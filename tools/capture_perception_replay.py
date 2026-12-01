#!/usr/bin/env python3
"""Capture actual detector outputs in an isolated ROS domain, without hardware.
Only processes spawned here are stopped. Original bags and runtime nodes are
never modified. Results are a NEW replay, not recovered historical outputs.
"""
import argparse,hashlib,json,os,re,signal,subprocess,time
from pathlib import Path
import numpy as np


def xyz(msg):
    fields={f.name:f.offset for f in msg.fields}
    if not all(k in fields for k in ['x','y','z']):return np.empty((0,3))
    endian='>' if msg.is_bigendian else '<'
    dtype=np.dtype(dict(names=['x','y','z'],formats=[endian+'f4']*3,
                       offsets=[fields[k] for k in ['x','y','z']],itemsize=msg.point_step))
    if not msg.width or not msg.height:return np.empty((0,3))
    a=np.ndarray((msg.height,msg.width),dtype=dtype,buffer=msg.data,strides=(msg.row_step,msg.point_step))
    p=np.column_stack([a[k].ravel() for k in ['x','y','z']]).astype(float)
    return p[np.isfinite(p).all(axis=1)]


def seconds(stamp):return stamp.sec+stamp.nanosec*1e-9


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--root',type=Path,default=Path('/data/robot_core'))
    ap.add_argument('--domain',type=int,default=78);ap.add_argument('--rate',type=float,default=1.0);args=ap.parse_args();root=args.root
    os.environ['ROS_DOMAIN_ID']=str(args.domain)
    os.environ['FASTRTPS_DEFAULT_PROFILES_FILE']=str(root/'scripts/config/fastdds_navigation_udp.xml')
    os.environ['FASTDDS_DEFAULT_PROFILES_FILE']=os.environ['FASTRTPS_DEFAULT_PROFILES_FILE']
    import yaml,rclpy
    from rclpy.parameter import Parameter
    from sensor_msgs.msg import PointCloud2
    from visualization_msgs.msg import MarkerArray
    from vision_msgs.msg import Detection2DArray
    from rclpy.qos import qos_profile_sensor_data
    base=root/'data/perception_exp';assets=base/'keyframes_v5';manifest=json.loads((assets/'manifest.json').read_text())
    audit={'domain':args.domain,'provenance':'NEW isolated replay of actual detector binary; not original historical output','scenes':{},'playback_rate':args.rate}
    binpath=root/'install/ws_perception/onboard_detector/lib/onboard_detector/detector_node'
    audit['detector_binary_sha256']=hashlib.sha256(binpath.read_bytes()).hexdigest()
    rclpy.init();owned=[];logs=[]
    def launch(cmd,path):
        log=path.open('w');logs.append(log)
        p=subprocess.Popen(cmd,env=os.environ.copy(),stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        owned.append(p);return p
    def stop_owned():
        for p in owned:
            if p.poll() is None:
                try:os.killpg(p.pid,signal.SIGINT)
                except ProcessLookupError:pass
        deadline=time.monotonic()+4
        while any(p.poll() is None for p in owned) and time.monotonic()<deadline:time.sleep(.1)
        for p in owned:
            if p.poll() is None:
                try:os.killpg(p.pid,signal.SIGKILL)
                except ProcessLookupError:pass
            try:p.wait(timeout=2)
            except subprocess.TimeoutExpired:pass
        owned.clear()
        for f in logs:f.close()
        logs.clear()
    try:
        for scene in ['S1','S2']:
            out=assets/('replay_'+scene);out.mkdir(exist_ok=True)
            cfg=yaml.safe_load((root/'perception/visual_dynamic_perception/runtime/336l/detector.yaml').read_text())
            p=cfg['/dynamic_detector']['ros__parameters']['onboard_detector'];p.update(odom_topic='/odometry_base',geometry_motion_classifier=True,semantic_assist=True,require_semantic_support=True)
            config=out/'detector.yaml';config.write_text(yaml.safe_dump(cfg,sort_keys=False))
            node=rclpy.create_node('perception_keyframe_capture_'+scene.lower(),parameter_overrides=[Parameter('use_sim_time',value=True)])
            frames=[e for e in manifest['keyframes'] if e['scene']==scene];best={};counts={}
            def receive(msg,name):
                counts[name]=counts.get(name,0)+1
                if hasattr(msg,'header'):t=seconds(msg.header.stamp)
                elif getattr(msg,'markers',None):t=max(seconds(m.header.stamp) for m in msg.markers)
                else:return
                for e in frames:
                    key=(e['label'],name);dt=abs(t-e['t_msg'])
                    if dt<=.3 and (key not in best or dt<best[key][0]):best[key]=(dt,msg,t)
            subs=[]
            for name,topic,cls in [('dynamic','/onboard_detector/dynamic_point_cloud',PointCloud2),('filtered','/onboard_detector/filtered_depth_cloud',PointCloud2),('boxes','/onboard_detector/dynamic_bboxes',MarkerArray),('tracked','/onboard_detector/tracked_bboxes',MarkerArray),('semantic','/detection/semantic_boxes',Detection2DArray)]:
                subs.append(node.create_subscription(cls,topic,lambda msg,n=name:receive(msg,n),qos_profile_sensor_data))
            detector=launch([str(binpath),'--ros-args','--params-file',str(config),'-p','use_sim_time:=true'],out/'detector.log')
            yolo=launch(['/usr/bin/python3',str(root/'perception/visual_dynamic_perception/scripts/yolo_semantics.py'),'--calibration',str(root/'perception/visual_dynamic_perception/runtime/336l/calibration.json'),'--ros-args','-p','use_sim_time:=true'],out/'yolo.log')
            deadline=time.monotonic()+4
            while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.1)
            if detector.poll() is not None or yolo.poll() is not None:raise RuntimeError('Replay frontend did not initialize; see '+str(out))
            bag=sorted(base.glob(scene+'_*/raw_bag'))[0]
            player=launch(['ros2','bag','play',str(bag),'--clock','100','--rate',str(args.rate)],out/'player.log')
            deadline=time.monotonic()+max(35,15/args.rate)
            while player.poll() is None and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.1)
            if player.poll() is None:raise TimeoutError('Replay exceeded deadline')
            until=time.monotonic()+.5
            while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.1)
            for e in frames:
                record={};dynamic=np.empty((0,3));filtered=np.empty((0,3));boxes=[]
                for name in ['dynamic','filtered','boxes','tracked','semantic']:
                    if (e['label'],name) not in best:continue
                    dt,msg,t=best[(e['label'],name)];record[name]={'stamp':t,'time_difference_s':dt}
                    if name=='dynamic':dynamic=xyz(msg)
                    if name=='filtered':filtered=xyz(msg)
                    if name in ['boxes','tracked']:
                        items=[]
                        for m in msg.markers:
                            if m.action!=m.ADD:continue
                            # Current publisher appends prior boxes' vertices. The LAST
                            # 24 LINE_LIST vertices belong to this box; do not mutate it.
                            pts=np.array([[v.x,v.y,v.z] for v in m.points[-24:]])
                            if not len(pts):continue
                            lo=pts.min(axis=0);hi=pts.max(axis=0)
                            match=re.search(r'obs\s+([+-]?[0-9.]+)\s+([+-]?[0-9.]+)',m.text)
                            items.append(dict(id=int(m.id),lo=lo.tolist(),hi=hi.tolist(),obs=[float(match.group(1)),float(match.group(2))] if match else ((lo+hi)/2)[:2].tolist(),text=m.text))
                        record[name]['items']=items
                        if name=='boxes':boxes=items
                    if name=='semantic':
                        record[name]['items']=[dict(xyxy=[d.bbox.center.position.x-d.bbox.size_x/2,d.bbox.center.position.y-d.bbox.size_y/2,d.bbox.center.position.x+d.bbox.size_x/2,d.bbox.center.position.y+d.bbox.size_y/2],score=d.results[0].hypothesis.score) for d in msg.detections if d.results and d.results[0].hypothesis.class_id=='person']
                selected=np.ones(len(dynamic),bool)
                target=next((b for b in boxes if b['id']==e['target_id']),None)
                if target is None and boxes:target=min(boxes,key=lambda b:abs(b['id']-e['target_id']))
                if target:
                    selected=np.all((dynamic>=np.array(target['lo'])-.01)&(dynamic<=np.array(target['hi'])+.01),axis=1)
                core=np.zeros(len(dynamic),bool);low=high=np.nan;center=np.full(3,np.nan)
                if selected.sum()>=6:
                    zs=np.sort(dynamic[selected,2]);low=float(zs[int(.35*(len(zs)-1))]);high=float(zs[int(.85*(len(zs)-1))]);core=selected&(dynamic[:,2]>=low)&(dynamic[:,2]<=high);center=np.median(dynamic[core],axis=0)
                path=assets/(scene+'_'+e['label']+'_detector_cloud.npz')
                np.savez_compressed(path,points_world=dynamic,selected=selected,core=core,background_world=filtered,center_world=center,height_bounds=[low,high])
                e['detector_cloud_path']=path.name;e['replay_outputs']=record;e['replay_selected_points']=int(selected.sum());e['replay_core_points']=int(core.sum())
                if target:e['replay_bbox_world']=target
                print(scene,e['label'],'dynamic points',len(dynamic),'target',selected.sum(),'core',core.sum(),'callbacks',counts,flush=True)
            audit['scenes'][scene]={'callback_counts':counts,'player_exit_code':player.poll(),'config_sha256':hashlib.sha256(config.read_bytes()).hexdigest()}
            node.destroy_node();stop_owned()
    finally:
        stop_owned();rclpy.shutdown()
    (assets/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
    (assets/'replay_audit.json').write_text(json.dumps(audit,ensure_ascii=False,indent=2))

if __name__=='__main__':main()

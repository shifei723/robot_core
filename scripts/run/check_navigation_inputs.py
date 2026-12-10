#!/usr/bin/env python3
"""Read-only navigation admission: fresh geometry, source timestamps and real feedback."""
import argparse,math,time,json
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image,CameraInfo,JointState
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32,Bool,String
from rcl_interfaces.srv import GetParameters


def main():
    ap=argparse.ArgumentParser();ap.add_argument('depth',nargs='?',default='/camera/depth/image_raw')
    ap.add_argument('--odom',default='/odometry_base');ap.add_argument('--camera-info',default='/camera/depth/camera_info')
    ap.add_argument('--calibration');ap.add_argument('--mount');ap.add_argument('--registered',action='store_true');ap.add_argument('--full',action='store_true')
    ap.add_argument('--require-leg',action='store_true');ap.add_argument('--require-prior',action='store_true');ap.add_argument('--expected-db')
    a=ap.parse_args();rclpy.init();n=rclpy.create_node('navigation_input_check')
    pending={'depth','odometry','camera_info'};latest={};subs=[];errors=[]
    if a.require_leg:pending.add('leg_height')
    if a.full:pending.update(['tracking','map','map_observation','command_gate'])
    if a.require_prior:pending.add('static_prior')
    def seconds():return n.get_clock().now().nanoseconds*1e-9
    def receive(kind,m):
        stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        if stamp<=0 or not -.05<=seconds()-stamp<=.5:return
        if kind=='odometry':
            p=m.pose.pose.position;q=m.pose.pose.orientation
            if m.header.frame_id!='world' or m.child_frame_id!='base_link' or not all(math.isfinite(v) for v in [p.x,p.y,p.z,q.x,q.y,q.z,q.w]):return
        if kind=='depth' and m.encoding not in ['16UC1','32FC1']:return
        latest[kind]=m;pending.discard(kind)
    for kind,topic,typ in [('depth',a.depth,Image),('odometry',a.odom,Odometry),('camera_info',a.camera_info,CameraInfo)]:
        subs.append(n.create_subscription(typ,topic,lambda m,k=kind:receive(k,m),qos_profile_sensor_data))
    def leg(m):
        source=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        if m.header.frame_id=='base_link' and m.name==['leg_height'] and len(m.position)==1 and math.isfinite(m.position[0]) and .08<=m.position[0]<=.45 and -.05<=seconds()-source<=.3:
            latest['leg_height']=source;pending.discard('leg_height')
    if a.require_leg:subs.append(n.create_subscription(JointState,'/robot/leg_height_stamped',leg,1))
    if a.full:
        from haven_planner_msgs.msg import DynamicObstacleArray
        from sensor_msgs.msg import PointCloud2
        def tracks(m):
            stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
            if m.healthy and m.header.frame_id=='world' and -.05<=seconds()-stamp<=.3:latest['tracking']=stamp;pending.discard('tracking')
        subs.append(n.create_subscription(DynamicObstacleArray,'/dynamic_obstacles/tracks',tracks,1))
        subs.append(n.create_subscription(PointCloud2,'/grid_map/occupancy',lambda m:receive('map',m),qos_profile_sensor_data))
        subs.append(n.create_subscription(Odometry,'/grid_map/sensor_pose_extrinsic',lambda m:receive('map_observation',m),qos_profile_sensor_data))
        if a.require_prior:subs.append(n.create_subscription(PointCloud2,'/grid_map/static_prior_applied',lambda m:receive('static_prior',m),1))
        def gate(m):
            if m.data=='READY':latest['command_gate']=seconds();pending.discard('command_gate')
        subs.append(n.create_subscription(String,'/navigation/command_gate/state',gate,1))
    deadline=time.monotonic()+12.
    try:
        while pending and time.monotonic()<deadline:rclpy.spin_once(n,timeout_sec=.1)
        if pending:errors.append('缺少新鲜输入：'+', '.join(sorted(pending)))
        image=latest.get('depth');info=latest.get('camera_info')
        if image is not None and info is not None:
            if image.header.frame_id!=info.header.frame_id or (image.width,image.height)!=(info.width,info.height):errors.append('深度与CameraInfo坐标帧/尺寸不一致')
            if a.calibration:
                report=json.loads(Path(a.calibration).read_text());expected=report['color_intrinsics' if a.registered else 'depth_intrinsics']
                actual=[info.k[0],info.k[4],info.k[2],info.k[5]]
                if any(not math.isfinite(v) or abs(v-e)>.1 for v,e in zip(actual,expected)):errors.append('当前CameraInfo与所用标定不一致')
        # Reject a reused localization process that still has the legacy IMU-origin bridge.
        if a.calibration:
            for node_name in ['odom_to_tf']+(['perception_imu_base'] if a.full else []):
                client=n.create_client(GetParameters,'/'+node_name+'/get_parameters')
                if not client.wait_for_service(timeout_sec=.5):errors.append(node_name+'参数服务不可用');continue
                request=GetParameters.Request();request.names=['calibration_file','geometry_signature'];f=client.call_async(request)
                rclpy.spin_until_future_complete(n,f,timeout_sec=1.)
                response=f.result() if f.done() else None
                if response is None or not response.values or Path(response.values[0].string_value)!=Path(a.calibration).resolve():errors.append(node_name+'仍使用旧标定/旧桥接，请重启定位链路')
                if response is not None and len(response.values)>1 and a.mount:
                    import sys
                    sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'tools'))
                    from prepare_336l_navigation import prepare
                    g,_=prepare(a.calibration,a.mount)
                    if response.values[1].string_value!=g.signature:errors.append(node_name+'的安装外参/标定已变更，请重启定位链路')
        if a.expected_db:
            if a.calibration and a.mount:
                import sys
                sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'tools'))
                from prepare_336l_navigation import prepare
                g,_=prepare(a.calibration,a.mount)
                metadata=Path(a.expected_db+'.navigation_geometry.json')
                if not metadata.exists() or json.loads(metadata.read_text()).get('signature')!=g.signature:errors.append('地图与当前安装外参/标定不匹配，需要重新建图')
            client=n.create_client(GetParameters,'/rtabmap/get_parameters')
            if client.wait_for_service(timeout_sec=.5):
                request=GetParameters.Request();request.names=['database_path'];f=client.call_async(request);rclpy.spin_until_future_complete(n,f,timeout_sec=1.)
                response=f.result() if f.done() else None
                if response is None or not response.values or Path(response.values[0].string_value).resolve()!=Path(a.expected_db).resolve():errors.append('运行中的RTAB-Map数据库与导航配置不一致')
            else:errors.append('RTAB-Map参数服务不可用')
        if a.full:
            client=n.create_client(GetParameters,'/wl_base_node/get_parameters')
            if not client.wait_for_service(timeout_sec=.5):errors.append('底盘未启动')
            else:
                request=GetParameters.Request();request.names=['command_source'];f=client.call_async(request)
                rclpy.spin_until_future_complete(n,f,timeout_sec=1.);response=f.result() if f.done() else None
                if response is None or not response.values or response.values[0].string_value!='navigation':errors.append('底盘没有切到导航安全出口')
        if a.full:
            for topic,allowed in [(t,'navigation_command_gate') for t in ['/cmd_vel','/cmd_posture','/navigation/chassis_cmd_vel','/navigation/chassis_cmd_posture']]:
                publishers=n.get_publishers_info_by_topic(topic)
                if len(publishers)!=1 or publishers[0].node_name!=allowed:errors.append(topic+'存在缺失或竞争的底盘指令发布者')
        # Admission requires simultaneous current evidence, not one message at any point in the wait.
        for kind in ['depth','odometry']+(['map','map_observation']+(['static_prior'] if a.require_prior else []) if a.full else []):
            if kind in latest:
                stamp=latest[kind].header.stamp
                if seconds()-(stamp.sec+stamp.nanosec*1e-9)>.5:errors.append(kind+'在检查结束前已过期')
        if a.require_leg and seconds()-latest.get('leg_height',-math.inf)>.5:errors.append('腿高反馈已过期')
        if a.full and seconds()-latest.get('tracking',-math.inf)>.3:errors.append('FRS健康快照已过期')
        if errors:
            print('[失败] '+'；'.join(errors),flush=True);return 1
        print('[输入就绪] 深度、标定、定位及所需闭环输入均有效',flush=True);return 0
    finally:n.destroy_node();rclpy.shutdown()
if __name__=='__main__':raise SystemExit(main())

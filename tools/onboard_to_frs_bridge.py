#!/usr/bin/env python3
"""Complete tracking snapshots -> ID-isolated, timestamped FRS state lifecycle."""
import json,math,time
from collections import deque
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Point
from sensor_msgs.msg import Image,CameraInfo
from nav_msgs.msg import Odometry
from frs_clearance import NearestPoseCache,pose_matrix,camera_from_world
from visualization_msgs.msg import Marker,MarkerArray
from haven_planner_msgs.msg import DynamicObstacle,DynamicObstacleArray
from tf2_ros import Buffer,TransformListener
from frs_bridge_core import BridgeCore,Config,observation_from_data,free_space_report,observation_identity,display_identity

class OnboardToFrsBridge(Node):
    def __init__(self):
        super().__init__('onboard_to_frs_bridge');c=Config()
        for field in c.__dataclass_fields__:setattr(c,field,self.declare_parameter(field,getattr(c,field)).value)
        if not 0<c.coast_seconds<=1.5 or not c.coast_seconds<=c.handover_seconds<=2. or not math.isfinite(c.unknown_seconds) or not 0<c.unknown_seconds<=5. or c.max_source_age<=0 or c.acceleration_sigma<0:raise ValueError('Invalid bridge lifecycle configuration')
        self.frame=self.declare_parameter('frame_id','world').value;self.core=BridgeCore(c);self.run_epoch=time.time_ns();self.last_publish=-1.;self.raw_velocity={};self.clear_votes={};self.event_offset=0
        self.pub=self.create_publisher(DynamicObstacleArray,'/dynamic_obstacles/tracks',10);self.vel_pub=self.create_publisher(MarkerArray,'/onboard_detector/dynamic_velocity_markers',10)
        self.sub=self.create_subscription(MarkerArray,'/onboard_detector/tracked_bboxes',self.on_markers,10)
        self.timer=self.create_timer(.05,self.on_timer);self.K=None;self.pending_depth=deque(maxlen=10)
        self.clear_enabled=self.declare_parameter('enable_free_space_clear',True).value
        self.depth_scale=self.declare_parameter('depth_scale',1000.).value
        self.tf=Buffer();self.listener=TransformListener(self.tf,self)
        self.clear_pose_source=self.declare_parameter('free_space_pose_source','high_rate').value
        self.clear_pose_topic=self.declare_parameter('clear_pose_topic','/odometry_imu_base').value
        self.clear_base_frame=self.declare_parameter('clear_base_frame','base_link').value
        delta=self.declare_parameter('clear_pose_max_delta',.01).value
        if self.clear_pose_source not in ['high_rate','tf'] or not math.isfinite(delta) or not 0<delta<=.02:
            raise ValueError('Invalid free-space pose selection')
        self.clear_poses=NearestPoseCache(self.frame,self.clear_base_frame,delta)
        self.clear_pose_sub=self.create_subscription(Odometry,self.clear_pose_topic,self.on_clear_pose,qos_profile_sensor_data)
        self.clearance=dict(pose_source=self.clear_pose_source,pose_topic=self.clear_pose_topic,
                            poses_received=0,poses_rejected=0,pose_matches=0,waiting_pose=0,
                            waiting_extrinsic=0,checked_frames=0,cleared_regions=0,
                            last_pose_delta_ms=None,last_transform_reason='startup',region_reasons={})
        self.info_frame=None;self.info_shape=None
        self.get_logger().info('UNKNOWN clearance: '+self.clear_pose_source+' pose selection, no interpolation; static base-camera extrinsics')

        self.depth_info_sub=self.create_subscription(CameraInfo,self.declare_parameter('camera_info_topic','/camera/depth/camera_info').value,self.on_info,qos_profile_sensor_data)
        self.depth_sub=self.create_subscription(Image,self.declare_parameter('depth_topic','/camera/depth/image_raw').value,self.on_depth,qos_profile_sensor_data)
        self.get_logger().info('FRS bridge: complete tracked snapshots, per-ID history, source observation times, bounded Coast -> UNKNOWN')
        if not c.use_tracker_covariance:self.get_logger().info('Base covariance uses explicit engineering noise; source-age propagation enabled. Tracker covariance is exported but requires separate calibration/validation.')

    @staticmethod
    def seconds(s):return s.sec+s.nanosec*1e-9
    @staticmethod
    def stamp(t):return Time(nanoseconds=int(round(max(0.,t)*1e9))).to_msg()

    def on_markers(self,msg):
        now=self.get_clock().now().nanoseconds*1e-9;observations=[];stamps=[];seen=set()
        for m in msg.markers:
            if m.header.frame_id and m.header.frame_id!=self.frame:
                self.get_logger().warning('Ignoring tracking snapshot in unexpected frame '+m.header.frame_id);return
            if m.action==Marker.DELETEALL:stamps.append(self.seconds(m.header.stamp));continue
            if m.action!=Marker.ADD:continue
            ident=observation_identity(m.id,m.text)
            if ident in seen:self.get_logger().warning('Ignoring duplicate-ID tracking snapshot');return
            o=observation_from_data(ident,self.seconds(m.header.stamp),m.text,[[p.x,p.y,p.z] for p in m.points],[m.pose.position.x,m.pose.position.y,m.pose.position.z],[m.scale.x,m.scale.y,m.scale.z])
            if o is None:continue
            seen.add(ident);observations.append(o);stamps.append(o.stamp);self.raw_velocity[ident]=o.velocity
        changed=self.core.process(observations,now,max(stamps) if stamps else None)
        if changed:self.publish(now)

    def on_timer(self):
        now=self.get_clock().now().nanoseconds*1e-9
        epoch=self.core.epoch;changed=self.core.process([],now,None)
        if epoch!=self.core.epoch:
            self.last_publish=-1.;self.raw_velocity.clear();self.clear_votes.clear()
            self.clear_poses.clear();self.pending_depth.clear();self.clearance['region_reasons'].clear()
        for m in list(self.pending_depth):
            age=now-self.seconds(m.header.stamp)
            if age>.3 or self.try_depth(m):self.pending_depth.remove(m)
        if changed or self.last_publish<0 or now-self.last_publish>=.35:self.publish(now)

    def publish(self,now):
        rows=self.core.snapshot(now)
        active_ids=set(self.core.tracks)
        self.raw_velocity={k:v for k,v in self.raw_velocity.items() if k in active_ids}
        self.clear_votes={k:v for k,v in self.clear_votes.items() if k in active_ids}
        unknown_ids={r['id'] for r in rows if r['state']==3}
        self.clearance['region_reasons']={k:v for k,v in self.clearance['region_reasons'].items() if k in unknown_ids}
        msg=DynamicObstacleArray();msg.header.stamp=self.stamp(now);msg.header.frame_id=self.frame;msg.epoch=self.run_epoch+self.core.epoch;msg.healthy=self.core.healthy(now)
        msg.status=json.dumps(dict(source='complete_tracking_snapshot',covariance='tracker_if_available' if self.core.config.use_tracker_covariance else 'engineering_with_age_propagation',source_age=now-self.core.frame_stamp if self.core.frame_stamp>=0 else None,unknown=sum(r['state']==3 for r in rows),unknown_retention_s=self.core.config.unknown_seconds,coasting=sum(r['state']==2 for r in rows),free_space_clearance=self.clearance))
        markers=MarkerArray();clear=Marker();clear.action=Marker.DELETEALL;clear.header=msg.header;markers.markers.append(clear)
        for i,r in enumerate(rows):
            o=DynamicObstacle();o.id=r['id'];o.state=r['state'];o.observed=r['observed'];o.last_observed=self.stamp(r['last_observed']);o.position.x,o.position.y,o.position.z=map(float,r['position']);o.velocity.x,o.velocity.y=map(float,r['velocity']);o.radius=float(r['radius']);o.covariance=list(map(float,r['covariance'].ravel()));msg.obstacles.append(o)
            c=self.core.tracks[r['id']];v=r['velocity'];p=r['position'];raw=self.raw_velocity.get(r['id'],np.zeros(2))
            if r['state']!=3:
                for j,(vel,ns,color) in enumerate([(raw,'kf_vel',(0.,.85,1.)),(v,'frs_vel',(1.,.55,0.))]):
                    m=Marker();m.header=msg.header;m.ns=ns;m.id=i*3+j;m.pose.orientation.w=1.;m.type=Marker.ARROW;m.action=Marker.ADD;m.points=[Point(x=float(p[0]),y=float(p[1]),z=float(p[2]+.15)),Point(x=float(p[0]+vel[0]),y=float(p[1]+vel[1]),z=float(p[2]+.15))];m.scale.x=.04;m.scale.y=.08;m.scale.z=.1;m.color.r,m.color.g,m.color.b=color;m.color.a=.9;markers.markers.append(m)
            text=Marker();text.header=msg.header;text.ns='frs_state';text.id=i*3+2;text.type=Marker.TEXT_VIEW_FACING;text.action=Marker.ADD;text.pose.position=Point(x=float(p[0]),y=float(p[1]),z=float(p[2]+.3));text.pose.orientation.w=1.;text.scale.z=.12;text.color.r=text.color.g=text.color.b=.9;text.color.a=1.;text.text=f'{display_identity(r["id"])} '+{1:'OBSERVED',2:'COAST',3:'UNKNOWN'}[r['state']]+f' age={now-r["last_observed"]:.2f}s';markers.markers.append(text)
        self.pub.publish(msg);self.vel_pub.publish(markers);self.last_publish=now
        for e in self.core.events[self.event_offset:]:self.get_logger().info(json.dumps(e))
        self.event_offset=len(self.core.events)

    def on_clear_pose(self,m):
        p=m.pose.pose.position;q=m.pose.pose.orientation
        self.clearance['poses_received']+=1
        now=self.get_clock().now().nanoseconds*1e-9
        accepted=self.clear_poses.add(self.seconds(m.header.stamp),(p.x,p.y,p.z),(q.x,q.y,q.z,q.w),
                                      m.header.frame_id,m.child_frame_id,now)
        if not accepted:self.clearance['poses_rejected']+=1

    def on_info(self,m):
        K=[m.k[0],m.k[4],m.k[2],m.k[5]]
        if not np.isfinite(K).all() or min(K[:2])<=0:return
        self.K=K;self.info_frame=m.header.frame_id;self.info_shape=(m.height,m.width) if m.height>0 and m.width>0 else None

    def depth_camera_from_world(self,m):
        if self.clear_pose_source=='tf':
            try:
                tr=self.tf.lookup_transform(m.header.frame_id,self.frame,Time.from_msg(m.header.stamp))
                q=tr.transform.rotation;p=tr.transform.translation
                self.clearance['last_transform_reason']='explicit_tf_mode'
                return pose_matrix((p.x,p.y,p.z),(q.x,q.y,q.z,q.w))
            except Exception:
                self.clearance['last_transform_reason']='waiting_dynamic_tf';return None
        selected=self.clear_poses.nearest(self.seconds(m.header.stamp))
        if selected is None:
            self.clearance['waiting_pose']+=1;self.clearance['last_transform_reason']='waiting_high_rate_pose';return None
        world_from_base,delta=selected
        try:
            # This path contains only rigid mounting transforms. No world-base TF query.
            tr=self.tf.lookup_transform(self.clear_base_frame,m.header.frame_id,Time())
            if tr.header.stamp.sec or tr.header.stamp.nanosec:
                self.clearance['last_transform_reason']='non_static_mount';return None
            q=tr.transform.rotation;p=tr.transform.translation
            base_from_camera=pose_matrix((p.x,p.y,p.z),(q.x,q.y,q.z,q.w))
        except Exception:
            self.clearance['waiting_extrinsic']+=1;self.clearance['last_transform_reason']='waiting_static_extrinsic';return None
        self.clearance['pose_matches']+=1;self.clearance['last_pose_delta_ms']=float(delta*1000.)
        self.clearance['last_transform_reason']='high_rate_pose_and_static_extrinsic'
        return camera_from_world(world_from_base,base_from_camera)

    def on_depth(self,m):
        if any(t.unknown for t in self.core.tracks.values()):
            self.pending_depth.append(m)
        else:self.pending_depth.clear()

    def try_depth(self,m):
        if not self.clear_enabled or self.K is None:return
        unknown={k:t for k,t in self.core.tracks.items() if t.unknown}
        if not unknown:return True
        t=self.seconds(m.header.stamp);now=self.get_clock().now().nanoseconds*1e-9
        if not -.05<=now-t<=.3:return
        try:
            if self.info_frame and self.info_frame!=m.header.frame_id:
                self.clearance['last_transform_reason']='camera_info_frame_mismatch';return True
            if self.info_shape and self.info_shape!=(m.height,m.width):
                self.clearance['last_transform_reason']='camera_info_size_mismatch';return True
            T=self.depth_camera_from_world(m)
            if T is None:return
            endian='>' if m.is_bigendian else '<'
            if m.encoding in ['16UC1','mono16']:dtype=np.dtype(endian+'u2');scale=self.depth_scale
            elif m.encoding=='32FC1':dtype=np.dtype(endian+'f4');scale=1.
            else:return
            depth=np.frombuffer(m.data,dtype).reshape(m.height,m.step//dtype.itemsize)[:,:m.width].astype(float)/scale
        except Exception:return
        clear=[];self.clearance['checked_frames']+=1
        self.clearance['region_reasons']={k:v for k,v in self.clearance['region_reasons'].items() if k in unknown}
        for ident,track in unknown.items():
            if t<max(track.stamp,track.last_real+self.core.config.coast_seconds):
                self.clearance['region_reasons'][ident]='depth_precedes_frozen_region';continue
            p,P=track.frozen;size=track.size.copy();size[:2]+=6*np.sqrt(np.maximum(np.diag(P)[:2],0.))
            report=free_space_report(depth,self.K,T,p,size);evidence=report['clear']
            self.clearance['region_reasons'][ident]=report['reason']
            count,last=self.clear_votes.get(ident,(0,-1.))
            if t<=last:continue
            count=count+1 if evidence and (last<0 or t-last<=.2) else (1 if evidence else 0);self.clear_votes[ident]=(count,t)
            if count>=3:clear.append(ident)
        if clear:
            self.core.clear_unknown(clear,t);self.clearance['cleared_regions']+=len(clear)
            for ident in clear:
                self.clear_votes.pop(ident,None);self.raw_velocity.pop(ident,None)
                self.clearance['region_reasons'].pop(ident,None)
            self.publish(now)
        return True

def main():
    rclpy.init();node=OnboardToFrsBridge()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()

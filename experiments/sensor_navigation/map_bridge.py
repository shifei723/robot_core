#!/usr/bin/env python3
"""Bridge estimated RTAB-Map evidence into continuous VIO world; no simulator access."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import time
import numpy as np,rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from sensor_msgs.msg import Image,PointCloud2,CameraInfo
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer,TransformListener
from scipy.spatial.transform import Rotation
from free_space import resample_observed_free
class MapBridge(Node):
 def __init__(self):
  super().__init__('estimated_map_bridge');self.buffer=Buffer();self.listener=TransformListener(self.buffer,self);self.clouds={};self.depth=deque(maxlen=12);self.info=None;self.last_prior=-1.;self.free_cache=None;self.free_transform=None;self.free_center=None;self.worker=ThreadPoolExecutor(max_workers=1);self.pending=None
  latch=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
  self.pub=self.create_publisher(PointCloud2,'/dynamic_obstacles/static_prior',latch)
  self.free=self.create_publisher(PointCloud2,'/grid_map/observed_free',latch)
  self.live=self.create_publisher(PointCloud2,'/sensor_navigation/observed_cloud',qos_profile_sensor_data)
  for topic in ['/cloud_obstacles','/sensor_navigation/mapper_free_voxels','/cloud_ground']:
   self.create_subscription(PointCloud2,topic,lambda m,t=topic:self.clouds.update({t:m}),latch)
  self.create_subscription(CameraInfo,'/camera/depth/camera_info',lambda m:setattr(self,'info',m),10)
  self.create_subscription(Image,'/camera/depth/image_raw',lambda m:self.depth.append(m),qos_profile_sensor_data)
  self.create_timer(.02,self.tick)
 def matrix(self,source,stamp=None):
  t=self.buffer.lookup_transform('world',source,rclpy.time.Time() if stamp is None else rclpy.time.Time.from_msg(stamp));q=t.transform.rotation;p=t.transform.translation
  return Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix(),np.array([p.x,p.y,p.z])
 def publish(self,p,pub):
  h=Header();h.frame_id='world';h.stamp=self.get_clock().now().to_msg();pub.publish(point_cloud2.create_cloud_xyz32(h,np.asarray(p,np.float32)))
 def tick(self):
  now=self.get_clock().now().nanoseconds*1e-9
  if now-self.last_prior>.3:
   for topic,pub in [('/cloud_obstacles',self.pub),('/sensor_navigation/mapper_free_voxels',self.free)]:
    m=self.clouds.get(topic)
    if m is None:continue
    try:
     r,p=self.matrix(m.header.frame_id);points=point_cloud2.read_points_numpy(m,field_names=('x','y','z'),skip_nans=True)
     if topic=='/sensor_navigation/mapper_free_voxels':
      _,center=self.matrix('base_link')
      if self.pending is not None and self.pending.done():
       self.free_cache,self.free_transform,self.free_center,ms=self.pending.result();self.pending=None
       self.get_logger().info(f'Observed-free resampling: {len(self.free_cache)} voxels, {ms:.1f} ms (background worker)')
      fresh=self.free_transform is not None and np.linalg.norm(p-self.free_transform[:,3])<.002 and np.linalg.norm(r-self.free_transform[:,:3])<.0007
      moved=self.free_center is None or np.linalg.norm(center-self.free_center)>.5
      if (not fresh or moved) and self.pending is None:
       matrix=np.c_[r,p]
       def calculate(points=points.copy(),r=r.copy(),p=p.copy(),center=center.copy(),matrix=matrix.copy()):
        start=time.perf_counter();result=resample_observed_free(points,r,p,center)
        return result,matrix,center,(time.perf_counter()-start)*1000
       self.pending=self.worker.submit(calculate)
      if fresh:
       # A measured, classified ground endpoint has the same Miss semantics as
       # the live ground-ray endpoint. This does not fill an extrapolated plane.
       ground=self.clouds.get('/cloud_ground')
       if ground is not None:
        gr,gp=self.matrix(ground.header.frame_id)
        support=point_cloud2.read_points_numpy(ground,field_names=('x','y','z'),skip_nans=True)@gr.T+gp
        self.publish(np.vstack([self.free_cache,support]),pub)
       else:self.publish(self.free_cache,pub)
     else:self.publish(points@r.T+p,pub)
    except Exception:continue
   self.last_prior=now
  if self.info is None:return
  while self.depth:
   m=self.depth[0];t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
   if now-t>.35:self.depth.popleft();continue
   try:r,p=self.matrix(m.header.frame_id,m.header.stamp)
   except Exception:break
   self.depth.popleft();d=np.frombuffer(m.data,'<u2').reshape(m.height,m.step//2)[:,:m.width][::4,::4]/1000.
   v,u=np.mgrid[0:m.height:4,0:m.width:4];valid=(d>.1)&(d<6.)
   points=np.c_[((u-self.info.k[2])*d/self.info.k[0])[valid],((v-self.info.k[5])*d/self.info.k[4])[valid],d[valid]]
   self.publish(points@r.T+p,self.live)
rclpy.init();node=MapBridge()
try:rclpy.spin(node)
finally:node.destroy_node();rclpy.shutdown()

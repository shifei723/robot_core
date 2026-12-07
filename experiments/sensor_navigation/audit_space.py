#!/usr/bin/env python3
"""Offline occupancy/observability diagnostic from real ROS messages, never used for control."""
import argparse,json,time
from pathlib import Path
import numpy as np,rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32
from sensor_msgs_py import point_cloud2
ap=argparse.ArgumentParser();ap.add_argument('output',type=Path);a=ap.parse_args();rclpy.init();n=rclpy.create_node('sensor_navigation_space_audit');received={};state={};subs=[]
for name,t in [('prior','/dynamic_obstacles/static_prior'),('free','/grid_map/observed_free'),('occupied','/grid_map/occupancy')]:
 def cb(m,name=name):received[name]=point_cloud2.read_points_numpy(m,field_names=('x','y','z'),skip_nans=True)
 q=qos_profile_sensor_data if name=='occupied' else QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
 subs.append(n.create_subscription(PointCloud2,t,cb,q))
subs.append(n.create_subscription(Odometry,'/odometry_base',lambda m:state.update(x=m.pose.pose.position.x,y=m.pose.pose.position.y,z=m.pose.pose.position.z),100))
subs.append(n.create_subscription(Float32,'/robot/leg_height',lambda m:state.update(h=m.data),10))
end=time.monotonic()+8
while time.monotonic()<end and not(len(received)==3 and 'h'in state and 'z'in state):rclpy.spin_once(n,timeout_sec=.05)
a.output.parent.mkdir(parents=True,exist_ok=True);np.savez_compressed(a.output,**received)
report={'counts':{k:len(v) for k,v in received.items()},'state':state}
if len(received)==3 and 'h' in state and 'z' in state:
 res=.05;obs=set(map(tuple,np.floor(received['occupied']/res).astype(int)));prior=set(map(tuple,np.floor(received['prior']/res).astype(int)));free=set(map(tuple,np.floor(received['free']/res).astype(int)))
 columns={}
 for x,y,z in prior:columns[x,y]=min(columns.get((x,y),10000),z)
 ground=state['z']-state['h']-.0322;iz0=int(np.floor((ground+res)/res));iz1=int(np.floor((ground+.4+.34+.03)/res))
 report['ground']=ground;report['samples']=[]
 for x in np.arange(.3,4.01,.3):
  # Diagnostic slice along the local corridor heading, not a planned command.
  y=state['y']-(x-state['x'])*.12;unknown=0;low=10000.;missing=[]
  for dx in range(-9,10):
   for dy in range(-9,10):
    if np.hypot(dx,dy)*res>=.43:continue
    ix,iy=np.floor((np.array([x,y])+np.array([dx,dy])*res)/res).astype(int);top=columns.get((ix,iy),10000);low=min(low,top*res)
    for z in range(iz0,min(iz1,top-1)+1):
     if(ix,iy,z)in obs:low=min(low,z*res);break
     if(ix,iy,z)not in free:unknown+=1;missing.append(z*res)
  report['samples'].append(dict(x=float(x),y=float(y),ceiling=low,cap_leg=low-.34-.03-ground-.0322,unknown=unknown,missing_z_range=[min(missing),max(missing)]if missing else None))
(a.output.with_suffix('.json')).write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2));n.destroy_node();rclpy.shutdown()

#!/usr/bin/env python3
"""RGB-D + stereo IR + IMU sensor simulator; no estimator-facing ground-truth pose/TF."""
import argparse,csv,json,time
from pathlib import Path
import cv2,numpy as np,rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image,Imu,CameraInfo,JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32,String
from rosgraph_msgs.msg import Clock
from scene import Scene,WIDTH,HEIGHT,FX,CX,CY,BASELINE

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--scene-style',choices=['legacy','indoor'],default='indoor');ap.add_argument('--phase',choices=['mapping','localization'],required=True)
    ap.add_argument('--output',type=Path,required=True);ap.add_argument('--duration',type=float,default=100)
    ap.add_argument('--nominal-leg-height',type=float,default=.25);ap.add_argument('--beam-clearance',type=float,default=.61);ap.add_argument('--rate',type=float,default=.6);ap.add_argument('--image-hz',type=float,default=15.)
    a=ap.parse_args();a.output.mkdir(parents=True,exist_ok=True);(a.output/'frames').mkdir(exist_ok=True)
    rclpy.init();node=rclpy.create_node('stereo_rgbd_sensor_sim',parameter_overrides=[Parameter('use_sim_time',value=True)])
    scene=Scene(a.beam_clearance,style=a.scene_style);rng=np.random.default_rng(37);t=0.;dt=.005;next_image=0.;next_save=0.
    x,y,yaw=(0.,0.,0.) if a.phase=='mapping' else (.3,-.12,.12)
    h=a.nominal_leg_height;hv=0.;vx=wz=0.;previous_velocity=np.zeros(3);cmd=[0.,0.,-1e6];height=[a.nominal_leg_height];mode=[a.phase]
    node.create_subscription(Twist,'/cmd_vel',lambda m:cmd.__setitem__(slice(None),[m.linear.x,m.angular.z,t]),10)
    node.create_subscription(Float32,'/leg_height_cmd',lambda m:height.__setitem__(0,float(m.data)),10)
    node.create_subscription(String,'/sim/mode',lambda m:mode.__setitem__(0,m.data),10)
    clock=node.create_publisher(Clock,'/clock',10)
    pubs={k:node.create_publisher(Image,'/camera/'+k+'/image_raw',10) for k in ['left_ir','right_ir','depth','color']}
    infos={k:node.create_publisher(CameraInfo,'/camera/'+k+'/camera_info',10) for k in ['left_ir','right_ir','depth','color']}
    imu_pub=node.create_publisher(Imu,'/camera/gyro_accel/sample',400)
    leg_pub=node.create_publisher(Float32,'/robot/leg_height',10);joint_pub=node.create_publisher(JointState,'/joint_states',10)
    truth_pub=node.create_publisher(Odometry,'/evaluation/ground_truth',10)
    raw= (a.output/'truth.csv').open('w');writer=csv.writer(raw);writer.writerow(['t','x','y','yaw','leg_height','base_z','vx','wz','collision','height_contact'])
    def image(data,encoding,frame,stamp):
        m=Image();m.header.stamp=stamp;m.header.frame_id=frame;m.height=HEIGHT;m.width=WIDTH;m.encoding=encoding
        m.step=data.strides[0];m.data=np.ascontiguousarray(data).tobytes();return m
    wall_start=time.monotonic();ticks=0;wheel_angle=np.zeros(2)
    try:
        while rclpy.ok() and t<a.duration:
            rclpy.spin_once(node,timeout_sec=0.)
            if mode[0]=='mapping':
                if t<3:target_v=.06*np.sin(t*2);target_w=0.;target_h=a.nominal_leg_height+.008*np.sin(t*3)
                elif t<21:target_v=.2;target_w=0.;target_h=a.nominal_leg_height if t<10 else .17
                elif t<25:target_v=.15;target_w=0.;target_h=.17
                elif t<32:target_v=0.;target_w=np.pi/7;target_h=.17
                elif t<52:target_v=.2;target_w=0.;target_h=.17
                elif t<59:target_v=0.;target_w=np.pi/7;target_h=.17
                else:target_v=target_w=0.;target_h=a.nominal_leg_height
            elif mode[0]=='localization':
                target_v=.065*(1-np.cos(2*t)) if t<5 else 0.;target_w=0.
                target_h=a.nominal_leg_height+.008*np.sin(t*3) if t<5 else a.nominal_leg_height
            elif mode[0]=='stop':
                # Mission arrival stops planar motion only. Height remains the actual controller command.
                target_v=target_w=0.;target_h=height[0]
            else:
                target_v,target_w=(cmd[:2] if t-cmd[2]<.5 else [0.,0.]);target_h=height[0]
            target_v=np.clip(target_v,-.4,.4);target_w=np.clip(target_w,-.8,.8);target_h=np.clip(target_h,.14,.37)
            vx+=np.clip(target_v-vx,-.35*dt,.35*dt);wz+=np.clip(target_w-wz,-1.*dt,1.*dt)
            old_h=h
            desired_hv=np.clip(4*(target_h-h),-.08,.08);hv+=np.clip(desired_hv-hv,-.4*dt,.4*dt);h+=hv*dt
            vertical_contact=bool(h>old_h and scene.collision(x,y,h+.0322))
            if vertical_contact:h=old_h;hv=0.
            nx=x+vx*np.cos(yaw)*dt;ny=y+vx*np.sin(yaw)*dt
            collision=bool(scene.collision(nx,ny,h+.0322) or vertical_contact)
            if collision:velocity=np.array([0.,0.,hv])
            else:x,y=nx,ny;velocity=np.array([vx*np.cos(yaw),vx*np.sin(yaw),hv])
            yaw+=wz*dt;acc=(velocity-previous_velocity)/dt;previous_velocity=velocity.copy()
            t+=dt;ticks+=1;stamp=rclpy.time.Time(seconds=1.+t).to_msg();cm=Clock();cm.clock=stamp;clock.publish(cm)
            c,s=np.cos(yaw),np.sin(yaw);r=np.array([[c,-s,0],[s,c,0],[0,0,1.]])
            im=Imu();im.header.stamp=stamp;im.header.frame_id='body';specific=r.T@(acc+np.array([0,0,9.81]))+rng.normal(0,.005,3)
            im.linear_acceleration.x,im.linear_acceleration.y,im.linear_acceleration.z=map(float,specific)
            im.angular_velocity.z=float(wz+rng.normal(0,.0002));im.angular_velocity.x=float(rng.normal(0,.0002));im.angular_velocity.y=float(rng.normal(0,.0002))
            imu_pub.publish(im)
            if ticks%4==0:
                measured_h=float(h+rng.normal(0,.0002));leg_pub.publish(Float32(data=measured_h))
                wheel_angle+=(np.array([vx-.23*wz,vx+.23*wz])/.0922)*dt*4
                js=JointState();js.header.stamp=stamp;js.name=['left_wheel','right_wheel','leg_extension'];js.position=[*map(float,wheel_angle),measured_h];joint_pub.publish(js)
                gt=Odometry();gt.header.stamp=stamp;gt.header.frame_id='evaluation_world';gt.child_frame_id='evaluation_robot'
                gt.pose.pose.position.x=x;gt.pose.pose.position.y=y;gt.pose.pose.position.z=h+.0322;gt.pose.pose.orientation.z=float(np.sin(yaw/2));gt.pose.pose.orientation.w=float(np.cos(yaw/2))
                truth_pub.publish(gt);writer.writerow([t,x,y,yaw,h,h+.0322,vx,wz,int(collision),int(vertical_contact)])
            if t>=next_image:
                pos=np.array([x,y,h+.0322]);rgb,depth=scene.render(pos,yaw);right,_=scene.render(pos,yaw,True)
                left_gray=cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY);right_gray=cv2.cvtColor(right,cv2.COLOR_RGB2GRAY)
                depth=np.clip(depth+rng.normal(0,.001,depth.shape)*(depth>0),0,65.)
                arrays={'left_ir':(left_gray,'mono8'),'right_ir':(right_gray,'mono8'),'depth':(np.round(depth*1000).astype('<u2'),'16UC1'),'color':(rgb,'rgb8')}
                for key,(data,encoding) in arrays.items():
                    frame='camera_right_optical' if key=='right_ir' else 'camera_left_optical';pubs[key].publish(image(data,encoding,frame,stamp))
                    ci=CameraInfo();ci.header.stamp=stamp;ci.header.frame_id=frame;ci.width=WIDTH;ci.height=HEIGHT;ci.distortion_model='plumb_bob';ci.d=[0.]*5
                    ci.k=[FX,0.,CX,0.,FX,CY,0.,0.,1.];ci.r=[1.,0.,0.,0.,1.,0.,0.,0.,1.]
                    ci.p=[FX,0.,CX,-FX*BASELINE if key=='right_ir' else 0.,0.,FX,CY,0.,0.,0.,1.,0.];infos[key].publish(ci)
                if t>=next_save:
                    cv2.imwrite(str(a.output/'frames'/f'{t:08.2f}.jpg'),cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR));next_save=t+.5
                next_image+=1/a.image_hz
            deadline=wall_start+t/max(a.rate,.01);delay=deadline-time.monotonic()
            if delay>0:time.sleep(delay)
    finally:
        raw.close();(a.output/'simulator_summary.json').write_text(json.dumps(dict(phase=a.phase,scene_style=a.scene_style,beam_clearance=a.beam_clearance,nominal_leg_height=a.nominal_leg_height,duration=t,wall_seconds=time.monotonic()-wall_start,model='bounded kinematic actuator with geometric collision checking, not balance/contact dynamics',truth_topic='/evaluation/ground_truth',sensor_sources=['stereo textured rendering','depth rendering','specific-force IMU model','noisy joint encoders']),indent=2));node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()

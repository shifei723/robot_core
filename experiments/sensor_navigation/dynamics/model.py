"""Freeze the existing CAD/inertia/closed-chain model and add physical test geometry."""
import hashlib,json,shutil
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import mujoco
A=np.array([[0.,-1.,0.],[1.,0.,0.],[0.,0.,1.]]) # FLU -> native robot: native forward is +Y.
def create_model(destination,reference,beam=.68,initial=(0.,0.,0.),hip_limit=12.):
 destination=Path(destination);destination.mkdir(parents=True,exist_ok=True);reference=Path(reference)
 source=reference/'assets/mjcf';robot=ET.parse(source/'slash.xml').getroot()
 assets=destination/'robot_assets';assets.mkdir(exist_ok=True)
 hashes={}
 for item in robot.findall('./asset/*[@file]'):
  relative=Path(item.get('file'));target=assets/relative;target.parent.mkdir(parents=True,exist_ok=True)
  shutil.copy2(source/relative,target);hashes[str(relative)]=hashlib.sha256(target.read_bytes()).hexdigest();item.set('file',str(target.resolve()))
 for actuator in robot.findall('./actuator/position'):
  actuator.set('forcerange',f'{-hip_limit} {hip_limit}')
  actuator.set('forcelimited','true')
 # Sensor site is colocated with navigation base, FLU aligned: no IMU lever arm approximation.
 body=robot.find('./worldbody/body[@name="base_link"]')
 ET.SubElement(body,'site',name='navigation_imu',pos='0 0 0',quat='.707106781 0 0 .707106781',size='.005',group='4')
 sensor=robot.find('sensor');ET.SubElement(sensor,'gyro',name='navigation_gyro',site='navigation_imu');ET.SubElement(sensor,'accelerometer',name='navigation_acc',site='navigation_imu')
 root=ET.Element('mujoco',model='slash_sensor_navigation_dynamics')
 ET.SubElement(root,'option',timestep='.002',gravity='0 0 -9.81',integrator='implicitfast',iterations='50',tolerance='1e-10')
 for child in list(robot):root.append(child)
 world=root.find('worldbody')
 ET.SubElement(world,'geom',name='floor',type='plane',pos='0 0 0',size='10 10 .1',rgba='.75 .75 .72 1',friction='1 .005 .001',condim='6')
 for name,pos,size in [('left_wall',(2.3,1.45,1.2),(3.5,.05,1.2)),('right_wall',(2.3,-1.45,1.2),(3.5,.05,1.2)),('back_wall',(-1.25,0,1.2),(.05,1.4,1.2)),('end_wall',(5.85,0,1.2),(.05,1.4,1.2)),('low_beam',(2.85,0,beam+.08),(.35,1.4,.08))]:
  ET.SubElement(world,'geom',name=name,type='box',pos=' '.join(map(str,pos)),size=' '.join(map(str,size)),rgba='.55 .6 .65 1',friction='.8 .005 .001')
 ET.SubElement(world,'light',pos='2 0 5',dir='0 0 -1',directional='true')
 # Native robot forward +Y is rotated to world +X. Reset position ONLY before physics begins.
 angle=initial[2]-np.pi/2
 root.append(ET.fromstring(f'<keyframe><key name="home" qpos="{initial[0]} {initial[1]} .5 {np.cos(angle/2)} 0 0 {np.sin(angle/2)} .88 1.42 .88 1.42 0 .73 -1.18 .73 1.18 0" ctrl="1.008 1.008 1.008 1.008 0 0"/></keyframe>'))
 ET.SubElement(root,'visual');ET.SubElement(root.find('visual'),'global',offwidth='1280',offheight='720')
 path=destination/'scene.xml';ET.ElementTree(root).write(path,encoding='utf-8',xml_declaration=True)
 (destination/'model_provenance.json').write_text(json.dumps(dict(source=str(reference),assets_sha256=hashes,hip_force_limit_Nm=hip_limit,wheel_force_limit_Nm=5.,beam_clearance=beam,native_forward='+Y',imu_frame='FLU, colocated with base',constraints='free base + 2 five-bar connect equality constraints; no planar weld or pose servo'),indent=2))
 return path

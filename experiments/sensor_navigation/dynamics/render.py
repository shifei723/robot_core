#!/usr/bin/env python3
"""Render recorded MuJoCo states only: no controller or state integration in this script."""
import argparse,json,os
os.environ.setdefault('MUJOCO_GL','egl')
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np,mujoco
from PIL import Image,ImageDraw
ap=argparse.ArgumentParser();ap.add_argument('run',type=Path);ap.add_argument('--output',type=Path);a=ap.parse_args()
if (a.run/'telemetry.npz').exists():
 data=np.load(a.run/'telemetry.npz');states=np.column_stack([data['t'],data['qpos']]);xml=a.run/'model/scene.xml'
else:
 data=np.load(a.run/'physics_states.npz');states=data['states'];xml=a.run/'physics_model/scene.xml'
root=ET.parse(xml).getroot()
# Paths in Docker-generated XML point to /repo; repair only visualization file references for host replay.
repo=Path(__file__).resolve().parents[3]
for item in root.findall('./asset/*[@file]'):
 value=item.get('file')
 if value.startswith('/repo/'):item.set('file',str(repo/value[len('/repo/'):]))
model=mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'));d=mujoco.MjData(model)
for name in ['left_wall','right_wall','back_wall','end_wall']:
 model.geom_group[model.geom(name).id]=4
option=mujoco.MjvOption();option.geomgroup[4]=0
model.geom_rgba[model.geom('low_beam').id,3]=.25
renderer=mujoco.Renderer(model,height=480,width=800);camera=mujoco.MjvCamera();camera.distance=2.1;camera.elevation=-13;camera.azimuth=120
frames=[]
for i in np.linspace(0,len(states)-1,min(120,len(states))).astype(int):
 d.qpos[:]=states[i,1:];mujoco.mj_forward(model,d)
 camera.lookat[:]=[d.qpos[0],d.qpos[1],.32];renderer.update_scene(d,camera=camera,scene_option=option)
 rgb=renderer.render();frame=Image.fromarray(rgb);draw=ImageDraw.Draw(frame);draw.rectangle((0,0,800,25),fill='white');draw.text((12,5),f'MuJoCo contact dynamics | t={states[i,0]:.2f} s | free base, motor torques, wheel contacts',fill='black');frames.append(frame)
output=a.output or a.run/'contact_dynamics.gif';frames[0].save(output,save_all=True,append_images=frames[1:],duration=120,loop=0);frames[len(frames)//2].save(output.with_suffix('.png'));renderer.close();print(output)

"""Offline XML/CAD side-view renderer. It is never imported by a control process.
Joint configuration comes from recorded MuJoCo replay, not from a drawn envelope.
The sprite is placed at recorded physical base height, for offline replay only.
"""
import os
os.environ.setdefault('MUJOCO_GL','egl')
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import mujoco

class RobotSideView:
    def __init__(self,run,width=560,height=420):
        run=Path(run);self.states=np.load(run/'simulation/physics_states.npz')['states']
        root=ET.parse(run/'simulation/physics_model/scene.xml').getroot();repo=Path(__file__).resolve().parents[3]
        for item in root.findall('./asset/*[@file]'):
            value=item.get('file')
            if value.startswith('/repo/'):item.set('file',str(repo/value[len('/repo/'):]))
        self.model=mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'));self.data=mujoco.MjData(self.model)
        self.model.vis.global_.orthographic=1;self.model.vis.global_.fovy=.90;self.model.vis.global_.ipd=0.
        self.base=self.model.body('base_link').id
        # Hide static scene and debug/collision display geometries only in this cutout.
        self.model.geom_group[self.model.geom_bodyid==0]=4
        self.option=mujoco.MjvOption();self.option.geomgroup[4]=0;self.option.geomgroup[3]=0
        self.renderer=mujoco.Renderer(self.model,height=height,width=width)
        self.camera=mujoco.MjvCamera();self.camera.orthographic=1;self.camera.distance=1.6;self.camera.elevation=0.
    def frame(self,t):
        i=int(np.argmin(abs(self.states[:,0]-t)));self.data.qpos[:]=self.states[i,1:];mujoco.mj_forward(self.model,self.data)
        p=self.data.xpos[self.base];native=self.data.xmat[self.base].reshape(3,3)
        forward=native[:,1];yaw=np.arctan2(forward[1],forward[0])
        self.camera.azimuth=np.rad2deg(yaw)+90.;self.camera.lookat[:]=[p[0],p[1],p[2]+.10]
        self.renderer.update_scene(self.data,camera=self.camera,scene_option=self.option)
        rgb=self.renderer.render().copy();self.renderer.enable_segmentation_rendering();seg=self.renderer.render();self.renderer.disable_segmentation_rendering()
        geom=seg[:,:,0];mask=(seg[:,:,1]==int(mujoco.mjtObj.mjOBJ_GEOM))&(geom>=0)&(geom<self.model.ngeom)
        visible=np.zeros_like(mask);visible[mask]=self.model.geom_bodyid[geom[mask]]>0
        rgba=np.dstack([rgb,visible.astype('uint8')*255])
        camera=self.renderer.scene.camera[0];half_y=(camera.frustum_top-camera.frustum_bottom)/2
        half_x=half_y*rgb.shape[1]/rgb.shape[0]
        centre=float(p[2])+.10
        self.base_height=float(p[2])
        return rgba,[-half_x,half_x,centre-half_y,centre+half_y],float(self.states[i,0])
    def close(self):self.renderer.close()

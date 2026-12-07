"""Sensor consistency tests; simulator geometry is used only for independent checks."""
import unittest
import cv2,numpy as np
from calibration import FX,BASELINE
from scene import Scene
from free_space import resample_observed_free
class SensorModel(unittest.TestCase):
 def test_stereo_disparity_agrees_with_rendered_depth(self):
  scene=Scene();left,depth=scene.render(np.array([0,0,.2822]),0);right,_=scene.render(np.array([0,0,.2822]),0,True)
  left=cv2.cvtColor(left,cv2.COLOR_RGB2GRAY);right=cv2.cvtColor(right,cv2.COLOR_RGB2GRAY)
  features=cv2.goodFeaturesToTrack(left,200,.01,9)
  matched,status,error=cv2.calcOpticalFlowPyrLK(left,right,features,None,winSize=(21,21),maxLevel=3)
  p=features[:,0];q=matched[:,0];x=p[:,0].astype(int);y=p[:,1].astype(int)
  disparity=p[:,0]-q[:,0];expected=FX*BASELINE/np.maximum(depth[y,x],1e-8)
  good=(status[:,0]>0)&(np.abs(p[:,1]-q[:,1])<.8)&(expected>3)&(disparity>2)
  self.assertGreater(np.count_nonzero(good),30)
  self.assertLess(float(np.median(np.abs(disparity[good]-expected[good])/expected[good])),.12)
 def test_material_changes_rgb_but_preserves_depth_geometry(self):
  pos=np.array([.5,0.,.35]);old=Scene(.68,style='legacy');new=Scene(.68,style='indoor')
  a,da=old.render(pos,0.);b,db=new.render(pos,0.)
  np.testing.assert_array_equal(da,db)
  self.assertGreater(float(np.mean(np.abs(a.astype(float)-b.astype(float)))),10.)
 def test_unknown_neighbour_is_not_filled_during_voxel_resampling(self):
  p=(np.indices((5,5,5)).reshape(3,-1).T+.5)*.05
  self.assertEqual(len(resample_observed_free(p,np.eye(3),np.zeros(3),np.ones(3)*.1,padding=0)),125)
  self.assertEqual(len(resample_observed_free(p,np.eye(3),np.array([.023,0,0]),np.ones(3)*.1,padding=0)),100)
  self.assertEqual(len(resample_observed_free(p,np.eye(3),np.zeros(3),np.ones(3)*.1)),27)
if __name__=='__main__':unittest.main()

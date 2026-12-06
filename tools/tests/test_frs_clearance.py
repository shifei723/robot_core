import unittest
import numpy as np
from frs_clearance import NearestPoseCache,pose_matrix,camera_from_world
from frs_bridge_core import free_space_report

class ClearanceTests(unittest.TestCase):
 def test_nearest_discrete_pose_is_not_interpolation(self):
  c=NearestPoseCache(max_delta=.01);c.add(10.,(0,0,0),(0,0,0,1),'world','base_link',10.)
  c.add(10.01,(1,0,0),(0,0,0,1),'world','base_link',10.01)
  T,delta=c.nearest(10.004);self.assertAlmostEqual(T[0,3],0.);self.assertAlmostEqual(delta,-.004)
  self.assertIsNone(c.nearest(10.1))
 def test_invalid_and_wrong_frame_poses_cannot_clear(self):
  c=NearestPoseCache()
  for p,q,frame,child in [((np.nan,0,0),(0,0,0,1),'world','base_link'),((0,0,0),(0,0,0,0),'world','base_link'),((0,0,0),(0,0,0,1),'map','base_link'),((0,0,0),(0,0,0,1),'world','body')]:self.assertFalse(c.add(10.,p,q,frame,child,10.))
  self.assertFalse(c.add(11.,(0,0,0),(0,0,0,1),'world','base_link',10.));self.assertIsNone(c.nearest(10.))
 def test_static_extrinsic_direction_and_camera_rotation(self):
  B=pose_matrix((1,2,0),(0,0,np.sqrt(.5),np.sqrt(.5)))
  C=pose_matrix((.02,0,0),(-.5,.5,-.5,.5));T=camera_from_world(B,C)
  q=np.array([0,0,2,1]);world=B@C@q;np.testing.assert_allclose(T@world,q,atol=1e-12)
  report=free_space_report(np.full((200,200),4.),[100,100,100,100],T,world[:3],[.4,.4,.4]);self.assertTrue(report['clear'])
 def test_occupied_occluded_invalid_and_out_of_view_are_retained(self):
  K=[100,100,100,100];T=np.eye(4);p=[0,0,2];size=[.4,.4,.6]
  self.assertEqual(free_space_report(np.full((200,200),2.),K,T,p,size)['reason'],'occupied_or_occluded')
  self.assertEqual(free_space_report(np.zeros((200,200)),K,T,p,size)['reason'],'invalid_depth')
  self.assertEqual(free_space_report(np.full((200,200),4.),K,T,[4,0,2],size)['reason'],'outside_view')
  self.assertEqual(free_space_report(np.full((200,200),4.),K,T,[0,0,-2],size)['reason'],'behind_camera')
 def test_cache_is_bounded_and_accepts_out_of_order_samples(self):
  c=NearestPoseCache()
  for t in np.arange(10.,15.,.005):self.assertTrue(c.add(t,(0,0,0),(0,0,0,1),'world','base_link',t))
  self.assertLessEqual(len(c.samples),512);self.assertLessEqual(c.samples[-1].stamp-c.samples[0].stamp,2.)
  self.assertFalse(c.add(10.,(0,0,0),(0,0,0,1),'world','base_link',15.))
  self.assertTrue(c.add(14.123,(1,0,0),(0,0,0,1),'world','base_link',15.));self.assertAlmostEqual(c.nearest(14.123)[0][0,3],1.)
if __name__=='__main__':unittest.main(verbosity=2)

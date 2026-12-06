import unittest
import numpy as np
from frs_bridge_core import BridgeCore,Observation,observation_identity,display_identity

def obs(t,v=.5,ident='a',coast=False):return Observation(ident,t,np.array([0.,0.,1.]),np.array([v,0.]),np.array([.4,.4,1.]),True,coast,1)
class LifecycleTests(unittest.TestCase):
 def test_unknown_only_lasts_point_three_seconds(self):
  b=BridgeCore();b.process([obs(10)],10,10);b.snapshot(10)
  self.assertEqual(b.snapshot(10.81)[0]['state'],3)
  self.assertEqual(b.snapshot(11.099)[0]['state'],3)
  self.assertTrue(b.process([],11.1,None));self.assertFalse(b.snapshot(11.1));self.assertNotIn('a',b.tracks)
 def test_late_snapshot_does_not_extend_unknown_lifetime(self):
  b=BridgeCore();b.process([obs(10)],10,10);self.assertFalse(b.snapshot(30))
 def test_reobservation_before_expiry_refreshes_lifetime(self):
  b=BridgeCore();b.process([obs(10)],10,10);b.snapshot(10.9)
  b.process([obs(11.0,-.7)],11.05,11.0);self.assertTrue(b.snapshot(11.12));self.assertLess(b.tracks['a'].velocity[0],0)
 def test_coast_messages_cannot_keep_unknown_alive(self):
  b=BridgeCore();b.process([obs(10)],10,10);b.snapshot(10)
  for t in [10.5,10.9,11.0,11.1,11.2]:b.process([obs(t,coast=True)],t,t);r=b.snapshot(t)
  self.assertFalse(r)
 def test_retired_target_starts_with_own_velocity(self):
  b=BridgeCore();b.process([obs(10,1.)],10,10);b.snapshot(11.1)
  b.process([obs(11.2,-.7)],11.2,11.2);self.assertAlmostEqual(b.snapshot(11.2)[0]['velocity'][0],-.7)
 def test_same_public_number_with_different_generation_is_not_same_track(self):
  first=observation_identity(0,'Vx 1 Vy 0 uid 999_0_1');second=observation_identity(0,'Vx -1 Vy 0 uid 999_0_2')
  self.assertNotEqual(first,second);self.assertEqual(display_identity(first),'onboard_0');self.assertEqual(display_identity(second),'onboard_0')
  b=BridgeCore();b.process([obs(10,1,first)],10,10);b.snapshot(10);b.process([obs(10.1,-.7,second)],10.1,10.1)
  result={r['id']:r for r in b.snapshot(10.1)};self.assertLess(result[second]['velocity'][0],0)
 def test_legacy_ids_are_supported(self):self.assertEqual(observation_identity(5,'Vx 0 Vy 1'),'onboard_5')
if __name__=='__main__':unittest.main(verbosity=2)

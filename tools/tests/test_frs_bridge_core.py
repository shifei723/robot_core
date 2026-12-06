import unittest
import numpy as np
from frs_bridge_core import BridgeCore,Config,Observation,free_space_evidence

def obs(i,t,x=0.,v=.5,dyn=True,coast=False,sem=1):
 return Observation(i,t,np.array([x,0.,1.]),np.array([v,0.]),np.array([.4,.4,1.6]),dyn,coast,sem,-1.)
class BridgeTests(unittest.TestCase):
 def test_new_id_never_inherits_velocity(self):
  b=BridgeCore();b.process([obs('old',10,0,1.)],10.,10.);b.snapshot(10.)
  b.process([obs('new',10.1,.3,-.7)],10.1,10.1);r=next(r for r in b.snapshot(10.1) if r['id']=='new');self.assertLess(r['velocity'][0],0)
 def test_duplicate_source_not_new_observation(self):
  b=BridgeCore();o=obs('a',10);b.process([o],10.2,10);r=b.snapshot(10.2)[0];self.assertTrue(r['observed']);self.assertEqual(r['last_observed'],10.)
  self.assertFalse(b.process([o],10.3,10));r=b.snapshot(10.3)[0];self.assertFalse(r['observed']);self.assertEqual(r['last_observed'],10.)
 def test_delay_propagated_once(self):
  b=BridgeCore();b.process([obs('a',10,0,1.)],10.3,10);r=b.snapshot(10.3)[0];self.assertAlmostEqual(r['position'][0],.3);self.assertGreater(r['covariance'][0,0],.0025)
 def test_coast_ignores_fake_measurement_and_expires(self):
  b=BridgeCore();b.process([obs('a',10,0,1.)],10,10);b.snapshot(10)
  b.process([obs('a',10.1,99,1.,coast=True)],10.1,10.1);r=b.snapshot(10.1)[0];self.assertFalse(r['observed']);self.assertAlmostEqual(r['position'][0],.1);self.assertEqual(r['last_observed'],10.)
  r=b.snapshot(10.9)[0];self.assertEqual(r['state'],3);p=r['position'].copy();P=r['covariance'].copy();r=b.snapshot(11.)[0];np.testing.assert_allclose(r['position'],p);np.testing.assert_allclose(r['covariance'],P);np.testing.assert_allclose(r['velocity'],0)
 def test_transient_dynamic_flag_does_not_delete(self):
  b=BridgeCore();b.process([obs('a',10,0)],10,10);b.snapshot(10)
  b.process([obs('a',10.2,.1,dyn=False)],10.2,10.2);r=b.snapshot(10.2)[0];self.assertEqual(r['state'],1);self.assertTrue(r['observed'])
 def test_stationary_confirmed_retires_without_reactivation(self):
  b=BridgeCore();b.process([obs('a',10,0)],10,10);b.snapshot(10)
  for t in np.arange(10.1,11.5,.1):b.process([obs('a',t,.01,0.)],t,t);rows=b.snapshot(t)
  self.assertEqual(rows,[])
 def test_handover_requires_two_supported_updates(self):
  b=BridgeCore();b.process([obs('a',10,0)],10,10);b.snapshot(10)
  b.process([obs('b',10.2,.12,.1,dyn=False)],10.2,10.2);self.assertEqual([r['id'] for r in b.snapshot(10.2)],['a'])
  b.process([obs('b',10.3,.15,-.1,dyn=False)],10.3,10.3);r=b.snapshot(10.3);self.assertEqual([r['id'] for r in r],['b']);self.assertLess(r[0]['velocity'][0],.1)
 def test_two_visible_people_not_merged(self):
  b=BridgeCore()
  for t in [10.,10.1,10.2]:b.process([obs('a',t,0.),obs('b',t,.2,-.4)],t,t);r=b.snapshot(t)
  self.assertEqual({x['id'] for x in r},{'a','b'})
 def test_ambiguous_handover_not_forced(self):
  b=BridgeCore();b.process([obs('a',10,0.)],10,10);b.snapshot(10)
  for t in [10.2,10.3]:b.process([obs('b',t,.12,dyn=False),obs('c',t,.18,dyn=False)],t,t);r=b.snapshot(t)
  self.assertEqual([x['id'] for x in r],['a'])
 def test_free_space_only_with_valid_full_view(self):
  K=[100,100,100,100];T=np.eye(4);p=np.array([0.,0.,2.]);size=np.array([.4,.4,.6]);depth=np.full((200,200),4.)
  self.assertTrue(free_space_evidence(depth,K,T,p,size));self.assertFalse(free_space_evidence(depth*0,K,T,p,size));self.assertFalse(free_space_evidence(np.full((200,200),2.),K,T,p,size));self.assertFalse(free_space_evidence(depth,K,T,p+np.array([4.,0.,0.]),size))
 def test_unknown_clearing_does_not_reaccept_old_measurement(self):
  b=BridgeCore();b.process([obs('a',10)],10,10);b.snapshot(11);b.clear_unknown(['a'],11.1);b.process([obs('a',10.9)],11.2,10.9);self.assertFalse(b.snapshot(11.2))
 def test_clock_reset_and_covariance_rejection(self):
  b=BridgeCore(Config(use_tracker_covariance=True));o=obs('a',10);o.covariance=np.eye(4);b.process([o],10,10);self.assertTrue(b.snapshot(10));o=obs('a',10.2);o.covariance=-np.eye(4);b.process([o],10.2,10.2);self.assertEqual(b.tracks['a'].stamp,10.)
  b.process([],1.,1.);self.assertFalse(b.snapshot(1.));self.assertEqual(b.epoch,2)
if __name__=='__main__':unittest.main(verbosity=2)

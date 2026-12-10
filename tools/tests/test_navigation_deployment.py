"""Deployment contract regressions; no graph or actuator is created."""
import importlib.util,json,math,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
sys.path.insert(0,str(ROOT/'navigation/HAVEN-Planner/src/planner/plan_manage/scripts'))
from navigation_geometry import Geometry,mounting
from input_freshness import FreshInput
from navigation_command_gate import GateState
from prepare_336l_navigation import prepare

def geometry():
 report=json.loads((ROOT/'perception/visual_dynamic_perception/tests/fixtures/gemini336l/calibration.json').read_text())
 return Geometry(report,mounting())

def test_base_pose_and_both_point_cloud_paths_agree_under_rotation():
 g=geometry();twb=np.eye(4);twb[:3,:3]=Rotation.from_euler('xyz',[.12,-.2,1.4]).as_matrix();twb[:3,3]=[1,2,.28]
 twi=twb@g.base_imu
 pose,v,w=g.base_state(twi[:3,3],Rotation.from_matrix(twi[:3,:3]).as_quat(),[0,0,0],[0,0,0])
 np.testing.assert_allclose(pose,twb,atol=1e-12)
 point=np.array([.1,-.2,2.,1.]);expected=twb@g.base_depth@point
 np.testing.assert_allclose(pose@g.base_depth@point,expected,atol=1e-12)
 # Driver optical calibration and physical mount compose to the same map location.
 np.testing.assert_allclose(pose@g.base_camera@np.array(g.report['transforms']['depth'])@point,expected,atol=1e-12)

def test_pure_rotation_accounts_for_imu_lever_arm_velocity():
 g=geometry();twb=np.eye(4);twi=twb@g.base_imu;omega_base=np.array([0,0,.5])
 omega_imu=g.base_imu[:3,:3].T@omega_base
 v_imu=np.cross(omega_base,g.base_imu[:3,3])
 _,v,w=g.base_state(twi[:3,3],Rotation.from_matrix(twi[:3,:3]).as_quat(),v_imu,omega_imu)
 np.testing.assert_allclose(v,[0,0,0],atol=1e-12);np.testing.assert_allclose(w,omega_base,atol=1e-12)

def test_covariance_is_transformed_and_missing_covariance_not_fabricated():
 g=geometry();q=Rotation.from_euler('z',1.).as_quat()
 for jac in [g.pose_jacobian(q),g.velocity_jacobian(q)]:
  np.testing.assert_array_equal(jac@np.zeros((6,6))@jac.T,np.zeros((6,6)))
  transformed=jac@np.eye(6)@jac.T
  assert np.linalg.eigvalsh(transformed).min()>0

def test_freshness_uses_source_time_and_drops_duplicate_future_and_old_data():
 f=FreshInput(.3)
 assert not f.accept(10,100)
 assert not f.accept(101,100)
 assert f.accept(99.9,100)
 assert not f.accept(99.9,100.01)
 assert not f.accept(99.8,100.02)
 assert not f.fresh(100.3)
 assert f.accept(1,1) # ROS clock restart clears ordering state

def ready_gate():
 g=GateState();g.odometry(10,10,'world');g.stop=False;g.watchdog_time=10;g.leg_time=10;g.measured_height=.2;g.height=.2;g.command(.3,.1,10)
 return g

def test_watchdog_has_priority_over_continuing_motion_requests():
 g=ready_gate();assert g.output(10)[0]==.3
 g.stop=True
 for i in range(10):
  now=10+i*.01;g.command(.3,.1,now);assert g.output(now)[:2]==(0.,0.)

def test_stale_pose_leg_and_command_each_stop_and_never_raise_under_beam():
 for attribute in ['odom_source','odom_receipt','leg_time','cmd_time','watchdog_time']:
  g=ready_gate();g.height=.25;setattr(g,attribute,8.)
  v,w,h,state=g.output(10);assert v==w==0;assert h==.2;assert state!='READY'
  # Further encoder load deflection must not ratchet the held reference down.
  g.measured_height=.19;assert g.output(10.01)[2]==.2

def test_recovery_needs_new_sources_and_clock_reset_stops():
 g=ready_gate();g.stop=True;assert g.output(10)[0]==0
 g.stop=False;g.watchdog_time=10.01;g.command(.2,0,10.01);assert g.output(10.01)[0]==.2
 assert g.output(1)[:2]==(0.,0.)
 assert not g.odometry(10,1,'world')
 assert g.state(1)!='READY'

def test_nan_command_cannot_enter_chassis_and_geometry_serial_must_match():
 g=ready_gate();g.command(float('nan'),0,10);assert g.output(10)[0]==0
 path=ROOT/'perception/visual_dynamic_perception/tests/fixtures/gemini336l/calibration.json'
 try:prepare(path,ROOT/'scripts/config/slash_336l_mount.yaml','wrong-camera')
 except ValueError:pass
 else:raise AssertionError('wrong-camera calibration was accepted')


def test_map_signature_and_registered_depth_parameters_roundtrip(tmp_path,monkeypatch):
 import yaml,pytest
 from prepare_336l_navigation import main
 path=ROOT/'perception/visual_dynamic_perception/tests/fixtures/gemini336l/calibration.json'
 mount=ROOT/'scripts/config/slash_336l_mount.yaml';dest=tmp_path/'geometry.yaml';database=tmp_path/'map.db'
 args=['prepare','--calibration',str(path),'--mount',str(mount),'--output',str(dest)]
 monkeypatch.setattr(sys,'argv',args+['--record-map',str(database)]);main()
 metadata=Path(str(database)+'.navigation_geometry.json');saved=metadata.read_bytes()
 monkeypatch.setattr(sys,'argv',args+['--check-map',str(database),'--registered']);main()
 p=yaml.safe_load(dest.read_text())['/haven_planner_node']['ros__parameters'];g,_=prepare(path,mount)
 np.testing.assert_allclose(p['grid_map.depth_extrinsic_xyz'],g.base_color[:3,3])
 assert p['grid_map.fx']==g.report['color_intrinsics'][0]
 assert metadata.read_bytes()==saved
 metadata.write_text('{"signature":"old-frame"}')
 with pytest.raises(ValueError,match='geometry mismatch'):main()

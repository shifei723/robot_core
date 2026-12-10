"""Source launch-contract checks; never executes ROS nodes or subprocesses."""
import importlib.util
from pathlib import Path
import pytest,yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
import ament_index_python.packages
ROOT=Path(__file__).resolve().parents[2]
BASE=ROOT/'navigation/HAVEN-Planner/src/planner/plan_manage'

def launch(monkeypatch,tmp_path,**overrides):
 monkeypatch.setattr(ament_index_python.packages,'get_package_share_directory',lambda p:str(BASE if p=='haven_planner' else ROOT/'output/package_stub'/p))
 spec=importlib.util.spec_from_file_location('launch_contract',BASE/'launch/run.launch.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
 m.Node=lambda **kwargs:kwargs
 sys_path=str(ROOT/'tools')
 import sys
 if sys_path not in sys.path:sys.path.insert(0,sys_path)
 from prepare_336l_navigation import main
 geometry=tmp_path/'geometry.yaml'
 monkeypatch.setattr(sys,'argv',['prepare','--calibration',str(ROOT/'perception/visual_dynamic_perception/tests/fixtures/gemini336l/calibration.json'),
  '--mount',str(ROOT/'scripts/config/slash_336l_mount.yaml'),'--output',str(geometry)])
 main()
 c=LaunchContext();c.launch_configurations.update(dict(is_real_world='true',robot_model='slash',sensor_type='depth',dynamic_prediction='frs',geometric_perception='false',real_odometry_topic='/odometry_imu_base',real_geometry_params=str(geometry),**overrides))
 for a in m.generate_launch_description().entities:
  if isinstance(a,DeclareLaunchArgument):a.execute(c)
 return [n for n in m._setup(c) if isinstance(n,dict)]

def params(node):
 d={}
 for p in node.get('parameters',[]):
  if isinstance(p,dict):d.update(p)
  else:d.update(yaml.safe_load(Path(p).read_text()).get(node['name'],{}).get('ros__parameters',{}))
 return d

def test_onboard_profile_enables_physical_height_guards_and_fresh_depth(monkeypatch,tmp_path):
 nodes=launch(monkeypatch,tmp_path);ctrl=next(n for n in nodes if n['name']=='closed_loop_controller');p=params(ctrl)
 for key in ['height_safety_enabled','height_spatial_tracking','require_leg_feedback','require_stamped_leg_height','terminal_stop_enabled','terminal_reference_required']:assert p[key] is True
 assert p['odom_twist_in_world'] is False
 assert p['map_observation_topic']=='/grid_map/sensor_pose_extrinsic'
 assert p['leg_height_min']==.14 and p['leg_height_max']==.36
 planner=params(next(n for n in nodes if n['name']=='haven_planner_node'))
 assert planner['grid_map.require_camera_info'] and planner['grid_map.skip_invalid_depth']
 assert planner['manager.wheel_grid_trajectory'] and planner['fsm.odom_twist_in_world'] is False
 assert ('sensor_pose','/odometry_imu_base') in next(n for n in nodes if n['name']=='haven_planner_node')['remappings']

def test_onboard_can_load_prebuilt_map_without_second_detector(monkeypatch,tmp_path):
 nodes=launch(monkeypatch,tmp_path,static_prior='true')
 assert any(n['name']=='navigation_prior_bridge' for n in nodes)
 assert not any(n['name']=='geometric_obstacles' for n in nodes)
 assert params(next(n for n in nodes if n['name']=='closed_loop_controller'))['static_prior_required']

def test_navigation_has_one_actuator_outlet_and_goal_reference_updates(monkeypatch,tmp_path):
 nodes=launch(monkeypatch,tmp_path)
 assert [n['name'] for n in nodes if ('cmd_vel_out','/cmd_vel') in n.get('remappings',[])]==['navigation_command_gate']
 ctrl=next(n for n in nodes if n['name']=='closed_loop_controller')
 assert ('cmd_vel','/navigation/cmd_vel_request') in ctrl['remappings']
 goal=next(n for n in nodes if n['name']=='goal_frame_bridge')
 assert params(goal)['track_goal_transform']
 assert ('cmd_vel','/cmd_vel') not in goal['remappings']
 visual=next(n for n in nodes if n['name']=='slash_leg_controller')
 assert params(visual)['publish_height_feedback'] is False

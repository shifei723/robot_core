"""Launch unchanged HAVEN planner/controller binaries with measured-input experiment config."""
from pathlib import Path
import os,yaml
from calibration import FX,CX,CY,LEFT
ROOT=Path(os.environ.get('ROBOT_CORE','/repo'))
def start_navigation(procs,folder,ground_z,nominal_leg_height=.25,minimum_leg_height=.14,height_policy='adaptive',fixed_leg_height=.18,fixed_height_band=.015):
 base=ROOT/'navigation/HAVEN-Planner/src/planner/plan_manage'
 p=yaml.safe_load((base/'config/planner.yaml').read_text())['haven_planner_node']['ros__parameters']
 p.update({'use_sim_time':True,'fsm.navi_mode':1,'fsm.controller_terminal_confirmation':True,'fsm.replan_interval':.4,'fsm.collision_horizon':3.,'fsm.collision_step':.05,'fsm.max_replan_fail_count':1000,
  'manager.wheel_grid_trajectory':True,'manager.wheel_search_timeout':.35,'manager.wheel_search_heuristic':2.5,
  'manager.max_vel':.3,'manager.max_acc':.3,'manager.height_lattice_anchor':minimum_leg_height+.0322,
  'manager.execution_radius':.43,'manager.execution_offset':0.,'manager.execution_height_min':minimum_leg_height+.0322,
  'grid_map.sensor_type':'depth','grid_map.need_extrinsic':True,'grid_map.cloud_is_world':False,
  'grid_map.ground_filter_enabled':True,'grid_map.observed_free_enabled':True,'grid_map.skip_invalid_depth':True,
  'grid_map.depth_extrinsic_xyz':LEFT.tolist(),'grid_map.depth_extrinsic_rpy':[0.,0.,0.],
  'grid_map.fx':FX,'grid_map.fy':FX,'grid_map.cx':CX,'grid_map.cy':CY,
  'grid_map.world_bound_enable':False,'grid_map.ground_height':float(ground_z),
  'grid_map.height_min':float(ground_z)+minimum_leg_height+.0322,'grid_map.height_max':float(ground_z)+.4,
  'grid_map.static_prior_enabled':True,'grid_map.allow_unverified_ceiling_clearance':False,
  'grid_map.double_cylinder_radius':.43,'grid_map.double_cylinder_offset':0.,
  'optimization.height_min':minimum_leg_height+.0322,'optimization.height_nominal':nominal_leg_height+.0322,'optimization.max_vel':.3,'optimization.max_acc':.3})
 c=yaml.safe_load((base/'config/controllers.yaml').read_text())['closed_loop_controller']['ros__parameters']
 c.update({'use_sim_time':True,'max_vx':.3,'max_vyaw':.6,'height_safety_enabled':True,'static_acceleration_limit':p['manager.max_acc'],
  'static_prior_required':True,'body_top_offset':.34,'ceiling_margin':.03,'height_spatial_tracking':True,'odom_twist_in_world':True,
  'leg_height_default':nominal_leg_height,'leg_height_min':minimum_leg_height,'leg_height_max':.37,'dynamic_prediction':'off','data_timeout':.8,'terminal_stop_enabled':True,'terminal_reference_required':True,'spatial_lookahead_base':.28,'spatial_lookahead_time':.8,'spatial_heading_deadband':.025,'spatial_yaw_response_time':.15,'spatial_yaw_acceleration':1.2})
 if height_policy not in ['adaptive','fixed_nominal','fixed_low']:raise ValueError('unknown height policy')
 if height_policy!='adaptive':
  fixed=nominal_leg_height if height_policy=='fixed_nominal' else fixed_leg_height
  if not minimum_leg_height<=fixed<=.37:raise ValueError('fixed height outside execution bounds')
  # Constrain both planner and controller. Do not turn off collision/height gates.
  # The lattice must include the measured height despite actuator tracking bias.
  # This is a bounded tracking-error tube, not a changing actuator reference.
  if not 0.<fixed_height_band<=.03:raise ValueError('invalid fixed-height tracking band')
  lo=max(minimum_leg_height,fixed-fixed_height_band)+.0322
  hi=min(.37,fixed+fixed_height_band)+.0322
  p.update({'manager.execution_height_min':lo,
            'manager.execution_height_max':hi,
            'manager.height_lattice_anchor':fixed+.0322,
            'optimization.height_min':lo,
            'optimization.height_max':hi,
            'optimization.height_nominal':fixed+.0322})
  c.update(leg_height_default=fixed,leg_height_min=fixed,leg_height_max=fixed)
 pf=folder/'planner.yaml';cf=folder/'controller.yaml'
 pf.write_text(yaml.safe_dump({'haven_planner_node':{'ros__parameters':p}},sort_keys=False))
 cf.write_text(yaml.safe_dump({'closed_loop_controller':{'ros__parameters':c}},sort_keys=False))
 root=ROOT/'install/sensor_navigation/haven_planner/lib/haven_planner'
 procs.start('planner',[str(root/'haven_planner_node'),'--ros-args','--params-file',str(pf),'-r','body_pose:=/odometry_base','-r','sensor_pose:=/odometry_base','-r','depth:=/camera/depth/image_raw','-r','/move_base_simple/goal:=/planner/goal_world'])
 procs.start('controller',[str(root/'closed_loop_controller'),'--ros-args','--params-file',str(cf),'-r','body_pose:=/odometry_base','-r','cloud:=/sensor_navigation/observed_cloud'])
 procs.start('goal_bridge',['python3',str(base/'scripts/goal_frame_bridge.py'),'--ros-args','-p','use_sim_time:=true','-p','track_goal_transform:=true','-r','goal_in:=/goal_pose','-r','goal_in_legacy:=/move_base_simple/goal','-r','goal_out:=/planner/goal_world','-r','body_pose:=/odometry_base'])

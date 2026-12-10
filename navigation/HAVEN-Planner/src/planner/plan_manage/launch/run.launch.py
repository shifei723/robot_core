"""Main ROS 2 launch entry point for simulation and real-robot remapping."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _as_bool(value):
    return value.lower() in ("1", "true", "yes", "on")


# Robot model config: name → (description_pkg, urdf_path, child_frame_id)
def _robot_urdf_source(cfg):
    """Return a Command substitution for generating robot_description."""
    if cfg["urdf"]:
        return Command(cfg["urdf"])
    return Command(["cat ", os.path.join(
        get_package_share_directory(cfg["pkg"]), "urdf", "slash.urdf")])


ROBOT_CONFIGS = {
    "go2": {
        "pkg": "go2_description",
        "urdf": ["xacro ", os.path.join(
            get_package_share_directory("go2_description"), "xacro", "robot.xacro"),
            " use_gazebo:=false"],
        "child_frame_id": "base",
        "kinematic_sim": "go2_kinematic_sim",
        "gait_publisher": "go2_gait_publisher",
    },
    "slash": {
        "pkg": "slash_description",
        "urdf": None,  # using cat to read static URDF
        "child_frame_id": "base_link",
        "kinematic_sim": "slash_kinematic_sim",
        "gait_publisher": "slash_gait_publisher",
    },
}


def _setup(context):
    scan_share = get_package_share_directory("haven_planner")
    robot_model = LaunchConfiguration("robot_model").perform(context)
    cfg = ROBOT_CONFIGS.get(robot_model)
    if cfg is None:
        raise RuntimeError(f"robot_model must be one of {list(ROBOT_CONFIGS.keys())}")

    planner_yaml = os.path.join(scan_share, "config", "planner.yaml")
    controllers_yaml = os.path.join(scan_share, "config", "controllers.yaml")
    is_real = _as_bool(LaunchConfiguration("is_real_world").perform(context))
    use_sim_time = _as_bool(LaunchConfiguration("use_sim_time").perform(context))
    sensor_type = LaunchConfiguration("sensor_type").perform(context)
    controller_mode = LaunchConfiguration("controller_mode").perform(context)
    keypoints_file = LaunchConfiguration("keypoints_file").perform(context)
    navi_mode = int(LaunchConfiguration("navi_mode").perform(context))
    # 不显式指定时按场景取默认: 真机走 D435i 深度图, 仿真走模拟雷达
    if not sensor_type:
        sensor_type = "depth" if is_real else "lidar"
    if sensor_type not in ("lidar", "depth"):
        raise RuntimeError("sensor_type must be 'lidar' or 'depth'")
    if controller_mode not in ("open_loop", "closed_loop"):
        raise RuntimeError("controller_mode must be 'open_loop' or 'closed_loop'")
    if navi_mode not in (1, 2, 3):
        raise RuntimeError("navi_mode must be 1, 2, or 3")
    if navi_mode == 2 and (not keypoints_file or not os.path.isfile(keypoints_file)):
        raise RuntimeError(
            "navi_mode=2 requires keypoints_file to reference a ROS 2 parameter YAML"
        )

    if is_real:
        # VINS(局部, 连续) + rtabmap(全局, 会跳变) 定位链路:
        # 规划全部跑在 VINS 的 world 系, 重定位修正不会传到轨迹上。
        # odom_to_tf.py 把 VINS 位姿转成 base_link @ world 后发到 /odometry_base。
        body_pose = LaunchConfiguration("real_odometry_topic").perform(context)
        # depth 模式下 need_extrinsic=True, grid_map 会拿机体位姿乘外参
        # 自行算出相机位姿, 所以这里和 body_pose 共用同一个话题
        sensor_pose = body_pose
        cloud = "/LIO/clouds_lidar"
        depth = LaunchConfiguration("real_depth_topic").perform(context)
        cloud_is_world = False
        need_extrinsic = True
        # 默认为 D435i 640x360 Color 实测值; 336L 等其他相机可通过 real_fx/fy/cx/cy 覆盖。
        intrinsics = {
            "grid_map.cx": float(LaunchConfiguration("real_cx").perform(context)),
            "grid_map.cy": float(LaunchConfiguration("real_cy").perform(context)),
            "grid_map.fx": float(LaunchConfiguration("real_fx").perform(context)),
            "grid_map.fy": float(LaunchConfiguration("real_fy").perform(context)),
        }
    else:
        body_pose = "/quad_0/body_pose"
        sensor_pose = "/quad_0/camera_pose" if sensor_type == "depth" else "/quad_0/lidar_pose"
        cloud = "/quad_0/cloud"
        depth = "/quad_0/depth"
        cloud_is_world = True
        need_extrinsic = False
        intrinsics = {}

    geometric = _as_bool(LaunchConfiguration("geometric_perception").perform(context))
    if geometric and (sensor_type != "depth" or controller_mode != "closed_loop"):
        raise RuntimeError("geometric_perception requires depth and closed_loop")
    prior_enabled = _as_bool(LaunchConfiguration("static_prior").perform(context))
    prior_file = LaunchConfiguration("static_prior_pcd").perform(context)
    if prior_file and not os.path.isfile(prior_file):
        raise RuntimeError("static_prior_pcd must reference an existing PCD file")
    prior_topic = "/navigation_static_map" if prior_file else LaunchConfiguration("static_prior_topic").perform(context)
    raw_depth = depth
    if geometric:
        sensor_pose = "/dynamic_obstacles/camera_pose"
        depth = "/dynamic_obstacles/depth_static"
        cloud = "/dynamic_obstacles/cloud_static"
        need_extrinsic = False
    common = {"use_sim_time": use_sim_time}
    ground_arg = LaunchConfiguration("ground_filter").perform(context).lower()
    if ground_arg not in ("auto", "true", "false"):
        raise ValueError("ground_filter must be auto, true or false")
    ground_enabled = (is_real and robot_model == "slash") if ground_arg == "auto" else ground_arg == "true"
    planner_overrides = {
        "grid_map.ground_filter_enabled": ground_enabled,
        **common,
        **intrinsics,
        "fsm.navi_mode": navi_mode,
        "grid_map.sensor_type": sensor_type,
        "grid_map.cloud_is_world": cloud_is_world,
        "grid_map.need_extrinsic": need_extrinsic,
    }
    if geometric:
        planner_overrides.update({"fsm.collision_horizon": 3.0, "fsm.collision_step": 0.05,
                                  "fsm.replan_interval": 0.4, "manager.dynamic_frs_weight": 1.5, "manager.wheel_search_timeout": 0.25,
                                  "grid_map.static_prior_enabled": prior_enabled,
                                  "grid_map.dynamic_mask_sentinel": 65535,
                                  "grid_map.skip_invalid_depth": True,
                                  "grid_map.require_camera_info": True,
                                  "grid_map.k_depth_scaling_factor": 1000.0,
                                  "grid_map.ground_height": float(LaunchConfiguration("geometric_ground_z").perform(context))})
    if robot_model == "slash":
        # Minimum leg height 0.14 m + base-link geometry offset 0.0322 m.
        planner_overrides.update({"grid_map.height_min": 0.1722,
                                  "optimization.height_min": 0.1722,
                                  "manager.execution_height_min": 0.1722})
    if robot_model == "slash" and not is_real:
        planner_overrides.update({
            "manager.wheel_grid_trajectory": True,
            "grid_map.double_cylinder_radius": 0.55,  # 0.25 radius + 0.18 offset + 0.12 tracking allowance
            "grid_map.double_cylinder_offset": 0.0,  # circumscribed disc permits in-place turns

            "fsm.max_replan_fail_count": 1000 if geometric else 5,
            "grid_map.ceiling_margin": 0.05,
            "optimization.ceiling_margin": 0.05,
            "grid_map.height_min": 0.1722,
            "grid_map.height_max": 0.3922,
            "optimization.height_min": 0.1722,
            "optimization.height_max": 0.3922,
        })
    if geometric and prior_enabled and robot_model == "slash":
        # Same low-speed wheel planning mode as the prebuilt-map depth validation.
        planner_overrides.update({"manager.wheel_grid_trajectory": True,
            "grid_map.double_cylinder_radius": 0.43, "grid_map.double_cylinder_offset": 0.0,
            "fsm.max_replan_fail_count": 1000,
            "grid_map.allow_unverified_ceiling_clearance": False})
    if not is_real:
        # 仿真世界边界与仿真地图尺寸保持一致, 边界外不可达
        planner_overrides.update({
            "grid_map.world_bound_enable": True,
            "grid_map.world_size_x": float(LaunchConfiguration("map_size_x").perform(context)),
            "grid_map.world_size_y": float(LaunchConfiguration("map_size_y").perform(context)),
            # 仿真地图是完整静态场景：允许用已识别的横梁净空规划下蹲；
            # 真机保持 planner.yaml 中的保守未知区策略。
            "grid_map.allow_unverified_ceiling_clearance": True,
        })
    else:
        planner_overrides["grid_map.world_bound_enable"] = False
        # 真机首跑降速: 深度相机有效视距只有 3m 左右, 视野外全是 unknown,
        # 速度上限必须配合视距压低, 否则来不及对新出现的障碍反应。
        real_max_vel = float(LaunchConfiguration("real_max_vel").perform(context))
        real_max_acc = float(LaunchConfiguration("real_max_acc").perform(context))
        planner_overrides.update({
            "manager.max_vel": real_max_vel,
            "manager.max_acc": real_max_acc,
            "optimization.max_vel": real_max_vel,
            "optimization.max_acc": real_max_acc,
        })

    geometry_params = LaunchConfiguration("real_geometry_params").perform(context)
    if geometry_params and not os.path.isfile(geometry_params):
        raise RuntimeError("real_geometry_params must point to generated calibrated parameters")
    if is_real and robot_model == "slash" and not geometry_params:
        raise RuntimeError("Slash real navigation requires real_geometry_params from prepare_336l_navigation.py")
    if is_real and robot_model == "slash":
        planner_overrides.update({
            "fsm.controller_terminal_confirmation": True,
            "fsm.odom_twist_in_world": False,"fsm.require_stamped_leg_height":True,
            "fsm.replan_interval": .4,
            "manager.wheel_grid_trajectory": True,
            "manager.wheel_search_timeout": .15,
            "manager.execution_radius": .43, "manager.execution_offset": 0.,
            "manager.execution_height_min": .1722, "manager.execution_height_max": .3922,
            "manager.static_tracking_margin": 0., "manager.shortcut_wheel_path": False,
            "manager.dynamic_frs_weight": .5 if LaunchConfiguration("dynamic_prediction").perform(context)=="frs" else 0.,
            "grid_map.double_cylinder_radius": .43, "grid_map.double_cylinder_offset": 0.,
            "grid_map.height_max": .3922, "optimization.height_max": .3922,
            "grid_map.body_top_offset": .34, "optimization.body_top_offset": .34,
            "grid_map.skip_invalid_depth": True, "grid_map.require_camera_info": True,
            "grid_map.camera_info_topic": "/dynamic_obstacles/camera_info" if geometric else LaunchConfiguration("real_camera_info").perform(context),
            "grid_map.input_max_age": .3, "grid_map.pose_match_tolerance": .02,
            "grid_map.static_prior_enabled": prior_enabled,
        })

    # RViz2 的 SetGoal 在当前 vins_map.rviz 中发 /goal_pose，旧版 slash.rviz
    # 使用 /move_base_simple/goal。规划器不看 frame_id，真机模式下两者都先经
    # goal_frame_bridge 转到 world 再喂给规划器，中间话题避免自环。
    planner_goal = "/planner/goal_world" if is_real else "/move_base_simple/goal"
    if geometric and prior_enabled:
        planner_overrides["grid_map.allow_unverified_ceiling_clearance"] = False
        prior_speed=float(LaunchConfiguration("real_max_vel").perform(context))
        prior_acc=float(LaunchConfiguration("real_max_acc").perform(context))
        planner_overrides.update({"manager.max_vel":prior_speed,"manager.max_acc":prior_acc,
                                  "optimization.max_vel":prior_speed,"optimization.max_acc":prior_acc})
    # These launch profiles use height-aware or dynamic tracking. Keep their
    # existing corridor geometry; planar static tracking is tested separately.
    if geometric or (robot_model == "slash" and not is_real):
        planner_overrides.update({"manager.shortcut_wheel_path": False,
                                  "manager.static_tracking_margin": 0.0})
    actions = [
        Node(
            package="haven_planner",
            executable="haven_planner_node",
            name="haven_planner_node",
            output="screen",
            parameters=[planner_yaml] + ([keypoints_file] if keypoints_file else []) + [planner_overrides] + ([geometry_params] if geometry_params else []),
            remappings=[
                ("body_pose", body_pose),
                ("sensor_pose", sensor_pose),
                ("cloud", cloud),
                ("depth", depth),
                ("move_base_simple/goal", planner_goal),
                ("initial_path", "/initial_path"),
            ],
        )
    ]
    actions.append(
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name=f"{robot_model}_robot_state_publisher",
            output="screen",
            parameters=[
                common,
                {"robot_description": ParameterValue(_robot_urdf_source(cfg), value_type=str)},
            ],
        )
    )

    # 真机首跑跟踪器限速, 与规划器上限保持一致。
    # open_loop 自己积分出 body_pose, 只用于仿真, 不参与真机限速。
    controller_overrides = [common]
    if is_real:
        controller_overrides = [common, {
            "max_vx": float(LaunchConfiguration("real_max_vel").perform(context)),
            "max_vyaw": float(LaunchConfiguration("real_max_vyaw").perform(context)),
        }]

    if robot_model == "slash":
        controller_overrides.append({"leg_height_min": 0.14})
    if robot_model == "slash" and not is_real:
        controller_overrides.append({"height_safety_enabled": True,
            "dynamic_prediction": LaunchConfiguration("dynamic_prediction").perform(context),
            "dynamic_min_tracks": int(LaunchConfiguration("dynamic_min_tracks").perform(context)),
            "stable_heading": LaunchConfiguration("stable_heading").perform(context).lower() == "true",
            "max_vx": 0.35, "max_vy": 0.0, "max_vyaw": 0.8,
            "heading_error_threshold": 0.35,
            "leg_height_min": 0.14, "leg_height_max": 0.36})
    if geometric:
        if prior_enabled:
            controller_overrides.append({"max_vx":float(LaunchConfiguration("real_max_vel").perform(context)),
                "max_vyaw":float(LaunchConfiguration("real_max_vyaw").perform(context)),
                "heading_error_threshold":0.8,"leg_height_min":0.14,"leg_height_max":0.37,
                "stable_heading":True})
        if prior_enabled and prior_file:
            actions.append(Node(package="map_generator",executable="map_pub",name="navigation_prior_map",
                output="screen",parameters=[common,{"file_name":prior_file,
                "frame_id":LaunchConfiguration("static_prior_frame").perform(context),
                "publish_rate":0.2,"downsample_res":0.05}],
                remappings=[("global_cloud",prior_topic)]))
        mode = LaunchConfiguration("dynamic_prediction").perform(context)
        controller_overrides.append({"dynamic_soft_constraint": True, "dynamic_frs_weight": 2.0, "dynamic_horizon": 1.5, "dynamic_input": "array", "dynamic_prediction": "frs" if mode == "off" else mode,
                                     "height_safety_enabled": True, "static_prior_required": prior_enabled})
        actions.append(Node(package="geometric_obstacles", executable="geometric_obstacles_node",
            name="geometric_obstacles", output="screen", parameters=[common, {
                "static_prior_enabled": prior_enabled,
                "static_prior_topic": prior_topic,
                "static_prior_match_distance": float(LaunchConfiguration("static_prior_match_distance").perform(context)),
                "depth_topic": raw_depth,
                "camera_info_topic": LaunchConfiguration("geometric_camera_info").perform(context),
                "ground_z": float(LaunchConfiguration("geometric_ground_z").perform(context)),
                "semantic_assist": _as_bool(LaunchConfiguration("geometric_semantic_assist").perform(context)),
                "require_semantic_support": _as_bool(LaunchConfiguration("geometric_require_semantic_support").perform(context)),
            }]))
    elif LaunchConfiguration("dynamic_prediction").perform(context) == "frs":
        controller_overrides.append({"dynamic_soft_constraint": True, "dynamic_frs_weight": 2.0, "dynamic_horizon": 1.5, "dynamic_input": "array", "dynamic_prediction": "frs"})
    if prior_enabled and not geometric:
        if prior_file:
            actions.append(Node(package="map_generator",executable="map_pub",name="navigation_prior_map",
                output="screen",parameters=[common,{"file_name":prior_file,
                "frame_id":LaunchConfiguration("static_prior_frame").perform(context),
                "publish_rate":.2,"downsample_res":.05}],remappings=[("global_cloud",prior_topic)]))
        actions.append(Node(package="haven_planner",executable="navigation_prior_bridge.py",
            name="navigation_prior_bridge",output="screen",parameters=[common,{"source_topic":prior_topic}]))
    if is_real and robot_model == "slash":
        controller_overrides.append({"height_safety_enabled":True,"height_spatial_tracking":True,
            "require_leg_feedback":True,"require_stamped_leg_height":True,"expected_odom_frame":"world","odom_twist_in_world":False,
            "body_top_offset":.34,"ceiling_margin":.03,"leg_height_max":.36,
            "static_acceleration_limit":float(LaunchConfiguration("real_max_acc").perform(context)),
            "map_observation_topic":"/grid_map/sensor_pose_extrinsic","data_timeout":.35,
            "static_prior_required":prior_enabled,"terminal_stop_enabled":True,"terminal_reference_required":True,
            "spatial_lookahead_base":.28,"spatial_lookahead_time":.8,
            "spatial_heading_deadband":.025,"spatial_yaw_response_time":.15,"spatial_yaw_acceleration":1.2,
            "active_escape_enabled":True,"active_escape_max_speed":float(LaunchConfiguration("real_max_vel").perform(context))})
        actions.append(Node(package="haven_planner",executable="navigation_command_gate.py",name="navigation_command_gate",
            output="screen",parameters=[common,{"require_stamped_leg_height":True,"max_vx":float(LaunchConfiguration("real_max_vel").perform(context)),
            "max_vyaw":float(LaunchConfiguration("real_max_vyaw").perform(context))}],
            remappings=[("cmd_vel_in","/navigation/cmd_vel_request"),("cmd_posture_in","/navigation/cmd_posture_request"),
                        ("cmd_vel_out","/cmd_vel"),("cmd_posture_out","/cmd_posture"),("body_pose",body_pose)]))
    if controller_mode == "open_loop":
        actions.append(
            Node(
                package="haven_planner",
                executable="open_loop_controller",
                name="open_loop_controller",
                output="screen",
                parameters=[controllers_yaml, common],
                remappings=[
                    ("planning/bspline", "/planning/bspline"),
                    ("body_pose", body_pose),
                ],
            )
        )
    else:
        actions.append(
            Node(
                package="haven_planner",
                executable="closed_loop_controller",
                name="closed_loop_controller",
                output="screen",
                parameters=[controllers_yaml] + controller_overrides,
                remappings=[
                    ("body_pose", body_pose),
                    ("cmd_vel", ("/navigation/cmd_vel_request" if robot_model=="slash" else "/cmd_vel") if is_real else "/quad_0/cmd_vel"),
                    ("cloud", cloud),
                ],
            )
        )
        if not is_real:
            actions.append(
                Node(
                    package="haven_planner",
                    executable=cfg["kinematic_sim"],
                    name=f"{robot_model}_kinematic_sim",
                    output="screen",
                    parameters=[
                        controllers_yaml,
                        common,
                        {
                            "init_x": float(LaunchConfiguration("init_x").perform(context)),
                            "init_y": float(LaunchConfiguration("init_y").perform(context)),
                            "init_z": float(LaunchConfiguration("init_z").perform(context)),
                            "init_yaw": float(LaunchConfiguration("init_yaw").perform(context)),
                            "publish_tf": True,
                            **({"leg_height_rate": float(LaunchConfiguration("leg_height_rate").perform(context)), "leg_height_min": 0.14, "leg_height_max": 0.36} if robot_model == "slash" else {}),
                            "child_frame_id": cfg["child_frame_id"],
                        },
                    ],
                    remappings=[
                        ("body_pose", "/quad_0/body_pose"),
                        ("cmd_vel", "/quad_0/cmd_vel"),
                    ],
                )
            )

    if is_real:
        # 真机下 slash_leg_controller 不启动, leg_height_cmd 没有消费者,
        # 由本节点转成底盘认的 /cmd_posture (JointState)。
        actions.append(
            Node(
                package="haven_planner",
                executable="leg_height_to_posture.py",
                name="leg_height_to_posture",
                output="screen",
                parameters=[common],
                remappings=[("leg_height_cmd", "/leg_height_cmd"),("cmd_posture", "/navigation/cmd_posture_request" if robot_model=="slash" else "/cmd_posture")],
            )
        )
        # 目标点 map → world 转换, 并带里程计发散看门狗
        actions.append(
            Node(
                package="haven_planner",
                executable="goal_frame_bridge.py",
                name="goal_frame_bridge",
                output="screen",
                parameters=[common, {"target_frame": "world", "track_goal_transform":True,"odom_timeout":.35}],
                remappings=[
                    ("goal_in", "/goal_pose"),
                    ("goal_in_legacy", "/move_base_simple/goal"),
                    ("goal_out", planner_goal),
                    ("body_pose", body_pose),
                    ("cmd_vel", "/navigation/watchdog_cmd" if robot_model=="slash" else "/cmd_vel"),
                ],
            )
        )

    # Slash 关节状态发布器（仿真与真机均启用）：
    # 仿真下订阅 body_pose + /leg_height_cmd；真机下不绑定 VINS /odometry_base
    # （避免 VIO 垂直漂移导致可视化腿长失真且忽略指令），直接跟随 /leg_height_cmd。
    if robot_model == "slash":
        leg_remaps = [
            ("leg_height_cmd", "/leg_height_cmd"),
            ("robot_joint_states", "/robot_joint_states"),
        ]
        if not is_real:
            leg_remaps.append(("body_pose", body_pose))
        actions.append(
            Node(
                package="haven_planner",
                executable="slash_leg_controller.py",
                name="slash_leg_controller",
                output="screen",
                parameters=[controllers_yaml, common, {"publish_height_feedback":not is_real}],
                remappings=leg_remaps,
            )
        )

    if not is_real:
        # go2 uses C++ gait publisher in sim
        if robot_model != "slash":
            actions.append(
                Node(
                    package="haven_planner",
                    executable=cfg["gait_publisher"],
                    name=f"{robot_model}_gait_publisher",
                    output="screen",
                    parameters=[controllers_yaml, common],
                    remappings=[("body_pose", body_pose)],
                )
            )
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(scan_share, "launch", "simulator.launch.py")
                ),
                launch_arguments={
                    **{
                        name: LaunchConfiguration(name)
                        for name in (
                            "is_real_world",
                            "use_gpu",
                            "use_pcd_map",
                            "pcd_map_file",
                            "map_size_x",
                            "map_size_y",
                            "map_size_z",
                            "beam_clearance",
                            "dynamic_obstacles",
                            "use_sim_time",
                        )
                    },
                    # 传解析后的值, 避免把 sensor_type 的置空默认漏到仿真器
                    "sensor_type": sensor_type,
                }.items(),
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("ground_filter", default_value="auto"),
            DeclareLaunchArgument("robot_model", default_value="go2"),
            DeclareLaunchArgument("is_real_world", default_value="false"),
            DeclareLaunchArgument("navi_mode", default_value="1"),
            # 置空时自动选: 真机 depth, 仿真 lidar
            DeclareLaunchArgument("sensor_type", default_value=""),
            DeclareLaunchArgument("controller_mode", default_value="closed_loop"),
            DeclareLaunchArgument("keypoints_file", default_value=""),
            DeclareLaunchArgument("use_gpu", default_value="false"),
            DeclareLaunchArgument("use_pcd_map", default_value="false"),
            DeclareLaunchArgument("pcd_map_file", default_value=""),
            DeclareLaunchArgument("map_size_x", default_value="20.0"),
            DeclareLaunchArgument("map_size_y", default_value="20.0"),
            DeclareLaunchArgument("map_size_z", default_value="3.0"),
            DeclareLaunchArgument("beam_clearance", default_value=""),
            DeclareLaunchArgument("geometric_perception", default_value="false"),
            DeclareLaunchArgument("geometric_camera_info", default_value="/camera/camera/color/camera_info"),
            DeclareLaunchArgument("geometric_ground_z", default_value="0.0"),
            DeclareLaunchArgument("geometric_semantic_assist", default_value="false"),
            DeclareLaunchArgument("geometric_require_semantic_support", default_value="false"),
            DeclareLaunchArgument("real_odometry_topic", default_value="/odometry_base"),
            DeclareLaunchArgument("real_camera_info", default_value="/camera/depth/camera_info"),
            DeclareLaunchArgument("real_geometry_params", default_value=""),
            DeclareLaunchArgument("real_depth_topic", default_value="/camera/camera/aligned_depth_to_color/image_raw"),
            DeclareLaunchArgument("real_cx", default_value="320.937377929688"),
            DeclareLaunchArgument("real_cy", default_value="190.828170776367"),
            DeclareLaunchArgument("real_fx", default_value="455.744598388672"),
            DeclareLaunchArgument("real_fy", default_value="455.591918945312"),
            DeclareLaunchArgument("static_prior", default_value="false"),
            DeclareLaunchArgument("static_prior_topic", default_value="/cloud_obstacles"),
            DeclareLaunchArgument("static_prior_pcd", default_value=""),
            DeclareLaunchArgument("static_prior_frame", default_value="map"),
            DeclareLaunchArgument("static_prior_match_distance", default_value="0.10"),
            DeclareLaunchArgument("dynamic_obstacles", default_value="false"),
            DeclareLaunchArgument("dynamic_prediction", default_value="off"),
            DeclareLaunchArgument("dynamic_min_tracks", default_value="1"),
            DeclareLaunchArgument("leg_height_rate", default_value="0.08"),
            DeclareLaunchArgument("stable_heading", default_value="true"),
            DeclareLaunchArgument("init_yaw", default_value="0.0"),
            DeclareLaunchArgument("init_x", default_value="-8.0"),
            DeclareLaunchArgument("init_y", default_value="-8.0"),
            DeclareLaunchArgument("init_z", default_value="0.28"),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            # 真机首跑限速 (仅 is_real_world:=true 时生效, 不影响仿真默认值)
            DeclareLaunchArgument("real_max_vel", default_value="0.3"),
            DeclareLaunchArgument("real_max_acc", default_value="0.3"),
            DeclareLaunchArgument("real_max_vyaw", default_value="0.5"),
            OpaqueFunction(function=_setup),
        ]
    )

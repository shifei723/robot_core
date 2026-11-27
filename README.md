# robot_core — 机器人功能代码库

`robot_core` 为机器人端到端运行与开发代码库，包含视觉动态感知、定位与 SLAM、局部/全局导航规划、多传感器驱动、轮足本体控制及端侧语音交互模块。

---

## 一、功能分区

| 目录 | 功能定位 | 主要内容 |
|---|---|---|
| `perception/` | **视觉动态障碍感知** | `visual_dynamic_perception/`（336L 视觉惯性定位与动态感知集成）、`onboard_detector/`（深度点云 DBSCAN 聚类、卡尔曼跟踪与语义辅助） |
| `localization/` | **定位与 SLAM** | `lidar_slam/`（`fastlio2`、`point_lio_ros2`、`FAST-LIVO2`、`SC_PGO`、`FAST-Calib-ROS2`）、`lidar_localization/`（激光重定位）、`visual_slam/`（`rtabmap`、`rtabmap_ros`、`vins_fusion`、`open_vins`、`realsense_ros`） |
| `navigation/` | **导航与运动规划** | `scan_planner/`（局部规划器与几何动态避障）、`zone_interfaces/`、`nav2_task_manager/`、`rviz2_zone_plugin/`、`l2_nav_bringup/`、`costmap_intensity/` |
| `sensors/` | **传感器驱动** | `camera/`（`orbbec_camera` 336L 驱动、`mvs_ros2_pkg`、`librealsense`）、`lidar/`（Livox / Robosense / Hesai / Unitree）、`imu_serial/` |
| `robot/` | **机器人本体控制** | `wheeled_legged_pkg/`（轮足底盘控制节点与接口） |
| `voice/` | **端侧语音交互** | `kws/`（语音唤醒）、`tts/`（`hobot_tts` / `tts_cpp` 语音合成）、`agent/`（多模态交互）、`llm_sdk/`（端侧大模型运行时） |
| `scripts/` | **顶层运行与测试入口** | `run/`（建图、定位、导航、动态感知启动脚本）、`test/`（功能测试脚本） |
| `tools/` | **辅助工具** | `odom_to_tf.py`、`tf_to_odom.py`、`ground_anchor.py` 等 TF/里程计桥接与标定工具 |
| `assets/` | **依赖与资产管理** | `PREREQUISITES.md`、Open3D 获取脚本 `fetch_open3d.sh`、资产校验脚本 `verify_assets.sh` |
| `data/` | **地图与可视化配置** | `rtabmap_maps/`（RTAB-Map 数据库、RViz 与 Foxglove 布局）、`vins_output/`、`third_party/` |
| `third/` · `third_party/` | **第三方编译依赖** | `lapacke`、按需拉取的 `open3d141/` 等 |

---

## 二、编译与环境加载

### 1. 自动 ROS 2 版本适配
`build.sh` 与 `setup.sh` 支持自动探测系统 `/opt/ros/*` 已安装的 ROS 2 发行版（兼容 **Humble** 与 **Jazzy**），也可通过环境变量 `ROS_DISTRO=humble|jazzy` 显式指定。

### 2. 分组编译
工作区按依赖顺序隔离构建到 `install/<组名>`：

```bash
cd /data/robot_core

# 编译常规工作区（ros_ws -> rtabmap -> ws_nav -> agent_ws -> tts）
./build.sh all

# 单独编译某一组
./build.sh <ros_ws|rtabmap|ws_nav|agent_ws|tts>
```

**编译 336L 视觉动态感知工作区（`ws_perception`）**：
```bash
cd /data/robot_core
# 首次构建或切换 ROS 版本前先准备本地依赖（Ceres 2.1、foxglove_bridge、YOLO 模型等）
bash perception/visual_dynamic_perception/scripts/bootstrap_dependencies.sh
bash build.sh ws_perception
```

**并行度控制（防小内存机器 OOM）**：
```bash
./build.sh all                      # 默认: 单包 make -j2 + 包间串行
MAKE_JOBS=1 ./build.sh rtabmap      # 最稳（单线程编译单个包）
MAKE_JOBS=4 PKG_SERIAL=0 ./build.sh all   # 大内存机器可提高并行度
```

### 3. 加载环境与校验资产
```bash
source /data/robot_core/setup.sh
bash assets/verify_assets.sh
```

---

## 三、常用启动入口

### 1. Gemini 336L 视觉动态感知（独立链路，ROS 域 36）
```bash
cd /data/robot_core
# VINS-Fusion + YOLO 语义辅助（默认）
LOCALIZATION_MODE=vins bash scripts/run/run_visual_dynamic_perception.sh

# OpenVINS
LOCALIZATION_MODE=openvins bash scripts/run/run_visual_dynamic_perception.sh
```
- Foxglove 连接：`ws://<机器人IP>:9876`，布局文件 [336l_yolo_foxglove.json](perception/visual_dynamic_perception/config/336l_yolo_foxglove.json)
- 详情见 [perception/visual_dynamic_perception/README.md](perception/visual_dynamic_perception/README.md)

### 2. Gemini 336L 建图 → 定位 → 导航 + 动态避障
```bash
cd /data/robot_core

# 1) 建图（保存至 data/rtabmap_maps/rtabmap_336l_vins.db）
bash scripts/run/run_336l_vins_mapping.sh --no-rviz
bash scripts/run/run_336l_vins_mapping.sh stop

# 2) 重定位 + 局部导航 + 动态障碍感知
bash scripts/run/run_336l_vins_navigation.sh --no-rviz
bash scripts/run/run_336l_vins_navigation.sh status
bash scripts/run/run_336l_vins_navigation.sh stop
```
- 如需配合 Foxglove 查看建图/导航/动态障碍，在同 ROS 域另开终端启动桥接：
  ```bash
  source /data/robot_core/perception/visual_dynamic_perception/scripts/env.sh
  ROS_DOMAIN_ID=0 ros2 run foxglove_bridge foxglove_bridge --ros-args -p port:=9876 -p address:=0.0.0.0
  ```
- Foxglove 综合布局文件：[data/rtabmap_maps/336l_nav_foxglove.json](data/rtabmap_maps/336l_nav_foxglove.json)

### 3. RealSense 建图 / 定位 / 导航
```bash
bash scripts/run/run_vins_mapping.sh
bash scripts/run/run_vins_localization.sh
bash scripts/run/run_vins_navigation.sh
```

### 4. 激光 SLAM 与全流程
```bash
bash scripts/run/run_mapping.sh l2
bash scripts/run/run_pipeline.sh
```

---

## 四、系统依赖与可选组件

### 1. 系统依赖（apt，详见 `assets/PREREQUISITES.md`）
```bash
sudo apt install -y \
  ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-cv-bridge \
  libpcl-dev libopencv-dev libeigen3-dev libboost-filesystem-dev \
  libyaml-cpp-dev libcereal-dev libceres-dev \
  libzmq3-dev libasound2-dev libusb-1.0-0-dev \
  librealsense2-dev liblapacke-dev
```

### 2. Open3D 预编译版（按需获取）
`open3d_loc` 与 `rtabmap` 需要 Open3D 1.4.1（不随 Git 入库），可通过脚本按架构拉取：
```bash
bash assets/fetch_open3d.sh
```

### 3. 可选跳过组件（`COLCON_IGNORE`）
| 目录 | 启用条件 | 启用方式 |
|---|---|---|
| `sensors/camera/mvs_ros2_pkg` | 需安装海康 MVS SDK（`/opt/MVS`） | 装好 SDK 后删除该目录下 `COLCON_IGNORE` |
| `voice/agent/src/omni_node` | 需补齐地平线 `voice/llm_sdk/.../oellm_runtime/lib` | 补齐动态库后删除该目录下 `COLCON_IGNORE` |
| `localization/visual_slam/open_vins` | 随 `ws_perception` 显式路径编译 | 由 `build.sh ws_perception` 自动指定路径编译 |

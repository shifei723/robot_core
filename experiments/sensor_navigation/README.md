# 由双目 RGB-D / IMU 驱动的导航验证

这组实验用于区分“规划器回放”与“传感器—定位—建图—重定位—导航闭环”。定位和规划不读取仿真位姿，不加载世界几何作为地图。默认使用独立 ROS domain 181、Docker Jazzy 环境；不启动或停止真机链路。

## 数据链路

1. 带纹理室内场景渲染左右灰度 IR、与左相机对齐的 RGB/深度，生成 200 Hz 比力/角速度和带噪声关节编码器。双目 IR 提供给 VINS；深度来自可见表面光线投射的光轴距离，并非运行双目匹配生成。该深度是仿真传感器测量，不是预制导航地图。
2. **实际 VINS-Fusion** 处理左右图像和 IMU；`/imu_propagate` 经已知标定转换为 `/odometry_base`，发布 `world -> base_link`。初始 Z 原点仅用关节 FK 设置，后续 Z 保留 VINS 估计，不以真值或指令高度覆盖。
3. **实际 RTAB-Map** 使用 RGB-D 和 VINS 位姿建图，保存 SQLite 数据库。
4. 关闭估计器与建图节点，从不同初始位置和朝向重新启动 VINS，复制数据库并以只读重定位模式打开；只有记录到已知节点匹配后才允许开始导航。
5. 目标取自建图阶段记录的 **估计 map 位姿**，经 `map -> world` 的估计 TF 进入最新 HAVEN-Planner。原数据库保留并比较 SHA-256。
6. 规划使用实时深度、实际建图得到的障碍层，以及 Octomap 已观测自由叶节点。自由体积按八角覆盖检查保守重采样；实测分类地面端点按地面 Miss 语义处理。未观测区域不会由包围盒、几何世界或地面外推填空。
7. `ground_anchor.py` 从实际 RTAB-Map 地面点和估计 TF 计算视觉离地高度。腿高反馈来自模拟关节编码器。

`/evaluation/ground_truth` 和 `simulation/truth.csv` 仅供离线评价；启动器保存 ROS 订阅图并检查算法节点没有订阅真值话题。仿真器不发布真值 TF。

## 适用范围

- 摄像头话题与 336L 链路兼容，模拟内外参由独立配置生成；不是 336L 全噪声/曝光/双目匹配误差的硬件等效模型。
- 底盘是带速度、加速度和腿高变化率限制的运动学执行模型，使用几何碰撞检查并记录接触尝试。**不验证双轮平衡、轮地接触动力学或真实电机性能。**
- 本轮主任务为静态低横梁通行；还不包含动态目标/FRS 交互实验。
- 默认主场景横梁底面 0.68 m、标称腿高 0.32 m，站立包络顶部约 0.6922 m，因而必须降身。保留 0.14 m 最低腿高及配置中的净空裕度。`SENSOR_NAV_PROFILE=tight` 使用 0.61 m / 0.25 m，`stress` 使用 0.59 m / 0.25 m；这两组此前未成功，作为窄净空压力测试保留，不能与主组混合计算成功率。
- 默认拒绝未确认净空；没有启用 `allow_unverified_ceiling_clearance`。

## 运行

需要 Docker、本机已有 `barn-jazzy:local` 基础镜像，以及已经构建的 `install/ws_perception/vins/lib/vins/vins_node` 与其 `.deps` 依赖。现有 VINS 工作区可通过仓库的 `bash build.sh ws_perception` 构建。本模块不依赖相机硬件。

```bash
cd /home/robotx-2/ws_tianji_sharpa/temp/robot_core
bash experiments/sensor_navigation/run.sh build
bash experiments/sensor_navigation/run.sh all output/my_sensor_navigation
```

分阶段运行：

```bash
bash experiments/sensor_navigation/run.sh mapping output/my_sensor_navigation
MAPPING_DIR=output/my_sensor_navigation/mapping \
  bash experiments/sensor_navigation/run.sh relocalization output/check_localization
MAPPING_DIR=output/my_sensor_navigation/mapping \
  bash experiments/sensor_navigation/run.sh navigation output/check_navigation
```

`ROS_DOMAIN_ID`、`SIM_RATE` 可以覆盖默认值。`run.sh` 只清理自己创建的容器；Python 驱动器只停止自己启动的进程组。

## 输出与判据

每阶段保存传感器 rosbag、标定/算法参数、各节点日志、估计位姿和控制状态 JSON、实际建图点云快照、任务目标来源和仿真独立评价 CSV。原始图像回放可以重新运行算法，不需要记录真值位姿作为输入。

需分别检查：有有效 VINS 位姿；数据库有关键节点；重启后确实匹配到已知节点；原建图数据库不变；发布非零速度和腿高变化；到达所请求的原始目标而不是回退点；独立物理终点误差不超过 **0.25 m**，且无几何接触尝试。估计器自报到达不能替代独立评价。

## 本次发现并修复的软件接口问题

- 地图只有障碍表面，缺少被实际观测到的自由体积：增加默认关闭的 `grid_map.observed_free_enabled` 输入。障碍优先，坐标证据超时后不再用于确认净空。
- 净空检查误要求横梁上方未知区域也必须可见：只要求机器人拟合包络下方/最低净空以内有自由证据。
- 轮式 A* 与曲线校验净空参数不一致；轮式高度上下限和格点锚缺少地面坐标偏移：统一配置并保持物理腿高不变。
- 临时回退覆盖任务终点：高度感知轮式模式保留原始目标，由局部规划器选择经过检查的中间目标，不能把局部段结束当作任务到达。

这些改动在本机代码中；不会自动同步到 RDK 或云端。

## 已完成的主场景运行（2026-12-07）

原始结果目录：`output/sensor_navigation_20261207/main_068_h032/`。建图手动巡航 64 s，随后关闭并重启算法；导航从与建图不同的位置及朝向初始化。结果为一次闭环功能验证，不是多次统计基准。

| 项目 | 结果 |
|---|---:|
| 实际 RTAB-Map 数据库节点数 | 116 |
| 建图回环/邻近匹配消息 | 3 |
| 导航阶段已知地图匹配消息 | 39 |
| 首次重定位时间（仿真启动计时） | 3.535 s |
| 目标发布至估计到达 | 41.600 s |
| 独立物理终点误差 | 0.171 m（判据 0.25 m） |
| 水平/高度几何接触样本 | 0 / 0 |
| 最低物理腿高 | 0.1415 m |
| 视觉离地高度 RMSE | 0.0307 m |
| 发布轨迹消息数 | 8 |
| 原始及只读重定位数据库哈希 | 均未改变 |
| 算法订阅真值话题 | 无 |

估计到达条件是地图平面目标距离 < 0.18 m；到达后由实验监督器停止仿真平面运动并保留 4 s 观测；不是控制器自身最终停车的验证。最低腿高发生在降身通过过程中，终点腿高约 0.290 m，尚未完全恢复 0.32 m 标称值；图注不将其表述为“完全恢复站高”。仿真 `stop` 只停平面运动，腿高仍服从实际控制器，不能脚本强制抬高制造恢复效果。

```bash
python3 experiments/sensor_navigation/report.py \
  output/sensor_navigation_20261207/main_068_h032/mapping \
  output/sensor_navigation_20261207/main_068_h032/navigation --gif
```

报告中的 RGB 来自执行时保存的相机帧，BEV 来自实际 RTAB-Map 重建点云；IR/深度图从 `sensors_bag` 原消息反序列化，未为出图重新渲染。`report/evaluation.json`、`process.png/.pdf`、`temporal.png/.pdf`、`sensors.png/.pdf`、`sensor_navigation.gif` 分别保存评价与图像。先在 ROS Docker 环境运行 `extract_sensor_frames.py`，再运行报告即可生成传感器图：

```bash
# 在容器内 source experiments/sensor_navigation/env.sh 后执行：
python3 experiments/sensor_navigation/extract_sensor_frames.py \
  output/sensor_navigation_20261207/main_068_h032/navigation/sensors_bag \
  output/sensor_navigation_20261207/main_068_h032/navigation/report/original_sensor_frames.npz \
  --times 10.055 37.905 55.605
```

## 额外修复和验证

- 机械下限附近至多 3 mm 的参考噪声向物理安全边界投影，再检查净空；不允许下发低于 0.14 m 的指令，不放宽上边界。
- 控制器用当前 VIO 与新鲜关节 FK 更新高度参考，重基准化轨迹高度目标，避免把旧地面参考误当成当前物理腿高；VIO 位姿和实际碰撞检查保持独立。
- 规划重试预算耗尽后停车保留任务，退避后重新检查，避免直接清空目标。
- 27 项 C++ 断言用例通过（地面、射线、观测自由、静态底图、高度安全）；2 项 Python 测试通过（双目视差与深度一致性、未知区域保守重采样）。

**部署边界：**这是本机运行并验证的代码；没有自动替换 RDK 的启动链路或部署参数。传感器时延、真实深度噪声、实机平衡和动态行人 FRS 需要独立后续验证。

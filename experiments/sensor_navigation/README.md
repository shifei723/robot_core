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

## MuJoCo 接触动力学执行端

`EXECUTION_MODEL=dynamics` 用自由基座、双轮接触、五连杆闭链和 VMC 低层控制替代运动学积分。导航只下发速度/偏航角速度/腿高，控制器用 IMU 姿态、角速度及轮/髋编码器驱动轮力矩和髋位置伺服。运行中不写基座 qpos/qvel，不施加平面焊接约束，不将速度指令直接积分为位置。双目图像的机身位置和完整姿态、比力与角速度都随动力学结果变化；定位端仍只读模拟传感器。相机图像由同场景光线投射生成，尚未模拟机身自遮挡、IR 投射与立体匹配误差。

模型资产取自现有 `../slash_robot_control/assets/mjcf/slash.xml`；控制器快照存于本目录 `dynamics/`，没有启动原工程的 GUI/雷达/旧导航。每次运行冻结引用的 CAD 资产并保存哈希。物理仿真假设：髋输出力矩限幅 ±12 N·m、轮输出 ±5 N·m，轮地摩擦 1.0；这些不是已辨识的实机参数。低层升降速率限制为 0.08 m/s。动力学测试使用 0.15 m 导航指令下限，为伺服柔顺偏差留余量，未降低 0.14 m 机械约束。

```bash
# 需要存在旁侧 slash_robot_control 模型目录，或显式设置 SLASH_ROBOT_REFERENCE。
EXECUTION_MODEL=dynamics bash experiments/sensor_navigation/run.sh build
EXECUTION_MODEL=dynamics bash experiments/sensor_navigation/run.sh all output/my_contact_navigation
```

独立底层测试（MuJoCo Python 环境，不依赖 ROS）：

```bash
python3 experiments/sensor_navigation/dynamics/verify.py \
  --reference ../slash_robot_control --output output/contact_control_check
MUJOCO_GL=egl python3 experiments/sensor_navigation/dynamics/render.py output/contact_control_check
```

测试覆盖稳态、10 N × 0.1 s 推扰、行驶时 0.32→0.15 m 降身和恢复、转向。初步 34 s 测试最大俯仰 6.37°，最大横滚 0.009°，FK 腿高约 0.148–0.318 m，髋峰值约 3.84 N·m。以上是该模型和参数下的运行结果，不代表实机抗扰上限。`simulation/physics_states.npz` 仅保存离线回放状态；`dynamics/render.py` 只在出图时读取，不参与定位与导航。


动力学模式默认使用 `SIM_RATE=.5`（仿真时间与墙钟时间之比）为感知处理留余量，速度单位仍是仿真 m/s，不是把导航速度减半。动力学模式默认使用修复后的 `STOP_POLICY=native`；`STOP_POLICY=supervised` 仅保留历史对照。`STOP_POLICY=native` 要求实际控制器发布 `GOAL_REACHED`、零速度指令，且估计地图平面目标距离 < 0.25 m；不会调用仿真 `stop` 模式。`STOP_POLICY=supervised` 保留旧监督到达协议以便对照，不能作为原生停车证据。两者都通过离线真实终点和实际接触情况评价。

本轮已保留的完整运行包括：初始时间跟踪冻结失败 `navigation/`、空间推进修正后的通行 `navigation_spatial/`、以及原生停车补测 `navigation_native_stop/`（地图定位跳变后 A* 超时，失败）。这些不是同一初值下充分重复的性能对比，不将成功的一次替代失败记录。独立不驱动电机的负对照中，模型倒至约 90°，说明模型没有被焊接或外部姿态保持约束固定。

重现本次已记录地图与原生导航的分阶段协议：

```bash
EXECUTION_MODEL=dynamics SIM_RATE=.8 bash experiments/sensor_navigation/run.sh mapping output/contact_stages
EXECUTION_MODEL=dynamics SIM_RATE=.5 STOP_POLICY=native \
 MAPPING_DIR=output/contact_stages/mapping \
 bash experiments/sensor_navigation/run.sh navigation output/contact_check
```


### 动力学验证汇总（与前面的运动学结果分开）

结果根目录：`output/dynamics_navigation_20261207/`。

| 运行 | 平衡与接触 | 导航与终点 |
|---|---|---|
| `control_with_states`，34 s 底层验证 | 最大俯仰 6.37°，髋峰值 3.84 N·m | 独立速度、升降、转向与推扰测试 |
| `navigation`，旧推进条件 | 没有倒地 | 跟踪冻结，失败 |
| `navigation_spatial`，修正空间推进 | 最大俯仰 9.73°，无非轮环境接触 | 监督到达约 18.48 s，物理终点误差 0.142 m，通过 |
| `navigation_native_stop`，原生停车补测 | 没有倒地、无非轮接触 | 地图定位跳变后 A* 超时，失败 |
| `navigation_native_rate05`，0.5 倍率原生停车 | 最大俯仰 7.74°，无非轮接触 | 完成横梁通行，但最终误差 0.296 m > 0.25 m，且短暂 GOAL_REACHED 后恢复转向，失败 |

上述修复前运行支持“该动力学模型中能够平衡执行变高度导航”，当时尚不能声称原生终点停车通过；后续修复记录见下节。原生停车仍需到达保持、底层制动与估计地图一致性的后续适配；不通过放宽终点误差阈值解决。导航指令最高 0.30 m/s，但实际速度峰值约 0.49 m/s，反映低层速度环仍有超调，不能把指令限速当作物理速度上界。完整成功组视觉离地高度 RMSE 约 0.0117 m，最低 FK 腿高约 0.180 m，终点恢复至约 0.315 m。

`navigation_spatial/simulation/contact_dynamics.gif` 展示真实物理状态离线回放，墙壁仅在显示时隐藏、横梁透明；物理接触与建图使用完整几何。`navigation_spatial/report/` 保存相机/地图过程图与时序；底层独立响应见 `control_with_states/balance_response.png/.pdf`。所有失败组保留日志、原始传感器录包、独立评价，不能只汇报成功率为 100%。


## 感知与降身可视化、原生停车诊断

`extract_perception_replay.py` 从原录包读取 RGB、左右 IR、深度和 CameraInfo；`visualize_perception.py` 用记录的 VINS 位姿反投影深度，用 RTAB-Map 点云显示横梁与机身包络，联动显示腿高指令/FK 反馈，输出 GIF 与 300 DPI PNG/PDF。橙色水平表面是离线法向/高度筛选的解释标注，不是线上新增的横梁语义检测器；在线规划仍根据占据体素和净空检查降身。点云反投影不使用真值位姿；新版 XML 侧视单独读取冻结模型和物理关节回放，只用于离线显示。旧录包缺少深度 CameraInfo 时，只在与同分辨率已对齐渲染模型核对一致后使用 color CameraInfo；后续录包已补录 depth CameraInfo。

```bash
# 在 ROS Docker 环境读取历史消息：
python3 experiments/sensor_navigation/extract_perception_replay.py output/dynamics_navigation_20261207/navigation_spatial
# 以下在 Matplotlib / OpenCV / SciPy 环境执行：
python3 experiments/sensor_navigation/visualize_perception.py \
 output/dynamics_navigation_20261207/navigation_spatial --mapping output/dynamics_navigation_20261207/mapping
python3 experiments/sensor_navigation/analyze_native_stop.py \
 output/dynamics_navigation_20261207/mapping output/dynamics_navigation_20261207/navigation_native_rate05
```

停车诊断的重要区分：0.5 倍率这次在 25.632 s 首次报告到达时，实际目标距离仅 0.0354 m，估计距离约 0.0122 m，但实际速度仍为 0.306 m/s；26.332 s 又从 GOAL_REACHED 恢复为 TRACKING，最终物理误差增至 0.296 m，控制器仍在转向。该次主要暴露的是制动与终端状态管理，不能泛称为里程计漂移。另一条 `navigation_native_stop` 的地图定位跳变/A* 超时是独立失败模式。

代码对应：`SpatialTracker::step` 使用保留的指令速度判断终端相位，距离离开 finish 半径后相位可退出终点；高度安全控制器逐周期计算 GOAL_REACHED，没有终端保持锁存；其规划状态回调不处理 WAIT_TARGET。实验原生到达判据也只检查零指令，不检查实测速度持续停稳。因此下一步应：按实测速度/底层响应提前制动；增加持续停稳确认；任务完成后保持零平面指令与安全腿高，直到新目标明确解除，而非继续追踪旧曲线。以上为修复前诊断；后续终端制动与到达保持实现见下节。

### 相机标定审计

**当前结果没有按 336L 工厂参数生成。**当前模拟相机是 320×200、fx=fy=228、cx=159.5、cy=99.5，水平视场约 70.12°，基线 95 mm，模拟 IMU 位于机身原点。仓库保存的 CPC87630003A 标定为 IR/深度 640×400、fx=fy=311.701、cx=320.5、cy=198.0，水平视场约 91.51°，基线 94.603 mm；RGB 则为 640×480，fx≈369.565、fy≈369.710，且真实 IMU/相机存在偏移。详见原始 fixture 与 `output/dynamics_navigation_20261207/camera_calibration_audit.json`。

模拟参数内部一致：渲染、发布 CameraInfo、VINS 与深度反投影使用同一 K，因此这不是向算法喂入错误内参的问题；但是视场和安装外参尚不等效于 336L。后续按设备序列号的实时 CameraInfo / TF 统一渲染、标定、RGB-D 对齐及 IMU 外参后，必须重新建图和导航，不能只改 VINS YAML 或沿用旧图表冒充硬件等效结果。


## 物理终端停车修复

RGB 看起来灰，是 `scene.py` 的模拟纹理以灰色高频纹理为主，而不是 RGB 转成了灰度或缺失通道。原始编码为 `rgb8`；抽取的 82 帧中约 6.25% 像素有超过 10 灰度级的通道差。IR 单独转换成 mono8。感知相机使用这一光线投射纹理模型，不是 MuJoCo 外部回放相机的材质画面；本轮停车比较保持原纹理和相机参数。

停车控制新增 `TerminalStop`，在静态高度安全模式、取得有效全局任务目标后启用。规划器通过 `planning/task_goal` 发布新接受的任务终点，普通局部重规划不重置终端保持。速度上界考虑剩余距离、实测前向速度、0.20 m/s² 有效制动减速度与 1.0 s 响应延迟；该值是可配置的平台参数，不是从真值在线调节。进入终点捕获带后保持零前进/转向指令，且腿高不盲目上升；只有实测线速度 <0.03 m/s、角速度 <0.05 rad/s、目标距离 <0.18 m 连续 0.5 s 才报告 GOAL_REACHED。报告后保持停车直到收到新的任务目标，不因测量抖动或普通换轨迹恢复追踪。

低速捕获带比 0.08 m 基准多 0.015 m，只在实测低速时生效，避免速度上界渐近为零而长时间爬行；它仍在 0.18 m 完成范围内。最终独立物理误差阈值保持 **0.25 m**，没有修改。路径跟踪器末段完成半径与捕获带协调，避免路径先停在捕获带之外。

当前通用 `controllers.yaml` 明确保留 `terminal_stop_enabled: false`，本实验配置显式启用；当前验证范围是人工/任务桥接目标的静态变高度导航，不覆盖动态目标下驻留避险或所有参考路径/预设航点模式。RDK 没有部署本轮变更。原始失败结果保持不动。


### 修复后的独立回归结果

`stop_fix_native/` 保存首次修复回归（通过，但末段缓慢爬行）；`stop_fix_final/` 保存加入有限低速捕获和协调末段半径后的最终版本。均使用原始传感器链、同一已建地图与 0.25 m 离线误差阈值，不订阅真值、不调用监督停车模式。

| 指标 | 原生停车修复前 | 最终修复后 |
|---|---:|---:|
| 报告到达时实际速度 | 0.3062 m/s | 0.0097 m/s |
| 最终物理终点误差 | 0.2960 m | 0.0446 m |
| 到达后恢复 TRACKING | 是 | 否 |
| 4 s 观察末尾实际速度 | −0.1028 m/s | −0.00434 m/s |
| 最终控制状态 | TRACKING | GOAL_REACHED |
| 非轮环境接触 | 0 | 0 |
| 独立原生停车评价 | 不通过 | 通过 |

最终版从目标发布至确认停稳约 28.21 s，最低 FK 腿高 0.1606 m，最大俯仰约 8.25°，末尾偏航角速度约 4.4e-7 rad/s。16 项高度/停车 GTest 用例和空间跟踪断言测试通过。本结果是该场景的一次独立回归；此前 SLAM 定位跳变失败仍保留，停车模块不替代定位鲁棒性验证。

`stop_fix_final/report/terminal_stop_comparison.png/.pdf` 比较前后实际运动；时间曲线明确以各自首次到达报告时刻对齐，不作为通行速度优势比较。原始数据、节点日志、独立评价、全流程相机/地图 GIF、MuJoCo 物理状态 GIF 均保留。复测：

```bash
EXECUTION_MODEL=dynamics STOP_POLICY=native \
 MAPPING_DIR=output/dynamics_navigation_20261207/mapping \
 bash experiments/sensor_navigation/run.sh navigation output/stop_check
```


## 木质横梁、室内墙面与 XML 侧视四联图

默认 `SCENE_STYLE=indoor`：感知场景使用木纹横梁、米白涂料墙（含少量装饰画）和暖灰瓷砖地面，不再使用灰噪声与随机数字标记。材质函数统一放在 `surface_textures.py`；MuJoCo 外部回放使用木纹障碍与浅色涂料墙，关闭近侧遮挡墙方便观察。两种渲染器不是像素级同一光照模型。材质不改变碰撞几何、摩擦、质量、控制增益或相机标定。`world_manifest.json` 保存样式；载入历史缺少样式字段的地图时按 `legacy` 处理，避免新外观和旧地图混用。

四联图保留相机 RGB、深度、侧视点云和腿高响应；第三幅将蓝色矩形替换为冻结 Slash XML 的真实 CAD 网格。`dynamics/side_view.py` 用录下的关节构型生成正交侧视透明图，在估计地面/机身参考内摆放。它是离线可视化：关节构型来自物理回放，不回灌定位/建图/规划，也不把实际世界几何混入感知点云。正交比例和前向方向有独立检查记录。

本次新场景结果保存在 `output/indoor_material_navigation_20261207/`：实际建图 117 节点；同地图、同控制配置两次导航都完成了降身通行、没有非轮环境接触。首次 `navigation/` 最终物理目标误差 0.276 m，规划器重试，未通过；同参数复测 `navigation_repeat/` 误差 0.144 m，原生停车评价通过，发目标到确认到达约 18.59 s。两组都保留，不能只选复测宣称稳定成功。完整评价和末端坐标差异见 `material_trials_summary.json`。

首次失败末尾，控制器距保留的 world 目标约 0.132 m，却距地图系原目标约 0.289 m；按末尾估计 TF 重新投影目标，与初始保留 world 目标的水平差约 0.169 m。控制器停在 GOAL_REACHED，规划器仍 GEN_NEW_TRAJ，并出现搜索端点越界。当前目标桥接在新目标到来时只转换一次，故这组证据指向目标坐标/完成判据以及高度参考的衔接，而非单纯提高制动速度或 A* 超时能解决。上述为诊断，本文材质/绘图更新没有擅自修改目标坐标链路。

```bash
EXECUTION_MODEL=dynamics SCENE_STYLE=indoor bash experiments/sensor_navigation/run.sh all output/my_indoor_scene
# 提取与四联图（前者在 ROS 环境，后者需 MuJoCo + Matplotlib，支持 MUJOCO_GL=egl）：
python3 experiments/sensor_navigation/extract_perception_replay.py output/my_indoor_scene/navigation
python3 experiments/sensor_navigation/visualize_perception.py output/my_indoor_scene/navigation --mapping output/my_indoor_scene/mapping
```

新版四联 GIF 及四幅关键帧 PNG/PDF：`navigation_repeat/report/perception_height*`。首次失败组图像只截取 8–42 s 活动窗口，原始 100 s 数据完整保留，裁切窗口在提取 JSON 中标明。相机目前仍是先前的简化模拟标定，本轮没有改成 336L 工厂参数，也没有更新论文。

## 定位—规划—控制参考一致性及转向抖动修复（2026-12-07）

传感器动力学实验配置现在启用以下协作协议，通用节点保留旧模式默认值，尚未下发到 RDK：

- `goal_frame_bridge.track_goal_transform=true`：保存用户原始地图目标，以最新 TF 更新 world 参考。参考每 0.25 s 发布，平移修正超过 0.04 m 且距上次规划目标发布至少 0.7 s 时请求重新规划，避免每次重定位都打断轨迹。
- `planning/task_goal_reference` 的 `PoseStamped.header.stamp` **是同一任务的稳定编号，不是位姿观测时间**；控制器按接收时间检查新鲜度（0.8 s）。`planning/task_goal` 保留规划器接受的参考，同任务时优先使用桥接参考。原有话题应处于同一命名空间。
- `fsm.controller_terminal_confirmation=true`、`terminal_stop_enabled=true`、`terminal_reference_required=true` 必须配套。控制器依据任务 XY 距离、估计线/角速度及静止保持时间完成停车，再发同任务编号的 `planning/task_completed`。规划器确认后进入 WAIT_TARGET，桥接器停止该任务的 TF 更新；小范围目标更新不再重置停车状态。完成前显著的参考校正可以释放制动、重新靠近，完成后的保持需新任务解除。
- 变高度轮式轨迹将历史全局曲线高度先还原为相对地面量，再投影到当前 FK/里程计地面参考，并限制到执行高度区间。轮式进度采用水平距离；VIO 的 z 修正不再直接拖动水平搜索终点。当前闭环验证为手动目标模式（`fsm.navi_mode=1`）。
- `spatial_lookahead_base=0.28 m`、`spatial_lookahead_time=0.8 s`、`spatial_heading_deadband=0.025 rad`、`spatial_yaw_response_time=0.15 s`、`spatial_yaw_acceleration=1.2 rad/s²`：减弱短前视对栅格折点/定位抖动的放大。限速、静态扫掠检查和近障停车仍执行，不用滤波绕过安全检查。
- 里程计看门狗改用消息采样时间和 0.1 s 窗口检查异常运动，不再将高频回调中 3 cm 的估计校正误判成发散。NaN、单次超过 0.25 m 的跳变仍立即锁存停车；断流仍按接收时长检查。

诊断话题 `planning/tracking_metrics` 额外记录稳定任务号、原始/输出转向、航向误差、测得速度、路径误差、目标距离和两种地面参考。日志位于 `tracking_diagnostics.json`。

本地证据目录 `output/reference_yaw_navigation_20261207/`：保持同一真实传感器建图数据库与物理场景，不使用真值作为控制输入，终点误差由真值离线计算。

| 运行 | 结果 | 真实终点误差 | 目标下发至到达 | 最低 FK 腿高 | 接触 |
|---|---|---|---|---|---|
| run1（修复看门狗之前） | 3 cm 校正被误报，锁存停车；原始失败保留 | 未到达 | — | 见原始数据 | 见原始数据 |
| run2（完整修复） | GOAL_REACHED / WAIT_TARGET | 0.156 m | 19.38 s | 0.161 m | 0 |
| run3（同配置重复） | GOAL_REACHED / WAIT_TARGET | 0.215 m | 22.12 s | 0.175 m | 0 |

两次完成后均保持零指令，物理最终线速度约 0.0023 / 0.0043 m/s。行进指令（`cmd_vx > 0.03 m/s`）转向 RMS 为 0.110 / 0.171 rad/s，旧材质复测为 0.235 rad/s；两次均未出现 `abs(cmd_wz)>0.58 rad/s`。方向修正并未完全消失（±0.12 rad/s 门限的换向次数仍为 3）。这是独立回放的工程复核，定位轨迹不完全相同，多项修复同时应用，不作为单因素消融或统计优势。重复运行仍有 21.5 cm 的终点误差，参考一致性修复不会消除视觉定位本身的误差。模拟相机标定仍为简化配置，并非 336L 工厂标定。

```bash
# ROS 环境：目标变换刷新/任务保持、看门狗回归
ROS_DOMAIN_ID=173 python3 experiments/sensor_navigation/test_goal_reference_ros.py -v
# 纯离线：比较目标下发至到达期间的转向指令及物理响应
python3 experiments/sensor_navigation/compare_reference_tracking.py \
  output/indoor_material_navigation_20261207/navigation_repeat \
  output/reference_yaw_navigation_20261207/run2 \
  --output output/reference_yaw_navigation_20261207/comparison
```

四联回放：`run2/report/perception_height.gif`；真实 XML 接触动力学侧视：`run2/simulation/contact_dynamics.gif`；转向对比：`comparison/reference_yaw_comparison.png`（同目录含 PDF 和统计 JSON）。这些输出用于本地审查，未改论文。

## 独立低横梁对照与回放高度修正

实验分组、指标和图 5-22 的后续替换条件见 [EXPERIMENT_PLAN_zh.md](EXPERIMENT_PLAN_zh.md)。BARN、DynaBARN 保留原评测，不受本实验影响。三组低横梁配置为自适应高度、固定正常高度和固定低姿态，由 `low_beam_protocol.json` 配置；固定执行高度组的规划器保留 ±15 mm 跟踪误差带，实际高度指令固定；`run_height_suite.py` 冻结协议、脚本、二进制哈希并运行，`analyze_height_suite.py` 导出逐次结果 CSV/JSON 与 300 DPI PNG/PDF。正常高度不能通行时安全拒绝属于预期响应；必须区分安全穿越、终点停车和恢复高度，不能把三者混作同一个成功标记。

图 (c) 原先使用视觉离地估计摆放物理 XML，导致虚假的整体竖直跳变。`RobotSideView.frame(t)` 现在始终按记录的物理 base 高度摆放；不平滑视觉估计，也不将真值注入控制。相机标记采用相同物理高度参考，点云仍使用估计坐标。为避免把图示拼接误认为状态估计输出，图题与说明明确“物理姿态回放与估计点云”。新增独立视觉高度误差图，区分高度估计误差和腿部实际升降。

旧回放与原始数据保留，修正版示例输出到 `output/reference_yaw_navigation_20261207/run2/report_physical_height/`。可用以下命令另存新目录：

```bash
python3 experiments/sensor_navigation/visualize_perception.py RUN \
  --mapping MAPPING --output RUN/report_physical_height
```

本轮试跑还发现：终点制动期间，多次小于 2.5 cm 的目标参考修正可累计成显著偏差。`TerminalStop` 现在累计**参考变化**，当累计修正超过 2.5 cm 且当前距目标超过既有到达半径加 2 cm 时，允许尚未完成的制动重新靠近。单纯里程计距离变化不会触发解除，完成后的保持仍锁存。未放宽原终点误差、速度或安全阈值，并新增累计小修正回归用例。

配置排查记录保存在 `output/low_beam_mechanism_20261207/`，含启动配置错误和修复前导航失败；`output/low_beam_validation_20261207/` 是随后排查过窄固定高度区间的开发记录，也不作为最终分组对照。最终串行冻结版本为 `output/low_beam_final_20261207/`，每条件两次，共六次；不同版本不可混为同一版本统计，原始失败始终保留。


最终低横梁结果（每行列出两次运行，不作统计优势声明）：

| 配置 | 穿越并到达停车 | 高度回升 | 目标下发至到达 | 最终真实目标误差 | 接触 |
|---|---|---|---|---|---|
| 自适应高度 | 2/2 | 两次回升至约 0.30 m（正常参考 0.32 m，判定容差 0.04 m） | 22.64 / 29.26 s | 0.108 / 0.122 m | 0 |
| 固定正常高度 | 两次均安全拒绝，未进入横梁 | 不适用 | — | 未到达 | 0 |
| 固定低姿态 | 2/2 | 保持低姿态 | 18.55 / 17.79 s | 0.215 / 0.216 m | 0 |

自适应组最小保守包络净空为 0.104 / 0.106 m。当前梁高验证的是**保守包络约束下的主动升降流程**；正常站姿 XML 网格顶部约 0.598 m，不能将 0.68 m 梁高写成 CAD 实体必须降身才能通过。正式论文的物理几何必要性工况仍需标定顶部包络、相机安装尺寸并重新建图，详见实验方案。

结果：`report/results.csv`、`report/results.json`、`report/low_beam_comparison.png/pdf`；视觉高度误差：`report/height_estimation_diagnosis.png/pdf`；真实 XML 四联回放：`adaptive_1/report/perception_height.gif`；接触动力学侧视：`adaptive_1/simulation/contact_dynamics.gif`。图中蓝色实线为自适应、砖红点线为固定正常高度、青绿点划线为固定低姿态，深/浅线分别对应第一/二次运行。

长批次可直接由实验容器托管，避免宿主交互终端关闭中断：

```bash
docker exec -d robot-core-reference-fix-20261207 bash -c '
  cd /repo
  python3 experiments/sensor_navigation/run_height_suite.py --inside \
    --mapping /repo/output/indoor_material_navigation_20261207/mapping \
    --output /repo/output/my_new_low_beam_suite --jobs 1 \
    > /repo/output/my_new_low_beam_suite.log 2>&1
'
```

批次结束后检查 `run_status.json`。管线返回码 1 也可能是已经完整记录的“导航未到达”，需要结合 `recording_valid` 和逐次指标判断，不能直接丢弃负例。变更几何需重建地图，且结果输出目录必须是新目录。

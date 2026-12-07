# 航向追转与角速度反馈修复验证

基线提交：`9082b42`。本次针对本机 robot_core 的通用控制与里程计接口修改；未部署 RDK，未修改论文。

## 确认的问题与修改

1. `SpatialTracker` 用 `max(v, 0.12)` 计算纯追踪转向，把虚构的前进速度带入角速度；临近停止仍可能转向。改为使用实际保留指令速度，并将原地对准保留为带迟滞的独立动作。进入局部端点位置容差后不再要求端点朝向。
2. `TerminalStop` 原本始终追逐捕获点，在已满足位置任务精度时仍可能根据点方位反复转向。现在只要位置和保守停车包络均落在**原有**到达区域内，就进入制动：
   `distance + |measured_v| * lag + measured_v² / (2 * deceleration) <= reached_radius`。
   此条件对朝向、地图位置、腿高和场景布局均无特判。捕获半径 0.08 m、到达半径 0.18 m、静止速度阈值及持续时间均未放宽；必须实测线速度和角速度持续满足静止条件才完成任务。
3. VINS 的 `/imu_propagate` 和后端 `/odometry` 只填写线速度，角速度默认零，导致上层无法判断真实转动。现在在发布端填写减去陀螺仪偏置的 IMU 角速度；高频消息使用该次传播的同时间 IMU 样本。实机 `odom_to_tf.py` 将光学 body 的角速度转为 REP-103 base，并一致变换协方差及交叉项。仿真 IMU 已是 FLU，原桥接直接透传即可。线速度保持现有 world 系兼容约定，未擅自改变下游接口。

没有增加“降身/回升时锁航向”、目标位置补偿、特定时间锁定或真值控制输入。

## 验证

- 使用修改前头文件编译新回归用例：端点已停车仍产生转向的断言失败；使用修复后头文件通过。
- HAVEN-Planner 13 组 CTest 全部通过，包括直线、90°转弯、曲线、重新规划速度连续性、动态安全与高度安全。独立原地大角度对准仍可从零速执行。
- 新增 3 项角速度坐标转换、协方差和输入不被修改的测试，全部通过。
- 相同只读地图、336L 内参、深度生成、VINS、RTAB-Map 重定位、规划和 MuJoCo 双轮平衡接触动力学闭环，重复两次低横梁任务；另测试横梁前平地目标的原生停车。三次均到达、无碰撞、停车实测速度通过原有阈值。
- 物理真值仅用于下述离线指标，三次运行的真值订阅者均为空。

| 独立运行 | 目标下发至到达 / s | 物理终点误差 / m | 终点邻域累计转角 / ° | 角速度反馈 RMSE / (rad/s) |
|---|---:|---:|---:|---:|
| 修复前 1 | 22.642 | 0.1083 | 40.286 | 0.17051 |
| 修复前 2 | 29.256 | 0.1220 | 7.886 | 0.12091 |
| 修复后 1 | 26.746 | 0.1785 | 0.588 | 0.00059 |
| 修复后 2 | 18.374 | 0.0617 | 0.00042 | 0.00049 |
| 修复后平地目标 | 9.120 | 0.0863 | 0.283 | 0.00093 |

“终点邻域”按在线估计目标距离 ≤ 0.18 m 截取，转角由实际角速度积分；最终物理误差仍按既有 0.25 m 离线阈值评价。两组运行不是逐帧一致的配对样本，不能据此得出统计性效率提升结论。第一条修复后轨迹的中途路径修正仍有明显偏航，不能将结果解释为全程摆动完全消失；当前直接证据支持角速度接口和终点追转故障得到修复。第二次原生停车时腿高约 0.282 m，第一条约 0.297 m；未以修改高度或时长门限来美化回升效果。

地图 SHA256：`2f2ced41f8d4a2fd9c67f4930ab2e02af1c4d7d78ed3d650afc055dde924bbaf`。
原始输出保留在 `output/navigation_generic_fix_20261207/`，基线保留在 `output/low_beam_final_20261207/`。所有失败与成功结果均未覆盖。

## 复现

在已按 `experiments/sensor_navigation/env.sh` 配好的隔离 Jazzy/MuJoCo 容器内重新编译 VINS 和 HAVEN-Planner；仅修改 Python 桥接不能让旧 VINS 二进制产生角速度。RDK 实际部署时需要重编译 `ws_perception` 和 `ws_nav`，重启定位和导航链路。

```bash
source experiments/sensor_navigation/env.sh
ctest --test-dir build/sensor_navigation/haven_planner --output-on-failure
python3 experiments/sensor_navigation/test_angular_odometry.py

ROS_DOMAIN_ID=174 python3 experiments/sensor_navigation/run_pipeline.py \
  --execution-model dynamics --stop-policy native --phase localization \
  --output output/heading_repeat_new_directory \
  --database output/indoor_material_navigation_20261207/mapping/map.db \
  --goal output/indoor_material_navigation_20261207/mapping/recorded_goal.json \
  --navigate --duration 100 --rate .5 --record

python3 experiments/sensor_navigation/analyze_heading_fix.py \
  --mapping output/indoor_material_navigation_20261207/mapping \
  --before output/low_beam_final_20261207/adaptive_1 output/low_beam_final_20261207/adaptive_2 \
  --after output/navigation_generic_fix_20261207/adaptive_1 output/navigation_generic_fix_20261207/adaptive_2 \
  --flat output/navigation_generic_fix_20261207/flat_terminal \
  --flat-goal output/navigation_generic_fix_20261207/flat_goal.json \
  --output output/navigation_generic_fix_20261207/comparison
```

`heading_fix_metrics.json` 保存全部运行的数值，`heading_feedback_comparison.png/.pdf` 展示各组第一条独立运行；两列使用相同坐标范围，灰色竖线为各自原生到达报告时刻。

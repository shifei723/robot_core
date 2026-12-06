# 实验分组与历史脚本使用说明

| 分组 | 结果与原脚本 | 正确解释 |
|---|---|---|
| 最新真实行走原始录包 | `output/raw_sensor_eval_20261204`；维护入口为本工作区 run.sh | 当前版本单方法离线质量展示，无原版 DODT 对照 |
| 低频 / 高频位姿消融 | `output/perception_pose_benchmark_20261204`，replay.py / analyze.py / draw_results.py | 使用更早的已录制位姿包，不是新 raw 包的对照 |
| Bonn 两条公开序列前景分离对照 | `output/bonn_foreground_validation`；tools/run_bonn_perception.py 的 --foreground-comparison | 特定功能消融，不是官方 DODT |
| Bonn 语义保活对照 | `output/bonn_perception_validation`；tools/run_bonn_perception.py | baseline 关闭语义保活，其他改动共享 |
| 原版 DODT 独立 ROS2 适配 | `output/dodt_sequence_20261203/run_dodt_bonn.py` 与 upstream/ | 历史 pilot；检查 audit/帧数，不宣称已完成双序列完整公平对照 |
| 折返、大 FRS 诊断 | `output/frs_turn_diagnosis_20261204`，diagnose.py / export_dynamic.py / plot.py | 问题分析，不是正式性能成绩 |
| 时间同步、关联修复 | `output/perception_sync_check_20261204` 的 step1/step2 | 区分源帧缺失、到达晚、匹配失败、目标换 ID |
| 在线 CPU/录包负载 | `output/perception_live_recording_20261204`、`output/perception_live_timing_20261204` | 在线性能证据，不与慢放输出帧率混算 |
| 地面、语义、ID 生命周期单项验证 | 各 ground_prior/semantic_foreground/semantic_hold/person_motion/track_lifecycle 目录 | 功能诊断与历史快照，见 inventory.json |
| 老 CSV 绘图 report_v2…v5 | `data/perception_exp/report*`；tools/analyze_perception_exp_v*.py | 可能使用旧坐凳数据、旧标签或示意 FRS；不当作当前真实点云预测图 |

## 生产模块索引

| 作用 | 代码 |
|---|---|
| 原始传感器采集启动 | scripts/run/run_336l_capture_only.sh |
| 网页录包 / 数据导出 | tools/perception_eval_logger.py |
| 定位与整链路启动 | scripts/run/run_336l_vins_navigation.sh |
| 位姿坐标转换 / 高频基座位姿 | tools/odom_to_tf.py、tools/perception_imu_base.py |
| 检测 / 聚类 / 跟踪 / 同步 | perception/onboard_detector/src/dynamicDetector.cpp 及 include/onboard_detector/ |
| YOLO 语义 | perception/visual_dynamic_perception/scripts/yolo_semantics.py |
| FRS 状态桥接 / Coast / UNKNOWN | tools/onboard_to_frs_bridge.py、tools/frs_bridge_core.py |
| 自由空间清除 | tools/frs_clearance.py |
| 意图控制集 / FRS 传播 | navigation/HAVEN-Planner/src/planner/plan_manage/include/plan_manage/intent_frs.hpp |

当前桥接已有指数速度平滑与反向位移支持；FRS 历史加速度取窗口极值，未加入历史时间衰减。此处只是记录当前实现，本轮整理未增加新的加权/折返算法。

## 公开数据集重新处理的入口

先阅读 `output/bonn_perception_validation/README.md`：公开包使用相机真值运动补偿，不是 VINS 定位评测；人体轨迹没有真值。

```bash
# 在已加载 ROS 环境中先看帮助，再根据具体消融版本选择参数
python3 tools/prepare_bonn_rgbd.py --help
python3 tools/run_bonn_perception.py --help
python3 tools/analyze_bonn_perception.py --help
```

准备数据支持 --root 指定数据集目录、--hz 指定采样；运行支持 --output-root 指定新的结果目录、--methods、--sequences 及 --foreground-comparison。分析 --root 指向结果目录。不同年代原脚本可能依赖当时的 helper、编译版本和语义缓存，仅移动脚本会破坏相对路径，因此本次保留原位置并建索引，没有宣称旧结果在最新二进制上自动逐值复现。

旧 replay.py 和老 CSV 绘图脚本可能覆盖默认结果目录。不要直接批量执行 inventory 中所有脚本，尤其 deploy.py、update_thesis.py、*.before.py、backup/；它们是历史操作记录，不属于新统一运行入口。

## 后续正式对照的要求

固定同一输入、源帧、位姿、语义检测、地面先验和统计时间段，仅切换待验证模块。若要对比真正原版 DODT，需要明确其上游版本、ROS2 适配及参数，完整重跑；不能将 no-semantic 或 no-foreground baseline 改名为原版 DODT。

保存每次 run_manifest、二进制哈希、配置、同步事件、完整轨迹、FRS 与画图输入。发布间隔、Coast 保活、实际观测间隔、目标覆盖率是不同指标，不能混用。

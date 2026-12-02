# Bonn 行走人员 RGB-D 感知验证

本次验证已运行完两段数据，不改变生产感知/导航算法参数，不启动真实相机、VINS、导航控制器或底盘，不修改论文。

## 数据与适配

输入 ZIP 位于 `/data/robot_core/data/perception_exp/data_set/`：

- `rgbd_bonn_person_tracking.zip`：约 19.37 s，10 Hz 采样后 193 个有效 RGB-D/位姿对。
- `rgbd_bonn_person_tracking2.zip`：约 18.91 s，10 Hz 采样后 188 个有效对。

两包索引分别引用了 2、3 个不存在的深度文件；其中第二包有 2 个缺失文件落在测试采样点上，已剔除并重跑。没有补零或使用邻帧替代。首轮受影响结果留在 `output/bonn_perception_validation_first_pass/`，不纳入最终统计。

相机内参与转换来自 [Bonn 官方说明](https://www.ipb.uni-bonn.de/data/rgbd-dynamic-dataset/index.html)，PNG 与轨迹格式参照 [TUM 官方格式](https://cvg.cit.tum.de/data/datasets/rgbd-dataset/file_formats)。

- 使用官方 `fx=542.822841, fy=542.576870, cx=315.593520, cy=237.756098` 及给定畸变。
- RGB 和已注册深度使用同一去畸变映射，RGB 双线性、深度最近邻采样。
- 原始 PNG 深度单位为 1/5000 m；官方 `T_m` 的左上矩阵含约 1.05929 的统一尺度。将其分解为旋转和统一尺度，尺度用于深度，旋转/平移用于相机位姿，未针对行人结果拟合额外参数。
- 使用官方公式 `T_optical(t)=T_ROS^-1 * T_GT(t) * T_ROS * T_m` 做坐标转换。直接将 TXT 四元数当成当前相机姿态会产生背景错位。
- 固定世界水平对齐由首个有效深度帧的地面平面建立，之后不逐帧重新对齐。相邻帧点云最近邻距离中位数抽查约 1–3 cm；点云包含动态物体，该值仅作输入一致性检查，不是独立位姿/行人误差真值。
- 地面先验仅由首帧真实可见地面点构造，未使用未来帧补全地图，不是完整 RTAB-Map 地图；转向后会出现先验无覆盖。两种方法共用同一先验。
- `groundtruth.txt` 用于相机运动补偿，不包含行人轨迹真值。本次不是 VINS 估计评测，也不是完整导航 benchmark。

原 ZIP 保持不变，解压与适配输出分别在 `data_set/extracted/`、`data_set/prepared/`。

## 实际运行链路

固定 10 Hz 数据时刻逐帧发布 RGB、深度、插值后的相机/伪机体里程计及 `/clock`，调用真实 `onboard_detector` 二进制，再调用当前旧式 FRS 桥接。每帧等待语义和检测完成再推进数据时间，运行于独立 ROS_DOMAIN_ID=87/UDP。

该锁步方式排除了播放丢帧，但不代表实时性能。墙钟开销和 ROS 确认延迟单独记录，不能将 10 Hz 数据时间称为 10 Hz 实际吞吐量。

对照仅切换 `semantic_hold_enabled`：

- `baseline`：关闭最近新增的语义宽限，其他代码、核心测心、地面配置一致。
- `ours`：当前语义宽限＋静止确认版本。

它不是“官方 DODT vs 本文完整方法”的比较。YOLO11n-BPU 结果在 baseline 中生成并缓存，ours 逐帧复用完全相同的语义框；分析代码检查二者语义输入相等。生产 FRS 的 `SnapshotTracks` 与 `IntentFrs` 通过 C++ 工具离线调用，没有另写示意传播公式。

## 指标口径与结果

“有效参考帧”指 YOLO 有 person 候选、核心区域有效深度比例至少 20%、深度中位数在 0.3–4 m 内。它是操作性参考，不是人工标注真值。候选通过其三维包围盒投影与人像框的重叠关联。

**不能把 `roi_overlapping_cloud_pct=100%` 理解为跟踪准确率 100%**：整片背景的大包围盒也可能覆盖人像区域。必须结合尺寸、语义和图像检查。

| 当前版本（ours） | Tracking 1 | Tracking 2 |
|---|---:|---:|
| 总处理帧 | 193 | 188 |
| 有效人像/深度参考帧 | 102 | 110 |
| 满足现有 <3 m 尺寸门限的候选帧 | 40 / 102 | 52 / 110 |
| 明显超尺寸的匹配簇 | 62 / 102 | 58 / 110 |
| 目标 FRS 输出帧 | 20 / 102 | 29 / 110 |
| 目标 FRS 输出占比 | 19.6% | 26.4% |
| 连续帧选中候选 ID 变化次数 | 9 | 9 |
| 有效参考条件下最长连续无目标 FRS | 约 4.77 s | 约 4.50 s |

两种方法的上述结果相同，在统计的有效目标候选中未触发语义宽限，不能声称此次优化改善了 Bonn 的行走跟踪。

主要失败是三维点云把人与地面、家具/背景合并；超大簇随后受到尺寸与语义支持条件拒绝，目标 ID 也会随簇变化。语义宽限只能延续已确认且仍有可靠几何运动证据的目标，不能分离已经粘连的点云。

这不是检测 precision/recall、MOTA/IDF1，也不是导航安全性或通行效率结论。尺寸合格同样不保证是独立人体簇。

FRS 输出时，Tracking 1 的 1.5 s 位置矩形面积中位数/最大值均约 2.16 m²；Tracking 2 中位数约 2.16 m²、最大值约 21.17 m²，说明局部速度/加速度估计仍可能产生较大的可达范围。图中的视域裁切不会改变计算结果；超界预测会标注。

优先改进方向是聚类前的前景点分离、目标/背景粘连处理、完整地面覆盖和关联，而非继续延长动态状态保持时间。此次未自动修改这些算法。

## 产物

远端：`/data/robot_core/output/bonn_perception_validation/`。

- `summary.json/.csv`：上述统计。
- 每个序列的 `baseline/records.json`、`ours/records.json`：逐帧原始检测与 FRS 桥接状态。
- `frame_metrics.csv`：逐帧候选关联、尺寸、动态状态与 FRS 可用性。
- `production_frs.csv`：生产可达集计算结果。
- `bonn_temporal_comparison.png/.pdf`：两序列速度、候选状态和 ID 对照。
- `*_keyframes.png/.pdf`：初始化、首个保存的动态/FRS 帧、首个保存的超尺寸簇、末个有效人像帧，包含失败案例。
- `*_replay.gif`：真实 RGB、实际检测器点云和位置 FRS 的全序列回放。每 3 个测试帧取一帧，以 5 fps 播放，约 1.5 倍数据时间速度；画面标注实际数据时刻。

灰虚线是 YOLO 框，蓝框是选中三维候选的投影，`merged cloud` 表示尺寸超门限。蓝点云来自检测器动态框内点，非独立逐点真值。橙色位置矩形为未来 0.5/1.0/1.5 s FRS，不含实体半径膨胀。

图中空白可能表示没有有效人像参考，不等于 ROS 话题断流。图像为 300 DPI PNG 与 PDF，字体使用 DejaVu Serif + Noto Serif CJK SC 回退。

## 复现

```bash
cd /data/robot_core
source setup.sh
source install/ws_perception/local_setup.bash
python3 tools/prepare_bonn_rgbd.py
python3 tools/run_bonn_perception.py
python3 tools/annotate_bonn_reference.py
g++ -std=c++17 -O2 -I/usr/include/eigen3 \
  -Inavigation/HAVEN-Planner/src/planner/plan_manage/include \
  tools/evaluate_bonn_frs.cpp \
  -o output/bonn_perception_validation/evaluate_snapshot_frs
python3 tools/analyze_bonn_perception.py \
  --root output/bonn_perception_validation \
  --evaluator output/bonn_perception_validation/evaluate_snapshot_frs
```

依赖 ROS 2 Humble/当前工作区、OpenCV、NumPy、SciPy、Matplotlib、fonttools、Pillow、Eigen 和当前 BPU/YOLO 模型。模型与相机生产运行配置没有被覆盖。仅清理由脚本自己启动的测试进程。

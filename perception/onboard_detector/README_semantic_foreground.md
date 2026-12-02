# 聚类前语义前景分离：实现与回放验证

## 处理顺序

深度与位姿同步 → 投影至 world 并做运动补偿 → 体素与已有地图地面过滤 → **二维候选框内前景深度分离和局部 DBSCAN** → 剩余点的通用 DBSCAN → 关联/KF → 原有运动判别 → 原有 FRS 桥接。

原先语义支持度在全局聚类后计算，无法拆开已经粘连的人体、墙面和家具。本分支在聚类前将当前实测点投影到语义图像时刻附近的相机位姿，在内缩 5% 框的中央 60% 区域估计前景深度主峰；用 0.25 + 0.03z m 半宽的深度带选择点，再做局部聚类。优先保留中央支持充分的连通分量。前景候选仍须通过原有运动证据才能成为动态目标，语义命中本身不会直接置为动态。

仅从通用聚类的成员中移除已选择的点；完整过滤点云仍保留，未选择的点继续进入通用分支。无有效语义、深度不足或局部聚类失败时回退。重复二维框抑制防止二次抽取背景。

短时语义漏检可使用已确认前景航迹投影框，最多 0.5 s，从**当前实测点**中选取相近深度分量。不会虚构遮挡点云，预测种子的原始语义时间不会被续期。此功能不等于完全遮挡后的 Coast 修复。

## 参数与可视化

参数前缀 `onboard_detector.`：

| 参数 | 默认值 | 含义 |
|---|---:|---|
| semantic_foreground_enabled | true | 开关；仅 semantic_assist=true 且 require_uv_confirmation=false 时启用 |
| semantic_foreground_max_age | 0.15 | 新鲜二维候选最大时差 / s |
| semantic_foreground_seed_age | 0.5 | 有界预测框的最大语义年龄 / s |
| semantic_foreground_depth_half | 0.25 | 前景深度带基础半宽 / m |
| semantic_foreground_epsilon | 0.20 | 局部 DBSCAN 参数，沿用工程 DBSCAN 距离约定 |
| semantic_foreground_min_cluster | 12 | 局部簇最少体素点数 |

新增 `/onboard_detector/semantic_foreground_cloud` 与 `/onboard_detector/semantic_foreground_bboxes`：显示当前分离出的候选点和框，**不代表动态判定**，框 ID 也不是稳定航迹 ID。最终动态结果仍看 `dynamic_point_cloud`、`dynamic_bboxes`。跟踪框文本新增 `fg 0/1`。同时修正多框可视化复用顶点数组的问题。

## Bonn 两序列对照

输入为 person_tracking（193 帧）与 person_tracking2（188 帧），10 Hz 采样。新旧方法共用缓存 YOLO、深度/位姿转换和同一首帧地面先验；旧方法复用 `output/bonn_perception_validation/<sequence>/ours` 已完成记录，新方法启用前景分离，语义宽限均开启。源数据缺失帧在准备阶段跳过，未填补。

| 指标 | 序列1 原版→新版 | 序列2 原版→新版 |
|---|---|---|
| YOLO+有效深度参考帧数 | 102 | 110 |
| 尺寸合格候选帧比例 | 39.2% → 100% | 47.3% → 100% |
| 合并成 ≥3 m 候选的帧数 | 62 → 0 | 58 → 0 |
| 对应 FRS 可用帧比例 | 19.6% → 92.2% | 26.4% → 96.4% |
| 相邻可见参考帧候选 ID 变化 | 9 → 0 | 9 → 0 |
| 最长连续可见但无 FRS 时间 | 4.77 → 0.83 s | 4.50 → 0.40 s |

该口径使用 YOLO 框和有效深度定义可见参考，再匹配三维候选投影；不是人工目标真值，不代表 MOTA、召回率或速度精度。Bonn 真值仅用于相机运动补偿，且逐帧等待处理，不据此声明实时性能。完整记录、配置、审计、原始点云帧和图片见 `output/bonn_foreground_validation/`。图中青绿为前景候选、蓝为动态点、橙为真实算法输出的位置 FRS；缺失输出不插值。

地面过滤保持原样，未在本次加入未来帧地面或在线补图；转向后的地面覆盖不足仍是后续待处理项。实机定位误差与完全遮挡也仍需现场验证。本次没有修改实际 KF 协方差、legacy FRS 桥接或规划器。

## 复现

先按 README_bonn_validation.md 准备数据、生成缓存；原版记录复制为新目录的 baseline 并保留 reference_provenance.json，使用相同缓存：

```bash
source setup.sh
source install/ws_perception/local_setup.bash
python3 tools/run_bonn_perception.py --foreground-comparison --methods ours \
  --output-root /data/robot_core/output/bonn_foreground_validation \
  --detector-binary /data/robot_core/install/ws_perception/onboard_detector/lib/onboard_detector/detector_node
python3 tools/annotate_bonn_reference.py --output-root /data/robot_core/output/bonn_foreground_validation
python3 tools/analyze_bonn_perception.py --root output/bonn_foreground_validation \
  --ours-label 聚类前前景分离 --evaluator output/bonn_perception_validation/evaluate_snapshot_frs
```

分析前将各序列 prepared/manifest.json 复制到结果序列根目录。`--foreground-comparison` 固定语义宽限开启、仅切换前景开关；不加此参数保留旧版语义宽限对照实验定义。

验证：四项 CTest 通过（含新增背景守恒、无语义回退、重复框、遮挡错误深度和坐标变换测试）；隔离 ROS 合成测试覆盖移动—短时漏检—静止摆臂、带背景墙及全静止场景。各场景末段静止动态输出均为 0。测试通过独立 ROS_DOMAIN_ID 运行，不启动硬件或控制器。

```bash
python3 tools/test_foreground_stop_ros.py
python3 tools/test_foreground_stop_ros.py --with-wall
python3 tools/test_foreground_stop_ros.py --static --with-wall
```

原版源码与安装包备份：`output/semantic_foreground_backup_20261202/`，原 Git 基线 c4d9d4e。

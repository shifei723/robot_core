# 动态感知与 FRS 实验工作区

本目录集中维护实验入口、处理脚本、数据/结果索引与复现说明。生产定位、检测和规划代码仍在原模块；原始录包、已有结果和历史脚本保持原位置。没有修改论文或感知算法。

## 从哪里开始

```bash
cd /data/robot_core
# 查看实验分组、最新输入
bash experiments/perception_frs/run.sh list
# 检查当前机器 ROS/Python 依赖、二进制与原始输入；不启动算法
bash experiments/perception_frs/run.sh check
# 更新已有文件索引、结果摘要和便捷目录链接；不运行算法
bash experiments/perception_frs/run.sh catalog
```

- `links/latest/`：最新实验完整目录。S1、S2 的 `report/` 各有联合 GIF、关键帧 PNG/PDF、时序 PNG/PDF、预测 CSV、统计 JSON。
- `links/input_S1/`、`links/input_S2/`：最新录包和采集时配置。
- `results/latest_summary.json`：小体积结果摘要，可随代码保存；不是人工标注准确率。
- `manifest.json`：人工维护的实验分组与数据配置。
- `inventory.json`：由 catalog 生成的文件清单、生产源码 SHA256 与录包目录清单。
- `docs/EXPERIMENTS.md`：如何区分最新结果、旧链路对照、公开数据集消融和诊断。
- `scripts/raw_sensor/`：从输出目录提升为正式维护入口的最新原始传感器处理流程；`code/` 保存本次实验桥接与生产 FRS 头文件快照。

`links/` 是本机相对软链接，Git 忽略；重新 clone 后执行 catalog 恢复。大体积原始数据、图片、GIF、字体和编译产物保留在运行数据目录，未强行塞入源码版本库。

## 最新 S1 / S2

| 场景 | 最新原始输入 | 联合动图 |
|---|---|---|
| S1 | `data/perception_exp/s1_raw_20261204_210537/raw_bag` | `links/latest/S1/report/S1_rgb_cloud_frs.gif` |
| S2 | `data/perception_exp/s2_raw_20261204_210555/raw_bag` | `links/latest/S2/report/S2_rgb_cloud_frs.gif` |

两段均为真实行走，包含横移与折返。不要沿用旧的“S1 单次通过”标题。`s1_raw_20261204_210514` 不是此次使用的最新 S1。

处理流程：原始 RGB/左右 IR/深度/IMU → 真正 VINS 与 YOLO 首遍 → 按源时间戳构造派生输入 → 检测器与同段因果地面重建 → FRS 生命周期桥接 → 生产 C++ FRS 传播 → 实拍/点云/BEV 联合可视化。

**实验口径：**第二遍按首遍输出源时间戳调度，排除了首遍计算完成的等待，属于慢放离线质量检查，不代表端到端实时性能。没有人工行人真值，不提供召回率、MOTA 或速度 RMSE。地面来自本段在线重建，不是预建静态地图。更详细条件见 `links/latest/README.md`。

## 重新绘图

只读取已导出数据，不重跑 VINS/检测器，但会更新所选结果目录内 `report/`。需要保留旧图时先选择复制的结果目录。

```bash
bash experiments/perception_frs/run.sh redraw
# 或指定另一份相同结构的实验输出
bash experiments/perception_frs/run.sh redraw --output /data/robot_core/output/perception_frs_runs/my_run
```

入口自动以当前主机架构编译 `assets/evaluate_frs_query`，不混用 x86/ARM 二进制。绘图依赖 numpy、scipy、matplotlib、PyYAML、Pillow；不依赖 pandas。原始图片保留栅格，图表同时保存 300 DPI PNG 与 PDF。

## 完整重跑原始录包实验

```bash
bash experiments/perception_frs/run.sh check
bash experiments/perception_frs/run.sh replay \
  --output /data/robot_core/output/perception_frs_runs/s1_s2_new_run \
  --rate 0.2
```

输出目录必须全新；不允许覆盖原录包、既有结果或其父/子目录。失败后不自动续跑覆盖半成品，选择新的 run 名称重跑；保留失败日志诊断。调用期间持有目录锁，避免本入口并发执行。

此命令会启动离线 VINS、YOLO、RTAB-Map、检测器、FRS 桥接与 rosbag 播放，不启动相机、导航控制器或底盘。默认首/次遍 ROS 域为 96/97，应与在线节点域区分；可用 `--domain-first`、`--domain-second` 指定。只清理本次创建的子进程，不执行全局 kill。

首遍 BPU YOLO 目前适用于本 RDK。ROS 环境由现有 `setup.sh` 提供，附加依赖按检测到的 `ROS_DISTRO` 加载；这不是新环境一键安装器。首次先执行 check。本次整理没有重新训练或重建生产二进制。

### 换一批 336L 录包

复制如下配置为一个 JSON，path 为仓库相对路径或绝对路径，时间裁剪仅控制展示。当前输入适配器支持每个 raw_bag 一个 SQLite3 `.db3`，分包/MCAP 会明确拒绝，需另加适配。

```json
{
  "datasets": {
    "S1": {"path": "data/perception_exp/s1_raw_20261204_210537", "display_crop_s": [0.8, 10.5]},
    "S2": {"path": "data/perception_exp/s2_raw_20261204_210555", "display_crop_s": [0.8, 9.0]}
  }
}
```

```bash
bash experiments/perception_frs/run.sh check --datasets /path/to/datasets.json
bash experiments/perception_frs/run.sh replay --datasets /path/to/datasets.json \
  --output /data/robot_core/output/perception_frs_runs/another_new_run
```

需要录制时仍使用 `bash scripts/run/run_336l_capture_only.sh`；录制网页脚本为 `tools/perception_eval_logger.py`。采集脚本会检查相机/算法占用，不应在完整导航运行中直接切换。

## 代码版本与结果的关系

最新归档结果对应的是归档时安装的 detector_node 和冻结桥接，不保证未来重新编译后数值完全相同。新 run 会写入运行配置、Git 工作区状态、实验脚本哈希，并在 secondpass/audit.json 记录实际检测器二进制哈希。`code/intent_frs.hpp` 与桥接是为复现实验保留的快照；修改生产实现后应明确更新快照并新建实验组，不能悄悄替换旧结果。

旧的 `output/raw_sensor_eval_20261204/*.py` 仍保持历史入口；今后使用本目录入口，避免向输出目录继续堆放唯一版本脚本。本次没有 commit 或推送。

## 整理后的数据处理验证

`bash experiments/perception_frs/run.sh validate` 会新建独立验证目录，利用已保存的首遍结果重建派生包并重绘两组图；检查位姿/审计、FRS 数值、GIF 帧数及防覆盖行为。不启动 VINS/检测器，不覆盖归档结果。验证需要原始 SQLite3 录包和已归档首遍输出。

# 导航与感知实验

本目录统一管理场景、启动脚本、评测、绘图和实验记录。算法、实机控制和正式 ROS 包仍在
`navigation/`、`perception/`；实验脚本调用它们，不复制规划器实现。

## 目录与入口

| 目录 | 内容 | 常用入口 |
| --- | --- | --- |
| `benchmarks/static_barn/` | 静态 BARN、MPPI 对照 | `run.sh method world trial` |
| `benchmarks/dynamic_dynabarn/` | DynaBARN、多动态目标对照 | `run.sh method phase trial` |
| `indoor_navigation/` | 室内转弯、动态避障、降身回升完整任务 | `run_indoor_full_speed.sh` |
| `height_adaptation/` | 运动学低横梁、高度控制专项 | `validate_height_navigation.py` |
| `sensor_navigation/` | 双目/IMU、VINS、RTAB-Map、MuJoCo 闭环及其高度对照 | `run.sh`、`run_height_suite.py` |
| `dynamic_navigation/` | FRS 交互、失观与软硬约束对照、历史绘图 | `validate_dynamic_navigation.py` |
| `perception_frs/` | 实拍 RGB-D 录包、感知回放、FRS 验证 | `run.py` |
| `common/` | 公共路径、射线仿真、指标和渲染工具 | `validate_geometric_pipeline.py` |
| `results/` | 按日期与算法提交归档的最新版论文图表、统计和绘图数据 | `20261208_haven_d13a1bc/index.html` |

BARN 与 DynaBARN 共用 `benchmarks/` 下的 Docker、构建工作空间，避免重复维护环境。
BARN/DynaBARN 当前构建入口已接入 `navigation/HAVEN-Planner` 与 `haven_planner_msgs`，
使用独立 `.workspaces/jazzy_haven`，旧 `.workspaces/jazzy` 保留。历史结果不会因接入更新而重标。
Jackal 基准仅验证二维导航，固定基座高度并关闭 `height_command_enabled` 与高度安全调节；
腿高反馈不作为基准输入，变高度能力仅在 Slash 专项及室内任务中评价。
正式统一复测入口为 `benchmarks/run_paper_study.py`，先 `--pilot` 预检，再按冻结计划运行。

在仓库根目录执行：

```bash
python3 experiments/run.py list
python3 experiments/run.py check
# 查看实际命令，不启动服务：
python3 experiments/run.py run --dry-run indoor -- full 0.22 output/indoor_retest/new_run
```

运行前按模块 README 准备 ROS overlay 或 Docker。统一入口仅转发参数，不自动构建环境，
不停止已有服务，不改变方法、场景或评价协议。

```bash
# 原室内协议：理想位姿、射线深度、运动学执行，最低腿高 0.14 m。
python3 experiments/run.py run indoor -- full 0.22 output/indoor_retest/new_run
python3 experiments/indoor_navigation/report_indoor_navigation.py \
  output/indoor_retest/new_run --output output/indoor_retest/evaluation.json
python3 experiments/indoor_navigation/render_indoor_preview.py \
  output/indoor_retest/new_run --output output/indoor_retest/preview

# 基准需要其专用 Docker 环境；只在需要时构建。
python3 experiments/run.py run barn-build
BARN_RUN_SET=my_new_run python3 experiments/run.py run barn -- slash 0 0
DYNA_GROUP=my_new_run python3 experiments/run.py run dynabarn -- frs_joint 0 0
```

## 数据与版本

- 原始录包、地图继续放 `data/`；新的导航结果优先放 `output/<实验>/<新运行名>/`。
- 已核验的论文结果放 `results/<日期_算法提交>/`，包含当前方法对照、独立子图、绘图数据和校验文件。
  最终包只保存选定最新版，不收录旧版本对比或排障图；原始大体积输入与中间输出仍留在原处。
- 为兼容冻结基准协议，BARN 原有 `results/`、`logs/` 随目录整体迁移，路径不另行拆分。
- `benchmarks/reference_results/` 保留工程回归指标与版本记录；不并入最终论文结果统计。
- 本次迁移不移动根目录 `output/` 和 `data/`，不修改论文；大体积数据不纳入此次代码整理。
- 原 `navigation/HAVEN-Planner/tools/` 和 `navigation/benchmarks/` 为相对符号链接兼容入口。
  旧命令可继续执行，新代码应引用本目录；复制部署时需保留符号链接（如 `rsync -a`）。
- 文件映射见 `migration_manifest.json`，可用 `run.py check` 核验链接和入口。

最新版论文结果：`results/20261208_haven_d13a1bc/`。先打开其中的 `index.html`
或 `report/navigation_atlas.pdf`；`paper_figure_replacement.csv` 列出建议章节、图注与排版。

```bash
python3 experiments/results/20261208_haven_d13a1bc/verify.py
python3 experiments/results/20261208_haven_d13a1bc/reproduce.py \
  --output output/latest_paper_figures_rebuilt
```

结果归档采用复制与逐文件校验，不依赖指向 `output/` 的符号链接。后续结果另建版本目录，
不覆盖已选定的论文版；`report/data/` 足以重绘图表，完整重跑仿真仍需对应环境和原始输入。

## 修改约定

场景参数与评价阈值按各模块的协议保存，算法改动仍在正式 ROS 包完成。
结果记录代码提交、参数、输入数据版本和原始指标；运动学、接触动力学与真机结果分别报告。
新增公共功能放 `common/`，模块内的专用功能留在对应实验目录。

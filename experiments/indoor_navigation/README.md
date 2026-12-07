# 室内完整导航

原实验链路：理想位姿 → 射线深度 → 几何动态感知/地图 → HAVEN-Planner → 运动学执行。
包含 L 形转弯、三个动态目标交互、0.60 m 低横梁与主动降身回升。它与
`../sensor_navigation/` 的 VINS＋接触动力学链路分别验证。

从仓库根目录执行；先加载匹配 ROS 的导航 overlay：

```bash
source experiments/sensor_navigation/env.sh  # 已配置的 Jazzy 仿真容器内
bash experiments/indoor_navigation/run_indoor_full_speed.sh full 0.22 output/indoor_retest/new_run
python3 experiments/indoor_navigation/report_indoor_navigation.py \
  output/indoor_retest/new_run --output output/indoor_retest/evaluation.json
python3 experiments/indoor_navigation/render_indoor_preview.py \
  output/indoor_retest/new_run --output output/indoor_retest/preview
```

`run_indoor_full_speed.sh` 可选 `full`、`soft_time`、`frs_hard`、`cv_hard`。
输出目录必须使用新名字，拒绝覆盖已经完成的运行。实际方法与参数以运行时 summary 为准。
`run_indoor_comparison.py --help` 为串行配对研究入口。

公共射线仿真器为 `../common/validate_geometric_pipeline.py`；此处仅维护室内场景定义。
`records/` 是历史结果记录，最近一次修复记录为 `indoor_clearance_fix_20261207.md`。
先前冻结结果不因本次目录迁移而改变；根目录 output 中的原始运行保持原位。

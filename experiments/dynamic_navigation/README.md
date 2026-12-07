# 动态交互与 FRS 专项

包含穿行、软硬约束对照、多目标交互、失观，以及相应离线报告和历史论文绘图。

```bash
python3 experiments/dynamic_navigation/validate_dynamic_navigation.py --help
python3 experiments/common/validate_geometric_pipeline.py --help
python3 experiments/dynamic_navigation/run_multi_frs_experiments.py --help
```

实际运行需加载 ROS 导航 overlay；旧对照 shell 脚本保留原协议及其 `ws_nav_frs` 依赖，
不会因整理目录自动切换到其他方法。BARN 场景对照见 `../benchmarks/`，
室内完整任务见 `../indoor_navigation/`，真实录包回放见 `../perception_frs/`。
`records/` 保存历史结论，不代表目录整理后重新执行过实验。

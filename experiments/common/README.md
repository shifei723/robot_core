# 公共实验工具

`experiment_paths.py` 统一仓库根目录、正式规划器目录和跨场景导入；无需切换工作目录。
`validate_geometric_pipeline.py` 是多场景共用射线仿真器，算法仍由正式构建的 ROS 节点执行。
其余工具读取已有日志、计算指标或回放，真值仅供仿真传感器、执行与离线评价使用。

```bash
python3 experiments/common/validate_geometric_pipeline.py --help
python3 -m pytest -q experiments/common/test_layout.py experiments/indoor_navigation/test_*.py
```

不要把实机导航节点或另一份算法实现放入本目录。

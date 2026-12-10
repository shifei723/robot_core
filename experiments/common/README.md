# 公共实验工具

`experiment_paths.py` 统一仓库根目录、正式规划器目录和跨场景导入；无需切换工作目录。
`validate_geometric_pipeline.py` 是多场景共用射线仿真器，算法仍由正式构建的 ROS 节点执行。
其余工具读取已有日志、计算指标或回放，真值仅供仿真传感器、执行与离线评价使用。

```bash
python3 experiments/common/validate_geometric_pipeline.py --help
python3 -m pytest -q experiments/common/test_layout.py experiments/indoor_navigation/test_*.py
```

不要把实机导航节点或另一份算法实现放入本目录。

`visualize_navigation_study.py` 将完整的静态、动态、室内及高度对照结果生成离线图册，
同时输出 300 DPI PNG、矢量 PDF、可独立排版的子图、逐次 CSV 和数据来源校验值。
默认只展示当前正式结果，不输出旧版本对比或排障图。散点保留各次重复，
短横线和竖线仅表示均值与观测范围；时间指标沿用各任务原评测时钟。

```bash
python3 experiments/common/visualize_navigation_study.py \
  --study output/haven_unified_retest_20261208/formal_v2 \
  --height-suite output/haven_unified_retest_20261208/height_suite \
  --output output/navigation_visual_review_new --zip
# 直接打开生成目录中的 index.html；无需 ROS 或网页服务。
# 携带报告中的 data/ 后可在另一台机器重新绘图：
python3 visualize_navigation_study.py --bundle data --output ../review_rebuilt --zip
```

字体优先使用宋体与 Times New Roman；Mac 可指定 `--cjk-font "Songti SC"`。
缺少这些字体时使用可用的思源宋体与 DejaVu Serif，实际字体写入 `figure_manifest.json`。
已安装 `pdfunite` 时同时生成合并 PDF 图册。输出目录须为新目录，避免覆盖已有结果。

`archive_navigation_study.py` 将当前图册、统计与绘图数据保存到新的版本目录；
不复制字体、原始录包、地图数据库和完整中间日志。`verify_navigation_archive.py`
核验文件内容与 84 次结果计数；归档中的 `reproduce.py` 可独立重新绘图。

```bash
python3 experiments/common/archive_navigation_study.py \
  --destination experiments/results/20261208_haven_d13a1bc
```

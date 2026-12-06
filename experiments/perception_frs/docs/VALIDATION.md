# 本次整理验证

2026-12-04 已在 RDK `/data/robot_core` 实际执行：

- 环境与输入 check：最新 S1/S2 录包、配置、ROS/Python 模块、VINS/检测器/RTAB 二进制均通过。
- 以当前 ARM 架构重新编译生产 FRS 计算器。
- 新入口重新生成派生包：S1 4500 条、S2 3846 条，位姿导出和输入审计与原归档完全一致。
- 新绘图脚本重绘两组结果，GIF 分别 49/41 帧，PNG 300 DPI，PDF 存在。
- 统计摘要与原归档一致；FRS 全部数值最大差异 1.3322676295501878e-15，跨 x86/ARM 不要求 CSV 文本逐字节相同，校验数值容差为 1e-9。
- 原结果路径的 replay 请求被明确拒绝。
- Python 语法和 shell 语法检查通过。

结构化记录见 `results/organization_validation.json`。独立重绘产物位于 `output/perception_frs_organization_check_20261204_v2/`，它是脚本整理的回归验证，不是新增算法性能对照。

本次实测修正了 RDK 旧版 Pillow 的调色板接口兼容问题，并使输入审计保持录包名称而非绝对路径。没有重新运行 VINS/检测器，没有改动生产感知算法。完整重跑入口已整理，但本轮没有为了文件整理而再跑一遍完整算法链。

可重复执行 `bash experiments/perception_frs/run.sh validate`，会创建新的验证目录。若只检查已重绘目录，可运行 `python3 experiments/perception_frs/scripts/verify_saved_outputs.py <验证目录>`。

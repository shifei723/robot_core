# 室内变高度导航净空一致性修复（2026-12-07）

本次不修改论文。复测沿用原室内实验的理想位姿、针孔深度射线模拟和运动学执行链路，
保留 A(0,0)→P(4,0)→B(4,4.7)、0.60 m 横梁及三动态目标事件配置。
最低腿高采用当前机械安全要求 0.14 m，不恢复旧实验的 0.13 m。

## 已修复的逻辑

1. 5 cm 体素向下取整把实际约 0.59992 m 的横梁表面记为 0.55 m，导致存在物理净空却无合法高度层。
   保留体素占据，另外记录真实命中表面的最低高度，并扣除 0.01 m 表面不确定裕量。
   没有表面证据的人工占据仍作为完整体素处理，未知空间也不转为已知自由空间。
2. `grid_map/occupancy` 保留原 XYZ 体素中心，增加可选 `ceiling_lower_z`，使控制器使用同一保守下界；
   旧点云缺少该字段时仍按体素底面计算。字段无效时同样回退。
3. 粗膨胀回退仅在其所有占据来源均已核对、且全部位于机身安全顶部以上时允许从下方通过；
   无法解释的膨胀、墙面和低障碍继续阻挡。查询缓存仅在同一回调中有效。
4. 最低高度路径回退保留原地下蹲/原地回升段，避免路径简化把竖直调整剪成斜线。
5. 原接口约定按“体素中心高于地面一层”扫描净空，但索引按体素底面取整。
   腿高/位姿反馈出现负地面残差时会因此额外扫描地面层，将地面命中误作顶部障碍。
   现按接口约定以体素中心选取扫描起点，并处理 Float32 传输舍入误差。
   回归覆盖 -5 mm、+5 mm 和极小负残差；上方真实低障碍仍必须阻挡。
6. 原运动学实验补充 `/robot/leg_height` 反馈（仅此平地运动学模型的 FK），避免新规划器缺少高度闭环输入。
   实机和 VINS 链路不得使用这个模拟反馈代替传感器。
7. 离线报告支持折线运动目标与压缩轨迹；同时观测多目标的指标独立报告，不把先后相遇冒充同时感知。

## 测试与结果

完整产物保存在 `output/indoor_clearance_fix_20261207/`，含失败、中间版本、源文件 SHA 和二进制 SHA。
`verified/` 是早期两次完成但停走频繁的版本（87.96、101.54 s），不能作为最终效率结果。
`final_consistent/` 是进一步排查版本，首轮 180 s 超时，保留用于定位地面边界错误；不计为成功。
`ground_boundary/` 为仅处理浮点误差的中间排查，仍有停走而中断，保留原始记录。
最终按体素中心修复的复测位于 `final_ground_centres/`，以该目录的 summary、trace 和评测文件为准。

地图回归测试覆盖实测表面、保守体素、先验与在线表面的混合、自由证据、缓存、近地浮点边界；
控制回归测试覆盖附加点云字段、旧输入回退及竖直段保留。具体最终结果见同目录 JSON。

最终代表运行：56.55 s 到达，终点误差约 7.2 mm，0 次规划器安全急停；
最低腿高 0.140 m，最终腿高 0.247 m，横梁下最小实体净空约 0.100 m；
三个动态目标均被观测并参与交互，未检测到实体碰撞。
地图测试 5/5 组、规划控制测试 13/13 组、离线报告测试 2/2 通过。
本轮为一次代表运行，不构成全场景统计比较；同时观测动态目标峰值为 1。
本轮最终版本尚未完成 VINS＋接触动力学全流程复测。

## 复现

编译环境应先加载 ROS 及实际使用的 overlay。若修改 GridMap 布局或内联函数，必须依次重编译并安装
`plan_env → path_searching → bspline_opt → haven_planner`，不能混用旧静态库。
仅修改 grid_map.cpp 时也须重新链接 haven_planner。

```bash
source experiments/sensor_navigation/env.sh
bash navigation/HAVEN-Planner/tools/run_indoor_full_speed.sh full 0.22 output/indoor_retest/new_run
python3 navigation/HAVEN-Planner/tools/report_indoor_navigation.py \
  output/indoor_retest/new_run --output output/indoor_retest/evaluation.json
python3 navigation/HAVEN-Planner/tools/render_indoor_preview.py \
  output/indoor_retest/new_run --output output/indoor_retest/preview
```

渲染需要 MuJoCo、机器人 XML 模型及 matplotlib。可通过 `--slash-root` 指定模型工程。
轨迹和阶段均由真实运行记录选择，渲染不反馈给规划器。

## 论文结果版本

论文现有室内实验来自 `navigation_chapter_complete_20261117` 冻结实验包，Git 基线
`96f56564ea72dd4bdae82b4928db5f60e8aee62d`。
精确复现应使用对应 `formal/source_snapshot.tar.gz` 和 `formal/manifest.json`，
不能只检出该提交就假定与运行二进制相同。代表运行 `full_v0.22_r0` 为 46.70 s，
原方法六次成功运行均值为 47.02 s。该版本的最低腿高为 0.13 m。
此次修复结果尚未写入论文，也不能直接与这些旧条件混为一组统计。

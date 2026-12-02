# 已确认动态目标的语义宽限与静止确认

修改前本地 Git 基线：`0ca640d`。既有地图运行配置 `data/rtabmap_maps/vins_loc_grid_params.ini` 未纳入本次功能提交，保留用户工作区状态。未推送云端、未修改论文、未启动真实导航或底盘运动。

## 修改范围

只修改 `onboard_detector` 中已确认动态目标的状态延续，不恢复结构化协方差桥接，不修改 FRS 传播、固定协方差、风险权重或预测时域。

- 首次确认仍要求真实几何运动、KF 速度及当前语义支持，并保留现有 2/5 帧启动确认；已停止目标不能凭旧启动计数重新激活。
- 每个稳定 ID 独立保存最后语义支持、最后运动证据、连续静止起点和状态更新时间。ID 消失后删除其状态。
- 已确认目标在语义支持为 0 或 -1 时，可在短时宽限内保持动态；语义恢复后不重新积累启动计数。
- 折返可能使直线拟合失效。因此，只有对已确认动态 ID，若核心观测轨迹跨度至少 0.03 m、KF 速度仍达原运动阈值，也允许作为延续证据。此条件不能启动新目标。
- 静止证据同时要求核心轨迹拟合速度和 KF 速度低于原运动阈值的 0.7 倍，至少 5 次有效观测、拟合跨度 0.2–2 s、残差不超过 0.04 m；持续满足静止确认时间后退出。
- 全部保持/退出时间使用深度消息时间戳，非墙钟处理时间。首次启动的历史计数仍沿用原方法。
- 完全失配时的原有 4 帧 Coast 及其限制保持原样；本次没有实现完整 UNKNOWN 区域管理。

参数（均为 `onboard_detector.*`）：

| 参数 | 默认值 |
|---|---:|
| `semantic_hold_enabled` | true |
| `semantic_grace_seconds` | 0.5 s |
| `stationary_confirm_seconds` | 0.6 s |
| `motion_evidence_hold_seconds` | 0.6 s |

设置 `semantic_hold_enabled: false` 可回到原动态判定策略。跟踪框 Marker 文本末尾增加 `grace 0/1`，仅作状态诊断，不改变桥接的速度字段。

## 验证口径

1. CTest：地面模型、核心运动、时间状态逻辑，共 3 项。
2. 合成深度完整链路：先平移，再停止并保持四肢边界伸缩；检查停止后不会一直输出动态。停止确认总延迟还包含原有速度滤波/观测窗口，不能把 0.6 s 参数直接解释为所有场景的实际退出延迟。
3. S1 原始 rosbag 自然回放。
4. 同一 S1 的受控语义漏检：将相对历史图时间原点 3.10–3.55 s 内的 YOLO 结果置为空，保留 RGB-D 和里程计。阴影区表示注入的语义缺失，不声称自然录包恰好发生同样漏检。

初次并行回放出现采样差异与 ID 重建，故最终使用单链路串行复测；初次结果保留，不能与最终结果混合统计。串行回放仍受异步推理和采样影响，不构成统计性能基准。

原始录包无地图地面先验，地面过滤按现有缺省策略保留点。这不是地图过滤效果评测。

## 复现

```bash
cd /data/robot_core
source setup.sh
source install/ws_perception/local_setup.bash
ctest --test-dir build/semantic_hold_check/onboard_detector --output-on-failure
python3 tools/test_semantic_hold_stop_ros.py
python3 tools/replay_semantic_hold.py --rate 0.2 --method base
python3 tools/replay_semantic_hold.py --rate 0.2 --method hold
python3 tools/analyze_semantic_hold.py --root output/semantic_hold_validation_serial
```

测试在独立域 85/86 运行，仅清理自己启动的进程，不启动硬件与控制器。停止测试从当前运行相机配置生成独立测试内参和外参，不依赖旧实验输出配置。

修改前源码和安装包：`output/semantic_hold_backup_20261202/`。
最终串行结果：`output/semantic_hold_validation_serial/`；合成停止测试结果：`output/semantic_hold_validation/stop_test/results.json`。

绘图保存 PNG（300 DPI）和 PDF。字体使用 DejaVu Serif 和 Noto Serif CJK SC 回退，系统无 SimSun/Times New Roman 时不冒称精确字体匹配。

## 最终结果（串行回放）

在两组共同跟踪区间、排除首次动态确认之前的阶段，统计“同一目标仍有跟踪观测、但动态标签为 0”的累计时长：

| 场景 | 基线 | 新策略 |
|---|---:|---:|
| 原始 S1 自然回放 | 0.234 s | 0 s |
| S1 + 0.45 s 受控语义漏检 | 0.467 s | 0 s |

自然回放共同区间约 0.934–6.708 s；受控组约 1.068–6.708 s。两个串行运行中的 ID 编号可以不同，不能把不同进程的 ID 数字差异当作换 ID；最终每次运行的主动态航迹在本段内连续。串行自然组基线/新策略有效目标观测数 64/63，受控组 64/64；异步采样仍有少量差异，结果只作该案例验证。

停止与摆臂完整深度测试：两组移动段均 20/20 帧动态，后段静止均 0/20 帧动态；最后动态输出分别在停止后约 1.321 s（基线）和 0.721 s（新策略）。这验证了该合成场景没有因保持机制而无限延长动态，不代表全部真实人体动作的误检率。

3 项 CTest 均通过。FRS 桥接与传播代码未修改，保留还原版本的协方差设定。只更新正常安装目录中的检测器，未启动真实导航。

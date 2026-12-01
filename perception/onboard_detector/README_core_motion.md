# 非刚性目标的核心平移补充判据

## 可回退基线

远端 `/data/robot_core` 的修改前功能基线：`1d8bdbb`。
提交说明：完善336L动态感知与地图地面过滤，补充实验分析及启动诊断。
本次未推送云端，未改论文。

## 修改

- 保留原有 5%/95% 可见边界共同运动判据。
- 增加 `onboard_detector.core_motion_enabled`（默认 true）：仅在当前语义支持成立时，允许核心点集的持续平移作为另一条运动证据。
- 核心测心沿用可见点高度分位 35%–85% 的水平中位数，不等同于解剖意义的躯干或完整物体质心。
- 对真实观测测心按时间戳做线性拟合，至少 5 个有效观测，时间跨度 0.2–2 s；要求累计拟合位移至少 0.06 m、速度达到既有阈值、与 KF 速度方向余弦大于 0.7。拟合位置 RMS 残差须不超过 `min(0.06, 0.025+0.1*位移)` m，前后半窗均需支持拟合方向。
- Coast 预测帧不参加核心运动证据拟合。既有 Coast、动态状态保持和语义硬门限未在本次调整。
- 当前检测的关联中心改用与 KF 观测相同的核心测心，避免将几何包围盒中心与核心测心混比。
- 地面先验过滤保留。

## 对照与复测

`tools/test_person_motion_ros.py` 使用隔离 ROS_DOMAIN_ID=80，不启动硬件、导航或运动控制。
它生成深度、里程计与语义框，实际经过投影、体素、DBSCAN、关联、KF 与动态判定；开关核心补充判据进行 A/B。
工况为刚性平移、平移叠加两侧反向伸缩、原地两侧伸缩。

```bash
cd /data/robot_core
source setup.sh
source install/ws_perception/local_setup.bash
python3 tools/test_person_motion_ros.py
ctest --test-dir build/person_motion_check/onboard_detector --output-on-failure
```

测试二进制为 `install/person_motion_check/onboard_detector/lib/onboard_detector/detector_node`。
结果位于 `output/person_motion_validation/`。

这是针对已发现失效机制的受控验证：合成点云中的形变代表摆臂导致的边界伸缩，不是实拍行走数据；语义框由测试注入，未测试 YOLO 的检测精度。真实人体单侧摆臂、转身、遮挡、点簇合并与语义漏检仍需录包评估。尤其是可见表面持续单向漂移，也可能满足核心平移条件，当前修改不能完全消除此类歧义。

## 2026-12-01 验证结果

远端 Humble/ARM64 Release 编译成功，CTest 2/2 通过。完整 ROS 对照统计仅覆盖预热后的有效输出帧：

| 合成工况 | 原判据动态帧 | 核心补充判据动态帧 |
|---|---:|---:|
| 刚性平移 | 16/16 | 16/16 |
| 平移叠加两侧反向伸缩 | 0/16 | 16/16 |
| 原地两侧伸缩 | 0/16 | 0/15 |

每次运行观测到的航迹 ID 均只有一个。两组有效帧数量存在调度差异，不将这些比例解释为实拍数据集的检测准确率。开关仅控制核心平移补充证据，关联测心统一在两组中均启用。

已验证安装包替换到 `install/ws_perception/onboard_detector`；替换前安装包及运行配置保存在 `output/person_motion_backup_20261201/`。未重启当前真实导航/检测进程，下一次启动生效。可在检测器配置中设置 `core_motion_enabled: false` 关闭补充判据；完整回退应使用基线 Git 版本并恢复备份安装包。

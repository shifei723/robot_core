# 336L：基于地图地面的聚类前过滤

## 数据链路

RTAB-Map `/cloud_ground`（地图地面先验）→ 局部地面模型；当前深度图 → 运动补偿与体素化 → TF 对齐地图系 → 地面过滤 → DBSCAN → 原有跟踪与动态判别。

`/cloud_ground` 是已拼接地图地面，不能直接当作当前相机坐标系中的地面。过滤器使用深度时间戳查询 TF；仅在受支持的局部平面附近移除点。默认距离阈值为 0.04 m、近邻支持半径为 0.18 m，并检查平面坡度、拟合残差和点集分布。台阶允许分层建模。地图空洞、缺少先验、缺少或过期 TF 时保留点，不退回全局固定 Z 截断。

地面地图采用 reliable/transient_local 订阅，RTAB-Map 发布端需保留 latched 地图。当前预建地图数据库检查发现 35 个节点有缓存地面数据；实际发布情况仍以运行时诊断为准。

## 启动与诊断

原启动入口不变，下一次启动检测器使用新安装版本：

```bash
cd /data/robot_core
bash scripts/run/run_336l_vins_navigation.sh --no-rviz
```

```bash
source /data/robot_core/setup.sh
source /data/robot_core/scripts/run/navigation_ros_env.sh
ros2 topic echo /onboard_detector/ground_filter/status --once
```

- `/onboard_detector/ground_points`：实际剔除的地面点，沿用检测器点云坐标系。
- `/onboard_detector/ground_filter/status`：模型状态、TF 年龄、支持/移除体素数和过滤耗时。
- `ready` 表示模型可用；`waiting_ground_map`、`waiting_ground_tf`、`stale_ground_tf`、`no_local_ground_support` 表示当前未使用地面剔除。

运行配置为 `perception/visual_dynamic_perception/runtime/336l/detector.yaml`，由 `configure_camera.py` 生成。导航启动器支持环境变量 `GROUND_FILTER_ENABLED`、`GROUND_FILTER_MODE`、`GROUND_MAP_TOPIC`。固定高度模式仅作为兼容选项保留，336L 默认 `map_prior`。

## 验证与边界

纯几何 CTest 通过，覆盖平地、坡道、台阶、多高度层、垂直面、离群点、地图空洞与坐标变换。隔离 ROS 集成测试通过深度投影、里程计、TF、过滤、DBSCAN 和输出话题完整链路：有效地图时 793 个输入体素中移除 685 个地面体素，保留 96 个高于地面 0.25 m 的人体表面体素；无地图、无 TF、过期 TF、地图无覆盖、恢复与关闭过滤共 7 类场景通过。

结果：`output/ground_prior_validation/integration_results.json`；复测工具：`tools/test_ground_prior_ros.py`。这是合成深度链路测试，不能代替实拍站立行人跟踪成功率评估。原有 35%–85% 测心、关联与动态判别没有在本次修改中调整。

后续新录制的感知实验包含地面先验、诊断及检测点云话题。旧录制若缺少地图地面与相关 TF，无法直接作为本功能的完整回放验证。

修改前备份（含原安装包）：`output/ground_prior_backup_20261201/`。此次只更新代码和安装包，未重启真实导航、未修改论文。

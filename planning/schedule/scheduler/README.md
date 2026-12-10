# C++ 多楼层调度器

在仓库根目录构建和运行。ROS 2 Humble 的 Nav2 Map Server 库负责加载原始 YAML 和 PGM。将构建目录设在 ASCII 路径下，避开 Humble 消息生成器在当前中文工作区路径上的问题。

```bash
source /opt/ros/humble/setup.bash
PATH="/usr/bin:$PATH" /usr/bin/colcon --log-base /tmp/navapex-scheduler-log build \
  --base-paths planning/schedule/scheduler --packages-select schedule_scheduler \
  --build-base /tmp/navapex-scheduler-build \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3
source install/setup.bash
ros2 run schedule_scheduler scheduler --ros-args -p map_dir:="$PWD/planning/schedule/map"
```

使用 `map_dir` 可以直接读取工作区中编辑过的图。省略它时使用构建安装时的地图副本。若需和地图预览一起运行，在启动节点和发送目标的终端设置相同的 `ROS_DOMAIN_ID` 和 `ROS_LOCALHOST_ONLY`。地图预览默认值分别是 `87` 和 `1`。

## RViz 编号目标测试

在仓库根目录运行以下命令，脚本会构建测试插件并启动调度器、地图发布器、模拟定位和 RViz。

```bash
bash planning/schedule/scheduler/test/run_rviz_test.sh
```

在另一个终端发布目标编号。把 `data` 改成 1 到 11 即可换目标。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=89 ROS_LOCALHOST_ONLY=1
ros2 topic pub --once /schedule/test/goal_id std_msgs/msg/UInt8 '{data: 1}'
```

| 编号 | 位置 | XY（m） |
| --- | --- | --- |
| 1 | 二楼东走廊 | (10.0, 4.0) |
| 2 | 二楼中段走廊 | (-15.0, 4.6) |
| 3 | 二楼西走廊 | (-39.0, 4.8) |
| 4 | 一楼东走廊 | (7.0, 4.0) |
| 5 | 一楼中段走廊 | (-15.0, 4.6) |
| 6 | 一楼西走廊 | (-39.0, 4.8) |
| 7 | 东侧楼梯平台 | (12.35, -5.0) |
| 8 | 西侧楼梯平台 | (-46.85, -5.6) |
| 9 | 二楼走廊东端 | (15.0, 4.0) |
| 10 | 一楼起点（主走廊） | (0.0, 4.8) |
| 11 | 一楼地图原点 | (0.0, 0.0) |

正式调度器与 RViz 测试共用 `planning/schedule/map/goals.yaml`。表里定义编号、坐标、楼层和目标朝向，高度取自同目录的 `stairs.yaml`。RViz 在稀疏点云上显示编号、红色全局路线、黄色目标朝向和橙色楼梯朝向。

模拟机器人从一楼主走廊的 10 号点起步。地图原点附近的通道在 0.40 m 半径下与主走廊断开。规划成功后，蓝色机器人标记立即移动到目标，当前路线继续显示，下一次规划从到达的位置出发。发送 10 可回到起点。关闭测试窗口会停止这些节点。使用 `SCHEDULE_TEST_ROS_DOMAIN_ID` 更改测试域时，发布编号的终端也要使用同一域。

## 输入与输出

| 接口 | 类型 | 用法 |
| --- | --- | --- |
| `/localization/pose` | `geometry_msgs/msg/PoseStamped` | FAST-LIO 的 `map` 下 `body` 位姿和时间戳。调度器将消息位姿与静态 `body → base_link` 外参组合，再减去 `pose_z_offset` 得到地面高度并匹配楼层、平台或楼梯。 |
| `/schedule/goal_id` | `std_msgs/msg/UInt8` | 真机预设点位编号。默认从 `map_dir` 下的 `goals.yaml` 查表，未知编号返回 `FAILED`。 |
| `/goal_pose` | `geometry_msgs/msg/PoseStamped` | `map` 下目标地面的 XYZ 和目标朝向。样例一楼参考 Z 为 -0.73 m，二楼为 3.31 m。 |
| `/schedule/plan` | `schedule_scheduler/msg/RoutePlan` | 一次性发布 `plan_id`、计算状态和按顺序排列的平面路径段。 |
| `/schedule/path` | `nav_msgs/msg/Path` | 整条路线的折线，RViz 预览配置已订阅。 |

两种输出均为 reliable、transient local。`READY` 消息中的 `segments` 按路线执行顺序排列，每段只包含 `nav_msgs/Path`。调度器仍使用楼层和楼梯拓扑计算跨层路线，并保留原始 Z 供不同坐标系间的 TF 变换使用。局部规划核心只取变换后路径的 XY，并按 XY 终点容差切换到下一段。

新的目标会替换旧计划并产生新的 `plan_id`。调度器不跟踪执行进度，也不接收分段完成请求。执行端收到新 `plan_id` 后从第一段开始跟踪。

## 规划参数

- `robot_radius` 是全局调度用的圆形足迹半径，默认 0.25 m。移动检查圆形足迹及沿线扫过的栅格，未知格按障碍处理。DDR 局部规划仍用 0.90 × 0.50 m 的六圆矩形模型。
- `base_frame` 默认 `base_link`。`pose_child_frame` 默认 `body`，表示定位消息描述的机体坐标系。如果输入直接描述 `base_link` 位姿，可将两者设为相同值。
- `pose_z_offset` 默认 0.49 m。它由样例回放的 `body` 地面偏移约 0.60 m 减去静态 `body → base_link` 的 Z 平移 0.11136 m 得到。更换机体坐标外参或底盘高度后需重新校准。输入已经是支撑面高度时可设为 `0.0`。
- `floor_z_tolerance` 默认 0.45 m。楼梯识别同时检查梯段范围、到中心线的横向距离和高度差。收到新目标时定位暂缺或超过 `max_pose_age`，计划状态为 `WAITING_FOR_POSE`。
- 同层使用八邻域 A* 且禁止斜切障碍角，算法参考本机 NavApex 的栅格搜索。跨层在主楼层优先选步行距离最近且全程可达的入口。在平台或楼梯上优先减少剩余梯段数，避免为了走最近的入口折回整层。楼梯端点之间的平地路线在启动时计算。

向正在运行的调度器发送 10 号点位。

```bash
ros2 topic pub --once /schedule/goal_id std_msgs/msg/UInt8 '{data: 10}'
```

向自定义坐标导航时使用 `/goal_pose`。

```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 10.0, y: 4.0, z: 3.31}, orientation: {w: 1.0}}}"
```

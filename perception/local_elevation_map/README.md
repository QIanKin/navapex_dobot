# Rover X1 局部高程图

`local_elevation_map` 消费 FAST-LIO 的 `/cloud_registered_body`。按点云的扫描结束时间查 TF，将这一帧已去畸变的点云投到重力对齐坐标系。窗口跟随 `base_link` 的水平位置移动，格子方向固定。默认窗口是 8 × 8 m，格距 0.05 m。

## 输入和坐标系

- 当前 FAST-LIO 的 `/cloud_registered_body` 来自 `feats_undistort`，坐标系为雷达 IMU 的 `body`。当前 `/cloud_registered` 位于 `odom`，默认经过 0.5 m 体素下采样，适合回放检查 TF 和话题链路。
- 定位成功后，节点用初次可用的 `map → odom` 的 Z 轴校平 `odom`，并发布静态 `odom → local_terrain`。`local_terrain` 与 `odom` 共用原点，后续地图定位修正独立更新 `map → odom`。高程图按扫描时间查询 `odom` 下的点云和机身位置。重新启动 FAST-LIO 开始新的里程计会话时，也重启高程图节点。
- 在点云入栅格前按水平半径和竖直高度裁剪，默认保留距机身 0.40 至 4.0 m、高度 -1.20 至 +1.50 m 的点。2.5D 栅格用最新有效扫描的最低和最高点更新，每格默认至少需要 1 点。此前的观测默认保留 1 秒，移出窗口即清除。

## 规划与可视化接口

`/perception/local_elevation_map` 发布 `grid_map_msgs/msg/GridMap`，使用 `local_terrain` 和最近处理的点云时间戳。各层共用同一个滚动缓冲区，C++ 端可以使用 `grid_map::GridMapRosConverter::fromMessage` 读取。

| 层 | 含义 |
| --- | --- |
| `elevation` | 最新有效观测帧内的最低点 Z，单位 m，基准为 `local_terrain` 原点 |
| `surface_max` | 同帧最高点 Z，单位 m |
| `height_range` | 同帧最高点与最低点的差，单位 m |
| `observation_count` | 同帧落入该格的点数 |
| `age` | 该格距本次地图时间戳的观测年龄，单位 s |

未知或超时格各层为 `NaN`。`elevation` 是最低可见表面的候选高程，地面遮挡时可能对应障碍物表面。

`/perception/local_elevation_cloud` 是可视化 `PointCloud2`。在 RViz 中将 Fixed Frame 设为 `local_terrain`，添加该话题，Reliability 选 `Best Effort`，按 Z 着色。

### 二维局部代价图

`/perception/local_costmap` 发布 `nav_msgs/msg/OccupancyGrid`，与高程图共享 `local_terrain`、扫描时间戳、窗口和分辨率。消息的 `info.origin` 为窗口左下角，格子按 `data[y * width + x]` 排列。

取每格的 `height_range` 和它与八邻域有效格之间的最大绝对高差。两者任一达到 `obstacle_height`，就将对应格标为占据。跨格高差影响边界两侧，涵盖上台阶和下落边缘。输出采用二值 OccupancyGrid 语义。

| 值 | 含义 |
| --- | --- |
| `-1` | 未观测、观测已过期或周围证据不足以补格 |
| `0` | 已观测且低于障碍阈值，或符合邻域补格条件 |
| `100` | 同格高度跨度或相邻高差达到障碍阈值 |

二维代价图通过环形邻域搜索填补小缺口。第 1 圈需要对向可通行格支撑，第 2、3 圈需要四侧支撑。搜索中遇到占据格或支撑点高度差超过 8 cm 时停止。支撑点来自当次输出中有效的实测高程，补格结果只用于当前二维代价图。没有足够回波支撑的楼梯遮挡区保持未知。

默认障碍阈值为 0.20 m。Rover X1 的实际跨越能力需实机确认。

局部规划器可订阅这张二维栅格，按其足迹处理障碍和未知格，并检查消息时间戳。点云停止时，地图时间戳也停止更新。在 RViz 添加 `Map` 显示，Topic 选 `/perception/local_costmap`，Durability 选 `Volatile`。

## 在机器人上运行

在已加载 ROS 2 Humble 环境的机器人工作区根目录构建此包。

```bash
rosdep install --from-paths perception/local_elevation_map --ignore-src --rosdistro humble -y
PYTHONNOUSERSITE=1 colcon build --base-paths perception/local_elevation_map \
  --packages-select local_elevation_map --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DPython3_EXECUTABLE=/usr/bin/python3
source install/local_setup.bash
```

正常启动 `rover_localization.launch.py`，再运行高程图节点。

```bash
ros2 launch local_elevation_map local_elevation_map.launch.py
```

上机可检查话题频率和 `local_terrain` 的 TF，再在 RViz 比较平地、原地转身和台阶。查看平地的已观测格是否为 0、达到阈值的台阶边缘是否为 100，以及超时格是否回到 -1。

```bash
ros2 topic hz /cloud_registered_body
ros2 topic hz /perception/local_elevation_map
ros2 topic hz /perception/local_costmap
ros2 run tf2_ros tf2_echo local_terrain base_link
```

关键参数可在启动时覆盖，例如楼梯回放时可检查上方裁剪范围为 1.5 m 时的效果。

```bash
ros2 launch local_elevation_map local_elevation_map.launch.py \
  min_range:=0.40 max_range:=4.0 \
  min_relative_z:=-1.20 max_relative_z:=1.50 \
  obstacle_height:=0.20
```

参数默认值如下。

| 参数 | 默认值 | 用途 |
| --- | --- | --- |
| `length` | 8.0 m | 正方形窗口边长 |
| `resolution` | 0.05 m | 栅格分辨率 |
| `min_range` / `max_range` | 0.40 / 4.0 m | 相对 `base_link` 的水平距离裁剪范围 |
| `min_relative_z` / `max_relative_z` | -1.20 / +1.50 m | 点相对 `base_link` 沿校平 Z 轴的高度裁剪范围 |
| `min_points_per_cell` | 1 | 单帧中更新一格所需的最少点数 |
| `observation_timeout` | 1.0 s | 没有新有效观测时的保留时长 |
| `obstacle_height` | 0.20 m | 以障碍标记的最小格内跨度或相邻高差 |
| `fill_elevation_gaps` | true | 在二维代价图中填补有足够邻域支撑的小缺口 |

## 用楼梯 bag 重新生成 costmap

在已安装新节点的 ROS 环境中，先启动高程图，再在另一终端回放点云和 TF。将 `BAG_DIR` 设为包含 `metadata.yaml` 的目录。RViz 的 `/perception/local_costmap` 由新版节点发布。

```bash
ros2 launch local_elevation_map local_elevation_map.launch.py use_sim_time:=true
ros2 bag play "$BAG_DIR" --clock --topics /tf /tf_static /cloud_registered_body
```

对比补格效果时，用 `fill_elevation_gaps:=false` 和 `fill_elevation_gaps:=true` 分别重新跑一遍同一段 bag。每次从头播放前重启节点，查看同一时刻上楼方向的未知格。

用只录了 `/cloud_registered` 的定位包检查链路时，启动参数加 `use_sim_time:=true cloud_topic:=/cloud_registered`，回放 `/tf`、`/tf_static`、`/cloud_registered` 并启用 `--clock`。只跑建图时，可在确认 `odom` 的 Z 方向符合精度要求后使用 `gravity_frame:=odom robot_frame:=body`。

回放使用旧里程计帧名录制的包时，设置 `odom_frame` 为包内的实际帧名。

ros2 bag record -s sqlite3 -o "$bag_dir" \
  /tf /tf_static \
  /Odometry /localization/pose /localization/status \
  /livox_Lidar_node/xyz/pointcloud /livox_Lidar_node/imu/raw_data \
  /cloud_registered_body \
  /perception/local_elevation_map /perception/local_costmap


./tmp/local_rviz/view_stairs_costmap.sh  /path/to/stairs_...
# Rover X1 局部高程图

`local_elevation_map` 消费 FAST-LIO 的 `/cloud_registered_body`。按点云的扫描结束时间查 TF，将这一帧已去畸变的点云投到重力对齐坐标系。窗口跟随 `base_link` 的水平位置移动，格子方向固定。默认窗口是 8 × 8 m，格距 0.05 m。

## 输入和坐标系

- 当前 FAST-LIO 的 `/cloud_registered_body` 来自 `feats_undistort`，坐标系为雷达 IMU 的 `body`。当前 `/cloud_registered` 位于 `camera_init`，默认经过 0.5 m 体素下采样，适合回放检查 TF 和话题链路。
- 定位启动后，节点用 `map` 的 Z 轴校平 `camera_init` 并发布静态 `camera_init → local_terrain`。`local_terrain` 与 `camera_init` 共用原点，初次校平的旋转固定在该定位会话内。点云和机身位置都用扫描时间查 TF。重新启动 FAST-LIO 开始新的定位会话时，也重启高程图节点。
- 该版本直接在 2.5D 栅格内维护观测，基于单雷达和现有 FAST-LIO 输出。每格用最新一次达到点数门槛的扫描更新最低和最高点。窗口内历史值最多继承 1 秒，移出窗口即清除。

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

取每格的 `height_range` 和它与八邻域有效格之间的最大绝对高差，两者取最大值作为该格的高度代价依据。跨格高差影响边界两侧，涵盖上台阶和下落边缘。

| 值 | 含义 |
| --- | --- |
| `-1` | 未观测或观测已过期，包括近场裁剪造成的空白 |
| `0` | 观测到的高度跨度和高差均在平地容差内 |
| `1–99` | 超过平地容差，随高度差增大而提高代价 |
| `100` | 同格高度跨度或相邻高差达到障碍阈值 |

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

上机可检查话题频率和 `local_terrain` 的 TF，再在 RViz 比较平地、原地转身和台阶。观察平地代价是否接近零、达到阈值的台阶边缘是否为障碍，以及超时格是否回到未知。

```bash
ros2 topic hz /cloud_registered_body
ros2 topic hz /perception/local_elevation_map
ros2 topic hz /perception/local_costmap
ros2 run tf2_ros tf2_echo local_terrain base_link
```

启动参数默认值见表。可用 `ros2 run local_elevation_map local_elevation_map_node --ros-args -p 参数名:=值` 调整。

| 参数 | 默认值 | 用途 |
| --- | --- | --- |
| `length` | 8.0 m | 正方形窗口边长 |
| `resolution` | 0.05 m | 栅格分辨率 |
| `min_radius` | 0.40 m | 围绕 `base_link` 的水平近场裁剪半径，用于压制机身回波 |
| `min_relative_z` / `max_relative_z` | -1.20 / +0.80 m | 点相对机身原点沿竖直轴的高度范围 |
| `min_points_per_cell` | 2 | 单帧中更新一格所需的最少点数 |
| `observation_timeout` | 1.0 s | 没有新有效观测时的保留时长 |
| `obstacle_height` | 0.20 m | 以障碍标记的最小格内跨度或相邻高差 |
| `flat_height_tolerance` | 0.02 m | 归零的高度差容差 |

用只录了 `/cloud_registered` 的定位包检查链路时，启动参数加 `use_sim_time:=true cloud_topic:=/cloud_registered min_points_per_cell:=1`，回放 `/tf`、`/tf_static`、`/cloud_registered` 并启用 `--clock`。只跑建图时，可在确认 `camera_init` 的 Z 方向符合精度要求后使用 `gravity_frame:=camera_init robot_frame:=body`。

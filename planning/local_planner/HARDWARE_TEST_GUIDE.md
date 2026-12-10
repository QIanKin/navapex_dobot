# Rover X1 真机测试指南

所有命令在背包 `192.168.0.196` 的 `robot` 账户下执行。gRPC 速度目标是机器狗本体 `192.168.5.2:50051`。如果从开发电脑登录背包，运行 `ssh robot@192.168.0.196`，密码由 SSH 交互提示。

## 1. 更新代码并安装依赖

```bash
cd /home/robot/navapex_dobot
git pull --ff-only --recurse-submodules
git submodule update --init --recursive

source /opt/ros/humble/setup.bash
source /home/robot/robot_controller_release/ros2_packages/setup.bash
source install/setup.bash

sudo apt update
sudo apt install -y python3-rosdep
rosdep update
rosdep install --from-paths planning/schedule/scheduler planning/local_planner/ros2 \
  --ignore-src --rosdistro humble -r -y
```

定位和高程感知包沿用背包上现有的编译结果。下面只编译调度器和局部规划器。

## 2. 编译调度器和局部规划器

```bash
cd /home/robot/navapex_dobot
source /opt/ros/humble/setup.bash
source /home/robot/robot_controller_release/ros2_packages/setup.bash
source install/setup.bash

PYTHONNOUSERSITE=1 PATH="/usr/bin:$PATH" /usr/bin/colcon \
  --log-base /tmp/navapex-planning-log build \
  --base-paths planning/schedule/scheduler planning/local_planner/ros2 \
  --packages-up-to navapex_local_planner_ros \
  --executor sequential --symlink-install \
  --build-base /tmp/navapex-planning-build \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
```

## 3. 编译并测试 10 ms gRPC 速度链路

```bash
cd /home/robot/navapex_dobot
cmake -S robot_control/rover_x1_control -B /tmp/rover-x1-control-build \
  -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/rover-x1-control-build -j2
/tmp/rover-x1-control-build/rover_keyboard_test 192.168.5.2:50051
```

在测试终端按 `W/S` 前进或后退，指令为 `0.5 m/s`。按 `A/D` 转向，指令为 `0.5 rad/s`。程序显示发送指令和 gRPC 回读的机身速度 `vx/vy/wz`，并显示发送周期。末次按键后 150 ms 没有新按键事件时自动发零速，按 `Space` 立即发零速。按 `Q` 或 `Ctrl+C` 退出，退出时会再发送零速并调用停止接口。

确认键盘测试程序退出后，再启动规划栈。

## 4. 启动定位、感知、调度和规划

```bash
cd /home/robot/navapex_dobot
source /opt/ros/humble/setup.bash
source /home/robot/robot_controller_release/ros2_packages/setup.bash
source install/local_setup.bash

ros2 launch navapex_local_planner_ros navapex_navigation.launch.py \
  map_file_path:="$PWD/localization/map/map.pcd" \
  robot_address:=192.168.5.2:50051 \
  pose_z_offset:=0.49 obstacle_height:=0.20 \
  trajectory_visualization_period:=0.1
```

Launch 會啟動 Rover 定位、局部高程圖、調度器、DDR 局部規劃器和速度发送器。地图文件 `tmp/local_rviz/map.pcd` 的 SHA-256 应为 `75bdbbb18845ca96ff02509a18ca891b013bb712e69c9fe172008bd2beb50486`。`pose_z_offset` 和障碍高度可在启动命令中覆盖。

## 5. 查看优化轨迹并录制 rosbag

优化轨迹通过 `/local_planner/optimized_trajectory` 发布，类型为 `nav_msgs/msg/Path`，坐标系为 `local_terrain`。规划器每次成功优化后都会发布当前轨迹，默认按 0.1 秒间隔采样。RViz 将 Fixed Frame 设为 `local_terrain`，添加 `Path` 显示并选择该话题。

在另一终端、发送目标之前开始录制：

```bash
cd /home/robot/navapex_dobot
source /opt/ros/humble/setup.bash
source /home/robot/robot_controller_release/ros2_packages/setup.bash
source install/local_setup.bash

mkdir -p "$HOME/rosbags"
BAG_DIR="$HOME/rosbags/navapex_$(date +%Y%m%d_%H%M%S)"
ros2 bag record -s sqlite3 -o "$BAG_DIR" \
  /tf /tf_static \
  /livox_Lidar_node/xyz/pointcloud /livox_Lidar_node/imu/raw_data \
  /cloud_registered /cloud_registered_body /Odometry /path \
  /localization/pose /localization/status \
  /perception/local_elevation_map /perception/local_elevation_cloud \
  /perception/local_costmap \
  /goal_pose /schedule/plan /schedule/path \
  /local_planner/optimized_trajectory \
  /local_planner/cmd_vel /local_planner/measured_velocity
```

录制终端按 `Ctrl+C` 结束并写入 bag。`/local_planner/optimized_trajectory` 保存每次优化后的轨迹，`cmd_vel` 和 `measured_velocity` 分别保存规划指令和 gRPC 回读速度。

## 6. 发送 10 号目标

在第三个终端发布一楼 10 号点。目标使用 `map` 坐标，楼层高度 `z=-0.73` 用于调度器选楼层，局部执行按平面 XY 路径跟踪。

```bash
source /opt/ros/humble/setup.bash
source /home/robot/robot_controller_release/ros2_packages/setup.bash
source /home/robot/navapex_dobot/install/local_setup.bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 0.0, y: 4.8, z: -0.73}, orientation: {w: 1.0}}}"
```

10 号是主走廊起点。如果机器狗当前已经在该坐标附近，规划器会判定目标已到达，因此不会产生明显移动。轨迹话题可用下面命令查看发布频率。

```bash
ros2 topic hz /local_planner/optimized_trajectory
```

# Rover X1 建图和定位

## 1. 背包首次准备

```bash
ssh robot@192.168.0.196
```

越疆的 MID-360S 驱动和消息接口已编译好，位于 `/home/robot/robot_controller_release/ros2_packages`。FAST-LIO 直接使用这套 Release。背包已有 RViz2，按已检查的环境只需补齐 OctoMap。

```bash
sudo apt update
sudo apt install -y ros-humble-octomap
```

## 2. 更新和编译

```bash
cd /home/robot/navapex_dobot
git pull --ff-only
git submodule sync --recursive
git submodule update --init --recursive

source /opt/ros/humble/setup.bash
source /home/robot/robot_controller_release/ros2_packages/setup.bash
ros2 pkg prefix livox_lidar_node
ros2 pkg prefix custom_msg
rosdep install --from-paths localization/FAST_LIO localization/fast_lio2_bridge --ignore-src --rosdistro humble -y

PYTHONNOUSERSITE=1 MAKEFLAGS=-j1 colcon build --base-paths localization/FAST_LIO localization/fast_lio2_bridge \
  --packages-select fast_lio fast_lio2_bridge --executor sequential --symlink-install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3
```

背包上每个新的 ROS 终端先加载环境。

```bash
source /opt/ros/humble/setup.bash
source /home/robot/robot_controller_release/ros2_packages/setup.bash
source /home/robot/navapex_dobot/install/local_setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

## 3. 建图、保存和定位

先让机器人静置初始化，再启动建图和移动机器人。以下 launch 默认启动越疆 MID-360S，RViz 默认关闭。通过普通 SSH 启动背包上的节点，在电脑上单独打开 RViz。

```bash
ros2 launch fast_lio2_bridge rover_mapping.launch.py
```

在另一个已加载环境的背包终端保存地图，等服务返回 `success=True` 后再关闭建图。

```bash
ros2 service call /map_save std_srvs/srv/Trigger '{}'
```

地图位于 `/home/robot/navapex_dobot/localization/map/map.pcd`。关闭建图后，把机器人放回建图起点附近，保持相近朝向并静置，启动定位。

```bash
ros2 launch fast_lio2_bridge rover_localization.launch.py
```

指定其他地图时，在对应 launch 后加 `map_file_path:=/home/robot/navapex_dobot/localization/map/office.pcd`。雷达已经单独运行时加 `start_lidar:=false`。

在另一个背包终端分别检查话题，按 `Ctrl+C` 结束每次检查。

```bash
ros2 topic hz /livox_Lidar_node/xyz/pointcloud
ros2 topic hz /livox_Lidar_node/imu/raw_data
ros2 topic echo /localization/status --qos-durability transient_local
```

越疆雷达网络配置位于 `/home/robot/robot_controller_release/ros2_packages/livox_lidar_node/share/livox_lidar_node/config/MID360s_config.json`。

## 4. 在电脑上看 RViz

通过 SSH 转发窗口时，从有桌面的电脑连接背包。登录后加载第 2 节的环境，再跑第 3 节的 launch 并加上 `rviz:=true`。

```bash
ssh -Y robot@192.168.0.196
printenv DISPLAY
```

背包使用默认参数启动时，在同一网络上的电脑打开 RViz。定位时把命令末尾的 `camera_init` 改为 `map`。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 run rviz2 rviz2 -d '/home/zhanghechao/桌面/Navapex_dobot/localization/FAST_LIO/rviz/fastlio.rviz' -f camera_init
```

`/Laser_map` 显示地图，`/cloud_registered` 显示实时点云。查看保存后的清理效果时，打开定位模式，在 RViz 中隐藏 `CloudRegistered`。

## 5. 局部高程图

使用 FAST-LIO 的 `/cloud_registered_body` 构建局部滚动高程图，并通过 `/perception/local_costmap` 发布二维通行代价。机器人部署、RViz 和规划接口见[局部高程图说明](perception/local_elevation_map/README.md)。

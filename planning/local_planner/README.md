# ROS-free local planner core

Rover X1 背包上的依赖安装、局部规划编译、键盘速度测试、全栈启动、10 号目标和 rosbag 录制步骤见 [真机测试指南](HARDWARE_TEST_GUIDE.md)。

This library accepts a plain 2D occupancy grid, start and goal states, and an optional seed path. It returns a time-parameterized differential-drive trajectory. The library has no ROS dependency.

## Map input

Build `esdf::OccupancyGrid2D` from `/perception/local_costmap`. Copy the occupancy grid frame and timestamp, resolution, width, height, origin pose, and data. The current perception output uses `local_terrain`, a 0.05 m resolution, identity grid rotation, and row-major `data[y * width + x]`. Interpret `0` as free, `100` as occupied, and `-1` as unknown. Unknown cells are obstacles by default.

The raw `GridMap` elevation layers and the derived `OccupancyGrid` are different inputs. This planner builds its ESDF from the derived 2D occupancy grid because that message already applies the elevation obstacle threshold, neighborhood edge checks, and gap filling configured by the perception package.

## Robot and trajectory

The default footprint is the approved 0.90 m by 0.50 m rectangle. Six circles tile the rectangle in a 3 by 2 arrangement. Each circle radius is the half-diagonal of its tile, so the union covers the rectangle conservatively. L-BFGS uses a low-temperature conservative soft minimum of the six ESDF clearances, while final validation uses the actual minimum clearance.

DDR-opt parameterizes yaw and signed traveled distance as a two-dimensional MINCO trajectory. World x and y are recovered by integrating `s_dot * [cos(yaw), sin(yaw)]`. Thus the optimized motion has zero lateral velocity by construction. Endpoint position uses an augmented-Lagrangian constraint. The local MINCO and L-BFGS utilities, time transformation, collision interpolation, and trajectory checking follow the supplied NavApex references.

## Build

```bash
cmake -S planning/local_planner -B build/local_planner -DCMAKE_BUILD_TYPE=Release
cmake --build build/local_planner -j
```

Include `traj_opt/optimizer_interface.hpp` and link `NavapexLocalPlanner::Core`. The public call is `OptimizerInterface::optimize(const OptimizerInput &)`. The start and goal poses locate the `base_link` origin in the ESDF frame, currently `local_terrain`. Seed points use that same frame. Linear velocities are body-forward speeds and angular velocities are yaw rates. The communication layer converts the incoming `base_link` state into the occupancy grid frame before calling the optimizer.

The optimizer weights, solver settings, seed piece spacing, and collision sampling interval live in `traj_opt/config/ddr.json`. Robot dimensions, motion limits, and circle smoothing live in `robot_model/config/robot.json`.

## Full navigation launch

`navapex_local_planner_ros/navapex_navigation.launch.py` starts the Rover localization launch, local elevation map, multi-floor scheduler, DDR local planner, and gRPC velocity sender. The launch defaults to the PCD referenced by `planning/schedule/map/stairs.yaml`. In this checkout that is `tmp/local_rviz/map.pcd`. The same file's SHA-256 matches the map hash recorded in `stairs.yaml`.

On the Rover, load the ROS and Dobot driver environments, then build the scheduler and planner packages from the workspace root:

```bash
source /opt/ros/humble/setup.bash
source /home/robot/robot_controller_release/ros2_packages/setup.bash
cd /home/robot/navapex_dobot
PYTHONNOUSERSITE=1 PATH="/usr/bin:$PATH" /usr/bin/colcon build \
  --base-paths planning/schedule/scheduler planning/local_planner/ros2 \
  --packages-up-to navapex_local_planner_ros --executor sequential --symlink-install \
  --build-base /tmp/navapex-planning-build \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3
source install/local_setup.bash
ros2 launch navapex_local_planner_ros navapex_navigation.launch.py
```

If localization and perception are not already built in the workspace, include `localization/FAST_LIO`, `localization/fast_lio2_bridge`, and `perception/local_elevation_map` in `--base-paths`, and add `fast_lio fast_lio2_bridge local_elevation_map` to `--packages-select` with the planner package names.

Publish a goal in the `map` frame. Set `z` to the floor height in `planning/schedule/map/stairs.yaml`, since the scheduler uses it to select the destination floor. For example, the second floor is at 3.31 m:

```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 10.0, y: 4.0, z: 3.31}, orientation: {w: 1.0}}}"
```

The scheduler transforms the timestamped FAST-LIO `body` pose to `base_link` through TF before floor selection. The local planner transforms each route segment from `map` to the costmap frame `local_terrain`, then plans with the `base_link` pose and keeps the segment's XY path and final yaw. It reads body-forward velocity and yaw rate from Rover gRPC. The node sends the latest command as a 10 ms velocity sequence and replaces it after each synchronous gRPC call returns.

When trajectory validation or optimization fails, the ROS node stores a zero velocity command. The sender thread then repeats that zero command on subsequent 10 ms sequences. Shutdown also sends a final zero sequence before asking the existing control wrapper to stop navigation.

## Rover velocity keyboard check

Build the existing control wrapper and the keyboard check program from the workspace root:

```bash
cmake -S robot_control/rover_x1_control -B /tmp/rover-x1-control-build \
  -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/rover-x1-control-build -j2
/tmp/rover-x1-control-build/rover_keyboard_test
```

The program runs on the backpack and connects to the robot body at `192.168.5.2:50051` by default. `W` and `S` command forward and reverse motion at 0.5 m/s. `A` and `D` command rotation at 0.5 rad/s. The last command expires to zero after 150 ms without a key event. `Space` sends zero immediately. `Q` or `Ctrl+C` sends a final zero command and invokes the existing `stop_navigation()` wrapper. A separate gRPC client polls the robot-reported body velocity and the terminal displays it beside the requested command and measured send-cycle timing.

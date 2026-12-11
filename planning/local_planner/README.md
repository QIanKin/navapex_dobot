# ROS-free local planner core

Rover X1 背包上的依赖安装、局部规划编译、键盘速度测试、全栈启动、10 号目标和 rosbag 录制步骤见 [真机测试指南](HARDWARE_TEST_GUIDE.md)。

This library accepts a plain 2D occupancy grid, start and goal states, and an optional seed path. It returns a time-parameterized differential-drive trajectory. The library has no ROS dependency.

## Map input

Build `esdf::OccupancyGrid2D` from `/perception/local_costmap`. Copy the occupancy grid frame and timestamp, resolution, width, height, origin pose, and data. The current perception output uses `local_terrain`, a 0.05 m resolution, identity grid rotation, and row-major `data[y * width + x]`. Interpret `0` as free, `100` as occupied, and `-1` as unknown. The shipped `diff.json` treats unknown cells as free in the local planner. Set `esdf.unknown_is_occupied` to `true` to block them.

The raw `GridMap` elevation layers and the derived `OccupancyGrid` are different inputs. This planner builds its ESDF from the derived 2D occupancy grid because that message already applies the elevation obstacle threshold, neighborhood edge checks, and gap filling configured by the perception package.

## Robot and trajectory

The default footprint is the approved 0.90 m by 0.50 m rectangle. Six circles tile the rectangle in a 3 by 2 arrangement. Each circle radius is the half-diagonal of its tile, so the union covers the rectangle conservatively. The optimizer queries each circle independently. Every circle inside the hard or soft clearance band contributes its own cost and analytic gradient. Final validation uses the actual minimum clearance.

DiffPlanner parameterizes `(x, y, yaw)` with a three-dimensional quintic MINCO trajectory. Its L-BFGS time transformation, smoothness, time, obstacle, soft-obstacle, spacing, kinematic, feasibility, collision interpolation, and trajectory acceptance logic follow the supplied NavApex reference. The rectangle footprint evaluates all six circle clearances and accumulates every active hard and soft obstacle penalty.

## Build

```bash
cmake -S planning/local_planner -B build/local_planner -DCMAKE_BUILD_TYPE=Release
cmake --build build/local_planner -j
```

Include `traj_opt/optimizer_interface.hpp` and link `NavapexLocalPlanner::Core`. The public call is `OptimizerInterface::optimize(const OptimizerInput &)`. The start and goal poses locate the `base_link` origin in the ESDF frame, currently `local_terrain`. Seed points use that same frame. Linear velocities are body-forward speeds and angular velocities are yaw rates. The communication layer converts the incoming `base_link` state into the occupancy grid frame before calling the optimizer.

The optimizer weights and solver settings live in `traj_opt/config/diff.json`. Robot dimensions, motion limits, and circle smoothing live in `robot_model/config/robot.json`.

Local A* uses `local.astar_search_radius` from `plan_manage/config/plan_manager.json`. The default is the rectangle half-width, 0.25 m. DiffPlanner validates trajectories against the six-circle footprint.

## Full navigation launch

`navapex_local_planner_ros/navapex_navigation.launch.py` starts the Rover localization launch, local elevation map, scheduler, and Diff local planner. The launch defaults to the PCD referenced by `planning/schedule/map/stairs.yaml`. In this checkout that is `tmp/local_rviz/map.pcd`. The same file's SHA-256 matches the map hash recorded in `stairs.yaml`.

Build FAST-LIO, the scheduler and the ROS planner adapter using the [hardware test guide](HARDWARE_TEST_GUIDE.md). The planner uses the velocity fields added to FAST-LIO odometry.

Publish a preset ID to navigate to a point listed in `planning/schedule/map/goals.yaml`. The scheduler looks up the position, floor height and final yaw.

```bash
ros2 topic pub --once /schedule/goal_id std_msgs/msg/UInt8 '{data: 10}'
```

For custom goals, publish a `geometry_msgs/msg/PoseStamped` on `/goal_pose` using the `map` frame and the destination floor height.

The scheduler transforms the timestamped FAST-LIO `body` pose to `base_link` through TF before floor selection. The local planner transforms each route segment from `map` to the costmap frame `local_terrain`, then plans with the `base_link` pose and keeps the segment's XY path and final yaw. It transforms the `/Odometry` twist from `body` to the `base_link` origin and uses the pose TF at the same odometry timestamp. FAST-LIO publishes the filter's linear velocity rotated into `body` and the scan-end gyroscope measurement with the estimated bias removed.

The node replans every 100 ms and samples the active polynomial every 20 ms to compute a fresh `/planner/vel_cmd`. It uses forward speed and yaw rate from the polynomial derivatives, with pose feedback against the reference at the odometry timestamp. The final tracking command uses the robot model's peak speed limits and linear acceleration limit, then checks the swept footprint. Invalid or stale inputs, an expired or rejected trajectory, a blocked command, and normal shutdown send zero immediately. Stamped diagnostics are available on `/local_planner/cmd_vel` and `/local_planner/measured_velocity`.

# Dobot Rover X1 EDU 导航接入记录

实机检查时间为 **2026-12-09 12:28–12:34（北京时间）**。登录入口为算力背包 `192.168.0.196`，主机名 `nano-super-2204`，镜像 NanoDobotOS 1.0.3，ROS 2 Humble。背包有线接口 `enP8p1s0` 同时配置了 `192.168.1.20/24`（雷达网段）和 `192.168.5.20/24`（本体网段）。附件是 EDU 配件包快速使用指南，其中的 `192.168.1.20` 对应背包有线地址。

## 1. 实机结果

| 项目 | 实测结果 |
| --- | --- |
| Livox MID-360S，`192.168.1.131` | 已收到点云和雷达 IMU。驱动 ROS 2 端发布了 `base_link → livox_frame`。 |
| USB RealSense D435i | 已收到 640×480 彩色、原始深度、对齐到彩色的深度、相机内参以及相机内置 IMU 样本。 |
| 背包 → 本体 `192.168.5.2` | 走 `enP8p1s0`，ICMP 回复 3/3，RTT 0.329–0.673 ms，TCP 22 握手成功。 |
| 本体 DDS | 在有线接口上收到本体发出的 CycloneDDS Domain 0 参与者发现报文（SPDP），包括 `rover_planning_controller`、`gcontrol` 和 `main`。端点发现未列出本体的发布者或订阅者。厂商 SDK 的 `rt/lower/state` 每次 10 秒采样均收到 0 条。ROS 2 图检查也未发现 `/planner/vel_cmd` 的本体订阅端。已确认发现层可达，应用数据与速度入口仍待验通。 |
| 本体 gRPC | 从背包到厂商默认地址 `192.168.5.2:50051` 的 TCP 连接超时。直接调用只读的 `GetRobotState` 也返回 `DEADLINE_EXCEEDED`。12:46 复测结果一致，见第 3 节。 |

传感器检查仅启动配件驱动，使用临时本机 ROS 域，通过订阅读取实际数据。两套驱动都已通过 SIGINT 停止，复查无 Livox、RealSense 驱动和相机兼容节点残留。Livox 退出时先记录 SDK 已反初始化，随后进程以 `-11` 退出。RealSense 主节点关闭传感器后正常退出，兼容节点因重复调用 `rcl_shutdown` 以 `1` 退出。雷达硬件的待机状态未读取。全程没有发布本体控制指令或切换姿态。

### 传感器话题

| 话题 | 实收内容 |
| --- | --- |
| `/livox_Lidar_node/xyz/pointcloud` | `custom_msg/msg/LivoxPointcloud`，`livox_frame`，单帧约 2 万点。轻量订阅实收 116 帧，约 9.4 Hz，驱动配置 10 Hz。 |
| `/livox_Lidar_node/imu/raw_data` | `sensor_msgs/msg/Imu`，`livox_frame`。实收 2,000 条，约 163 Hz。静置样本的加速度模长约 0.98，现有 FastLIO2 回调乘以 9.81 再使用。接其他估计器前确认单位，避免重复换算。 |
| `/realsense_camera_node/color/bgr/image_raw` | `sensor_msgs/msg/Image`，实测 `encoding=rgb8`，640×480，约 27 Hz 实收，配置 30 Hz。按消息编码解码。 |
| `/realsense_camera_node/depth/u16/image_raw` | 实测两路发布者共用话题，两路均为 `16UC1`、640×480，分别使用 `realsense_camera_node_depth_optical_frame` 和 `realsense_camera_node_color_optical_frame`，合计约 47 条/秒。接入时给原始深度和对齐深度各设话题，并匹配各自的 `CameraInfo`。 |
| `/realsense_camera_node/camera_info` | 彩色内参。640×480 的 `fx, fy, cx, cy` 约为 `605.6080, 605.3851, 320.7054, 255.3258`。原始深度的内参由 `/realsense_camera_node/depth/camera_info` 提供。对齐深度用 `/realsense_camera_node/aligned_depth_to_color/camera_info`。 |

表中的实收频率是同机短时订阅计数，受采样和处理影响。做融合时以消息时间戳为准，另验雷达与相机的时钟、延迟和同步误差。

## 2. 当前外参与坐标系

下表按 TF 父子关系书写。`T_parent_child` 表示子坐标在父坐标中的位姿，把子系下的点变换到父系。平移用米，RPY 按 roll、pitch、yaw 顺序，以弧度记录，旋转为 `Rz(yaw) · Ry(pitch) · Rx(roll)`。机身坐标按 ROS 约定为前、左、上，相机光学坐标为右、下、前。 [ROS REP-103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst)

| 父 → 子 | 平移 `[x, y, z]`（m） | 旋转 | 来源与状态 |
| --- | --- | --- | --- |
| `base_link → livox_frame` | `[-0.06855, 0, 0.15548]` | 四元数 `[0, 0, 0.707107, 0.707107]`（xyzw），yaw ≈ +90° | **Livox 驱动实发 TF**，取自 `lidar_tf_config.json`。实装方向和安装位置仍待物理核对。 |
| `base_link → livox_frame`（历史斜装） | `[0.08418, 0.00050, 0.17608]` | RPY `[-0.34906585, 0, -1.57079633]` | `robot_frames.json` 中 `owner: disabled` 的 CAD 条目。 |
| `base_link → camera_link` | `[0.34975, 0, 0.01033]` | RPY `[0, -0.13962634, 0]`（pitch −8°，光轴上扬） | `robot_frames.json` 中由导航启动文件发布的配置值。此相机安装位姿未做实物标定。 |
| `base_footprint → base_link` | `[0, 0, 0.40000]` | RPY `[0, 0, 0]` | 现有二维导航的静态高度假设。 |
| `body → base_footprint`（平装配置） | `[0, 0, 0.10000]` | RPY `[0, 0, -1.57079]` | `robot_frames.json` 当前会选择的条目。`body` 是 FastLIO2 的 **雷达内置 IMU** 坐标。 |
| `body → livox_frame`（LIO 机内参数） | `[-0.011, -0.02329, 0.04412]` | `R = I₃` | `lio.yaml` 的 `t_il/r_il`，计算 `p_imu = R_il · p_lidar + t_il`，`esti_il: false`。在当前配置中这条边由 LIO 内部使用。 |

`MID360s_config.json` 的 `extrinsic_parameter` 六项均为零。机身挂载 TF 由 `lidar_tf_config.json` 提供。旧的斜装雷达条目与实发 TF 的 x 平移相差 0.15273 m，yaw 相差约 180°，并有 20° roll 差异。选择挂载参数时应在实车核对雷达轴向。

**现有静态链存在几何不一致。** 取 `B=base_link`、`F=base_footprint`、`L=livox_frame`、`I=body`，用实发雷达 TF、FastLIO2 机内参数和静态 0.4 m 高度复算，`T_I_F = T_I_L · inv(T_B_L) · inv(T_F_B)`，得到平移约 `[-0.01100, -0.09184, -0.51136]` m、yaw 约 −90°。平装文件的 z 为 `+0.10` m，在这套 z 向上的定义里，相当于把地面投影原点放在雷达 IMU 上方 10 cm。**两套静态参数的 z 相差 0.61136 m。** 这个差值由配置推得，未使用机器人当时的姿态或实测离地高度。

趴卧会降低躯干实际离地高度。在平地、各坐标竖轴同向的假设下，若把 0.4 m 替换为当前机身离地高度 `h`，同一条链得到的 z 为 `-(h + 0.11136)` m。即使把 `h` 取 0，z 仍约 −0.11136 m。因此降低高度只能解释差值的一部分，平装条目的符号、方向和原点定义也需要核对。改配置前应测名义站立高度，并单独用实时位姿表达趴卧和步态起伏。

**相机机内标定已读取，安装 TF 仍需接通。** 驱动单独运行时，相机 TF 树根为 `realsense_camera_node_robot_base_frame_defined`，与 `camera_link` 或 `base_link` 无连接。机内 `depth_to_color` 消息把深度光学坐标转换到彩色光学坐标，`t=[0.01443778, 0.00015338, 0.00076786]` m。其旋转数组按列排列，见下方记录。接入导航时应明确 `camera_link` 指向哪个物理原点，再将驱动相机根接到机身。如果两个坐标的原点及轴已核对为同一个，可以统一命名或增加单位变换。相机和雷达之间的外参可由各自对机身的变换合成，再用点云和彩色图的重投影复核。 [RealSense 机内外参定义](https://realsenseai.github.io/librealsense/doxygen/structrs2__extrinsics.html)

```text
depth_to_color.rotation（列主序）
[0.99999243, -0.00151278, 0.00357858,
 0.00149540,  0.99998713, 0.00485473,
-0.00358588, -0.00484934, 0.99998182]
```

### 起伏和步态如何影响外参

雷达和相机如果固定在躯干上，机器人下蹲时它们会跟着躯干一起下降。所以 **机身到传感器的外参保持固定，传感器到地面的高度和角度随运动改变**。改步态主要改变机身的高度、横滚、俯仰和腿的摆动范围。支架重装、松动或变形会改变实际安装外参。机身内置 IMU 和雷达内置 IMU 也应按各自的原点定义。

做 2D 导航时，可由 LIO 或状态估计提供机身的连续三维位姿，再按同一个时间戳构造地面投影 `base_footprint`，保留平面位置和 yaw，利用地面基准计算机身相对它的高度、roll 和 pitch。地面基准可先采用平地假设，在坡面或台阶场景再由地面观测或接触估计提供。这样点云可先去畸变并做姿态补偿，再在地面参考系切成 `/scan`。名义高度 0.4 m 可用于平地站立的初始化。趴下、步态起伏和斜坡上的地面关系由动态位姿描述。

```text
map → odom → base_footprint → base_link → livox_frame
                                         ├→ camera_link → 相机内各光学坐标
                                         └→ body（雷达 IMU 坐标，可选）
      定位    平面里程计       机身动态位姿  固定安装关系
```

这是接入时可采用的目标 TF 树。若 FastLIO2 继续输出 `odom → body`，可由桥接组件根据固定的 IMU 到机身关系换算机身位姿，再统一发布图中的动态边。TF 中每个子坐标只保留一个父坐标和一处发布责任。代价地图的 footprint 多边形另行核对不同步态的腿足扫掠范围，现有参数是名义占地轮廓。 [ROS REP-105](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst) · [Nav2 TF 指南](https://docs.nav2.org/rolling/configuration_and_development/first_time_robot_setup_guide/transformation/setup_transforms/)

## 3. 导航速度如何交给本体

机上的 EDU 导航源码已有上位机侧管线。

```text
Nav2 → /cmd_vel_nav → velocity_smoother → /cmd_vel
     → safety_stop_node → /planner/vel_cmd（geometry_msgs/msg/Twist）
     → 本体速度接收端（待连通确认）
```

建议把 Nav2 和厂商控制接口之间做成一层速度适配，保留机身平面速度 `linear.x`（前后）、`linear.y`（横移）和 `angular.z`（转向），单位 m/s、rad/s。横移是否接收、正方向、允许速率、坐标约定和各步态的限值以本体固件接口合同及实机反馈为准。停发、超时、切步态和急停时的停车行为都需要在接入验收中覆盖。

| 通道 | 厂商或本机现有接口 | 适合的用法 |
| --- | --- | --- |
| ROS 2 DDS 导航速度 | 背包源码将速度发布到 `/planner/vel_cmd`，类型是 `geometry_msgs/msg/Twist`，发布深度为 10。本次只发现本体 DDS 参与者，未发现这个速度订阅端。 | 首选向厂商核对本体对应该话题的固件、服务、域、消息类型与 QoS。确认收到速度及安全超时后，可用于 Nav2 的连续速度流。 |
| 厂商 SDK DDS | `rt/lower/state` 是 `LowerState` 状态反馈。`rt/lower/cmd` 是关节电机控制。 | `LowerState` 可作为遥测候选。导航速度应交给本体的步态控制器，保留其平衡、落脚和安全逻辑。 |
| 厂商 SDK gRPC | `GetRobotState` 查询状态。`velocity_sequence` 接收一组 `(vx, vy, vyaw, duration)`，通过流式 RPC 执行。SDK 客户端会在构造时查询状态。本次用官方 proto 生成的 stub，单独给只读查询设置超时。 | gRPC 服务连通后，可用于状态、模式和有限时长的动作段。若考虑连续 Nav2 控制，需要另外确认对端是否支持实时覆盖、取消和断连停车，再决定是否做流式速度桥。 |

**12:46 gRPC 复测。** 本地 SDK 提交 `0740016` 与越疆公开仓库的 `main` 一致。用该版本的 proto 生成 C++ stub，在背包本地回环的测试服务上调用 `GetRobotState` 成功。相同 stub 请求实机 `192.168.5.2:50051` 时，4 秒后返回 `DEADLINE_EXCEEDED`。背包同一源地址 `192.168.5.20` 到本体 TCP 22 成功，到 50051 两次均超时。现有证据确定了有线 gRPC 端口连通问题，服务是否启动、监听地址和防火墙规则仍需从本体侧确认。官方另列了连接 `Rover-*` 热点时的地址 `192.168.1.6`，该路径本次未测。 [越疆 SDK 中文 README](https://github.com/Dobot-Team/dobot_quad_sdk/blob/main/README.zh-CN.md) · [官方 gRPC 协议定义](https://github.com/Dobot-Team/dobot_quad_sdk/blob/main/high_level/cpp/proto/grpc_service.proto)

高层 API 文档写到构造函数会启用避障。已核对 `0740016` 的 Python 和 C++ 实现，远端设置调用在构造函数里是注释，本地缓存被预设为 `true`。查询真实避障状态时以成功返回的 `GetRobotState.obstacle_avoidance_enabled` 为准。 [Python 客户端源码](https://github.com/Dobot-Team/dobot_quad_sdk/blob/07400162874e28ef70b0fbd8ed29855901f27ac1/high_level/python/dobot_quad/robot_client.py#L435) · [C++ 客户端源码](https://github.com/Dobot-Team/dobot_quad_sdk/blob/07400162874e28ef70b0fbd8ed29855901f27ac1/high_level/cpp/robot_client.h#L296)

现有 `safety_stop_node` 会缩放前进速度，并把非零且低于 0.3 m/s 的 `linear.x` 抬到 0.3 m/s。接新控制器前，应实测低速死区，检查建图、贴障和对点停车时是否会被这种抬升干扰。现有 LIO 发布 `/fastlio2/data`，其 child frame 为 `body`，接给 Nav2 前需明确机身速度参考点和 TF 归属。

DDS 适合高频发布订阅，但本次没有测出控制链路的端到端延迟，ICMP RTT 也无法替代。决定通道时优先看固件是否提供所需的速度语义。确定接口后，以命令发出到反馈更新和超时停车的时间对比 p50、p95、抖动与丢包。 [Dobot 官方 SDK](https://github.com/Dobot-Team/dobot_quad_sdk) · [Dobot 高层 gRPC API](https://github.com/Dobot-Team/dobot_quad_sdk/blob/main/docs/docs/api/high_level.zh.md) · [Rover X1 EDU 手册](https://dobotex-cdn.dobot.cc/pages/quadsdk/index.html?lang=zh)

## 4. 复核入口

1. **本体链路。** 从背包检查有线 `enP8p1s0` 到 `192.168.5.2`。本次用 CycloneDDS Domain 0 和厂商 ARM64 中间件 0.25.11 进行只读订阅，并用 ROS 2 CycloneDDS 和 Fast DDS 分别查图。进一步需在本体侧核对固件版本、`50051` 的监听地址、`/planner/vel_cmd` 的服务和 DDS 端点可见性。机上旧导航 README 提到防火墙，本次未取得规则或服务状态，超时原因尚无法归因。
2. **标定。** 确认实装雷达方向，量取机身原点到雷达和相机的三维偏置，并用水平板、墙面和有共同视野的标定目标复核旋转和跨传感器重投影。静态链闭合后，再验证站立、行走和不同高度下的地面点云、`/scan` 与代价地图。
3. **部署。** 开发期可先用现有传感器话题、LIO 和 Nav2 打通定位与规划的观测链。接入本体速度前，先从只读发现推进到速度接口和状态反馈匹配，再做有人员监护的低速闭环、取消和失联停车验收。

背包文件索引，路径均位于 `/home/robot` 下。

- `robot_controller_release/ros2_packages/livox_lidar_node/share/livox_lidar_node/config/{MID360s_config.json,lidar_tf_config.json}`
- `robot_controller_release/ros2_packages/realsense_camera_node/share/realsense_camera_node/{config/realsense_camera_node_parameters_setting.yaml,launch/start_node.launch.py}`
- `dobot_edu_2dnav/src/hex_nav2_bringup/{config/robot_frames.json,launch/robot_frames_tf.launch.py,launch/base_bringup.launch.py}`
- `dobot_edu_2dnav/src/hex_nav2_bringup/{launch/navigation_launch.py,hex_nav2_bringup/safety_stop.py,config/nav2_params.yaml}`
- `dobot_edu_2dnav/src/fastlio2/{config/lio.yaml,src/lio_node.cpp}`

读取时已核对 `robot_frames.json` 和 `lio.yaml` 的源码与安装副本一致。本地 SDK 副本为提交 `0740016`。

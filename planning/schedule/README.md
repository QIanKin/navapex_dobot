# 多楼层离线地图

从仓库根目录执行以下命令。离线脚本使用 NumPy、SciPy 和 PyYAML，第二条命令还使用 ROS 2 Humble、RViz 和 Pillow（`python3-pil`）。

```bash
/usr/bin/python3 planning/schedule/script/extract_schedule_map.py
bash planning/schedule/test/view_schedule_map.sh
```

输入默认是 `tmp/local_rviz/map.pcd`。输出位于 `planning/schedule/map`，每层包含一对 PGM 和 Nav2 map YAML。`stairs.yaml` 记录原始 PCD 的校验和、楼层参考地面高度，以及楼梯上下端点的 `floor_id, x, y, z, yaw`、栅格净空和默认直连。平面栅格和端点都使用 FAST-LIO 的 `map` 坐标系，端点的 `z` 是地面高度，`yaw` 是从该端朝向楼梯的角度，单位是弧度。

样例范围覆盖主走廊和东西楼梯间，输出 `floor_1`、`floor_2` 两张主楼层图，以及 `east_landing`、`west_landing` 两张中间平台图。东西楼梯各按两跑标注，每跑生成一条连接。东侧下跑根据 PCD 截面和 `tmp/rosbags/stairs_20261210_233833` 的定位回放标注，其余三跑依据 PCD 几何标注。上下跑之间在平台栅格内转向。

脚本在指定高度带内汇总地面和障碍回波，删除稀疏栅格和小连通块，对小缺口做闭运算。`support_boxes` 和 `support_corridors` 包括根据墙体、上方结构和回放推定的通行区域。障碍和楼梯开口优先于这些补录区域，其余缺少地面证据的区域保留未知。栅格级检查确认八个端点所属的同层空闲区域连通。对整条平地路线应用 0.28 m 净空时，西侧上跑出口到二楼主走廊还有窄段需要现场复核。

使用其他地图时，通过 `--pcd`、`--config` 和 `--output` 指定文件。参考 `script/sample_site.yaml` 配置楼层范围、高度带、楼梯开口和端点。输入支持 binary 和 ASCII PCD。楼梯端点会吸附到满足净空阈值的空闲格，否则脚本报错。楼梯连接当前为 `candidate`，上线前需核对端点和平台。直连是跨层拓扑和 RViz 参考线。执行时平地段仍在各自的楼层图内规划，跨层段应交给爬楼控制。

RViz 默认同时显示原始 XYZ、四张占据图和楼梯端点。橙线表示默认连接，箭头表示从两端进入楼梯的朝向。可在 Views 面板切换 East Stair 和 West Stair。查看其他输出时，给启动脚本传入 `--pcd` 和 `--map-dir`。更换楼层 ID 后，在 RViz 中订阅对应的 `/schedule/<floor_id>/map`。脚本使用独立的 ROS 域，可通过 `SCHEDULE_ROS_DOMAIN_ID` 修改。

用 GIMP 修改地图时，导出为 8 位灰度 PGM，保持原画布尺寸和地图 YAML 的原点。黑色为占据，白色为可通行，灰度 128 为未知。导出后重新启动预览即可载入修改。再次运行提取脚本会覆盖输出目录里的同名栅格。

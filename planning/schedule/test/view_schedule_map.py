#!/usr/bin/env python3
"""Publish the source cloud, floor grids, and stair geometry for RViz."""

import argparse
import math
from pathlib import Path
import sys

from geometry_msgs.msg import Point, TransformStamped
from nav_msgs.msg import OccupancyGrid
import numpy as np
from PIL import Image
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray
import yaml


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "script"))
from extract_schedule_map import DEFAULT_PCD, SCHEDULE, pcd_sha256
from pcd_xyz import read_xyz


def load_grid(directory, floor):
    metadata = yaml.safe_load((directory / floor["map"]).read_text())
    image_path = directory / metadata["image"]
    try:
        with Image.open(image_path, formats=["PPM"]) as image:
            if image.mode != "L":
                raise ValueError("expected an 8-bit grayscale PGM")
            width, height = image.size
            pixels = np.asarray(image)[::-1]
    except (OSError, ValueError) as error:
        raise ValueError(f"{image_path}: {error}") from error
    grid = OccupancyGrid()
    grid.info.width, grid.info.height = width, height
    grid.info.resolution = float(metadata["resolution"])
    x, y, yaw = metadata["origin"]
    grid.info.origin.position = Point(x=float(x), y=float(y), z=float(floor["ground_z"]))
    grid.info.origin.orientation.z = math.sin(yaw / 2)
    grid.info.origin.orientation.w = math.cos(yaw / 2)
    occupancy = (255 - pixels) / 255
    cells = np.full(pixels.shape, -1, dtype=np.int8)
    cells[occupancy < metadata["free_thresh"]] = 0
    cells[occupancy > metadata["occupied_thresh"]] = 100
    grid.data = cells.ravel().tolist()
    return grid


def cloud_message(xyz):
    cloud = PointCloud2()
    cloud.height, cloud.width = 1, len(xyz)
    cloud.fields = [PointField(name=axis, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                    for i, axis in enumerate(("x", "y", "z"))]
    cloud.point_step = 12
    cloud.row_step = cloud.point_step * cloud.width
    cloud.is_dense = bool(np.isfinite(xyz).all())
    cloud.data = xyz.tobytes()
    return cloud


def voxel_preview(xyz, resolution):
    valid = xyz[np.isfinite(xyz).all(axis=1)]
    cells = np.floor(valid / resolution).astype(np.int32)
    _, indices = np.unique(cells, axis=0, return_index=True)
    return valid[indices]


def stairs_markers(graph):
    markers = MarkerArray()

    def marker(stair, kind, color):
        result = Marker(id=len(markers.markers), ns=stair["id"], type=kind,
                        action=Marker.ADD)
        result.color.r, result.color.g, result.color.b, result.color.a = (*color, 1.0)
        result.pose.orientation.w = 1.0
        markers.markers.append(result)
        return result

    for stair in graph["stairs"]:
        line = marker(stair, Marker.LINE_STRIP, (1.0, 0.66, 0.12))
        line.scale.x = 0.075
        line.points = [Point(x=x, y=y, z=z + 0.15) for x, y, z in stair["preview_line"]]
        for end, color in (("lower", (0.16, 0.96, 0.45)), ("upper", (0.26, 0.74, 1.0))):
            pose = stair[end]
            x, y, z = (pose[axis] for axis in ("x", "y", "z"))
            center = marker(stair, Marker.SPHERE, color)
            center.pose.position = Point(x=x, y=y, z=z + 0.15)
            center.scale.x = center.scale.y = center.scale.z = 0.28
            arrow = marker(stair, Marker.ARROW, color)
            arrow.pose.position = Point(x=x, y=y, z=z + 0.20)
            arrow.pose.orientation.z = math.sin(pose["yaw"] / 2)
            arrow.pose.orientation.w = math.cos(pose["yaw"] / 2)
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.62, 0.12, 0.12
            label = marker(stair, Marker.TEXT_VIEW_FACING, color)
            label.pose.position = Point(x=x, y=y, z=z + 0.58)
            label.scale.z = 0.28
            label.text = f"{stair['id']} / {pose['floor_id']}"
    return markers


class ScheduleMapViewer(Node):
    def __init__(self, frame_id, xyz, floors, markers):
        super().__init__("schedule_map_viewer")
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publishers_by_topic = []
        stamp = self.get_clock().now().to_msg()
        # Register the fixed frame with RViz even when localization is offline.
        self.static_tf = StaticTransformBroadcaster(self)
        origin = TransformStamped(child_frame_id="schedule_preview_origin")
        origin.header.frame_id, origin.header.stamp = frame_id, stamp
        origin.transform.rotation.w = 1.0
        self.static_tf.sendTransform(origin)

        def publish(topic, msg):
            publisher = self.create_publisher(type(msg), f"/schedule/{topic}", qos)
            self.publishers_by_topic.append(publisher)
            publisher.publish(msg)

        cloud = cloud_message(xyz)
        cloud.header.frame_id, cloud.header.stamp = frame_id, stamp
        publish("raw_cloud", cloud)
        for floor_id, grid in floors:
            grid.header.frame_id, grid.header.stamp = frame_id, stamp
            grid.info.map_load_time = stamp
            publish(f"{floor_id}/map", grid)
        for marker in markers.markers:
            marker.header.frame_id, marker.header.stamp = frame_id, stamp
        publish("stairs", markers)
        self.get_logger().info(f"Published {len(xyz)} source points, {len(floors)} grids, "
                               f"and {len(markers.markers)} stair markers in {frame_id}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pcd", type=Path, default=DEFAULT_PCD)
    parser.add_argument("--map-dir", type=Path, default=SCHEDULE / "map")
    parser.add_argument("--preview-voxel", type=float, default=0.0, metavar="METERS",
                        help="Publish one source point per voxel for RViz; zero uses all points")
    parser.add_argument("--check-maps", action="store_true",
                        help="Validate the map images and exit before starting ROS")
    args = parser.parse_args()
    if not math.isfinite(args.preview_voxel) or args.preview_voxel < 0:
        parser.error("--preview-voxel must be finite and nonnegative")
    try:
        graph = yaml.safe_load((args.map_dir / "stairs.yaml").read_text())
        floors = [(floor["id"], load_grid(args.map_dir, floor)) for floor in graph["floors"]]
        if args.check_maps:
            return
        if pcd_sha256(args.pcd) != graph["pcd"]["sha256"]:
            raise ValueError("PCD differs from the one used to generate these maps")
        xyz = read_xyz(args.pcd)
        if args.preview_voxel:
            xyz = voxel_preview(xyz, args.preview_voxel)
        markers = stairs_markers(graph)
    except (KeyError, OSError, TypeError, ValueError, yaml.YAMLError) as error:
        parser.exit(1, f"{parser.prog}: {error}\n")

    rclpy.init()
    node = ScheduleMapViewer(graph["frame_id"], xyz, floors, markers)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

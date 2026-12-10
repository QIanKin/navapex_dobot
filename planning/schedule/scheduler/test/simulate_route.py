#!/usr/bin/env python3
"""Exercise the scheduler by teleporting to each successfully planned goal."""

import argparse
from copy import deepcopy
import math
from pathlib import Path

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import UInt8
from visualization_msgs.msg import Marker, MarkerArray
import yaml

from schedule_scheduler.msg import RoutePlan


class RouteSimulation(Node):
    def __init__(self, graph, goals):
        super().__init__("schedule_route_simulation")
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pose_pub = self.create_publisher(PoseStamped, "/schedule/test/pose", retained)
        self.goal_pub = self.create_publisher(PoseStamped, "/schedule/test/goal", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/schedule/test/markers", retained)
        self.presets_pub = self.create_publisher(MarkerArray, "/schedule/test/presets", retained)
        self.create_subscription(PoseStamped, "/schedule/test/click_goal", self.on_goal, 10)
        self.create_subscription(RoutePlan, "/schedule/plan", self.on_plan, retained)
        self.create_subscription(UInt8, "/schedule/test/goal_id", self.on_goal_id, 10)

        heights = {floor["id"]: floor["ground_z"] for floor in graph["floors"]}
        self.presets = {}
        for number, data in goals.items():
            pose = PoseStamped()
            pose.header.frame_id = graph["frame_id"]
            pose.pose.position.x = float(data["x"])
            pose.pose.position.y = float(data["y"])
            pose.pose.position.z = float(heights[data["floor"]])
            pose.pose.orientation.z = math.sin(data["yaw"] / 2)
            pose.pose.orientation.w = math.cos(data["yaw"] / 2)
            self.presets[number] = (data["name"], pose)
        self.pose = deepcopy(self.presets[10][1])
        self.goal = None
        self.plan = None
        self.goal_label = ""
        self.pending = False
        self.feedback = "Ready"
        self.forward_goal = False
        self.create_timer(0.1, self.tick)
        self.publish_pose()
        self.publish_markers()
        self.publish_presets()
        catalog = " | ".join(f"{number} {name}" for number, (name, _) in self.presets.items())
        self.get_logger().info(f"Publish UInt8 to /schedule/test/goal_id. {catalog}")

    def publish_pose(self):
        self.pose.header.stamp = self.get_clock().now().to_msg()
        self.pose_pub.publish(self.pose)

    def tick(self):
        self.publish_pose()
        if self.forward_goal and self.goal_pub.get_subscription_count():
            self.goal_pub.publish(self.goal)
            self.forward_goal = False

    def on_goal_id(self, message):
        preset = self.presets.get(message.data)
        if preset is None:
            self.get_logger().warning(f"Unknown goal {message.data}. Use a configured ID (1–11).")
            return
        _, template = preset
        pose = deepcopy(template)
        pose.header.stamp = self.get_clock().now().to_msg()
        self.on_goal(pose, f"#{message.data}")

    def on_goal(self, pose, label=""):
        if self.pending:
            self.get_logger().warning("Planning is in progress. Send the next goal after it finishes.")
            return
        if pose.header.frame_id != self.pose.header.frame_id:
            self.get_logger().warning(f"Select a goal in frame {self.pose.header.frame_id}")
            return
        self.goal = pose
        self.goal_label = label
        self.plan = None
        self.pending = True
        self.forward_goal = True
        self.feedback = "Planning"
        self.publish_markers()

    def on_plan(self, plan):
        if not self.pending:
            return
        if plan.status == RoutePlan.WAITING_FOR_POSE:
            return
        if plan.status != RoutePlan.READY:
            self.pending = False
            self.feedback = plan.detail
            self.publish_markers()
            return
        destination = plan.segments[-1].path.poses[-1]
        position = destination.pose.position
        if (position.x, position.y) != (self.goal.pose.position.x, self.goal.pose.position.y):
            return
        self.pending = False
        self.plan = plan
        self.pose = deepcopy(self.goal)
        self.feedback = "Route ready"
        self.publish_pose()
        self.publish_markers()
        self.get_logger().info(f"{self.feedback}, plan {plan.plan_id}, {len(plan.segments)} segments")

    def publish_markers(self):
        markers = MarkerArray()
        clear = Marker(action=Marker.DELETEALL)
        clear.header.frame_id = self.pose.header.frame_id
        markers.markers.append(clear)

        def append(pose, kind, color, z_offset):
            marker = Marker()
            marker.header.frame_id = self.pose.header.frame_id
            marker.id = len(markers.markers)
            marker.type = kind
            marker.pose = deepcopy(pose.pose)
            marker.pose.position.z += z_offset
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = (*color, 1.0)
            markers.markers.append(marker)
            return marker

        robot = append(self.pose, Marker.CYLINDER, (0.10, 0.78, 1.0), .13)
        robot.scale.x = robot.scale.y = .60
        robot.scale.z = .20
        heading = append(self.pose, Marker.ARROW, (0.10, 0.78, 1.0), .24)
        heading.scale.x, heading.scale.y, heading.scale.z = .65, .11, .11
        if self.goal:
            color = (1.0, .83, .23) if self.plan or self.feedback == "Planning" else (1.0, .29, .29)
            target = append(self.goal, Marker.ARROW, color, .46)
            target.scale.x, target.scale.y, target.scale.z = 1.05, .14, .14
            label = append(self.goal, Marker.TEXT_VIEW_FACING, color, .80)
            label.scale.z = .29
            label.text = f"{self.goal_label} {self.feedback}".strip()
        if self.plan:
            for segment in self.plan.segments:
                if not segment.path.poses:
                    continue
                for pose in (segment.path.poses[0], segment.path.poses[-1]):
                    arrow = append(pose, Marker.ARROW, (.98, .47, .16), .30)
                    arrow.scale.x, arrow.scale.y, arrow.scale.z = .65, .12, .12
        self.marker_pub.publish(markers)

    def publish_presets(self):
        markers = MarkerArray()
        for number, (_, pose) in self.presets.items():
            label = Marker(header=pose.header, id=number, type=Marker.TEXT_VIEW_FACING)
            label.pose = deepcopy(pose.pose)
            label.pose.position.z += 0.65
            label.scale.z = 0.55
            label.color.r, label.color.g, label.color.b, label.color.a = (0.68, 0.89, 0.96, 1.0)
            label.text = str(number)
            markers.markers.append(label)
        self.presets_pub.publish(markers)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map-dir", type=Path, required=True)
    args = parser.parse_args()
    graph = yaml.safe_load((args.map_dir / "stairs.yaml").read_text(encoding="utf-8"))
    goals = yaml.safe_load(Path(__file__).with_name("goals.yaml").read_text(encoding="utf-8"))

    rclpy.init()
    node = RouteSimulation(graph, goals)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

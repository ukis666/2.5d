#!/usr/bin/env python3

"""Evaluation-only ground-truth publisher for controlled simulation worlds.

This node publishes controlled-world object descriptors on
/sim/ground_truth/objects. Optional robot pose ground truth can be republished
from TF only when explicitly enabled for an evaluation run. These topics are
for metrics only and must not feed mapping, fusion, memory, or rendering nodes.
"""

import json
import math
from collections.abc import Sequence
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Point
from monolidar_25d_msgs.msg import SemanticObject, SemanticObjectArray
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
import tf2_ros


Vector3 = Tuple[float, float, float]
Pose6 = Tuple[float, float, float, float, float, float]
Matrix3 = Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]


def as_bool(value: Any, default: bool = False) -> bool:
    if value is None:
        return default
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        return value.strip().lower() in ("1", "true", "yes", "on")
    return bool(value)


def as_float_sequence(value: Any, expected_len: int, field_name: str) -> Tuple[float, ...]:
    if not isinstance(value, Sequence) or isinstance(value, (str, bytes)):
        raise ValueError(f"{field_name} must be a sequence of {expected_len} numbers")
    if len(value) != expected_len:
        raise ValueError(f"{field_name} must contain {expected_len} values")
    return tuple(float(v) for v in value)


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> Matrix3:
    cr = math.cos(roll)
    sr = math.sin(roll)
    cp = math.cos(pitch)
    sp = math.sin(pitch)
    cy = math.cos(yaw)
    sy = math.sin(yaw)

    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def mat_vec_mul(matrix: Matrix3, vector: Vector3) -> Vector3:
    return (
        matrix[0][0] * vector[0] + matrix[0][1] * vector[1] + matrix[0][2] * vector[2],
        matrix[1][0] * vector[0] + matrix[1][1] * vector[1] + matrix[1][2] * vector[2],
        matrix[2][0] * vector[0] + matrix[2][1] * vector[1] + matrix[2][2] * vector[2],
    )


def object_corners(pose: Pose6, size_xyz: Vector3) -> Iterable[Vector3]:
    sx, sy, sz = size_xyz
    x, y, z, roll, pitch, yaw = pose
    rotation = rpy_to_matrix(roll, pitch, yaw)
    for dx in (-0.5 * sx, 0.5 * sx):
        for dy in (-0.5 * sy, 0.5 * sy):
            for dz in (-0.5 * sz, 0.5 * sz):
                rx, ry, rz = mat_vec_mul(rotation, (dx, dy, dz))
                yield (x + rx, y + ry, z + rz)


def point_from_xyz(xyz: Sequence[float]) -> Point:
    point = Point()
    point.x = float(xyz[0])
    point.y = float(xyz[1])
    point.z = float(xyz[2])
    return point


def pose_from_item(item: Dict[str, Any]) -> Pose6:
    if "pose_in_map" in item:
        raw_pose = item["pose_in_map"]
        if not isinstance(raw_pose, Sequence) or isinstance(raw_pose, (str, bytes)):
            raise ValueError("pose_in_map must be a sequence")
        if len(raw_pose) == 3:
            x, y, z = (float(v) for v in raw_pose)
            return (x, y, z, 0.0, 0.0, 0.0)
        pose = as_float_sequence(raw_pose, 6, "pose_in_map")
        return (pose[0], pose[1], pose[2], pose[3], pose[4], pose[5])

    if "position_map" in item:
        raw_position = item["position_map"]
        if isinstance(raw_position, dict):
            x = float(raw_position.get("x", 0.0))
            y = float(raw_position.get("y", 0.0))
            z = float(raw_position.get("z", 0.0))
        else:
            x, y, z = as_float_sequence(raw_position, 3, "position_map")
        return (x, y, z, 0.0, 0.0, 0.0)

    raise ValueError("object requires pose_in_map or position_map")


def size_from_item(item: Dict[str, Any]) -> Optional[Vector3]:
    if "size_xyz" not in item:
        return None
    size_xyz = as_float_sequence(item["size_xyz"], 3, "size_xyz")
    if any(v <= 0.0 for v in size_xyz):
        raise ValueError("size_xyz values must be positive")
    return (size_xyz[0], size_xyz[1], size_xyz[2])


def height_bounds(item: Dict[str, Any], pose: Pose6, size_xyz: Optional[Vector3]) -> Tuple[float, float]:
    if "z_min" in item and "z_max" in item:
        z_min = float(item["z_min"])
        z_max = float(item["z_max"])
    elif "height_min" in item and "height_max" in item:
        z_min = float(item["height_min"])
        z_max = float(item["height_max"])
    elif size_xyz is not None:
        corners = list(object_corners(pose, size_xyz))
        z_min = min(corner[2] for corner in corners)
        z_max = max(corner[2] for corner in corners)
    else:
        height = float(item.get("height_gt", item.get("height_m", item.get("height", 0.0))))
        if height <= 0.0:
            raise ValueError("object requires positive size_xyz or height_gt")
        z_min = float(item.get("z_min", pose[2] - 0.5 * height))
        z_max = float(item.get("z_max", pose[2] + 0.5 * height))

    if not math.isfinite(z_min) or not math.isfinite(z_max) or z_max < z_min:
        raise ValueError("invalid height bounds")
    return z_min, z_max


class SimGroundTruthPublisherNode(Node):
    def __init__(self) -> None:
        super().__init__("sim_ground_truth_publisher_node")

        self.declare_parameter("object_config_path", "")
        self.declare_parameter("objects_topic", "/sim/ground_truth/objects")
        self.declare_parameter("robot_topic", "/sim/ground_truth/robot")
        self.declare_parameter("map_frame_id", "map")
        self.declare_parameter("robot_gt_child_frame_id", "base_footprint")
        self.declare_parameter("publish_robot_pose_from_tf", False)
        self.declare_parameter("publish_period_s", 1.0)
        self.declare_parameter("tf_timeout_s", 0.05)
        self.declare_parameter("object_confidence", 1.0)

        self.object_config_path = str(self.get_parameter("object_config_path").value)
        self.objects_topic = str(self.get_parameter("objects_topic").value)
        self.robot_topic = str(self.get_parameter("robot_topic").value)
        self.map_frame_id = str(self.get_parameter("map_frame_id").value)
        self.robot_child_frame_id = str(self.get_parameter("robot_gt_child_frame_id").value)
        self.publish_robot_pose_from_tf = as_bool(
            self.get_parameter("publish_robot_pose_from_tf").value,
            False,
        )
        self.publish_period_s = max(0.05, float(self.get_parameter("publish_period_s").value))
        self.tf_timeout_s = max(0.0, float(self.get_parameter("tf_timeout_s").value))
        self.object_confidence = float(self.get_parameter("object_confidence").value)

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.objects_pub = self.create_publisher(SemanticObjectArray, self.objects_topic, qos)
        self.robot_pub = self.create_publisher(Odometry, self.robot_topic, qos)

        self.tf_buffer: Optional[tf2_ros.Buffer] = None
        self.tf_listener: Optional[tf2_ros.TransformListener] = None
        if self.publish_robot_pose_from_tf:
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.objects = self.load_objects(self.object_config_path)
        self._tf_warned = False

        self.get_logger().warning(
            "sim_ground_truth_publisher_node is evaluation-only. The topics "
            f"{self.objects_topic} and {self.robot_topic} are forbidden inputs for "
            "SLAM, fusion, memory, and rendering nodes."
        )
        if self.publish_robot_pose_from_tf:
            self.get_logger().warning(
                "Robot ground truth is being derived from TF for this evaluation run. "
                "Use it only when the TF source is Gazebo/control truth, not an "
                "estimated SLAM transform."
            )
        else:
            self.get_logger().info(
                "Robot ground-truth publishing is disabled; object GT will still be "
                "published and pose metrics will remain NaN until robot GT exists."
            )

        self.timer = self.create_timer(self.publish_period_s, self.on_timer)

    def load_objects(self, config_path: str) -> List[SemanticObject]:
        if not config_path:
            self.get_logger().warning("No object_config_path supplied; publishing empty object GT.")
            return []

        path = Path(config_path)
        if not path.exists():
            self.get_logger().error(f"Ground-truth object config does not exist: {config_path}")
            return []

        try:
            with path.open("r", encoding="utf-8") as stream:
                data = json.load(stream)
        except (OSError, json.JSONDecodeError) as exc:
            self.get_logger().error(f"Failed to load ground-truth object config '{config_path}': {exc}")
            return []

        frame_id = str(data.get("frame_id", self.map_frame_id))
        if frame_id != self.map_frame_id:
            self.get_logger().warning(
                f"Ground-truth config frame_id '{frame_id}' differs from map_frame_id "
                f"'{self.map_frame_id}'; interpreting positions in {self.map_frame_id}."
            )

        objects: List[SemanticObject] = []
        for index, item in enumerate(data.get("objects", [])):
            if not isinstance(item, dict):
                self.get_logger().warning(f"Skipping invalid ground-truth object {index}: not a mapping")
                continue

            try:
                obj = self.object_from_item(index, item)
            except (KeyError, TypeError, ValueError) as exc:
                self.get_logger().warning(f"Skipping invalid ground-truth object {index}: {exc}")
                continue
            objects.append(obj)

        self.get_logger().info(
            f"Loaded {len(objects)} evaluation ground-truth objects from '{config_path}'"
        )
        return objects

    def object_from_item(self, index: int, item: Dict[str, Any]) -> SemanticObject:
        class_name = str(item["class_name"]).strip()
        if not class_name:
            raise ValueError("class_name must not be empty")

        pose = pose_from_item(item)
        size_xyz = size_from_item(item)
        z_min, z_max = height_bounds(item, pose, size_xyz)
        dynamic = as_bool(item.get("dynamic", False), False)
        persistent = as_bool(item.get("persistent", item.get("static", not dynamic)), not dynamic)

        obj = SemanticObject()
        obj.id = int(item.get("id", index))
        obj.class_id = str(item.get("class_id", class_name))
        obj.class_label = str(item.get("class_label", class_name))
        obj.class_name = class_name
        obj.confidence = self.object_confidence
        obj.position = point_from_xyz(pose[:3])
        obj.position_map = point_from_xyz(pose[:3])
        obj.height_min = float(z_min)
        obj.height_max = float(z_max)
        obj.z_min = float(z_min)
        obj.z_max = float(z_max)
        obj.weight = 1.0
        obj.covariance_xy = [0.0, 0.0, 0.0, 0.0]
        obj.persistent = persistent
        obj.dynamic = dynamic
        obj.observation_count = 1
        return obj

    def on_timer(self) -> None:
        stamp = self.get_clock().now().to_msg()

        objects_msg = SemanticObjectArray()
        objects_msg.header.stamp = stamp
        objects_msg.header.frame_id = self.map_frame_id
        for template in self.objects:
            obj = SemanticObject()
            obj.header.stamp = stamp
            obj.header.frame_id = self.map_frame_id
            obj.id = template.id
            obj.class_id = template.class_id
            obj.class_label = template.class_label
            obj.class_name = template.class_name
            obj.confidence = template.confidence
            obj.position = template.position
            obj.position_map = template.position_map
            obj.height_min = template.height_min
            obj.height_max = template.height_max
            obj.z_min = template.z_min
            obj.z_max = template.z_max
            obj.weight = template.weight
            obj.covariance_xy = template.covariance_xy
            obj.persistent = template.persistent
            obj.dynamic = template.dynamic
            obj.observation_count = template.observation_count
            obj.last_seen = stamp
            obj.t_last = stamp
            objects_msg.objects.append(obj)
        self.objects_pub.publish(objects_msg)

        if self.publish_robot_pose_from_tf:
            self.publish_robot_from_tf(stamp)

    def publish_robot_from_tf(self, stamp) -> None:
        if self.tf_buffer is None:
            return
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame_id,
                self.robot_child_frame_id,
                Time(),
                timeout=Duration(seconds=self.tf_timeout_s),
            )
        except Exception as exc:
            if not self._tf_warned:
                self.get_logger().warning(
                    f"Waiting for TF {self.map_frame_id} <- {self.robot_child_frame_id} "
                    f"before publishing optional robot GT: {exc}"
                )
                self._tf_warned = True
            return
        self._tf_warned = False

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.map_frame_id
        odom.child_frame_id = self.robot_child_frame_id
        odom.pose.pose.position.x = transform.transform.translation.x
        odom.pose.pose.position.y = transform.transform.translation.y
        odom.pose.pose.position.z = transform.transform.translation.z
        odom.pose.pose.orientation = transform.transform.rotation
        self.robot_pub.publish(odom)


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = SimGroundTruthPublisherNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

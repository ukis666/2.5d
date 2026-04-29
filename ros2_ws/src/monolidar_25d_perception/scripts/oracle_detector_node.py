#!/usr/bin/env python3

"""Simulation-only oracle detector for controlled geometry validation.

This node reads controlled-world object boxes, projects them into the active
camera optical frame through TF and CameraInfo, and publishes Detection2DArray.
It deliberately publishes only /detections plus optional debug markers; it does
not create semantic observations or semantic objects.
"""

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, List, Optional, Sequence, Tuple

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

from geometry_msgs.msg import Point
from monolidar_25d_msgs.msg import Detection2D, Detection2DArray
from sensor_msgs.msg import CameraInfo
from visualization_msgs.msg import Marker, MarkerArray

import tf2_ros

from class_normalization import ClassNormalizer


Vector3 = Tuple[float, float, float]
Matrix3 = Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]


@dataclass(frozen=True)
class OracleObject:
    class_name: str
    size_xyz: Vector3
    pose_in_map: Tuple[float, float, float, float, float, float]
    dynamic: bool = False


def clamp(value: int, low: int, high: int) -> int:
    return max(low, min(high, value))


def stamp_is_zero(stamp) -> bool:
    return stamp.sec == 0 and stamp.nanosec == 0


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


def rpy_to_quaternion(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)

    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def quaternion_to_matrix(x: float, y: float, z: float, w: float) -> Matrix3:
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1.0e-12:
        return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))

    x /= norm
    y /= norm
    z /= norm
    w /= norm

    xx = x * x
    yy = y * y
    zz = z * z
    xy = x * y
    xz = x * z
    yz = y * z
    wx = w * x
    wy = w * y
    wz = w * z

    return (
        (1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)),
        (2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)),
        (2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)),
    )


def mat_vec_mul(matrix: Matrix3, vector: Vector3) -> Vector3:
    return (
        matrix[0][0] * vector[0] + matrix[0][1] * vector[1] + matrix[0][2] * vector[2],
        matrix[1][0] * vector[0] + matrix[1][1] * vector[1] + matrix[1][2] * vector[2],
        matrix[2][0] * vector[0] + matrix[2][1] * vector[1] + matrix[2][2] * vector[2],
    )


def add_vec(a: Vector3, b: Vector3) -> Vector3:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def object_corners_in_map(obj: OracleObject) -> Iterable[Vector3]:
    sx, sy, sz = obj.size_xyz
    x, y, z, roll, pitch, yaw = obj.pose_in_map
    rotation = rpy_to_matrix(roll, pitch, yaw)
    center = (x, y, z)

    for dx in (-0.5 * sx, 0.5 * sx):
        for dy in (-0.5 * sy, 0.5 * sy):
            for dz in (-0.5 * sz, 0.5 * sz):
                yield add_vec(center, mat_vec_mul(rotation, (dx, dy, dz)))


class OracleDetectorNode(Node):
    def __init__(self):
        super().__init__("oracle_detector_node")

        self.declare_parameter("detections_topic", "/detections")
        self.declare_parameter("camera_info_topic", "/camera/camera_info")
        self.declare_parameter("debug_marker_topic", "/debug/oracle_detection_markers")
        self.declare_parameter("object_config_path", "")
        self.declare_parameter("map_frame_id", "map")
        self.declare_parameter("camera_optical_frame_id", "camera_optical_frame")
        self.declare_parameter("score", 0.99)
        self.declare_parameter("z_epsilon_m", 0.05)
        self.declare_parameter("min_bbox_area_px", 4)
        self.declare_parameter("tf_timeout_s", 0.05)
        self.declare_parameter("publish_debug_markers", True)
        self.declare_parameter("debug_marker_lifetime_s", 0.20)
        self.declare_parameter("fallback_image_width", 640)
        self.declare_parameter("fallback_image_height", 480)
        self.declare_parameter("fallback_fx_px", 554.256)
        self.declare_parameter("fallback_fy_px", 554.256)
        self.declare_parameter("fallback_cx_px", 319.5)
        self.declare_parameter("fallback_cy_px", 239.5)
        self.declare_parameter("class_taxonomy_path", "")

        self.detections_topic = self.get_parameter("detections_topic").value
        self.camera_info_topic = self.get_parameter("camera_info_topic").value
        self.debug_marker_topic = self.get_parameter("debug_marker_topic").value
        self.map_frame_id = self.get_parameter("map_frame_id").value
        self.camera_frame_id = self.get_parameter("camera_optical_frame_id").value
        self.score = float(self.get_parameter("score").value)
        self.z_epsilon = float(self.get_parameter("z_epsilon_m").value)
        self.min_bbox_area_px = int(self.get_parameter("min_bbox_area_px").value)
        self.tf_timeout = float(self.get_parameter("tf_timeout_s").value)
        self.publish_debug_markers = bool(self.get_parameter("publish_debug_markers").value)
        self.debug_marker_lifetime_s = float(self.get_parameter("debug_marker_lifetime_s").value)
        self.class_taxonomy_path = self.get_parameter("class_taxonomy_path").value
        self.class_normalizer = ClassNormalizer.from_yaml(
            self.class_taxonomy_path, self.get_logger()
        )

        config_path = self.get_parameter("object_config_path").value
        self.objects = self.load_objects(config_path)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.detections_pub = self.create_publisher(Detection2DArray, self.detections_topic, 10)
        self.markers_pub = self.create_publisher(MarkerArray, self.debug_marker_topic, 10)
        self.camera_info_sub = self.create_subscription(
            CameraInfo, self.camera_info_topic, self.on_camera_info, qos_profile_sensor_data
        )

        self._frame_warned = False
        self._empty_visible_warned = False
        self._tf_wait_warned = False

        self.get_logger().warning(
            "oracle_detector_node is simulation/debug only. It projects controlled-world "
            "object geometry to /detections and must not be used for final detector claims."
        )
        config_label = config_path if config_path else "<none>"
        self.get_logger().info(
            f"Oracle detector loaded {len(self.objects)} configured objects from '{config_label}'"
        )

    def load_objects(self, config_path: str) -> List[OracleObject]:
        if not config_path:
            self.get_logger().warning("No oracle object_config_path supplied; publishing empty detections.")
            return []

        path = Path(config_path)
        if not path.exists():
            self.get_logger().error(f"Oracle object config does not exist: {config_path}")
            return []

        try:
            with path.open("r", encoding="utf-8") as stream:
                data = json.load(stream)
        except (OSError, json.JSONDecodeError) as exc:
            self.get_logger().error(
                f"Failed to load oracle object config '{config_path}': {exc}"
            )
            return []

        frame_id = data.get("frame_id", self.map_frame_id)
        if frame_id != self.map_frame_id:
            self.get_logger().warning(
                f"Oracle config frame_id '{frame_id}' differs from map_frame_id "
                f"'{self.map_frame_id}'; interpreting poses as {self.map_frame_id}"
            )

        objects: List[OracleObject] = []
        for index, item in enumerate(data.get("objects", [])):
            try:
                class_name = self.class_normalizer.normalize(str(item["class_name"]))
                size_xyz = tuple(float(v) for v in item["size_xyz"])
                pose_in_map = tuple(float(v) for v in item["pose_in_map"])
                dynamic = bool(item.get("dynamic", False))
                if len(size_xyz) != 3 or len(pose_in_map) != 6:
                    raise ValueError("size_xyz must have 3 values and pose_in_map must have 6 values")
                if any(v <= 0.0 for v in size_xyz):
                    raise ValueError("size_xyz values must be positive")
                objects.append(
                    OracleObject(
                        class_name=class_name,
                        size_xyz=(size_xyz[0], size_xyz[1], size_xyz[2]),
                        pose_in_map=(
                            pose_in_map[0],
                            pose_in_map[1],
                            pose_in_map[2],
                            pose_in_map[3],
                            pose_in_map[4],
                            pose_in_map[5],
                        ),
                        dynamic=dynamic,
                    )
                )
            except (KeyError, TypeError, ValueError) as exc:
                self.get_logger().warning(f"Skipping invalid oracle object {index}: {exc}")

        return objects

    def on_camera_info(self, camera_info: CameraInfo) -> None:
        if camera_info.header.frame_id and camera_info.header.frame_id != self.camera_frame_id and not self._frame_warned:
            self.get_logger().warning(
                f"CameraInfo frame_id is '{camera_info.header.frame_id}' but oracle "
                f"projects into '{self.camera_frame_id}'"
            )
            self._frame_warned = True

        try:
            transform = self.tf_buffer.lookup_transform(
                self.camera_frame_id,
                self.map_frame_id,
                Time(),
                timeout=Duration(seconds=self.tf_timeout),
            )
        except Exception as exc:
            if not self._tf_wait_warned:
                self.get_logger().warning(
                    f"Waiting for TF {self.camera_frame_id} <- {self.map_frame_id} before "
                    f"publishing oracle detections: {exc}"
                )
                self._tf_wait_warned = True
            return
        self._tf_wait_warned = False

        stamp = camera_info.header.stamp
        if stamp_is_zero(stamp):
            stamp = self.get_clock().now().to_msg()

        detections_msg = Detection2DArray()
        detections_msg.header.stamp = stamp
        detections_msg.header.frame_id = self.camera_frame_id

        visible_objects: List[OracleObject] = []
        for obj in self.objects:
            bbox = self.project_object_bbox(obj, transform, camera_info)
            if bbox is None:
                continue

            x, y, width, height = bbox
            detection = Detection2D()
            detection.header = detections_msg.header
            detection.class_id = obj.class_name
            detection.class_label = obj.class_name
            detection.confidence = self.score
            detection.bbox_x = x
            detection.bbox_y = y
            detection.bbox_width = width
            detection.bbox_height = height
            detection.has_mask = False
            detections_msg.detections.append(detection)
            visible_objects.append(obj)

        self.detections_pub.publish(detections_msg)
        if self.publish_debug_markers:
            self.publish_markers(stamp, visible_objects)

        if not visible_objects and not self._empty_visible_warned:
            self.get_logger().info(
                "Oracle detector is running but no configured objects are currently inside the camera FOV."
            )
            self._empty_visible_warned = True
        elif visible_objects:
            self._empty_visible_warned = False

    def camera_intrinsics(self, camera_info: CameraInfo) -> Tuple[int, int, float, float, float, float]:
        width = int(camera_info.width) if camera_info.width > 0 else int(self.get_parameter("fallback_image_width").value)
        height = int(camera_info.height) if camera_info.height > 0 else int(self.get_parameter("fallback_image_height").value)
        fx = float(camera_info.k[0]) if camera_info.k[0] > 0.0 else float(self.get_parameter("fallback_fx_px").value)
        fy = float(camera_info.k[4]) if camera_info.k[4] > 0.0 else float(self.get_parameter("fallback_fy_px").value)
        cx = float(camera_info.k[2]) if camera_info.k[2] > 0.0 else float(self.get_parameter("fallback_cx_px").value)
        cy = float(camera_info.k[5]) if camera_info.k[5] > 0.0 else float(self.get_parameter("fallback_cy_px").value)
        return width, height, fx, fy, cx, cy

    def project_object_bbox(
        self, obj: OracleObject, transform, camera_info: CameraInfo
    ) -> Optional[Tuple[int, int, int, int]]:
        width, height, fx, fy, cx, cy = self.camera_intrinsics(camera_info)
        if width <= 1 or height <= 1 or fx <= 0.0 or fy <= 0.0:
            return None

        center_camera = self.transform_map_to_camera(obj.pose_in_map[:3], transform)
        if center_camera[2] <= self.z_epsilon:
            return None

        projected: List[Tuple[float, float]] = []
        for corner_map in object_corners_in_map(obj):
            x_c, y_c, z_c = self.transform_map_to_camera(corner_map, transform)
            if z_c <= self.z_epsilon:
                continue
            u = fx * x_c / z_c + cx
            v = fy * y_c / z_c + cy
            projected.append((u, v))

        if not projected:
            return None

        u_min = min(u for u, _ in projected)
        u_max = max(u for u, _ in projected)
        v_min = min(v for _, v in projected)
        v_max = max(v for _, v in projected)

        if u_max < 0.0 or u_min > float(width - 1) or v_max < 0.0 or v_min > float(height - 1):
            return None

        u1 = clamp(int(math.floor(u_min)), 0, width - 1)
        u2 = clamp(int(math.ceil(u_max)), 0, width - 1)
        v1 = clamp(int(math.floor(v_min)), 0, height - 1)
        v2 = clamp(int(math.ceil(v_max)), 0, height - 1)

        bbox_width = u2 - u1 + 1
        bbox_height = v2 - v1 + 1
        if bbox_width <= 1 or bbox_height <= 1:
            return None
        if bbox_width * bbox_height < self.min_bbox_area_px:
            return None

        return u1, v1, bbox_width, bbox_height

    def transform_map_to_camera(self, point_map: Sequence[float], transform) -> Vector3:
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        matrix = quaternion_to_matrix(rotation.x, rotation.y, rotation.z, rotation.w)
        rotated = mat_vec_mul(matrix, (float(point_map[0]), float(point_map[1]), float(point_map[2])))
        return (
            rotated[0] + translation.x,
            rotated[1] + translation.y,
            rotated[2] + translation.z,
        )

    def publish_markers(self, stamp, visible_objects: Sequence[OracleObject]) -> None:
        marker_array = MarkerArray()
        clear_marker = Marker()
        clear_marker.header.stamp = stamp
        clear_marker.header.frame_id = self.map_frame_id
        clear_marker.action = Marker.DELETEALL
        marker_array.markers.append(clear_marker)

        lifetime = Duration(seconds=max(0.0, self.debug_marker_lifetime_s)).to_msg()
        for marker_id, obj in enumerate(visible_objects):
            marker = Marker()
            marker.header.stamp = stamp
            marker.header.frame_id = self.map_frame_id
            marker.ns = "oracle_detection_boxes"
            marker.id = marker_id
            marker.type = Marker.CUBE
            marker.action = Marker.ADD
            marker.pose.position.x = obj.pose_in_map[0]
            marker.pose.position.y = obj.pose_in_map[1]
            marker.pose.position.z = obj.pose_in_map[2]
            qx, qy, qz, qw = rpy_to_quaternion(
                obj.pose_in_map[3], obj.pose_in_map[4], obj.pose_in_map[5]
            )
            marker.pose.orientation.x = qx
            marker.pose.orientation.y = qy
            marker.pose.orientation.z = qz
            marker.pose.orientation.w = qw
            marker.scale.x = obj.size_xyz[0]
            marker.scale.y = obj.size_xyz[1]
            marker.scale.z = obj.size_xyz[2]
            color = self.class_color(obj.class_name)
            marker.color.r = color[0]
            marker.color.g = color[1]
            marker.color.b = color[2]
            marker.color.a = 0.35
            marker.lifetime = lifetime
            marker_array.markers.append(marker)

            label = Marker()
            label.header = marker.header
            label.ns = "oracle_detection_labels"
            label.id = marker_id
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position = Point(
                x=obj.pose_in_map[0],
                y=obj.pose_in_map[1],
                z=obj.pose_in_map[2] + 0.5 * obj.size_xyz[2] + 0.15,
            )
            label.pose.orientation.w = 1.0
            label.scale.z = 0.16
            label.color.r = 1.0
            label.color.g = 1.0
            label.color.b = 1.0
            label.color.a = 1.0
            label.text = obj.class_name
            label.lifetime = lifetime
            marker_array.markers.append(label)

        self.markers_pub.publish(marker_array)

    def class_color(self, class_name: str) -> Tuple[float, float, float]:
        class_key = class_name.lower()
        if class_key == "low_wall":
            return (0.92, 0.08, 0.06)
        if class_key == "wall":
            return (0.15, 0.40, 0.90)
        if class_key == "table":
            return (0.95, 0.78, 0.05)
        if class_key == "box":
            return (0.85, 0.06, 0.85)
        if class_key == "cabinet":
            return (0.55, 0.35, 0.18)
        if class_key == "door":
            return (0.05, 0.20, 0.80)
        if class_key == "dynamic_person":
            return (0.95, 0.35, 0.15)
        return (0.20, 0.80, 0.55)


def main(args=None):
    rclpy.init(args=args)
    node = OracleDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

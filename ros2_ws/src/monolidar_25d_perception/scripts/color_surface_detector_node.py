#!/usr/bin/env python3

"""Simulation-only image detector for controlled colored Gazebo worlds.

This node consumes camera images, applies deterministic HSV/RGB thresholds from
a YAML file, and publishes Detection2DArray. It does not consume Gazebo ground
truth and it does not publish semantic observations or semantic objects.
"""

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from monolidar_25d_msgs.msg import Detection2D, Detection2DArray

from class_normalization import ClassNormalizer


@dataclass
class ThresholdRange:
    minimum: Tuple[int, int, int]
    maximum: Tuple[int, int, int]


@dataclass
class ColorClassConfig:
    name: str
    class_id: str
    class_label: str
    score: float = 0.85
    tau_area_min: int = 256
    hsv_ranges: List[ThresholdRange] = field(default_factory=list)
    rgb_ranges: List[ThresholdRange] = field(default_factory=list)
    debug_rgb: Tuple[int, int, int] = (255, 255, 255)


class ColorSurfaceDetectorNode(Node):
    def __init__(self):
        super().__init__("color_surface_detector_node")

        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera_info")
        self.declare_parameter("detections_topic", "/detections")
        self.declare_parameter("debug_image_topic", "/debug/color_detector_image")
        self.declare_parameter("config_path", "")
        self.declare_parameter("publish_debug_image", True)
        self.declare_parameter("global_tau_area_min", 256)
        self.declare_parameter("morph_kernel_size", 5)
        self.declare_parameter("morph_open_iterations", 1)
        self.declare_parameter("morph_close_iterations", 1)
        self.declare_parameter("max_detections_per_class", 12)
        self.declare_parameter("class_taxonomy_path", "")

        self.image_topic = self.get_parameter("image_topic").value
        self.camera_info_topic = self.get_parameter("camera_info_topic").value
        self.detections_topic = self.get_parameter("detections_topic").value
        self.debug_image_topic = self.get_parameter("debug_image_topic").value
        self.config_path = self.get_parameter("config_path").value
        self.publish_debug_image = bool(self.get_parameter("publish_debug_image").value)
        self.global_tau_area_min = int(self.get_parameter("global_tau_area_min").value)
        self.morph_kernel_size = int(self.get_parameter("morph_kernel_size").value)
        self.morph_open_iterations = int(self.get_parameter("morph_open_iterations").value)
        self.morph_close_iterations = int(self.get_parameter("morph_close_iterations").value)
        self.max_detections_per_class = int(self.get_parameter("max_detections_per_class").value)
        self.class_taxonomy_path = self.get_parameter("class_taxonomy_path").value
        self.class_normalizer = ClassNormalizer.from_yaml(
            self.class_taxonomy_path, self.get_logger()
        )

        self.color_classes = self.load_color_config(self.config_path)
        if not self.color_classes:
            raise RuntimeError(
                "No color classes loaded. Set config_path to a YAML file with color_classes."
            )
        self.warned_image_decode_error = False

        kernel_size = max(1, self.morph_kernel_size)
        if kernel_size % 2 == 0:
            kernel_size += 1
        self.morph_kernel = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE, (kernel_size, kernel_size)
        )

        self.latest_camera_info: Optional[CameraInfo] = None
        self.detections_pub = self.create_publisher(Detection2DArray, self.detections_topic, 10)
        self.debug_image_pub = (
            self.create_publisher(Image, self.debug_image_topic, 10)
            if self.publish_debug_image
            else None
        )

        self.camera_info_sub = self.create_subscription(
            CameraInfo, self.camera_info_topic, self.on_camera_info, qos_profile_sensor_data
        )
        self.image_sub = self.create_subscription(
            Image, self.image_topic, self.on_image, qos_profile_sensor_data
        )

        class_names = ", ".join(color_class.name for color_class in self.color_classes)
        self.get_logger().info(
            "color_surface_detector_node is simulation-only HSV/RGB segmentation, "
            "not YOLO and not a final image detector. It consumes camera images only "
            f"and publishes {self.detections_topic}. Loaded classes: {class_names}"
        )

    def load_color_config(self, config_path: str) -> List[ColorClassConfig]:
        if not config_path:
            raise RuntimeError("color detector config_path is empty")

        with open(config_path, "r", encoding="utf-8") as stream:
            config = yaml.safe_load(stream) or {}

        detector_config = config.get("color_surface_detector_node", config)
        color_entries = detector_config.get("color_classes", [])
        configs: List[ColorClassConfig] = []

        for entry in color_entries:
            name = str(entry.get("name", "")).strip()
            if not name:
                self.get_logger().warning("Skipping color class without a name")
                continue

            raw_class_id = str(entry.get("class_id", name)).strip()
            raw_class_label = str(entry.get("class_label", raw_class_id)).strip()
            class_id, class_label = self.class_normalizer.normalize_detection_pair(
                raw_class_id, raw_class_label
            )
            tau_area_min = int(entry.get("tau_area_min", self.global_tau_area_min))
            score = float(entry.get("score", 0.85))
            debug_rgb = self.parse_triplet(entry.get("debug_rgb", [255, 255, 255]), "debug_rgb")

            hsv_ranges = self.parse_ranges(entry.get("hsv_ranges", []), "hsv_ranges", name)
            rgb_ranges = self.parse_ranges(entry.get("rgb_ranges", []), "rgb_ranges", name)
            if not hsv_ranges and not rgb_ranges:
                self.get_logger().warning(
                    f"Skipping color class '{name}' because it has no HSV or RGB ranges"
                )
                continue

            configs.append(
                ColorClassConfig(
                    name=name,
                    class_id=class_id,
                    class_label=class_label,
                    score=max(0.0, min(1.0, score)),
                    tau_area_min=max(1, tau_area_min),
                    hsv_ranges=hsv_ranges,
                    rgb_ranges=rgb_ranges,
                    debug_rgb=debug_rgb,
                )
            )

        return configs

    def parse_ranges(
        self, entries: Sequence[Dict], field_name: str, class_name: str
    ) -> List[ThresholdRange]:
        ranges: List[ThresholdRange] = []
        for range_entry in entries:
            try:
                minimum = self.parse_triplet(range_entry["min"], f"{field_name}.min")
                maximum = self.parse_triplet(range_entry["max"], f"{field_name}.max")
            except (KeyError, TypeError, ValueError) as exc:
                self.get_logger().warning(
                    f"Skipping invalid {field_name} entry for '{class_name}': {exc}"
                )
                continue
            ranges.append(ThresholdRange(minimum=minimum, maximum=maximum))
        return ranges

    @staticmethod
    def parse_triplet(value: Sequence, field_name: str) -> Tuple[int, int, int]:
        if len(value) != 3:
            raise ValueError(f"{field_name} must contain exactly three values")
        return tuple(int(max(0, min(255, int(component)))) for component in value)

    def on_camera_info(self, msg: CameraInfo) -> None:
        self.latest_camera_info = msg

    def on_image(self, msg: Image) -> None:
        try:
            rgb_image = self.image_to_rgb(msg)
        except ValueError as exc:
            if not self.warned_image_decode_error:
                self.get_logger().warning(f"Cannot decode image: {exc}")
                self.warned_image_decode_error = True
            return

        detections: List[Detection2D] = []
        debug_image = rgb_image.copy() if self.debug_image_pub is not None else None
        hsv_image = cv2.cvtColor(rgb_image, cv2.COLOR_RGB2HSV)

        for color_class in self.color_classes:
            mask = self.build_mask(rgb_image, hsv_image, color_class)
            cleaned_mask = self.clean_mask(mask)
            class_detections = self.detect_components(cleaned_mask, color_class, msg)
            detections.extend(class_detections)

            if debug_image is not None:
                self.draw_debug(debug_image, cleaned_mask, class_detections, color_class)

        detection_array = Detection2DArray()
        detection_array.header = msg.header
        if self.latest_camera_info is not None and self.latest_camera_info.header.frame_id:
            detection_array.header.frame_id = self.latest_camera_info.header.frame_id
        detection_array.detections = detections
        self.detections_pub.publish(detection_array)

        if debug_image is not None:
            self.debug_image_pub.publish(self.rgb_to_image(debug_image, detection_array.header))

    def image_to_rgb(self, msg: Image) -> np.ndarray:
        height = int(msg.height)
        width = int(msg.width)
        if height <= 0 or width <= 0:
            raise ValueError(f"invalid dimensions {width}x{height}")

        encoding = msg.encoding.lower()
        channels_by_encoding = {
            "rgb8": 3,
            "bgr8": 3,
            "rgba8": 4,
            "bgra8": 4,
            "mono8": 1,
            "8uc1": 1,
            "8uc3": 3,
            "8uc4": 4,
        }
        channels = channels_by_encoding.get(encoding)
        if channels is None:
            raise ValueError(f"unsupported encoding '{msg.encoding}'")

        step = int(msg.step)
        row_bytes = width * channels
        if step < row_bytes:
            raise ValueError(
                f"image step {step} is smaller than expected row bytes {row_bytes}"
            )

        raw = np.frombuffer(msg.data, dtype=np.uint8)
        expected_bytes = step * height
        if raw.size < expected_bytes:
            raise ValueError(f"image data has {raw.size} bytes, expected at least {expected_bytes}")

        rows = raw[:expected_bytes].reshape((height, step))
        packed = rows[:, :row_bytes].reshape((height, width, channels))

        if encoding in ("rgb8", "8uc3"):
            return packed[:, :, :3].copy()
        if encoding == "bgr8":
            return cv2.cvtColor(packed[:, :, :3], cv2.COLOR_BGR2RGB)
        if encoding == "rgba8":
            return packed[:, :, :3].copy()
        if encoding == "bgra8":
            return cv2.cvtColor(packed[:, :, :3], cv2.COLOR_BGR2RGB)
        if encoding in ("mono8", "8uc1"):
            return cv2.cvtColor(packed[:, :, 0], cv2.COLOR_GRAY2RGB)
        if encoding == "8uc4":
            return packed[:, :, :3].copy()

        raise ValueError(f"unsupported encoding '{msg.encoding}'")

    def build_mask(
        self, rgb_image: np.ndarray, hsv_image: np.ndarray, color_class: ColorClassConfig
    ) -> np.ndarray:
        mask = np.zeros(rgb_image.shape[:2], dtype=np.uint8)

        for threshold in color_class.hsv_ranges:
            lower = np.array(threshold.minimum, dtype=np.uint8)
            upper = np.array(threshold.maximum, dtype=np.uint8)
            mask = cv2.bitwise_or(mask, cv2.inRange(hsv_image, lower, upper))

        for threshold in color_class.rgb_ranges:
            lower = np.array(threshold.minimum, dtype=np.uint8)
            upper = np.array(threshold.maximum, dtype=np.uint8)
            mask = cv2.bitwise_or(mask, cv2.inRange(rgb_image, lower, upper))

        return mask

    def clean_mask(self, mask: np.ndarray) -> np.ndarray:
        cleaned = mask
        if self.morph_open_iterations > 0:
            cleaned = cv2.morphologyEx(
                cleaned, cv2.MORPH_OPEN, self.morph_kernel, iterations=self.morph_open_iterations
            )
        if self.morph_close_iterations > 0:
            cleaned = cv2.morphologyEx(
                cleaned,
                cv2.MORPH_CLOSE,
                self.morph_kernel,
                iterations=self.morph_close_iterations,
            )
        return cleaned

    def detect_components(
        self, mask: np.ndarray, color_class: ColorClassConfig, image_msg: Image
    ) -> List[Detection2D]:
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        candidates = []
        for contour in contours:
            component_area = float(cv2.contourArea(contour))
            if component_area < color_class.tau_area_min:
                continue

            x, y, width, height = cv2.boundingRect(contour)
            if width <= 1 or height <= 1:
                continue

            bbox_area = float(width * height)
            mask_fill = min(1.0, component_area / max(1.0, bbox_area))
            candidates.append((component_area, mask_fill, x, y, width, height))

        candidates.sort(key=lambda item: item[0], reverse=True)
        detections: List[Detection2D] = []
        for component_area, mask_fill, x, y, width, height in candidates[
            : self.max_detections_per_class
        ]:
            confidence = color_class.score * (0.65 + 0.35 * mask_fill)
            detection = Detection2D()
            detection.header = image_msg.header
            if self.latest_camera_info is not None and self.latest_camera_info.header.frame_id:
                detection.header.frame_id = self.latest_camera_info.header.frame_id
            detection.class_id = color_class.class_id
            detection.class_label = color_class.class_label
            detection.confidence = float(max(0.0, min(1.0, confidence)))
            detection.bbox_x = int(x)
            detection.bbox_y = int(y)
            detection.bbox_width = int(width)
            detection.bbox_height = int(height)
            detection.has_mask = False
            detections.append(detection)

            self.get_logger().debug(
                f"Detected {color_class.name} area={component_area:.1f} "
                f"bbox=({x},{y},{width},{height}) score={detection.confidence:.3f}"
            )

        return detections

    def draw_debug(
        self,
        debug_image: np.ndarray,
        mask: np.ndarray,
        detections: List[Detection2D],
        color_class: ColorClassConfig,
    ) -> None:
        color = tuple(int(channel) for channel in color_class.debug_rgb)
        if np.any(mask):
            overlay = np.zeros_like(debug_image)
            overlay[:, :] = color
            debug_image[mask > 0] = (
                0.75 * debug_image[mask > 0] + 0.25 * overlay[mask > 0]
            ).astype(np.uint8)

        for detection in detections:
            x1 = int(detection.bbox_x)
            y1 = int(detection.bbox_y)
            x2 = x1 + int(detection.bbox_width) - 1
            y2 = y1 + int(detection.bbox_height) - 1
            cv2.rectangle(debug_image, (x1, y1), (x2, y2), color, 2)
            cv2.putText(
                debug_image,
                detection.class_label,
                (x1, max(12, y1 - 4)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.4,
                color,
                1,
                cv2.LINE_AA,
            )

    @staticmethod
    def rgb_to_image(rgb_image: np.ndarray, header) -> Image:
        image_msg = Image()
        image_msg.header = header
        image_msg.height = int(rgb_image.shape[0])
        image_msg.width = int(rgb_image.shape[1])
        image_msg.encoding = "rgb8"
        image_msg.is_bigendian = 0
        image_msg.step = int(rgb_image.shape[1] * 3)
        image_msg.data = rgb_image.astype(np.uint8).tobytes()
        return image_msg


def main(args=None):
    rclpy.init(args=args)
    node = ColorSurfaceDetectorNode()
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

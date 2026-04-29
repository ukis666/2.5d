#!/usr/bin/env python3

"""Image-only YOLO ONNX detector for runtime /detections publishing.

Supported ONNX outputs:
- Ultralytics YOLOv8/YOLOv11 raw detect tensors shaped [1, 4+C, N] or
  [1, N, 4+C], where boxes are center-x, center-y, width, height in the
  letterboxed network input frame and C is the configured class count.
- Post-NMS tensors shaped [1, N, 6] or [N, 6] with x1, y1, x2, y2, score,
  class_id in the letterboxed network input frame.

This node subscribes only to camera image data and CameraInfo. It does not
consume Gazebo ground truth, semantic observations, semantic objects, or
evaluation topics.
"""

from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import json
import math
import sys
import time

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from ament_index_python.packages import PackageNotFoundError
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from monolidar_25d_msgs.msg import Detection2D, Detection2DArray

try:
    from class_normalization import ClassNormalizer
except ModuleNotFoundError:
    scripts_dir = Path(__file__).resolve().parents[1] / "scripts"
    if scripts_dir.exists():
        sys.path.insert(0, str(scripts_dir))
    from class_normalization import ClassNormalizer


@dataclass(frozen=True)
class LetterboxMeta:
    scale: float
    pad_x: float
    pad_y: float
    original_width: int
    original_height: int


@dataclass(frozen=True)
class CandidateDetection:
    x1: float
    y1: float
    x2: float
    y2: float
    score: float
    class_index: int


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def safe_int(value, default: int) -> int:
    try:
        return int(value)
    except (TypeError, ValueError):
        return default


def package_uri_to_path(value: str) -> str:
    if not value.startswith("package://"):
        return value

    relative = value[len("package://") :]
    package_name, separator, package_relative_path = relative.partition("/")
    if not package_name or not separator:
        raise RuntimeError(f"Invalid package URI: {value}")

    try:
        share_dir = get_package_share_directory(package_name)
    except PackageNotFoundError as exc:
        raise RuntimeError(f"Cannot resolve package URI '{value}': {exc}") from exc

    return str(Path(share_dir) / package_relative_path)


def resolve_existing_path(path_value: str, purpose: str) -> Path:
    if not path_value:
        raise RuntimeError(f"{purpose} path is empty")

    expanded = Path(package_uri_to_path(path_value)).expanduser()
    if expanded.is_absolute():
        if expanded.exists():
            return expanded
        raise RuntimeError(f"{purpose} path does not exist: {expanded}")

    candidates: List[Path] = []
    cwd = Path.cwd()
    candidates.append(cwd / expanded)
    candidates.append(cwd.parent / expanded)

    for anchor in [cwd, Path(__file__).resolve()]:
        for parent in [anchor, *anchor.parents]:
            if (parent / ".git").exists() or (parent / "AGENTS.md").exists():
                candidates.append(parent / expanded)
                break

    seen = set()
    unique_candidates = []
    for candidate in candidates:
        resolved = candidate.resolve()
        if resolved in seen:
            continue
        seen.add(resolved)
        unique_candidates.append(resolved)
        if resolved.exists():
            return resolved

    searched = ", ".join(str(candidate) for candidate in unique_candidates)
    raise RuntimeError(f"{purpose} path does not exist: {path_value}; searched: {searched}")


def image_msg_to_rgb(msg: Image) -> np.ndarray:
    height = int(msg.height)
    width = int(msg.width)
    if height <= 0 or width <= 0:
        raise ValueError(f"invalid image dimensions {width}x{height}")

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
        raise ValueError(f"unsupported image encoding '{msg.encoding}'")

    step = int(msg.step)
    row_bytes = width * channels
    if step < row_bytes:
        raise ValueError(f"image step {step} is smaller than expected row bytes {row_bytes}")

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

    raise ValueError(f"unsupported image encoding '{msg.encoding}'")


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


def letterbox_rgb(rgb_image: np.ndarray, input_width: int, input_height: int) -> Tuple[np.ndarray, LetterboxMeta]:
    image_height, image_width = rgb_image.shape[:2]
    if image_width <= 0 or image_height <= 0:
        raise ValueError("cannot letterbox an empty image")

    scale = min(input_width / float(image_width), input_height / float(image_height))
    resized_width = max(1, int(round(image_width * scale)))
    resized_height = max(1, int(round(image_height * scale)))
    pad_x = 0.5 * float(input_width - resized_width)
    pad_y = 0.5 * float(input_height - resized_height)

    resized = cv2.resize(rgb_image, (resized_width, resized_height), interpolation=cv2.INTER_LINEAR)
    canvas = np.full((input_height, input_width, 3), 114, dtype=np.uint8)
    left = int(math.floor(pad_x))
    top = int(math.floor(pad_y))
    canvas[top : top + resized_height, left : left + resized_width] = resized

    return canvas, LetterboxMeta(
        scale=scale,
        pad_x=float(left),
        pad_y=float(top),
        original_width=image_width,
        original_height=image_height,
    )


def nms_class_aware(
    candidates: Sequence[CandidateDetection], iou_threshold: float, max_detections: int
) -> List[CandidateDetection]:
    by_class: Dict[int, List[CandidateDetection]] = {}
    for candidate in candidates:
        by_class.setdefault(candidate.class_index, []).append(candidate)

    kept: List[CandidateDetection] = []
    for class_candidates in by_class.values():
        remaining = sorted(class_candidates, key=lambda item: item.score, reverse=True)
        while remaining:
            current = remaining.pop(0)
            kept.append(current)
            remaining = [
                candidate
                for candidate in remaining
                if box_iou(current, candidate) <= iou_threshold
            ]

    kept.sort(key=lambda item: item.score, reverse=True)
    return kept[:max_detections]


def box_iou(a: CandidateDetection, b: CandidateDetection) -> float:
    inter_x1 = max(a.x1, b.x1)
    inter_y1 = max(a.y1, b.y1)
    inter_x2 = min(a.x2, b.x2)
    inter_y2 = min(a.y2, b.y2)
    inter_w = max(0.0, inter_x2 - inter_x1)
    inter_h = max(0.0, inter_y2 - inter_y1)
    intersection = inter_w * inter_h
    if intersection <= 0.0:
        return 0.0

    area_a = max(0.0, a.x2 - a.x1) * max(0.0, a.y2 - a.y1)
    area_b = max(0.0, b.x2 - b.x1) * max(0.0, b.y2 - b.y1)
    union = area_a + area_b - intersection
    if union <= 0.0:
        return 0.0
    return intersection / union


class YoloDetectorNode(Node):
    def __init__(self):
        super().__init__("yolo_detector_node")

        self.declare_parameter("model_path", "")
        self.declare_parameter("input_width", 640)
        self.declare_parameter("input_height", 640)
        self.declare_parameter("input_size", 0)
        self.declare_parameter("confidence_threshold", 0.25)
        self.declare_parameter("nms_iou_threshold", 0.45)
        self.declare_parameter("class_map_yaml", "")
        self.declare_parameter("class_config_path", "")
        self.declare_parameter("class_taxonomy_path", "")
        self.declare_parameter("publish_debug_image", False)
        self.declare_parameter("max_detections", 100)
        self.declare_parameter("device", "cpu")
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera_info")
        self.declare_parameter("detections_topic", "/detections")
        self.declare_parameter("debug_image_topic", "/debug/yolo_detector_image")
        self.declare_parameter("debug_stats_topic", "/debug/yolo_stats")
        self.declare_parameter("publish_stats", True)
        self.declare_parameter("normalize_mean", [0.0, 0.0, 0.0])
        self.declare_parameter("normalize_std", [1.0, 1.0, 1.0])

        self.image_topic = str(self.get_parameter("image_topic").value)
        self.camera_info_topic = str(self.get_parameter("camera_info_topic").value)
        self.detections_topic = str(self.get_parameter("detections_topic").value)
        self.debug_image_topic = str(self.get_parameter("debug_image_topic").value)
        self.debug_stats_topic = str(self.get_parameter("debug_stats_topic").value)
        self.publish_debug_image = bool(self.get_parameter("publish_debug_image").value)
        self.publish_stats = bool(self.get_parameter("publish_stats").value)

        input_size = int(self.get_parameter("input_size").value)
        self.input_width = int(self.get_parameter("input_width").value)
        self.input_height = int(self.get_parameter("input_height").value)
        if input_size > 0:
            self.input_width = input_size
            self.input_height = input_size
        if self.input_width <= 0 or self.input_height <= 0:
            raise RuntimeError("input_width and input_height must be positive")

        self.confidence_threshold = float(self.get_parameter("confidence_threshold").value)
        self.nms_iou_threshold = float(self.get_parameter("nms_iou_threshold").value)
        self.max_detections = int(self.get_parameter("max_detections").value)
        if not 0.0 <= self.confidence_threshold <= 1.0:
            raise RuntimeError("confidence_threshold must be in [0, 1]")
        if not 0.0 <= self.nms_iou_threshold <= 1.0:
            raise RuntimeError("nms_iou_threshold must be in [0, 1]")
        if self.max_detections <= 0:
            raise RuntimeError("max_detections must be positive")

        class_map_value = self._first_non_empty_parameter(
            ["class_map_yaml", "class_config_path", "class_taxonomy_path"]
        )
        if not class_map_value:
            raise RuntimeError(
                "class_map_yaml is required; set it to detector_classes.yaml or a YOLO names YAML"
            )
        self.class_map_path = resolve_existing_path(class_map_value, "class_map_yaml")
        self.class_map = self.load_class_map(self.class_map_path)
        if not self.class_map:
            raise RuntimeError(f"No YOLO classes loaded from {self.class_map_path}")

        class_taxonomy_value = self._first_non_empty_parameter(
            ["class_taxonomy_path", "class_map_yaml", "class_config_path"]
        )
        class_taxonomy_path = resolve_existing_path(class_taxonomy_value, "class_taxonomy_path")
        self.class_normalizer = ClassNormalizer.from_yaml(
            str(class_taxonomy_path), self.get_logger()
        )

        model_value = str(self.get_parameter("model_path").value)
        self.model_path = resolve_existing_path(model_value, "model_path")
        self.session = self.create_inference_session(self.model_path)
        self.input_name = self.session.get_inputs()[0].name
        self.latest_camera_info: Optional[CameraInfo] = None
        self.warned_image_decode_error = False
        self.warned_decode_shape = False

        self.normalize_mean = np.array(
            [float(value) for value in self.get_parameter("normalize_mean").value],
            dtype=np.float32,
        ).reshape((3, 1, 1))
        self.normalize_std = np.array(
            [float(value) if abs(float(value)) > 1.0e-12 else 1.0 for value in self.get_parameter("normalize_std").value],
            dtype=np.float32,
        ).reshape((3, 1, 1))

        self.detections_pub = self.create_publisher(Detection2DArray, self.detections_topic, 10)
        self.debug_image_pub = (
            self.create_publisher(Image, self.debug_image_topic, 10)
            if self.publish_debug_image
            else None
        )
        self.stats_pub = (
            self.create_publisher(String, self.debug_stats_topic, 10)
            if self.publish_stats
            else None
        )

        self.camera_info_sub = self.create_subscription(
            CameraInfo, self.camera_info_topic, self.on_camera_info, qos_profile_sensor_data
        )
        self.image_sub = self.create_subscription(
            Image, self.image_topic, self.on_image, qos_profile_sensor_data
        )

        self.get_logger().info(
            "yolo_detector_node started as an image-only detector. "
            f"model={self.model_path}, input={self.input_width}x{self.input_height}, "
            f"classes={len(self.class_map)}, detections_topic={self.detections_topic}"
        )

    def _first_non_empty_parameter(self, names: Sequence[str]) -> str:
        for name in names:
            value = str(self.get_parameter(name).value or "").strip()
            if value:
                return value
        return ""

    def create_inference_session(self, model_path: Path):
        try:
            import onnxruntime as ort
        except ImportError as exc:
            self.get_logger().fatal(
                "onnxruntime is not installed in this ROS Python environment. "
                "Install it through an isolated, documented route such as an OS package "
                "or run detector_mode:=none/color/oracle; the node will not publish fake detections."
            )
            raise RuntimeError("Missing optional dependency: onnxruntime") from exc

        available_providers = ort.get_available_providers()
        requested_device = str(self.get_parameter("device").value or "cpu").lower()
        if requested_device in ("cpu", "cpuexecutionprovider"):
            providers = ["CPUExecutionProvider"]
        elif requested_device in ("cuda", "gpu", "0", "cudaexecutionprovider"):
            if "CUDAExecutionProvider" not in available_providers:
                raise RuntimeError(
                    "device requests CUDAExecutionProvider but ONNX Runtime reports "
                    f"available providers: {available_providers}"
                )
            providers = ["CUDAExecutionProvider", "CPUExecutionProvider"]
        else:
            raise RuntimeError(
                "device must be 'cpu', 'cuda', 'gpu', '0', or an ONNX Runtime provider name"
            )

        missing = [provider for provider in providers if provider not in available_providers]
        if missing:
            raise RuntimeError(
                f"ONNX Runtime provider(s) unavailable: {missing}; "
                f"available providers: {available_providers}"
            )

        try:
            return ort.InferenceSession(str(model_path), providers=providers)
        except Exception as exc:
            raise RuntimeError(f"Failed to load ONNX model '{model_path}': {exc}") from exc

    def load_class_map(self, path: Path) -> Dict[int, str]:
        try:
            with path.open("r", encoding="utf-8") as stream:
                config = yaml.safe_load(stream) or {}
        except (OSError, yaml.YAMLError) as exc:
            raise RuntimeError(f"Failed to load class map '{path}': {exc}") from exc

        raw_names = None
        if isinstance(config.get("names"), (list, dict)):
            raw_names = config.get("names")
        elif isinstance(config.get("class_names"), (list, dict)):
            raw_names = config.get("class_names")
        elif isinstance(config.get("class_map"), (list, dict)):
            raw_names = config.get("class_map")
        elif "detector_class_contract" in config:
            entries = config.get("detector_class_contract", {}).get("classes", [])
            raw_names = [
                str(entry.get("canonical_class", "")).strip()
                for entry in entries
                if str(entry.get("canonical_class", "")).strip()
            ]
        elif isinstance(config.get("classes"), list):
            raw_names = config.get("classes")

        class_map: Dict[int, str] = {}
        if isinstance(raw_names, list):
            for index, item in enumerate(raw_names):
                if isinstance(item, dict):
                    name = str(
                        item.get("canonical_class", item.get("name", item.get("class", "")))
                    ).strip()
                else:
                    name = str(item).strip()
                if name:
                    class_map[index] = name
        elif isinstance(raw_names, dict):
            for key, value in raw_names.items():
                index = safe_int(key, -1)
                if index < 0:
                    continue
                name = str(value).strip()
                if name:
                    class_map[index] = name

        return class_map

    def on_camera_info(self, msg: CameraInfo) -> None:
        self.latest_camera_info = msg

    def on_image(self, msg: Image) -> None:
        start_time = time.perf_counter()
        try:
            rgb_image = image_msg_to_rgb(msg)
        except ValueError as exc:
            if not self.warned_image_decode_error:
                self.get_logger().warning(f"Cannot decode camera image: {exc}")
                self.warned_image_decode_error = True
            return

        network_image, meta = letterbox_rgb(rgb_image, self.input_width, self.input_height)
        input_tensor = self.preprocess(network_image)

        try:
            outputs = self.session.run(None, {self.input_name: input_tensor})
        except Exception as exc:
            self.get_logger().error(f"ONNX inference failed: {exc}")
            return

        candidates = self.decode_outputs(outputs, meta)
        kept = nms_class_aware(candidates, self.nms_iou_threshold, self.max_detections)

        detections_msg = Detection2DArray()
        detections_msg.header = msg.header
        if self.latest_camera_info is not None and self.latest_camera_info.header.frame_id:
            detections_msg.header.frame_id = self.latest_camera_info.header.frame_id
        detections_msg.detections = [self.to_detection(candidate, detections_msg.header) for candidate in kept]
        self.detections_pub.publish(detections_msg)

        if self.debug_image_pub is not None:
            debug_image = self.draw_debug(rgb_image.copy(), kept)
            self.debug_image_pub.publish(rgb_to_image(debug_image, detections_msg.header))

        elapsed_ms = (time.perf_counter() - start_time) * 1000.0
        if self.stats_pub is not None:
            stats = String()
            stats.data = json.dumps(
                {
                    "candidate_count": len(candidates),
                    "published_count": len(kept),
                    "inference_and_decode_ms": round(elapsed_ms, 3),
                    "input_width": self.input_width,
                    "input_height": self.input_height,
                    "model_path": str(self.model_path),
                },
                sort_keys=True,
            )
            self.stats_pub.publish(stats)

    def preprocess(self, network_image: np.ndarray) -> np.ndarray:
        image = network_image.astype(np.float32) / 255.0
        chw = np.transpose(image, (2, 0, 1))
        normalized = (chw - self.normalize_mean) / self.normalize_std
        return np.expand_dims(np.ascontiguousarray(normalized, dtype=np.float32), axis=0)

    def decode_outputs(self, outputs: Sequence[np.ndarray], meta: LetterboxMeta) -> List[CandidateDetection]:
        if not outputs:
            return []

        predictions = self.select_prediction_tensor(outputs)
        if predictions is None:
            if not self.warned_decode_shape:
                shapes = [list(np.asarray(output).shape) for output in outputs]
                self.get_logger().error(f"Unsupported YOLO ONNX output shapes: {shapes}")
                self.warned_decode_shape = True
            return []

        if self.looks_like_nms_output(predictions):
            return self.decode_nms_output(predictions, meta)
        return self.decode_raw_yolo_output(predictions, meta)

    def select_prediction_tensor(self, outputs: Sequence[np.ndarray]) -> Optional[np.ndarray]:
        class_count = len(self.class_map)
        for output in outputs:
            tensor = np.asarray(output)
            if tensor.ndim == 3 and tensor.shape[0] == 1:
                tensor = tensor[0]
            elif tensor.ndim == 3 and tensor.shape[1] == 1:
                tensor = tensor[:, 0, :]
            elif tensor.ndim > 3:
                tensor = np.squeeze(tensor)

            if tensor.ndim != 2:
                continue

            rows, cols = tensor.shape
            channel_counts = {4 + class_count, 5 + class_count}
            if rows in channel_counts and cols > rows:
                tensor = tensor.T
            elif rows > cols and cols in channel_counts:
                pass
            elif cols in (6, 7):
                pass
            elif cols >= 6 and rows > cols:
                pass
            elif rows >= 6 and cols > rows and rows <= 128:
                tensor = tensor.T
            else:
                continue

            return np.asarray(tensor, dtype=np.float32)

        return None

    def looks_like_nms_output(self, predictions: np.ndarray) -> bool:
        if predictions.ndim != 2 or predictions.shape[1] not in (6, 7):
            return False
        if predictions.shape[1] == 6 and predictions.shape[1] == 4 + len(self.class_map):
            last_column = predictions[:, 5]
            return bool(np.all(np.isfinite(last_column)) and np.all(np.abs(last_column - np.round(last_column)) < 1.0e-3))
        class_column = predictions[:, -1]
        return bool(np.all(np.isfinite(class_column)) and np.all(np.abs(class_column - np.round(class_column)) < 1.0e-3))

    def decode_raw_yolo_output(
        self, predictions: np.ndarray, meta: LetterboxMeta
    ) -> List[CandidateDetection]:
        class_count = len(self.class_map)
        column_count = predictions.shape[1]
        if column_count < 4 + class_count:
            return []

        boxes_xywh = predictions[:, :4].astype(np.float32)
        if boxes_xywh.size == 0:
            return []

        scores = predictions[:, 4 : 4 + class_count].astype(np.float32)
        class_indices = np.argmax(scores, axis=1)
        confidences = scores[np.arange(scores.shape[0]), class_indices]

        coordinate_scale_x = float(self.input_width)
        coordinate_scale_y = float(self.input_height)
        if np.nanmax(np.abs(boxes_xywh)) <= 2.0:
            boxes_xywh = boxes_xywh.copy()
            boxes_xywh[:, [0, 2]] *= coordinate_scale_x
            boxes_xywh[:, [1, 3]] *= coordinate_scale_y

        candidates: List[CandidateDetection] = []
        for box, confidence, class_index in zip(boxes_xywh, confidences, class_indices):
            score = float(confidence)
            if not math.isfinite(score) or score < self.confidence_threshold:
                continue

            center_x, center_y, width, height = [float(value) for value in box]
            if width <= 1.0 or height <= 1.0:
                continue

            x1 = center_x - 0.5 * width
            y1 = center_y - 0.5 * height
            x2 = center_x + 0.5 * width
            y2 = center_y + 0.5 * height
            mapped = self.map_box_to_original(x1, y1, x2, y2, meta)
            if mapped is None:
                continue
            candidates.append(CandidateDetection(*mapped, score, int(class_index)))

        return candidates

    def decode_nms_output(
        self, predictions: np.ndarray, meta: LetterboxMeta
    ) -> List[CandidateDetection]:
        candidates: List[CandidateDetection] = []
        for row in predictions:
            if predictions.shape[1] == 7:
                x1, y1, x2, y2, score, class_index = row[1], row[2], row[3], row[4], row[5], row[6]
            else:
                x1, y1, x2, y2, score, class_index = row[:6]

            score = float(score)
            if not math.isfinite(score) or score < self.confidence_threshold:
                continue

            if max(abs(float(x1)), abs(float(y1)), abs(float(x2)), abs(float(y2))) <= 2.0:
                x1 = float(x1) * self.input_width
                x2 = float(x2) * self.input_width
                y1 = float(y1) * self.input_height
                y2 = float(y2) * self.input_height

            mapped = self.map_box_to_original(float(x1), float(y1), float(x2), float(y2), meta)
            if mapped is None:
                continue

            class_index_int = int(round(float(class_index)))
            if class_index_int not in self.class_map:
                continue
            candidates.append(CandidateDetection(*mapped, score, class_index_int))

        return candidates

    def map_box_to_original(
        self, x1: float, y1: float, x2: float, y2: float, meta: LetterboxMeta
    ) -> Optional[Tuple[float, float, float, float]]:
        mapped_x1 = (min(x1, x2) - meta.pad_x) / meta.scale
        mapped_y1 = (min(y1, y2) - meta.pad_y) / meta.scale
        mapped_x2 = (max(x1, x2) - meta.pad_x) / meta.scale
        mapped_y2 = (max(y1, y2) - meta.pad_y) / meta.scale

        mapped_x1 = clamp(mapped_x1, 0.0, float(meta.original_width))
        mapped_y1 = clamp(mapped_y1, 0.0, float(meta.original_height))
        mapped_x2 = clamp(mapped_x2, 0.0, float(meta.original_width))
        mapped_y2 = clamp(mapped_y2, 0.0, float(meta.original_height))
        if mapped_x2 - mapped_x1 < 1.0 or mapped_y2 - mapped_y1 < 1.0:
            return None
        return mapped_x1, mapped_y1, mapped_x2, mapped_y2

    def to_detection(self, candidate: CandidateDetection, header) -> Detection2D:
        raw_class_name = self.class_map.get(candidate.class_index, "unknown_object")
        class_id, class_label = self.class_normalizer.normalize_detection_pair(
            raw_class_name, raw_class_name
        )
        detection = Detection2D()
        detection.header = header
        detection.class_id = class_id
        detection.class_label = class_label
        detection.confidence = float(max(0.0, min(1.0, candidate.score)))
        detection.bbox_x = int(round(candidate.x1))
        detection.bbox_y = int(round(candidate.y1))
        detection.bbox_width = int(round(candidate.x2 - candidate.x1))
        detection.bbox_height = int(round(candidate.y2 - candidate.y1))
        detection.has_mask = False
        return detection

    def draw_debug(
        self, rgb_image: np.ndarray, detections: Iterable[CandidateDetection]
    ) -> np.ndarray:
        for detection in detections:
            x1 = int(round(detection.x1))
            y1 = int(round(detection.y1))
            x2 = int(round(detection.x2))
            y2 = int(round(detection.y2))
            class_name = self.class_normalizer.normalize(self.class_map.get(detection.class_index, "unknown_object"))
            label = f"{class_name} {detection.score:.2f}"
            cv2.rectangle(rgb_image, (x1, y1), (x2, y2), (60, 220, 80), 2)
            cv2.putText(
                rgb_image,
                label,
                (x1, max(12, y1 - 5)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (60, 220, 80),
                1,
                cv2.LINE_AA,
            )
        return rgb_image


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = YoloDetectorNode()
        rclpy.spin(node)
    except RuntimeError as exc:
        logger = rclpy.logging.get_logger("yolo_detector_node")
        logger.fatal(str(exc))
        raise
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

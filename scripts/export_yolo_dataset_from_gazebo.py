#!/usr/bin/env python3
"""Export synthetic Gazebo oracle detections to a YOLO image dataset.

This is offline detector-development tooling. It attaches to an already running
Gazebo/ROS 2 simulation, records /camera/image_raw frames, pairs them with the
oracle-projection /detections topic, and writes YOLO-format labels. It must not
be used by runtime mapping, fusion, memory, or renderer nodes.
"""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any


SUPPORTED_WORLDS = ("height_test", "furniture_room", "dynamic_room", "stress_sync")
FALLBACK_CLASSES = [
    "wall",
    "low_wall",
    "table",
    "box",
    "cabinet",
    "door",
    "chair",
    "sofa",
    "person",
    "dynamic_person",
    "unknown_object",
]
SYNTHETIC_WARNING = (
    "Synthetic Gazebo/oracle labels only. Suitable for controlled simulation "
    "YOLO training or validation, not for real-world detector claims."
)


try:
    import cv2
    import numpy as np

    CV_IMPORT_ERROR: ImportError | None = None
except ImportError as exc:
    cv2 = None
    np = None
    CV_IMPORT_ERROR = exc


try:
    import rclpy
    from monolidar_25d_msgs.msg import Detection2DArray
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image

    ROS_IMPORT_ERROR: ImportError | None = None
except ImportError as exc:
    rclpy = None
    Detection2DArray = None
    Node = object
    qos_profile_sensor_data = None
    CameraInfo = None
    Image = None
    ROS_IMPORT_ERROR = exc


@dataclass(frozen=True)
class YoloLabel:
    class_index: int
    x_center: float
    y_center: float
    width: float
    height: float


def repository_root() -> Path:
    return Path(__file__).resolve().parents[1]


def timestamp_label() -> str:
    return datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Attach to a running controlled Gazebo simulation and export "
            "camera frames plus oracle-projection /detections as YOLO labels."
        )
    )
    parser.add_argument(
        "--world",
        choices=SUPPORTED_WORLDS,
        required=True,
        help="Controlled Gazebo world name used for dataset metadata.",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=None,
        help=(
            "Output dataset directory. Defaults to "
            "datasets/yolo_<world>_<utc_timestamp>."
        ),
    )
    parser.add_argument(
        "--frames",
        type=int,
        required=True,
        help="Number of image frames to export.",
    )
    parser.add_argument(
        "--rate",
        type=float,
        required=True,
        help="Maximum export rate in Hz.",
    )
    parser.add_argument(
        "--detector-source",
        choices=("oracle_projection",),
        default="oracle_projection",
        help="Label source. oracle_projection reads the /detections topic.",
    )
    parser.add_argument(
        "--min-box-area",
        type=float,
        default=4.0,
        help="Minimum clipped bounding-box area in pixels.",
    )
    parser.add_argument(
        "--train-val-split",
        type=float,
        default=0.8,
        help="Fraction of requested frames assigned to images/train.",
    )
    parser.add_argument(
        "--image-topic",
        default="/camera/image_raw",
        help="Camera image topic to record.",
    )
    parser.add_argument(
        "--camera-info-topic",
        default="/camera/camera_info",
        help="CameraInfo topic used for metadata.",
    )
    parser.add_argument(
        "--detections-topic",
        default="/detections",
        help="Detection2DArray topic produced by the oracle detector.",
    )
    parser.add_argument(
        "--class-config",
        type=Path,
        default=repository_root()
        / "ros2_ws"
        / "src"
        / "monolidar_25d_bringup"
        / "config"
        / "detector_classes.yaml",
        help="Detector class taxonomy YAML used to build YOLO class indices.",
    )
    parser.add_argument(
        "--max-sync-slop-sec",
        type=float,
        default=0.20,
        help="Maximum allowed timestamp delta between image and detections.",
    )
    parser.add_argument(
        "--startup-timeout-sec",
        type=float,
        default=30.0,
        help="Seconds to wait for the first usable synchronized frame.",
    )
    parser.add_argument(
        "--timeout-sec",
        type=float,
        default=None,
        help="Overall collection timeout. Default scales with frames/rate.",
    )
    return parser.parse_args()


def validate_args(args: argparse.Namespace) -> None:
    if args.frames <= 0:
        raise ValueError("--frames must be positive")
    if args.rate <= 0.0 or not math.isfinite(args.rate):
        raise ValueError("--rate must be a positive finite value")
    if args.min_box_area < 0.0 or not math.isfinite(args.min_box_area):
        raise ValueError("--min-box-area must be a non-negative finite value")
    if not 0.0 <= args.train_val_split <= 1.0:
        raise ValueError("--train-val-split must be in [0.0, 1.0]")
    if args.max_sync_slop_sec < 0.0:
        raise ValueError("--max-sync-slop-sec must be non-negative")
    if args.startup_timeout_sec <= 0.0:
        raise ValueError("--startup-timeout-sec must be positive")
    if args.timeout_sec is not None and args.timeout_sec <= 0.0:
        raise ValueError("--timeout-sec must be positive when supplied")


def load_class_names(class_config: Path) -> list[str]:
    if class_config.exists():
        try:
            import yaml

            with class_config.open("r", encoding="utf-8") as stream:
                config = yaml.safe_load(stream) or {}
            contract = config.get("detector_class_contract", {})
            entries = contract.get("classes", [])
            names = [
                str(entry.get("canonical_class", "")).strip()
                for entry in entries
                if str(entry.get("canonical_class", "")).strip()
            ]
            if names:
                if "unknown_object" not in names:
                    names.append("unknown_object")
                return names
        except Exception as exc:
            print(
                f"[warn] Failed to parse class config '{class_config}': {exc}; "
                "using fallback classes.",
                file=sys.stderr,
            )
    else:
        print(
            f"[warn] Class config '{class_config}' does not exist; using fallback classes.",
            file=sys.stderr,
        )
    return list(FALLBACK_CLASSES)


def prepare_output_directory(output_dir: Path) -> None:
    if output_dir.exists() and any(output_dir.iterdir()):
        raise FileExistsError(
            f"Output directory already exists and is not empty: {output_dir}. "
            "Choose a new --output path to avoid mixing datasets."
        )

    for relative in (
        "images/train",
        "images/val",
        "labels/train",
        "labels/val",
    ):
        (output_dir / relative).mkdir(parents=True, exist_ok=True)


def git_metadata() -> dict[str, Any]:
    root = repository_root()

    def run_git(args: list[str]) -> str:
        completed = subprocess.run(
            ["git", *args],
            cwd=root,
            check=False,
            capture_output=True,
            text=True,
            timeout=5.0,
        )
        if completed.returncode != 0:
            return "unknown"
        return completed.stdout.strip() or "unknown"

    commit = run_git(["rev-parse", "HEAD"])
    status = run_git(["status", "--short"])
    return {
        "commit": commit,
        "dirty": bool(status and status != "unknown"),
    }


def stamp_seconds(stamp: Any) -> float | None:
    if stamp is None:
        return None
    sec = int(getattr(stamp, "sec", 0))
    nanosec = int(getattr(stamp, "nanosec", 0))
    if sec == 0 and nanosec == 0:
        return None
    return float(sec) + float(nanosec) * 1.0e-9


def image_msg_to_rgb(msg: Any) -> Any:
    if np is None or cv2 is None:
        raise RuntimeError("OpenCV/numpy imports are unavailable")

    height = int(msg.height)
    width = int(msg.width)
    if height <= 0 or width <= 0:
        raise ValueError(f"invalid image dimensions {width}x{height}")

    encoding = str(msg.encoding).lower()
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
        raise ValueError(f"image step {step} is smaller than row bytes {row_bytes}")

    raw = np.frombuffer(msg.data, dtype=np.uint8)
    expected_bytes = step * height
    if raw.size < expected_bytes:
        raise ValueError(f"image has {raw.size} bytes, expected {expected_bytes}")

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


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def detection_to_yolo_label(
    detection: Any,
    image_width: int,
    image_height: int,
    class_to_index: dict[str, int],
    min_box_area: float,
) -> YoloLabel | None:
    raw_class = str(getattr(detection, "class_id", "")).strip()
    if not raw_class:
        raw_class = str(getattr(detection, "class_label", "")).strip()
    class_index = class_to_index.get(raw_class, class_to_index.get("unknown_object", 0))

    x1 = clamp(float(detection.bbox_x), 0.0, float(image_width))
    y1 = clamp(float(detection.bbox_y), 0.0, float(image_height))
    x2 = clamp(float(detection.bbox_x + detection.bbox_width), 0.0, float(image_width))
    y2 = clamp(float(detection.bbox_y + detection.bbox_height), 0.0, float(image_height))

    box_width = x2 - x1
    box_height = y2 - y1
    if box_width <= 0.0 or box_height <= 0.0:
        return None
    if box_width * box_height < min_box_area:
        return None

    return YoloLabel(
        class_index=class_index,
        x_center=clamp((x1 + 0.5 * box_width) / float(image_width), 0.0, 1.0),
        y_center=clamp((y1 + 0.5 * box_height) / float(image_height), 0.0, 1.0),
        width=clamp(box_width / float(image_width), 0.0, 1.0),
        height=clamp(box_height / float(image_height), 0.0, 1.0),
    )


class YoloDatasetExporter(Node):  # type: ignore[misc, valid-type]
    def __init__(
        self,
        args: argparse.Namespace,
        output_dir: Path,
        class_names: list[str],
        run_timestamp: str,
    ) -> None:
        super().__init__("offline_yolo_dataset_exporter")
        self.args = args
        self.output_dir = output_dir
        self.class_names = class_names
        self.class_to_index = {name: index for index, name in enumerate(class_names)}
        self.run_timestamp = run_timestamp
        self.period_sec = 1.0 / args.rate
        self.train_count = self.compute_train_count(args.frames, args.train_val_split)
        self.latest_camera_info: Any | None = None
        self.latest_detections: Any | None = None
        self.latest_detection_wall_time: float | None = None
        self.first_saved_wall_time: float | None = None
        self.last_saved_wall_time = 0.0
        self.start_wall_time = time.monotonic()
        self.done = False
        self.images_received = 0
        self.detections_received = 0
        self.camera_info_received = 0
        self.saved_count = 0
        self.label_count = 0
        self.filtered_small_boxes = 0
        self.filtered_unknown_classes = 0
        self.image_size: tuple[int, int] | None = None
        self.warned_missing_detections = False
        self.warned_sync = False
        self.warned_decode = False

        self.create_subscription(
            Image, args.image_topic, self.on_image, qos_profile_sensor_data
        )
        self.create_subscription(
            CameraInfo, args.camera_info_topic, self.on_camera_info, qos_profile_sensor_data
        )
        self.create_subscription(Detection2DArray, args.detections_topic, self.on_detections, 10)

        self.get_logger().warning(SYNTHETIC_WARNING)
        self.get_logger().info(
            "Attach-only mode: start Gazebo separately, for example "
            "full_sim.launch.py world:=height_test detector_mode:=oracle."
        )
        self.get_logger().info(
            f"Writing {args.frames} frames at up to {args.rate:.3f} Hz to {output_dir}"
        )

    @staticmethod
    def compute_train_count(frames: int, split: float) -> int:
        if split <= 0.0:
            return 0
        if split >= 1.0:
            return frames
        if frames <= 1:
            return 1
        return min(frames - 1, max(1, int(round(frames * split))))

    def on_camera_info(self, msg: Any) -> None:
        self.latest_camera_info = msg
        self.camera_info_received += 1

    def on_detections(self, msg: Any) -> None:
        self.latest_detections = msg
        self.latest_detection_wall_time = time.monotonic()
        self.detections_received += 1

    def on_image(self, msg: Any) -> None:
        self.images_received += 1
        if self.done:
            return

        now = time.monotonic()
        if self.latest_detections is None:
            if not self.warned_missing_detections:
                self.get_logger().warning(
                    f"Waiting for {self.args.detections_topic}; run oracle detector "
                    "before exporting labels."
                )
                self.warned_missing_detections = True
            return

        if self.saved_count > 0 and now - self.last_saved_wall_time < self.period_sec:
            return

        if not self.timestamps_are_compatible(msg, self.latest_detections):
            return

        try:
            rgb_image = image_msg_to_rgb(msg)
        except (RuntimeError, ValueError) as exc:
            if not self.warned_decode:
                self.get_logger().warning(f"Cannot decode image for dataset export: {exc}")
                self.warned_decode = True
            return

        image_height, image_width = int(rgb_image.shape[0]), int(rgb_image.shape[1])
        self.image_size = (image_width, image_height)
        labels = self.labels_for_latest_detections(image_width, image_height)
        self.write_frame(rgb_image, labels)

    def timestamps_are_compatible(self, image_msg: Any, detections_msg: Any) -> bool:
        image_time = stamp_seconds(image_msg.header.stamp)
        detection_time = stamp_seconds(detections_msg.header.stamp)
        if image_time is None or detection_time is None:
            return True

        delta = abs(image_time - detection_time)
        if delta <= self.args.max_sync_slop_sec:
            self.warned_sync = False
            return True

        if not self.warned_sync:
            self.get_logger().warning(
                f"Waiting for synchronized labels: image/detection stamp delta "
                f"{delta:.3f}s exceeds {self.args.max_sync_slop_sec:.3f}s."
            )
            self.warned_sync = True
        return False

    def labels_for_latest_detections(
        self, image_width: int, image_height: int
    ) -> list[YoloLabel]:
        labels: list[YoloLabel] = []
        for detection in self.latest_detections.detections:
            raw_class = str(getattr(detection, "class_id", "")).strip()
            if raw_class and raw_class not in self.class_to_index:
                self.filtered_unknown_classes += 1

            label = detection_to_yolo_label(
                detection,
                image_width,
                image_height,
                self.class_to_index,
                self.args.min_box_area,
            )
            if label is None:
                self.filtered_small_boxes += 1
                continue
            labels.append(label)
        return labels

    def write_frame(self, rgb_image: Any, labels: list[YoloLabel]) -> None:
        split = "train" if self.saved_count < self.train_count else "val"
        stem = f"{self.args.world}_{self.saved_count:06d}"
        image_path = self.output_dir / "images" / split / f"{stem}.png"
        label_path = self.output_dir / "labels" / split / f"{stem}.txt"

        bgr_image = cv2.cvtColor(rgb_image, cv2.COLOR_RGB2BGR)
        if not cv2.imwrite(str(image_path), bgr_image):
            raise RuntimeError(f"Failed to write image: {image_path}")

        with label_path.open("w", encoding="utf-8") as stream:
            for label in labels:
                stream.write(
                    f"{label.class_index} "
                    f"{label.x_center:.6f} {label.y_center:.6f} "
                    f"{label.width:.6f} {label.height:.6f}\n"
                )

        self.saved_count += 1
        self.label_count += len(labels)
        self.last_saved_wall_time = time.monotonic()
        if self.first_saved_wall_time is None:
            self.first_saved_wall_time = self.last_saved_wall_time
        if self.saved_count % 10 == 0 or self.saved_count == self.args.frames:
            self.get_logger().info(
                f"Saved {self.saved_count}/{self.args.frames} frames "
                f"({self.label_count} labels)"
            )
        if self.saved_count >= self.args.frames:
            self.done = True

    def write_dataset_files(self, status: str) -> None:
        write_data_yaml(self.output_dir, self.class_names)
        write_manifest(
            self.output_dir,
            {
                "world": self.args.world,
                "timestamp_utc": self.run_timestamp,
                "label_source": self.args.detector_source,
                "label_topic": self.args.detections_topic,
                "image_topic": self.args.image_topic,
                "camera_info_topic": self.args.camera_info_topic,
                "attach_only": True,
                "warning": SYNTHETIC_WARNING,
                "status": status,
                "git": git_metadata(),
                "class_map": {
                    str(index): name for index, name in enumerate(self.class_names)
                },
                "image_size": {
                    "width": self.image_size[0] if self.image_size else None,
                    "height": self.image_size[1] if self.image_size else None,
                },
                "frames_requested": self.args.frames,
                "frames_saved": self.saved_count,
                "train_frames": min(self.saved_count, self.train_count),
                "val_frames": max(0, self.saved_count - self.train_count),
                "labels_saved": self.label_count,
                "min_box_area_px": self.args.min_box_area,
                "train_val_split": self.args.train_val_split,
                "max_sync_slop_sec": self.args.max_sync_slop_sec,
                "images_received": self.images_received,
                "detections_received": self.detections_received,
                "camera_info_received": self.camera_info_received,
                "filtered_small_or_invalid_boxes": self.filtered_small_boxes,
                "detections_with_unknown_class": self.filtered_unknown_classes,
            },
        )


def write_data_yaml(output_dir: Path, class_names: list[str]) -> None:
    lines = [
        "# WARNING: synthetic Gazebo/oracle labels only.",
        "# Do not report this dataset as real-world detector evidence.",
        f"path: {output_dir.resolve().as_posix()}",
        "train: images/train",
        "val: images/val",
        "names:",
    ]
    for index, name in enumerate(class_names):
        lines.append(f"  {index}: {name}")
    (output_dir / "data.yaml").write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_manifest(output_dir: Path, manifest: dict[str, Any]) -> None:
    manifest_path = output_dir / "dataset_manifest.json"
    manifest_path.write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )


def computed_timeout(args: argparse.Namespace) -> float:
    if args.timeout_sec is not None:
        return args.timeout_sec
    collection_window = max(30.0, 4.0 * float(args.frames) / args.rate)
    return args.startup_timeout_sec + collection_window


def main() -> int:
    args = parse_args()
    try:
        validate_args(args)
    except ValueError as exc:
        print(f"[error] {exc}", file=sys.stderr)
        return 2

    if ROS_IMPORT_ERROR is not None:
        print(
            "[error] ROS 2 Python packages are unavailable. Source ROS 2 and the "
            f"workspace setup before running this exporter: {ROS_IMPORT_ERROR}",
            file=sys.stderr,
        )
        return 2
    if CV_IMPORT_ERROR is not None:
        print(
            "[error] python3-opencv and python3-numpy are required for image export. "
            f"Use ROS/Ubuntu packages, not global pip installs: {CV_IMPORT_ERROR}",
            file=sys.stderr,
        )
        return 2

    run_timestamp = timestamp_label()
    output_dir = args.output or (
        repository_root() / "datasets" / f"yolo_{args.world}_{run_timestamp}"
    )
    class_names = load_class_names(args.class_config)

    try:
        prepare_output_directory(output_dir)
    except OSError as exc:
        print(f"[error] {exc}", file=sys.stderr)
        return 2

    print(f"[warn] {SYNTHETIC_WARNING}", file=sys.stderr)
    print(
        "[info] Attach-only mode. Start simulation separately, for example: "
        "ros2 launch monolidar_25d_bringup full_sim.launch.py "
        f"world:={args.world} detector_mode:=oracle use_sim_time:=true rviz:=false",
        file=sys.stderr,
    )

    rclpy.init(args=None)
    node = YoloDatasetExporter(args, output_dir, class_names, run_timestamp)
    deadline = time.monotonic() + computed_timeout(args)
    status = "complete"

    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            if node.saved_count == 0 and now - node.start_wall_time > args.startup_timeout_sec:
                status = "startup_timeout"
                break
            if now > deadline:
                status = "timeout"
                break
    except KeyboardInterrupt:
        status = "interrupted"
    finally:
        if node.saved_count > 0:
            final_status = status if node.saved_count < args.frames else "complete"
            node.write_dataset_files(final_status)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if node.saved_count < args.frames:
        print(
            f"[error] Export incomplete: saved {node.saved_count}/{args.frames} frames "
            f"(status={status}). Output: {output_dir}",
            file=sys.stderr,
        )
        return 1

    print(
        f"[ok] Wrote YOLO dataset with {node.saved_count} frames and "
        f"{node.label_count} labels: {output_dir}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

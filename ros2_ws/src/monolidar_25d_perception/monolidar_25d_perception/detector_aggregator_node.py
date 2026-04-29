#!/usr/bin/env python3

"""Aggregate image-only detector outputs into one canonical /detections stream.

The aggregator subscribes only to detector Detection2DArray topics. It does not
consume Gazebo ground truth, semantic observations, semantic objects, or map
outputs. Every published detection is copied from an input detection, with class
names normalized and optional NMS applied; the node never fabricates detections.
"""

from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import json
import math
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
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
class SourceMessage:
    source: str
    msg: Detection2DArray
    stamp_sec: float
    stamp_key: Tuple[int, int]
    received_monotonic: float


@dataclass(frozen=True)
class PendingAnchor:
    stamp_sec: float
    first_seen_monotonic: float


@dataclass(frozen=True)
class CandidateDetection:
    detection: Detection2D
    source: str
    input_index: int


def stamp_to_float(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9


def stamp_is_zero(stamp) -> bool:
    return int(stamp.sec) == 0 and int(stamp.nanosec) == 0


def clamp01(value: float) -> float:
    if not math.isfinite(value):
        return 0.0
    return max(0.0, min(1.0, value))


def detection_iou(a: Detection2D, b: Detection2D) -> float:
    ax1 = float(a.bbox_x)
    ay1 = float(a.bbox_y)
    ax2 = ax1 + float(a.bbox_width)
    ay2 = ay1 + float(a.bbox_height)

    bx1 = float(b.bbox_x)
    by1 = float(b.bbox_y)
    bx2 = bx1 + float(b.bbox_width)
    by2 = by1 + float(b.bbox_height)

    inter_x1 = max(ax1, bx1)
    inter_y1 = max(ay1, by1)
    inter_x2 = min(ax2, bx2)
    inter_y2 = min(ay2, by2)
    inter_w = max(0.0, inter_x2 - inter_x1)
    inter_h = max(0.0, inter_y2 - inter_y1)
    intersection = inter_w * inter_h
    if intersection <= 0.0:
        return 0.0

    area_a = max(0.0, ax2 - ax1) * max(0.0, ay2 - ay1)
    area_b = max(0.0, bx2 - bx1) * max(0.0, by2 - by1)
    union = area_a + area_b - intersection
    if union <= 0.0:
        return 0.0
    return intersection / union


class DetectorAggregatorNode(Node):
    def __init__(self):
        super().__init__("detector_aggregator_node")

        self.declare_parameter("yolo_topic", "/detections/yolo")
        self.declare_parameter("surface_topic", "/detections/surface")
        self.declare_parameter("color_topic", "/detections/color")
        self.declare_parameter("detections_topic", "/detections")
        self.declare_parameter("debug_stats_topic", "/debug/detector_aggregator_stats")
        self.declare_parameter("subscribe_yolo", True)
        self.declare_parameter("subscribe_surface", True)
        self.declare_parameter("subscribe_color", False)
        self.declare_parameter("merge_window_sec", 0.05)
        self.declare_parameter("aggregation_delay_sec", 0.03)
        self.declare_parameter("publish_period_sec", 0.02)
        self.declare_parameter("max_buffer_age_sec", 1.0)
        self.declare_parameter("nms_policy", "per_class")
        self.declare_parameter("nms_iou_threshold", 0.50)
        self.declare_parameter("max_detections", 150)
        self.declare_parameter("min_confidence", 0.0)
        self.declare_parameter("class_taxonomy_path", "")
        self.declare_parameter("publish_debug_stats", True)

        self.output_topic = str(self.get_parameter("detections_topic").value)
        self.debug_stats_topic = str(self.get_parameter("debug_stats_topic").value)
        self.merge_window_sec = max(0.0, float(self.get_parameter("merge_window_sec").value))
        self.aggregation_delay_sec = max(
            0.0, float(self.get_parameter("aggregation_delay_sec").value)
        )
        self.max_buffer_age_sec = max(0.1, float(self.get_parameter("max_buffer_age_sec").value))
        self.publish_period_sec = max(0.005, float(self.get_parameter("publish_period_sec").value))
        self.nms_policy = str(self.get_parameter("nms_policy").value).strip().lower()
        self.nms_iou_threshold = max(
            0.0, min(1.0, float(self.get_parameter("nms_iou_threshold").value))
        )
        self.max_detections = max(1, int(self.get_parameter("max_detections").value))
        self.min_confidence = max(0.0, min(1.0, float(self.get_parameter("min_confidence").value)))
        self.publish_debug_stats = bool(self.get_parameter("publish_debug_stats").value)

        if self.nms_policy not in ("per_class", "class_agnostic", "disabled"):
            raise RuntimeError(
                "nms_policy must be one of: per_class, class_agnostic, disabled"
            )

        class_taxonomy_path = str(self.get_parameter("class_taxonomy_path").value)
        self.class_normalizer = ClassNormalizer.from_yaml(class_taxonomy_path, self.get_logger())

        self.buffers: Dict[str, List[SourceMessage]] = {}
        self.pending: Dict[Tuple[int, int], PendingAnchor] = {}
        self.source_subscriptions = []

        self.detections_pub = self.create_publisher(Detection2DArray, self.output_topic, 10)
        self.stats_pub = (
            self.create_publisher(String, self.debug_stats_topic, 10)
            if self.publish_debug_stats
            else None
        )

        self.configure_source(
            "yolo",
            str(self.get_parameter("yolo_topic").value),
            bool(self.get_parameter("subscribe_yolo").value),
        )
        self.configure_source(
            "surface",
            str(self.get_parameter("surface_topic").value),
            bool(self.get_parameter("subscribe_surface").value),
        )
        self.configure_source(
            "color",
            str(self.get_parameter("color_topic").value),
            bool(self.get_parameter("subscribe_color").value),
        )

        self.timer = self.create_timer(self.publish_period_sec, self.on_timer)
        enabled_sources = ", ".join(
            f"{source}:{topic}"
            for source, topic in self.source_topics.items()
            if source in self.buffers
        )
        self.get_logger().info(
            "detector_aggregator_node started. It subscribes only to detector "
            f"topics ({enabled_sources}) and publishes canonical detections to "
            f"{self.output_topic}; debug stats topic={self.debug_stats_topic}"
        )

    def configure_source(self, source: str, topic: str, enabled: bool) -> None:
        if not hasattr(self, "source_topics"):
            self.source_topics: Dict[str, str] = {}
        self.source_topics[source] = topic

        if not enabled:
            return
        if topic == self.output_topic:
            raise RuntimeError(
                f"Input topic for source '{source}' must not equal output topic {self.output_topic}"
            )

        self.buffers[source] = []
        self.source_subscriptions.append(
            self.create_subscription(
                Detection2DArray,
                topic,
                lambda msg, source_name=source: self.on_detections(source_name, msg),
                10,
            )
        )

    def on_detections(self, source: str, msg: Detection2DArray) -> None:
        now_monotonic = time.monotonic()
        stamp_sec, stamp_key = self.message_stamp(msg, now_monotonic)
        source_message = SourceMessage(
            source=source,
            msg=msg,
            stamp_sec=stamp_sec,
            stamp_key=stamp_key,
            received_monotonic=now_monotonic,
        )
        self.buffers[source].append(source_message)
        self.pending.setdefault(
            stamp_key,
            PendingAnchor(stamp_sec=stamp_sec, first_seen_monotonic=now_monotonic),
        )
        self.prune_old_messages(now_monotonic)
        self.get_logger().debug(
            f"received {len(msg.detections)} detections from {source} "
            f"stamp={stamp_key[0]}.{stamp_key[1]:09d}"
        )

    def message_stamp(
        self, msg: Detection2DArray, received_monotonic: float
    ) -> Tuple[float, Tuple[int, int]]:
        if stamp_is_zero(msg.header.stamp):
            sec = int(received_monotonic)
            nanosec = int((received_monotonic - float(sec)) * 1.0e9)
            return received_monotonic, (sec, nanosec)
        return stamp_to_float(msg.header.stamp), (
            int(msg.header.stamp.sec),
            int(msg.header.stamp.nanosec),
        )

    def on_timer(self) -> None:
        now_monotonic = time.monotonic()
        self.prune_old_messages(now_monotonic)
        ready_items = sorted(
            (
                (key, anchor)
                for key, anchor in self.pending.items()
                if now_monotonic - anchor.first_seen_monotonic >= self.aggregation_delay_sec
            ),
            key=lambda item: item[1].first_seen_monotonic,
        )

        for key, anchor in ready_items:
            if key not in self.pending:
                continue
            self.publish_merged(anchor.stamp_sec)

    def publish_merged(self, anchor_stamp_sec: float) -> None:
        selected = self.select_messages(anchor_stamp_sec)
        if not selected:
            self.remove_pending_near(anchor_stamp_sec)
            return

        candidates: List[CandidateDetection] = []
        source_input_counts: Dict[str, int] = {}
        source_candidate_counts: Dict[str, int] = {}

        for source_message in selected:
            source_input_counts[source_message.source] = len(source_message.msg.detections)
            for detection in source_message.msg.detections:
                normalized = self.copy_and_normalize_detection(detection)
                if normalized.confidence < self.min_confidence:
                    continue
                candidates.append(
                    CandidateDetection(
                        detection=normalized,
                        source=source_message.source,
                        input_index=len(candidates),
                    )
                )
                source_candidate_counts[source_message.source] = (
                    source_candidate_counts.get(source_message.source, 0) + 1
                )

        kept_candidates = self.apply_nms(candidates)
        output_msg = Detection2DArray()
        output_msg.header = self.select_output_header(selected, anchor_stamp_sec)
        output_msg.detections = [candidate.detection for candidate in kept_candidates]
        self.detections_pub.publish(output_msg)

        stats = {
            "anchor_stamp_sec": round(anchor_stamp_sec, 9),
            "source_input_counts": source_input_counts,
            "source_candidate_counts": source_candidate_counts,
            "source_kept_counts": self.count_by_source(kept_candidates),
            "class_kept_counts": self.count_by_class(kept_candidates),
            "input_count": len(candidates),
            "published_count": len(kept_candidates),
            "dropped_by_nms_or_limits": max(0, len(candidates) - len(kept_candidates)),
            "nms_policy": self.nms_policy,
            "nms_iou_threshold": self.nms_iou_threshold,
            "merge_window_sec": self.merge_window_sec,
        }
        self.publish_stats(stats)
        self.get_logger().debug(
            "aggregated detector sources "
            f"{source_input_counts} -> {len(output_msg.detections)} detections"
        )
        self.remove_pending_near(anchor_stamp_sec)

    def select_messages(self, anchor_stamp_sec: float) -> List[SourceMessage]:
        selected: List[SourceMessage] = []
        for source, messages in self.buffers.items():
            nearby = [
                message
                for message in messages
                if abs(message.stamp_sec - anchor_stamp_sec) <= self.merge_window_sec
            ]
            if not nearby:
                continue
            nearby.sort(
                key=lambda message: (
                    abs(message.stamp_sec - anchor_stamp_sec),
                    -message.received_monotonic,
                )
            )
            selected.append(nearby[0])
        selected.sort(key=lambda message: message.source)
        return selected

    def select_output_header(
        self, selected: Sequence[SourceMessage], anchor_stamp_sec: float
    ):
        selected_by_stamp = sorted(
            selected, key=lambda message: abs(message.stamp_sec - anchor_stamp_sec)
        )
        return selected_by_stamp[0].msg.header

    def copy_and_normalize_detection(self, detection: Detection2D) -> Detection2D:
        normalized = Detection2D()
        normalized.header = detection.header
        normalized.class_id, normalized.class_label = (
            self.class_normalizer.normalize_detection_pair(
                detection.class_id, detection.class_label
            )
        )
        normalized.confidence = float(clamp01(float(detection.confidence)))
        normalized.bbox_x = int(detection.bbox_x)
        normalized.bbox_y = int(detection.bbox_y)
        normalized.bbox_width = int(detection.bbox_width)
        normalized.bbox_height = int(detection.bbox_height)
        normalized.has_mask = bool(detection.has_mask)
        normalized.mask_u = list(detection.mask_u)
        normalized.mask_v = list(detection.mask_v)
        return normalized

    def apply_nms(self, candidates: Sequence[CandidateDetection]) -> List[CandidateDetection]:
        if not candidates:
            return []
        if self.nms_policy == "disabled":
            return list(candidates)[: self.max_detections]

        grouped: Dict[str, List[CandidateDetection]] = {}
        for candidate in candidates:
            group_key = "*" if self.nms_policy == "class_agnostic" else candidate.detection.class_id
            grouped.setdefault(group_key, []).append(candidate)

        kept: List[CandidateDetection] = []
        for group_candidates in grouped.values():
            remaining = sorted(
                group_candidates,
                key=lambda candidate: (
                    candidate.detection.confidence,
                    -candidate.input_index,
                ),
                reverse=True,
            )
            while remaining:
                current = remaining.pop(0)
                kept.append(current)
                remaining = [
                    candidate
                    for candidate in remaining
                    if detection_iou(current.detection, candidate.detection)
                    <= self.nms_iou_threshold
                ]

        kept.sort(
            key=lambda candidate: (
                candidate.detection.confidence,
                -candidate.input_index,
            ),
            reverse=True,
        )
        return kept[: self.max_detections]

    @staticmethod
    def count_by_source(candidates: Sequence[CandidateDetection]) -> Dict[str, int]:
        counts: Dict[str, int] = {}
        for candidate in candidates:
            counts[candidate.source] = counts.get(candidate.source, 0) + 1
        return counts

    @staticmethod
    def count_by_class(candidates: Sequence[CandidateDetection]) -> Dict[str, int]:
        counts: Dict[str, int] = {}
        for candidate in candidates:
            class_id = str(candidate.detection.class_id)
            counts[class_id] = counts.get(class_id, 0) + 1
        return counts

    def publish_stats(self, stats: Dict) -> None:
        if self.stats_pub is None:
            return
        msg = String()
        msg.data = json.dumps(stats, sort_keys=True)
        self.stats_pub.publish(msg)

    def remove_pending_near(self, anchor_stamp_sec: float) -> None:
        keys_to_remove = [
            key
            for key, pending in self.pending.items()
            if abs(pending.stamp_sec - anchor_stamp_sec) <= self.merge_window_sec
        ]
        for key in keys_to_remove:
            self.pending.pop(key, None)

    def prune_old_messages(self, now_monotonic: float) -> None:
        cutoff = now_monotonic - self.max_buffer_age_sec
        for source, messages in self.buffers.items():
            self.buffers[source] = [
                message for message in messages if message.received_monotonic >= cutoff
            ]

        stale_pending = [
            key
            for key, pending in self.pending.items()
            if now_monotonic - pending.first_seen_monotonic > self.max_buffer_age_sec
        ]
        for key in stale_pending:
            self.pending.pop(key, None)


def main(args=None):
    rclpy.init(args=args)
    node = DetectorAggregatorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

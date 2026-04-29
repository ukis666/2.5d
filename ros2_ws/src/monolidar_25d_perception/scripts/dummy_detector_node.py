#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from monolidar_25d_msgs.msg import Detection2D, Detection2DArray

from class_normalization import ClassNormalizer


class DummyDetectorNode(Node):
    def __init__(self):
        super().__init__("dummy_detector_node")

        self.declare_parameter("detections_topic", "/detections")
        self.declare_parameter("frame_id", "camera_optical_frame")
        self.declare_parameter("publish_rate_hz", 2.0)
        self.declare_parameter("class_id", "box")
        self.declare_parameter("class_label", "box")
        self.declare_parameter("confidence", 0.80)
        self.declare_parameter("image_width", 640)
        self.declare_parameter("image_height", 480)
        self.declare_parameter("bbox_width", 160)
        self.declare_parameter("bbox_height", 220)
        self.declare_parameter("oscillate", False)
        self.declare_parameter("class_taxonomy_path", "")

        topic = self.get_parameter("detections_topic").get_parameter_value().string_value
        rate_hz = self.get_parameter("publish_rate_hz").get_parameter_value().double_value
        period_s = 1.0 / max(rate_hz, 0.1)
        class_taxonomy_path = (
            self.get_parameter("class_taxonomy_path").get_parameter_value().string_value
        )
        self.class_normalizer = ClassNormalizer.from_yaml(
            class_taxonomy_path, self.get_logger()
        )

        self.publisher_ = self.create_publisher(Detection2DArray, topic, 10)
        self.timer_ = self.create_timer(period_s, self.publish_detection)
        self.phase_ = 0.0

        self.get_logger().info(f"Publishing synthetic detections on {topic}")

    def publish_detection(self):
        width = self.get_parameter("image_width").get_parameter_value().integer_value
        height = self.get_parameter("image_height").get_parameter_value().integer_value
        bbox_width = self.get_parameter("bbox_width").get_parameter_value().integer_value
        bbox_height = self.get_parameter("bbox_height").get_parameter_value().integer_value

        # TODO: Replace this pre-SLAM smoke-test bbox with a camera detector or Gazebo oracle projection.
        if self.get_parameter("oscillate").get_parameter_value().bool_value:
            center_x = 0.5 * width + 0.2 * width * math.sin(self.phase_)
        else:
            center_x = 0.5 * width
        center_y = 0.5 * height
        self.phase_ += 0.18

        detection = Detection2D()
        detection.header.stamp = self.get_clock().now().to_msg()
        detection.header.frame_id = self.get_parameter("frame_id").get_parameter_value().string_value
        raw_class_id = self.get_parameter("class_id").get_parameter_value().string_value
        raw_class_label = self.get_parameter("class_label").get_parameter_value().string_value
        detection.class_id, detection.class_label = self.class_normalizer.normalize_detection_pair(
            raw_class_id, raw_class_label
        )
        detection.confidence = (
            self.get_parameter("confidence").get_parameter_value().double_value
        )
        detection.bbox_x = int(max(0, min(width - bbox_width, center_x - 0.5 * bbox_width)))
        detection.bbox_y = int(max(0, min(height - bbox_height, center_y - 0.5 * bbox_height)))
        detection.bbox_width = int(bbox_width)
        detection.bbox_height = int(bbox_height)

        msg = Detection2DArray()
        msg.header = detection.header
        msg.detections.append(detection)
        self.publisher_.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = DummyDetectorNode()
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

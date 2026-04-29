#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROS_WS="${ROOT_DIR}/ros2_ws"
LOG_DIR="${ROOT_DIR}/.codex/logs"
mkdir -p "${LOG_DIR}"

set +u
source /opt/ros/jazzy/setup.bash
set -u
cd "${ROS_WS}"

if [[ ! -f install/setup.bash ]]; then
  colcon build --symlink-install
fi

set +u
source install/setup.bash
set -u

BRINGUP_SHARE="$(ros2 pkg prefix monolidar_25d_bringup)/share/monolidar_25d_bringup"
MEMORY_LOG="${LOG_DIR}/dynamic_memory_test_node.log"

ros2 run monolidar_25d_memory semantic_memory_node \
  --ros-args \
  --params-file "${BRINGUP_SHARE}/config/semantic_memory.yaml" \
  -p use_sim_time:=false \
  >"${MEMORY_LOG}" 2>&1 &
MEMORY_PID=$!

cleanup() {
  if kill -0 "${MEMORY_PID}" >/dev/null 2>&1; then
    kill "${MEMORY_PID}" >/dev/null 2>&1 || true
    wait "${MEMORY_PID}" >/dev/null 2>&1 || true
  fi
}
trap cleanup EXIT

python3 - <<'PY'
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Point
from monolidar_25d_msgs.msg import SemanticObjectArray, SemanticObservation
from std_msgs.msg import String


def make_observation(node, class_name, position, dynamic):
    msg = SemanticObservation()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = "map"
    msg.class_id = class_name
    msg.class_label = class_name
    msg.class_name = class_name
    msg.confidence = 0.95
    msg.position = Point(x=position[0], y=position[1], z=0.0)
    msg.position_map = Point(x=position[0], y=position[1], z=0.0)
    msg.range = math.hypot(position[0], position[1])
    msg.bearing = math.atan2(position[1], position[0])
    msg.vertical_angle_min = -0.15
    msg.vertical_angle_max = 0.25
    msg.height_min = 0.0
    msg.height_max = 1.4 if dynamic else 0.7
    msg.is_dynamic = dynamic
    msg.covariance_x = 0.02
    msg.covariance_y = 0.02
    msg.covariance_height = 0.04
    msg.covariance_xy = [0.02, 0.0, 0.0, 0.02]
    return msg


def main():
    rclpy.init()
    node = rclpy.create_node("dynamic_memory_test_driver")
    pub = node.create_publisher(SemanticObservation, "/semantic_observations", 10)
    latest_objects = {"msg": None}
    latest_stats = {"data": ""}

    objects_sub = node.create_subscription(
        SemanticObjectArray,
        "/semantic_objects",
        lambda msg: latest_objects.__setitem__("msg", msg),
        10,
    )
    stats_sub = node.create_subscription(
        String,
        "/debug/semantic_memory_stats",
        lambda msg: latest_stats.__setitem__("data", msg.data),
        10,
    )
    _subscriptions = (objects_sub, stats_sub)

    def stat_int(name):
        prefix = f"{name}="
        for token in latest_stats["data"].split():
            if token.startswith(prefix):
                try:
                    return int(token[len(prefix):])
                except ValueError:
                    return None
        return None

    deadline = time.monotonic() + 5.0
    while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)

    if pub.get_subscription_count() == 0:
        print("No /semantic_observations subscriber found", file=sys.stderr)
        rclpy.shutdown()
        return 1

    for _ in range(7):
        pub.publish(make_observation(node, "box", (1.0, 0.35), False))
        pub.publish(make_observation(node, "dynamic_person", (2.0, -0.35), True))
        rclpy.spin_once(node, timeout_sec=0.1)
        time.sleep(0.1)

    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        objects = latest_objects["msg"]
        if objects is None:
            continue
        static_persistent = any((not obj.dynamic) and obj.persistent for obj in objects.objects)
        dynamic_violation = any(obj.dynamic and obj.persistent for obj in objects.objects)
        stats_static = stat_int("persistent_static_count")
        stats_violation = stat_int("dynamic_persistent_violation_count")
        if (
            static_persistent
            and not dynamic_violation
            and stats_static is not None
            and stats_static >= 1
            and stats_violation == 0
        ):
            print(latest_stats["data"])
            rclpy.shutdown()
            return 0

    objects = latest_objects["msg"]
    if objects is None:
        print("No /semantic_objects message received", file=sys.stderr)
    else:
        for obj in objects.objects:
            print(
                f"id={obj.id} class={obj.class_name} dynamic={obj.dynamic} "
                f"persistent={obj.persistent} weight={obj.weight:.3f}",
                file=sys.stderr,
            )
        print(f"latest_stats={latest_stats['data']}", file=sys.stderr)
    rclpy.shutdown()
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
PY

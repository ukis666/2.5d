#!/usr/bin/env bash

set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
ROS_WS="${ROS_WS:-${REPO_ROOT}/ros2_ws}"

DURATION_S=60
SAMPLE_INTERVAL_S=1
OUTPUT_DIR=""
USE_PERF="${PROFILE_USE_PERF:-0}"
PROFILE_CMD=()
BG_PIDS=()
PROFILE_PID=""

PERF_EVENTS="task-clock,context-switches,cpu-migrations,page-faults,cycles,instructions,branches,branch-misses"

usage() {
  cat <<'EOF'
Usage:
  scripts/profile_semantic_pipeline.sh [options] [-- ros2 launch ...]

Options:
  -d, --duration SEC       Sampling duration in seconds. Default: 60.
  -i, --interval SEC       Process sampling interval in seconds. Default: 1.
  -o, --output-dir DIR     Result directory. Default: results/profiles/<UTC timestamp>.
      --perf               Wrap the optional command with perf stat when perf is available.
      --no-perf            Disable perf stat. This is the default.
  -h, --help               Show this help.

The script can attach to an already running ROS graph, or it can profile a
command passed after --. Results are written under results/ by default.
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    -d|--duration)
      DURATION_S="$2"
      shift 2
      ;;
    -i|--interval)
      SAMPLE_INTERVAL_S="$2"
      shift 2
      ;;
    -o|--output-dir)
      OUTPUT_DIR="$2"
      shift 2
      ;;
    --perf)
      USE_PERF=1
      shift
      ;;
    --no-perf)
      USE_PERF=0
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    --)
      shift
      PROFILE_CMD=("$@")
      break
      ;;
    *)
      echo "Unknown argument: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

if [[ -z "${OUTPUT_DIR}" ]]; then
  RUN_ID="$(date -u +%Y%m%dT%H%M%SZ)"
  OUTPUT_DIR="${REPO_ROOT}/results/profiles/${RUN_ID}"
else
  RUN_ID="$(basename "${OUTPUT_DIR}")"
fi
mkdir -p "${OUTPUT_DIR}"

START_EPOCH="$(date +%s)"
START_ISO="$(date -u +%Y-%m-%dT%H:%M:%SZ)"

log() {
  printf '[profile] %s\n' "$*" | tee -a "${OUTPUT_DIR}/profile.log"
}

sanitize_name() {
  local value="$1"
  value="${value#/}"
  value="${value//\//_}"
  value="${value//[^A-Za-z0-9_.-]/_}"
  printf '%s' "${value:-root}"
}

cleanup() {
  for pid in "${BG_PIDS[@]:-}"; do
    kill "${pid}" 2>/dev/null || true
  done
  if [[ -n "${PROFILE_PID}" ]]; then
    kill "${PROFILE_PID}" 2>/dev/null || true
  fi
}
trap cleanup INT TERM

if [[ -f /opt/ros/jazzy/setup.bash ]]; then
  # shellcheck source=/dev/null
  source /opt/ros/jazzy/setup.bash
else
  log "ROS 2 Jazzy setup not found at /opt/ros/jazzy/setup.bash; ROS collectors may be unavailable."
fi

if [[ -f "${ROS_WS}/install/setup.bash" ]]; then
  # shellcheck source=/dev/null
  source "${ROS_WS}/install/setup.bash"
else
  log "Workspace setup not found at ${ROS_WS}/install/setup.bash; run colcon build first for custom messages."
fi

start_topic_hz() {
  local topic="$1"
  local name
  name="$(sanitize_name "${topic}")"
  if ! command -v ros2 >/dev/null 2>&1; then
    printf 'ros2 command not available\n' > "${OUTPUT_DIR}/topic_hz_${name}.txt"
    return
  fi
  (
    timeout "${DURATION_S}s" ros2 topic hz -w 20 "${topic}" \
      > "${OUTPUT_DIR}/topic_hz_${name}.txt" 2>&1 || true
  ) &
  BG_PIDS+=("$!")
}

start_topic_list_snapshot() {
  if command -v ros2 >/dev/null 2>&1; then
    timeout 10s ros2 topic list -t > "${OUTPUT_DIR}/topic_list.txt" 2>&1 || true
  else
    printf 'ros2 command not available\n' > "${OUTPUT_DIR}/topic_list.txt"
  fi
}

start_process_sampler() {
  (
    local end_epoch
    end_epoch=$(( $(date +%s) + ${DURATION_S%.*} ))
    printf 'timestamp_epoch,pid,ppid,cpu_percent,rss_kb,comm,args\n' \
      > "${OUTPUT_DIR}/process_samples.csv"

    if command -v ps >/dev/null 2>&1; then
      while [[ "$(date +%s)" -lt "${end_epoch}" ]]; do
        local ts
        ts="$(date +%s.%N)"
        ps -eo pid=,ppid=,pcpu=,rss=,comm=,args= | awk -v ts="${ts}" '
          /semantic_fusion_node|semantic_memory_node|semantic_25d_renderer_node|yolo_detector_node.py|color_surface_detector_node.py|dummy_detector_node.py|oracle_detector_node.py|detector_aggregator_node.py|lidar_imu_slam_node|scan_25d_mapper_node|rviz2|gz sim|gzserver|gzclient|ros2 topic hz/ {
            raw=$0
            pid=$1
            ppid=$2
            cpu=$3
            rss=$4
            comm=$5
            sub(/^[[:space:]]*[0-9]+[[:space:]]+[0-9]+[[:space:]]+[0-9.]+[[:space:]]+[0-9]+[[:space:]]+[^[:space:]]+[[:space:]]*/, "", raw)
            gsub(/"/, "\"\"", raw)
            printf "%s,%s,%s,%s,%s,%s,\"%s\"\n", ts,pid,ppid,cpu,rss,comm,raw
          }' >> "${OUTPUT_DIR}/process_samples.csv"
        sleep "${SAMPLE_INTERVAL_S}"
      done
    elif command -v top >/dev/null 2>&1; then
      local iterations
      iterations=$(( (${DURATION_S%.*} + ${SAMPLE_INTERVAL_S%.*} - 1) / ${SAMPLE_INTERVAL_S%.*} ))
      top -b -d "${SAMPLE_INTERVAL_S}" -n "${iterations}" > "${OUTPUT_DIR}/top_samples.txt" 2>&1 || true
    else
      printf 'Neither ps nor top is available for process sampling.\n' \
        > "${OUTPUT_DIR}/process_sampling_unavailable.txt"
    fi
  ) &
  BG_PIDS+=("$!")
}

start_metric_collector() {
  if ! command -v python3 >/dev/null 2>&1; then
    printf 'python3 command not available\n' > "${OUTPUT_DIR}/metric_collector.log"
    return
  fi

  (
    PROFILE_DURATION_S="${DURATION_S}" PROFILE_OUTPUT_DIR="${OUTPUT_DIR}" python3 - <<'PY'
import csv
import json
import math
import os
import re
import statistics
import sys
import time
from pathlib import Path

duration_s = float(os.environ.get("PROFILE_DURATION_S", "60"))
output_dir = Path(os.environ["PROFILE_OUTPUT_DIR"])

try:
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from monolidar_25d_msgs.msg import SemanticObjectArray
    from rclpy.node import Node
    from std_msgs.msg import String
    from visualization_msgs.msg import MarkerArray
except Exception as exc:  # pragma: no cover - depends on sourced ROS workspace.
    (output_dir / "metrics_error.txt").write_text(
        f"ROS metric collector unavailable: {exc}\n", encoding="utf-8"
    )
    sys.exit(0)


def parse_float(value):
    try:
        parsed = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(parsed):
        return None
    return parsed


def percentile(values, fraction):
    if not values:
        return None
    ordered = sorted(values)
    index = int(round((len(ordered) - 1) * fraction))
    return ordered[index]


def summarize(values):
    if not values:
        return {"count": 0}
    return {
        "count": len(values),
        "min": min(values),
        "mean": statistics.fmean(values),
        "p50": percentile(values, 0.50),
        "p95": percentile(values, 0.95),
        "max": max(values),
    }


class ProfileCollector(Node):
    def __init__(self):
        super().__init__("semantic_pipeline_profile_collector")
        self.started = time.monotonic()
        self.detector_latency_ms = []
        self.fusion_processing_latency_ms = []
        self.fusion_abs_time_offset_ms = []
        self.memory_object_counts = []
        self.semantic_object_counts = []
        self.marker_counts = {
            "/semantic_markers": 0,
            "/semantic_25d_markers": 0,
        }
        self.csv_file = (output_dir / "metrics_samples.csv").open(
            "w", newline="", encoding="utf-8"
        )
        self.writer = csv.writer(self.csv_file)
        self.writer.writerow(["elapsed_s", "metric", "value", "source", "detail"])

        self.create_subscription(String, "/debug/yolo_stats", self.on_detector_stats, 10)
        self.create_subscription(
            String, "/debug/detector_aggregator_stats", self.on_detector_stats, 10
        )
        self.create_subscription(String, "/debug/semantic_memory_stats", self.on_memory_stats, 10)
        self.create_subscription(
            DiagnosticArray, "/debug/semantic_fusion_sync", self.on_fusion_sync, 10
        )
        self.create_subscription(SemanticObjectArray, "/semantic_objects", self.on_objects, 10)
        self.create_subscription(
            MarkerArray,
            "/semantic_markers",
            lambda msg: self.on_markers("/semantic_markers", msg),
            10,
        )
        self.create_subscription(
            MarkerArray,
            "/semantic_25d_markers",
            lambda msg: self.on_markers("/semantic_25d_markers", msg),
            10,
        )

    def elapsed(self):
        return time.monotonic() - self.started

    def write_sample(self, metric, value, source, detail=""):
        self.writer.writerow([f"{self.elapsed():.6f}", metric, value, source, detail])
        self.csv_file.flush()

    def on_detector_stats(self, msg):
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        for key in (
            "inference_and_decode_ms",
            "detector_latency_ms",
            "processing_ms",
            "latency_ms",
        ):
            value = parse_float(payload.get(key))
            if value is not None:
                self.detector_latency_ms.append(value)
                self.write_sample("detector_latency_ms", f"{value:.6f}", "detector_stats", key)
                break
        published = payload.get("published_count")
        if isinstance(published, int):
            self.write_sample("detector_published_count", published, "detector_stats")

    def on_memory_stats(self, msg):
        match = re.search(r"\bobjects=(\d+)\b", msg.data)
        if match:
            count = int(match.group(1))
            self.memory_object_counts.append(count)
            self.write_sample("memory_object_count", count, "/debug/semantic_memory_stats")

    def on_fusion_sync(self, msg):
        for status in msg.status:
            values = {item.key: item.value for item in status.values}
            latency = parse_float(values.get("fusion_processing_latency_ms"))
            if latency is not None:
                self.fusion_processing_latency_ms.append(latency)
                self.write_sample(
                    "fusion_processing_latency_ms",
                    f"{latency:.6f}",
                    "/debug/semantic_fusion_sync",
                    status.message,
                )
            offset_s = parse_float(values.get("abs_time_offset_s"))
            if offset_s is not None:
                offset_ms = 1000.0 * offset_s
                self.fusion_abs_time_offset_ms.append(offset_ms)
                self.write_sample(
                    "fusion_abs_time_offset_ms",
                    f"{offset_ms:.6f}",
                    "/debug/semantic_fusion_sync",
                    status.message,
                )

    def on_objects(self, msg):
        count = len(msg.objects)
        self.semantic_object_counts.append(count)
        self.write_sample("semantic_object_count", count, "/semantic_objects")

    def on_markers(self, topic, msg):
        self.marker_counts[topic] += 1
        self.write_sample("marker_array_count", len(msg.markers), topic)

    def close(self):
        elapsed = max(self.elapsed(), 1.0e-9)
        summary = {
            "duration_s": elapsed,
            "detector_latency_ms": summarize(self.detector_latency_ms),
            "fusion_processing_latency_ms": summarize(self.fusion_processing_latency_ms),
            "fusion_abs_time_offset_ms": summarize(self.fusion_abs_time_offset_ms),
            "memory_object_count_last": self.memory_object_counts[-1]
            if self.memory_object_counts
            else None,
            "memory_object_count_max": max(self.memory_object_counts)
            if self.memory_object_counts
            else None,
            "semantic_object_count_last": self.semantic_object_counts[-1]
            if self.semantic_object_counts
            else None,
            "semantic_marker_rates_hz": {
                topic: count / elapsed for topic, count in self.marker_counts.items()
            },
        }
        (output_dir / "metrics_summary.json").write_text(
            json.dumps(summary, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )
        self.csv_file.close()


rclpy.init()
collector = ProfileCollector()
deadline = time.monotonic() + duration_s
try:
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(collector, timeout_sec=0.1)
finally:
    collector.close()
    collector.destroy_node()
    rclpy.shutdown()
PY
  ) > "${OUTPUT_DIR}/metric_collector.log" 2>&1 &
  BG_PIDS+=("$!")
}

run_profiled_command() {
  local -a timed_cmd=()
  if command -v timeout >/dev/null 2>&1; then
    timed_cmd=(timeout --signal=TERM "${DURATION_S}s" "${PROFILE_CMD[@]}")
  else
    log "timeout command not available; profiled command will not be time-limited by this script."
    timed_cmd=("${PROFILE_CMD[@]}")
  fi

  local -a measured_cmd=("${timed_cmd[@]}")
  if [[ "${USE_PERF}" == "1" ]]; then
    if command -v perf >/dev/null 2>&1; then
      measured_cmd=(perf stat -o "${OUTPUT_DIR}/perf_stat.txt" -e "${PERF_EVENTS}" -- "${timed_cmd[@]}")
    else
      log "perf requested but not available; continuing without perf stat."
    fi
  fi

  if [[ -x /usr/bin/time ]]; then
    /usr/bin/time -v -o "${OUTPUT_DIR}/time_verbose.txt" "${measured_cmd[@]}"
  else
    log "/usr/bin/time -v unavailable; continuing without verbose time output."
    "${measured_cmd[@]}"
  fi
}

log "Writing profiling results to ${OUTPUT_DIR}"
log "Duration=${DURATION_S}s interval=${SAMPLE_INTERVAL_S}s perf=${USE_PERF}"

start_topic_list_snapshot
start_process_sampler
start_metric_collector

for topic in \
  /scan \
  /detections \
  /semantic_observations \
  /semantic_objects \
  /semantic_markers \
  /semantic_25d_markers \
  /debug/yolo_stats \
  /debug/semantic_fusion_sync \
  /debug/semantic_memory_stats
do
  start_topic_hz "${topic}"
done

if [[ "${#PROFILE_CMD[@]}" -gt 0 ]]; then
  printf '%q ' "${PROFILE_CMD[@]}" > "${OUTPUT_DIR}/profiled_command.txt"
  printf '\n' >> "${OUTPUT_DIR}/profiled_command.txt"
  (run_profiled_command) > "${OUTPUT_DIR}/profiled_command.log" 2>&1 &
  PROFILE_PID="$!"
fi

for pid in "${BG_PIDS[@]:-}"; do
  wait "${pid}" || true
done

if [[ -n "${PROFILE_PID}" ]]; then
  wait "${PROFILE_PID}" || true
fi

END_EPOCH="$(date +%s)"
END_ISO="$(date -u +%Y-%m-%dT%H:%M:%SZ)"
WALL_TIME_S=$(( END_EPOCH - START_EPOCH ))

{
  printf 'run_id=%s\n' "${RUN_ID}"
  printf 'repo_root=%s\n' "${REPO_ROOT}"
  printf 'ros_ws=%s\n' "${ROS_WS}"
  printf 'start_utc=%s\n' "${START_ISO}"
  printf 'end_utc=%s\n' "${END_ISO}"
  printf 'wall_time_s=%s\n' "${WALL_TIME_S}"
  printf 'requested_duration_s=%s\n' "${DURATION_S}"
  printf 'sample_interval_s=%s\n' "${SAMPLE_INTERVAL_S}"
  printf 'perf_requested=%s\n' "${USE_PERF}"
  printf 'perf_events=%s\n' "${PERF_EVENTS}"
} > "${OUTPUT_DIR}/manifest.txt"

log "Profiling complete."

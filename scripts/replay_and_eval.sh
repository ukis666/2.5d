#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_ROOT="$REPO_ROOT/ros2_ws"
BAG_ARG="${1:-bags/height_test_oracle_01}"
OUTPUT_ARG="${2:-results/height_test_eval.csv}"
WORLD="${WORLD:-height_test}"
BAG_DELAY_S="${BAG_DELAY_S:-2.0}"
SETTLE_S="${SETTLE_S:-2}"

resolve_bag() {
  local candidate="$1"
  if [[ -e "$candidate" ]]; then
    realpath "$candidate"
    return 0
  fi
  if [[ -e "$WS_ROOT/$candidate" ]]; then
    realpath "$WS_ROOT/$candidate"
    return 0
  fi
  if [[ -e "$REPO_ROOT/$candidate" ]]; then
    realpath "$REPO_ROOT/$candidate"
    return 0
  fi
  echo "Bag not found: $candidate" >&2
  return 2
}

resolve_output() {
  local candidate="$1"
  if [[ "$candidate" = /* ]]; then
    printf '%s\n' "$candidate"
    return 0
  fi
  printf '%s\n' "$REPO_ROOT/$candidate"
}

source /opt/ros/jazzy/setup.bash
cd "$WS_ROOT"

if [[ ! -f install/setup.bash ]]; then
  echo "Missing ros2_ws/install/setup.bash. Build first with: colcon build --symlink-install" >&2
  exit 2
fi

source install/setup.bash

BAG_PATH="$(resolve_bag "$BAG_ARG")"
OUTPUT_CSV="$(resolve_output "$OUTPUT_ARG")"

pids=()

cleanup() {
  local pid
  for pid in "${pids[@]:-}"; do
    if kill -0 "$pid" 2>/dev/null; then
      kill -INT "$pid" 2>/dev/null || true
    fi
  done
  for pid in "${pids[@]:-}"; do
    wait "$pid" 2>/dev/null || true
  done
}

trap cleanup EXIT INT TERM

echo "Starting semantic pipeline for replayed detections."
ros2 launch monolidar_25d_bringup semantic_pipeline.launch.py \
  use_sim_time:=true \
  detector_mode:=none \
  world:="$WORLD" &
pids+=("$!")

echo "Starting height-aware renderer."
ros2 launch monolidar_25d_bringup geometry_25d.launch.py \
  use_sim_time:=true \
  start_baseline_mapper:=false \
  start_semantic_renderer:=true &
pids+=("$!")

echo "Starting evaluation; metrics CSV: $OUTPUT_CSV"
ros2 launch monolidar_25d_bringup eval.launch.py \
  use_sim_time:=true \
  output_csv:="$OUTPUT_CSV" &
pids+=("$!")

echo "Replaying bag: $BAG_PATH"
ros2 bag play "$BAG_PATH" \
  --clock \
  --delay "$BAG_DELAY_S" \
  --disable-keyboard-controls \
  --exclude-topics \
  /semantic_observations \
  /semantic_objects \
  /semantic_markers \
  /semantic_25d_points \
  /semantic_25d_markers \
  /map_25d_baseline_points \
  /map_25d_baseline_markers \
  /metrics \
  /debug/selected_lidar_sector \
  /debug/semantic_fusion_markers \
  /debug/semantic_fusion_sync \
  /debug/semantic_association \
  /debug/semantic_memory_stats \
  /debug/color_detector_image \
  /debug/oracle_detection_markers &
bag_pid="$!"
pids+=("$bag_pid")

wait "$bag_pid"
sleep "$SETTLE_S"

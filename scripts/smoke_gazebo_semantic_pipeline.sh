#!/usr/bin/env bash
set -Eeuo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_ROOT="$REPO_ROOT/ros2_ws"

WORLD="empty_room"
DETECTOR="dummy"
SLAM="pre_slam"
RVIZ="false"
DURATION_SEC="20"
BUILD="false"
TOPIC_TIMEOUT_SEC="${TOPIC_TIMEOUT_SEC:-70}"
ECHO_TIMEOUT_SEC="${ECHO_TIMEOUT_SEC:-8}"

LOG_DIR=""
RUN_LOG=""
LAUNCH_PID=""

usage() {
  cat <<'EOF'
Usage:
  scripts/smoke_gazebo_semantic_pipeline.sh [options]

Options:
  --world empty_room|height_test|furniture_room|dynamic_room|stress_sync
  --detector oracle|color|dummy|none
  --slam pre_slam|lidar_imu
  --rviz true|false
  --duration-sec N
  --build true|false
  -h, --help
EOF
}

log() {
  local line
  line="[$(date +'%Y-%m-%dT%H:%M:%S%z')] $*"
  echo "$line"
  if [[ -n "$RUN_LOG" ]]; then
    echo "$line" >>"$RUN_LOG"
  fi
}

fail() {
  log "ERROR: $*"
  exit 1
}

source_setup() {
  local setup_file="$1"
  set +u
  # shellcheck disable=SC1090
  source "$setup_file"
  set -u
}

require_value() {
  local flag="$1"
  local value="${2:-}"
  [[ -n "$value" ]] || fail "$flag requires a value"
}

validate_choice() {
  local label="$1"
  local value="$2"
  shift 2
  local allowed
  for allowed in "$@"; do
    if [[ "$value" == "$allowed" ]]; then
      return 0
    fi
  done
  fail "invalid $label '$value'"
}

validate_positive_int() {
  local label="$1"
  local value="$2"
  [[ "$value" =~ ^[1-9][0-9]*$ ]] || fail "$label must be a positive integer"
}

sanitize_topic() {
  local topic="$1"
  topic="${topic#/}"
  topic="${topic//\//_}"
  echo "$topic"
}

cleanup() {
  local status=$?
  if [[ -n "${LAUNCH_PID:-}" ]] && kill -0 "$LAUNCH_PID" 2>/dev/null; then
    log "Stopping full_sim.launch.py process group $LAUNCH_PID"
    kill -INT "-$LAUNCH_PID" 2>/dev/null || kill -INT "$LAUNCH_PID" 2>/dev/null || true
    local deadline=$((SECONDS + 15))
    while kill -0 "$LAUNCH_PID" 2>/dev/null && (( SECONDS < deadline )); do
      sleep 1
    done
    if kill -0 "$LAUNCH_PID" 2>/dev/null; then
      log "Launch process group did not exit after SIGINT; sending SIGTERM"
      kill -TERM "-$LAUNCH_PID" 2>/dev/null || kill -TERM "$LAUNCH_PID" 2>/dev/null || true
      sleep 3
    fi
    if kill -0 "$LAUNCH_PID" 2>/dev/null; then
      log "Launch process group did not exit after SIGTERM; sending SIGKILL"
      kill -KILL "-$LAUNCH_PID" 2>/dev/null || kill -KILL "$LAUNCH_PID" 2>/dev/null || true
    fi
    wait "$LAUNCH_PID" 2>/dev/null || true
  fi
  if [[ -n "$LOG_DIR" ]]; then
    log "Smoke logs: $LOG_DIR"
  fi
  exit "$status"
}
trap cleanup EXIT INT TERM

while (($#)); do
  case "$1" in
    --world)
      require_value "$1" "${2:-}"
      WORLD="$2"
      shift 2
      ;;
    --world=*)
      WORLD="${1#*=}"
      shift
      ;;
    --detector)
      require_value "$1" "${2:-}"
      DETECTOR="$2"
      shift 2
      ;;
    --detector=*)
      DETECTOR="${1#*=}"
      shift
      ;;
    --slam)
      require_value "$1" "${2:-}"
      SLAM="$2"
      shift 2
      ;;
    --slam=*)
      SLAM="${1#*=}"
      shift
      ;;
    --rviz)
      require_value "$1" "${2:-}"
      RVIZ="$2"
      shift 2
      ;;
    --rviz=*)
      RVIZ="${1#*=}"
      shift
      ;;
    --duration-sec)
      require_value "$1" "${2:-}"
      DURATION_SEC="$2"
      shift 2
      ;;
    --duration-sec=*)
      DURATION_SEC="${1#*=}"
      shift
      ;;
    --build)
      require_value "$1" "${2:-}"
      BUILD="$2"
      shift 2
      ;;
    --build=*)
      BUILD="${1#*=}"
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      usage >&2
      fail "unknown argument '$1'"
      ;;
  esac
done

timestamp="$(date +%Y%m%d_%H%M%S)"
LOG_DIR="$REPO_ROOT/.codex/logs/smoke/$timestamp"
RUN_LOG="$LOG_DIR/smoke.log"
mkdir -p "$LOG_DIR/echo"
: >"$RUN_LOG"

validate_choice "world" "$WORLD" empty_room height_test furniture_room dynamic_room stress_sync
validate_choice "detector" "$DETECTOR" oracle color dummy none
validate_choice "slam" "$SLAM" pre_slam lidar_imu
validate_choice "rviz" "$RVIZ" true false
validate_choice "build" "$BUILD" true false
validate_positive_int "duration-sec" "$DURATION_SEC"

{
  echo "world=$WORLD"
  echo "detector=$DETECTOR"
  echo "slam=$SLAM"
  echo "rviz=$RVIZ"
  echo "duration_sec=$DURATION_SEC"
  echo "build=$BUILD"
  echo "topic_timeout_sec=$TOPIC_TIMEOUT_SEC"
  echo "echo_timeout_sec=$ECHO_TIMEOUT_SEC"
} >"$LOG_DIR/options.env"

log "Starting Gazebo semantic pipeline smoke: world=$WORLD detector=$DETECTOR slam=$SLAM rviz=$RVIZ duration=${DURATION_SEC}s build=$BUILD"

if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  fail "missing /opt/ros/jazzy/setup.bash"
fi

source_setup /opt/ros/jazzy/setup.bash

if [[ "$BUILD" == "true" ]]; then
  log "Building ROS workspace"
  (
    cd "$WS_ROOT"
    colcon build --symlink-install
  ) >"$LOG_DIR/colcon_build.log" 2>&1 || fail "colcon build failed; see $LOG_DIR/colcon_build.log"
fi

if [[ -f "$WS_ROOT/install/setup.bash" ]]; then
  source_setup "$WS_ROOT/install/setup.bash"
else
  fail "missing $WS_ROOT/install/setup.bash; run with --build true or build the workspace first"
fi

launch_cmd=(
  ros2 launch monolidar_25d_bringup full_sim.launch.py
  "world:=$WORLD"
  "detector_mode:=$DETECTOR"
  "slam_mode:=$SLAM"
  "rviz:=$RVIZ"
  "use_sim_time:=true"
)
printf '%q ' "${launch_cmd[@]}" >"$LOG_DIR/launch_command.txt"
printf '\n' >>"$LOG_DIR/launch_command.txt"

log "Launching full_sim.launch.py"
setsid bash -c 'cd "$1"; shift; exec "$@"' bash "$WS_ROOT" "${launch_cmd[@]}" \
  >"$LOG_DIR/full_sim.launch.log" 2>&1 &
LAUNCH_PID=$!
log "Launch PID: $LAUNCH_PID"

required_topics=(
  /clock
  /tf
  /tf_static
  /scan
  /imu/data
  /camera/image_raw
  /camera/camera_info
)

if [[ "$DETECTOR" != "none" ]]; then
  required_topics+=(/detections)
fi

if [[ "$DETECTOR" == "oracle" || "$DETECTOR" == "color" ]]; then
  required_topics+=(
    /semantic_observations
    /semantic_objects
    /semantic_markers
    /semantic_25d_markers
    /semantic_25d_points
  )
fi

wait_args=(--timeout-sec "$TOPIC_TIMEOUT_SEC")
for topic in "${required_topics[@]}"; do
  wait_args+=(--topic "$topic")
done

log "Waiting for required topics"
if ! python3 "$REPO_ROOT/scripts/wait_for_ros_topics.py" "${wait_args[@]}" \
  >"$LOG_DIR/topic_wait.log" 2>&1; then
  log "Required topic wait failed. Captured topic wait output:"
  sed -n '1,220p' "$LOG_DIR/topic_wait.log" | tee -a "$RUN_LOG"
  fail "required topics did not appear"
fi
sed -n '1,220p' "$LOG_DIR/topic_wait.log" >>"$RUN_LOG"

echo_field_for_topic() {
  local topic="$1"
  case "$topic" in
    /clock|/tf|/tf_static|/semantic_markers|/semantic_25d_markers)
      echo ""
      ;;
    *)
      echo "header"
      ;;
  esac
}

echo_topic_once() {
  local topic="$1"
  local field
  local file
  local cmd
  field="$(echo_field_for_topic "$topic")"
  file="$LOG_DIR/echo/$(sanitize_topic "$topic").txt"
  cmd=(
    ros2 topic echo
    --once
    --timeout "$ECHO_TIMEOUT_SEC"
    --qos-reliability best_available
    --qos-durability best_available
    --truncate-length 80
    --no-arr
  )
  if [[ -n "$field" ]]; then
    cmd+=(--field "$field")
  fi
  cmd+=("$topic")

  if "${cmd[@]}" >"$file" 2>&1; then
    log "Captured one message from $topic -> $file"
  else
    log "WARNING: could not capture one message from $topic within ${ECHO_TIMEOUT_SEC}s; see $file"
  fi
}

log "Capturing one message from required topics when available"
for topic in "${required_topics[@]}"; do
  echo_topic_once "$topic"
done

log "Holding launch for ${DURATION_SEC}s"
sleep "$DURATION_SEC"

if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
  fail "full_sim.launch.py exited before smoke duration completed; see $LOG_DIR/full_sim.launch.log"
fi

log "Smoke completed"

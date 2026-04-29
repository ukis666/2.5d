#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
VENV_PATH="${YOLO_VENV_PATH:-${REPO_ROOT}/.venv_yolo}"
VENV_PYTHON="${VENV_PATH}/bin/python"

DATA=""
MODEL="yolov8n.pt"
EPOCHS="50"
IMGSZ="640"
DEVICE="cpu"
PROJECT="runs/yolo_2_5d"
NAME="sim_finetune"

usage() {
  cat <<EOF
Usage: $0 --data datasets/.../data.yaml [options]

Required:
  --data PATH        YOLO data.yaml exported from Gazebo synthetic data.

Options:
  --model VALUE      YOLO seed model or model YAML (default: yolov8n.pt).
  --epochs N         Training epochs (default: 50).
  --imgsz N          Image size (default: 640).
  --device VALUE     Ultralytics device, for example cpu or 0 (default: cpu).
  --project PATH     Output project directory (default: runs/yolo_2_5d).
  --name VALUE       Ultralytics run name (default: sim_finetune).
EOF
}

repo_path() {
  local value="$1"
  if [[ "${value}" = /* ]]; then
    printf '%s\n' "${value}"
  else
    printf '%s\n' "${REPO_ROOT}/${value}"
  fi
}

model_arg() {
  local value="$1"
  if [[ "${value}" = /* ]]; then
    printf '%s\n' "${value}"
  elif [[ -f "${REPO_ROOT}/${value}" ]]; then
    printf '%s\n' "${REPO_ROOT}/${value}"
  else
    printf '%s\n' "${value}"
  fi
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --data)
      DATA="${2:-}"
      shift 2
      ;;
    --model)
      MODEL="${2:-}"
      shift 2
      ;;
    --epochs)
      EPOCHS="${2:-}"
      shift 2
      ;;
    --imgsz)
      IMGSZ="${2:-}"
      shift 2
      ;;
    --device)
      DEVICE="${2:-}"
      shift 2
      ;;
    --project)
      PROJECT="${2:-}"
      shift 2
      ;;
    --name)
      NAME="${2:-}"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "Unknown argument: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

if [[ -z "${DATA}" ]]; then
  echo "Missing required --data datasets/.../data.yaml" >&2
  usage >&2
  exit 2
fi

if [[ ! -x "${VENV_PYTHON}" ]]; then
  echo "Missing YOLO venv at ${VENV_PATH}; run tools/yolo/create_yolo_venv.sh first." >&2
  exit 2
fi

DATA_PATH="$(repo_path "${DATA}")"
PROJECT_PATH="$(repo_path "${PROJECT}")"
MODEL_VALUE="$(model_arg "${MODEL}")"

if [[ ! -f "${DATA_PATH}" ]]; then
  echo "Dataset YAML does not exist: ${DATA_PATH}" >&2
  exit 2
fi

mkdir -p "${PROJECT_PATH}"

export YOLO_DATA_PATH="${DATA_PATH}"
export YOLO_MODEL_VALUE="${MODEL_VALUE}"
export YOLO_EPOCHS="${EPOCHS}"
export YOLO_IMGSZ="${IMGSZ}"
export YOLO_DEVICE="${DEVICE}"
export YOLO_PROJECT="${PROJECT_PATH}"
export YOLO_NAME="${NAME}"

"${VENV_PYTHON}" - <<'PY'
import os
from ultralytics import YOLO

model = YOLO(os.environ["YOLO_MODEL_VALUE"])
results = model.train(
    data=os.environ["YOLO_DATA_PATH"],
    epochs=int(os.environ["YOLO_EPOCHS"]),
    imgsz=int(os.environ["YOLO_IMGSZ"]),
    device=os.environ["YOLO_DEVICE"],
    project=os.environ["YOLO_PROJECT"],
    name=os.environ["YOLO_NAME"],
    exist_ok=True,
)
print(f"YOLO training complete: {results.save_dir}")
PY

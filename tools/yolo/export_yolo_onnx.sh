#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
VENV_PATH="${YOLO_VENV_PATH:-${REPO_ROOT}/.venv_yolo}"
VENV_PYTHON="${VENV_PATH}/bin/python"

MODEL="runs/yolo_2_5d/sim_finetune/weights/best.pt"
OUTPUT="models/yolo/monolidar_yolo_sim.onnx"
IMGSZ="640"
DEVICE="cpu"
OPSET="12"
SIMPLIFY="true"

usage() {
  cat <<EOF
Usage: $0 [options]

Options:
  --model PATH       Trained YOLO .pt file (default: ${MODEL}).
  --output PATH      ONNX output path (default: ${OUTPUT}).
  --imgsz N          Export image size (default: ${IMGSZ}).
  --device VALUE     Ultralytics device, for example cpu or 0 (default: cpu).
  --opset N          ONNX opset (default: ${OPSET}).
  --simplify BOOL    true or false (default: ${SIMPLIFY}).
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

while [[ $# -gt 0 ]]; do
  case "$1" in
    --model)
      MODEL="${2:-}"
      shift 2
      ;;
    --output)
      OUTPUT="${2:-}"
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
    --opset)
      OPSET="${2:-}"
      shift 2
      ;;
    --simplify)
      SIMPLIFY="${2:-}"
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

if [[ ! -x "${VENV_PYTHON}" ]]; then
  echo "Missing YOLO venv at ${VENV_PATH}; run tools/yolo/create_yolo_venv.sh first." >&2
  exit 2
fi

MODEL_PATH="$(repo_path "${MODEL}")"
OUTPUT_PATH="$(repo_path "${OUTPUT}")"

if [[ ! -f "${MODEL_PATH}" ]]; then
  echo "Model file does not exist: ${MODEL_PATH}" >&2
  exit 2
fi

case "${SIMPLIFY}" in
  true|false) ;;
  *)
    echo "--simplify must be true or false" >&2
    exit 2
    ;;
esac

mkdir -p "$(dirname "${OUTPUT_PATH}")"

export YOLO_MODEL_PATH="${MODEL_PATH}"
export YOLO_OUTPUT_PATH="${OUTPUT_PATH}"
export YOLO_IMGSZ="${IMGSZ}"
export YOLO_DEVICE="${DEVICE}"
export YOLO_OPSET="${OPSET}"
export YOLO_SIMPLIFY="${SIMPLIFY}"

"${VENV_PYTHON}" - <<'PY'
import os
import shutil
from pathlib import Path
from ultralytics import YOLO

model_path = Path(os.environ["YOLO_MODEL_PATH"])
output_path = Path(os.environ["YOLO_OUTPUT_PATH"])
simplify = os.environ["YOLO_SIMPLIFY"].lower() == "true"

model = YOLO(str(model_path))
exported = model.export(
    format="onnx",
    imgsz=int(os.environ["YOLO_IMGSZ"]),
    device=os.environ["YOLO_DEVICE"],
    opset=int(os.environ["YOLO_OPSET"]),
    simplify=simplify,
)
exported_path = Path(exported)
if not exported_path.is_absolute():
    exported_path = model_path.parent / exported_path

output_path.parent.mkdir(parents=True, exist_ok=True)
if exported_path.resolve() != output_path.resolve():
    shutil.copy2(exported_path, output_path)

print(f"Exported ONNX model: {output_path}")
PY

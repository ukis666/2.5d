#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
VENV_PATH="${YOLO_VENV_PATH:-${REPO_ROOT}/.venv_yolo}"
REQUIREMENTS="${SCRIPT_DIR}/requirements-yolo.txt"

if [[ ! -f "${REQUIREMENTS}" ]]; then
  echo "Missing requirements file: ${REQUIREMENTS}" >&2
  exit 2
fi

python3 -m venv "${VENV_PATH}"

VENV_PYTHON="${VENV_PATH}/bin/python"
if [[ ! -x "${VENV_PYTHON}" ]]; then
  echo "Failed to create venv Python at ${VENV_PYTHON}" >&2
  exit 2
fi

"${VENV_PYTHON}" -m pip install --upgrade pip setuptools wheel
"${VENV_PYTHON}" -m pip install -r "${REQUIREMENTS}"

cat <<EOF
Created isolated YOLO venv:
  ${VENV_PATH}

This venv is separate from ROS 2. Do not source it in ROS terminals unless you
explicitly intend to run the offline YOLO tooling.

To run training/export scripts, call them directly; they use:
  ${VENV_PYTHON}
EOF

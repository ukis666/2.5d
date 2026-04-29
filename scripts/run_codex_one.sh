#!/usr/bin/env bash
set -euo pipefail
# Convenience wrapper: run one sprint by number.
if [[ $# -lt 1 ]]; then
  echo "Usage: scripts/run_codex_one.sh NN [extra run_codex_chain.sh args...]" >&2
  echo "Example: scripts/run_codex_one.sh 03 --repo \"/home/uki/Masaüstü/2.5d\"" >&2
  exit 2
fi
N="$1"
shift
"$(dirname "$0")/run_codex_chain.sh" --only "$N" "$@"

#!/usr/bin/env bash
set -euo pipefail
# Runs the critical sequence only:
# 00 audit, 01 controlled worlds, 02 oracle detector, 03 semantic fusion.
"$(dirname "$0")/run_codex_chain.sh" --from 00 --to 03 "$@"

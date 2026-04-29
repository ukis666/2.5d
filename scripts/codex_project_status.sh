#!/usr/bin/env bash
set -euo pipefail
REPO="${1:-/home/uki/Masaüstü/2.5d}"
cd "$REPO"

echo "== git branch =="
git branch --show-current || true

echo
echo "== git status =="
git status --short || true

echo
echo "== recent commits =="
git --no-pager log --oneline -n 15 || true

echo
echo "== latest codex logs =="
if [[ -d .codex/logs ]]; then
  find .codex/logs -type f | sort | tail -30
else
  echo "No .codex/logs directory."
fi

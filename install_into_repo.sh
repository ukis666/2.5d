#!/usr/bin/env bash
set -euo pipefail

SRC_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEST="${1:-/home/uki/Masaüstü/2.5d}"

if [[ ! -d "$DEST" ]]; then
  echo "[ERROR] Destination repo does not exist: $DEST" >&2
  exit 1
fi

echo "[INFO] Installing Codex automation files into: $DEST"
rsync -av \
  --exclude '.git' \
  "$SRC_DIR/" "$DEST/"

chmod +x "$DEST/scripts/run_codex_chain.sh" \
         "$DEST/scripts/run_codex_one.sh" \
         "$DEST/scripts/run_codex_critical_first.sh" \
         "$DEST/scripts/codex_project_status.sh"

echo "[DONE] Installed."
echo "Next:"
echo "  cd \"$DEST\""
echo "  scripts/run_codex_chain.sh --dry-run --to 03"
echo "  scripts/run_codex_critical_first.sh"

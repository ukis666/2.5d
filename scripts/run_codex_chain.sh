#!/usr/bin/env bash
set -euo pipefail

DEFAULT_REPO="/home/uki/Masaüstü/2.5d"
REPO="$DEFAULT_REPO"
PROMPT_DIR=""
FROM_PROMPT="00"
TO_PROMPT="12"
ONLY_PROMPT=""
DRY_RUN=0
NETWORK=1
EXTRA_CODEX_ARGS=()

usage() {
  cat <<'EOF'
Usage:
  scripts/run_codex_chain.sh [options]

Options:
  --repo PATH          Repository path. Default: /home/uki/Masaüstü/2.5d
  --from NN           First prompt number, e.g. 00, 01, 03. Default: 00
  --to NN             Last prompt number, e.g. 03, 12. Default: 12
  --only NN           Run only one prompt number.
  --prompt-dir PATH   Prompt directory. Default: <repo>/.codex/prompts
  --no-network        Do not pass sandbox_workspace_write.network_access=true
  --dry-run           Print selected prompts without running Codex.
  --help              Show this help.

Environment:
  CODEX_MODEL         Optional model override, e.g. gpt-5.5
  CODEX_EXTRA_ARGS    Optional extra raw arguments string appended to codex exec.

Examples:
  scripts/run_codex_chain.sh --repo "/home/uki/Masaüstü/2.5d" --to 03
  scripts/run_codex_chain.sh --only 03
  CODEX_MODEL=gpt-5.5 scripts/run_codex_chain.sh --from 01 --to 03
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --repo) REPO="$2"; shift 2 ;;
    --from) FROM_PROMPT="$2"; shift 2 ;;
    --to) TO_PROMPT="$2"; shift 2 ;;
    --only) ONLY_PROMPT="$2"; shift 2 ;;
    --prompt-dir) PROMPT_DIR="$2"; shift 2 ;;
    --no-network) NETWORK=0; shift ;;
    --dry-run) DRY_RUN=1; shift ;;
    --help|-h) usage; exit 0 ;;
    *) echo "[ERROR] Unknown argument: $1" >&2; usage; exit 2 ;;
  esac
done

if [[ -z "$PROMPT_DIR" ]]; then
  PROMPT_DIR="$REPO/.codex/prompts"
fi

Preamble="$REPO/.codex/AUTOMATION_PREAMBLE.md"
LOG_DIR="$REPO/.codex/logs"
RUN_ID="$(date +%Y%m%d_%H%M%S)"
RUN_LOG_DIR="$LOG_DIR/run_$RUN_ID"
mkdir -p "$RUN_LOG_DIR"

if ! command -v codex >/dev/null 2>&1; then
  echo "[ERROR] codex CLI not found. Install/login first, then rerun." >&2
  exit 127
fi

if [[ ! -d "$REPO" ]]; then
  echo "[ERROR] Repository path not found: $REPO" >&2
  exit 1
fi

if [[ ! -d "$PROMPT_DIR" ]]; then
  echo "[ERROR] Prompt directory not found: $PROMPT_DIR" >&2
  exit 1
fi

if [[ ! -f "$Preamble" ]]; then
  echo "[ERROR] Missing preamble: $Preamble" >&2
  exit 1
fi

cd "$REPO"

if git rev-parse --is-inside-work-tree >/dev/null 2>&1; then
  echo "[INFO] Git branch before run:" | tee "$RUN_LOG_DIR/git_before.txt"
  git branch --show-current | tee -a "$RUN_LOG_DIR/git_before.txt" || true
  echo "[INFO] Git status before run:" | tee -a "$RUN_LOG_DIR/git_before.txt"
  git status --short | tee -a "$RUN_LOG_DIR/git_before.txt" || true
fi

mapfile -t ALL_PROMPTS < <(find "$PROMPT_DIR" -maxdepth 1 -type f -name '*.md' | sort)

SELECTED=()
for p in "${ALL_PROMPTS[@]}"; do
  base="$(basename "$p")"
  num="${base:0:2}"
  if [[ -n "$ONLY_PROMPT" ]]; then
    [[ "$num" == "$ONLY_PROMPT" ]] && SELECTED+=("$p")
  else
    [[ "$num" < "$FROM_PROMPT" ]] && continue
    [[ "$num" > "$TO_PROMPT" ]] && continue
    SELECTED+=("$p")
  fi
done

if [[ ${#SELECTED[@]} -eq 0 ]]; then
  echo "[ERROR] No prompts selected. Check --from/--to/--only." >&2
  exit 1
fi

echo "[INFO] Repo: $REPO"
echo "[INFO] Prompt dir: $PROMPT_DIR"
echo "[INFO] Run log dir: $RUN_LOG_DIR"
echo "[INFO] Selected prompts:"
printf '  - %s\n' "${SELECTED[@]##*/}"

if [[ "$DRY_RUN" -eq 1 ]]; then
  exit 0
fi

CODEX_BASE_ARGS=(
  exec
  --cd "$REPO"
  --ask-for-approval never
  --sandbox workspace-write
)

if [[ "$NETWORK" -eq 1 ]]; then
  CODEX_BASE_ARGS+=(-c sandbox_workspace_write.network_access=true)
fi

if [[ -n "${CODEX_MODEL:-}" ]]; then
  CODEX_BASE_ARGS+=(--model "$CODEX_MODEL")
fi

# Optional raw extra args. Intentionally split by shell words.
if [[ -n "${CODEX_EXTRA_ARGS:-}" ]]; then
  # shellcheck disable=SC2206
  EXTRA_CODEX_ARGS=(${CODEX_EXTRA_ARGS})
fi

for prompt_file in "${SELECTED[@]}"; do
  prompt_name="$(basename "$prompt_file" .md)"
  combined="$RUN_LOG_DIR/${prompt_name}.combined_prompt.md"
  log="$RUN_LOG_DIR/${prompt_name}.codex.log"
  status="$RUN_LOG_DIR/${prompt_name}.git_status.txt"

  {
    cat "$Preamble"
    printf '\n\n# CURRENT SPRINT PROMPT\n\n'
    cat "$prompt_file"
  } > "$combined"

  echo
  echo "============================================================"
  echo "[RUNNING] $prompt_name"
  echo "============================================================"

  set +e
  codex "${CODEX_BASE_ARGS[@]}" "${EXTRA_CODEX_ARGS[@]}" "$(cat "$combined")" 2>&1 | tee "$log"
  rc=${PIPESTATUS[0]}
  set -e

  if git rev-parse --is-inside-work-tree >/dev/null 2>&1; then
    git status --short | tee "$status" || true
  fi

  if [[ "$rc" -ne 0 ]]; then
    echo "[ERROR] Codex failed on $prompt_name with exit code $rc"
    echo "[ERROR] See log: $log"
    exit "$rc"
  fi

  echo "[DONE] $prompt_name"
done

echo
echo "[DONE] All selected prompts completed."
echo "[INFO] Logs: $RUN_LOG_DIR"

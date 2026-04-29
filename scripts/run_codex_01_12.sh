#!/usr/bin/env bash
set -euo pipefail

REPO="/home/uki/Masaüstü/2.5d"
PROMPT_DIR="$REPO/.codex/prompts"
PREAMBLE="$REPO/.codex/AUTOMATION_PREAMBLE.md"
RUN_ID="$(date +%Y%m%d_%H%M%S)"
LOG_DIR="$REPO/.codex/logs/run_01_12_$RUN_ID"

mkdir -p "$LOG_DIR"
cd "$REPO"

echo "[INFO] Repo: $REPO"
echo "[INFO] Prompt dir: $PROMPT_DIR"
echo "[INFO] Log dir: $LOG_DIR"
echo "[INFO] PROMPT 0 skipped. Running PROMPT 01 -> PROMPT 12."
echo

echo "[INFO] Git branch:"
git branch --show-current || true

echo
echo "[INFO] Git status before run:"
git status --short || true
echo

for n in $(seq -w 1 12); do
    prompt_file="$(find "$PROMPT_DIR" -maxdepth 1 -type f -name "${n}_*.md" | sort | head -n 1)"

    if [ -z "${prompt_file:-}" ]; then
        echo "[ERROR] Prompt file for ${n} not found in $PROMPT_DIR"
        exit 1
    fi

    prompt_name="$(basename "$prompt_file" .md)"
    combined_prompt="$LOG_DIR/${prompt_name}.combined_prompt.md"
    log_file="$LOG_DIR/${prompt_name}.log"
    status_file="$LOG_DIR/${prompt_name}.gitstatus.txt"

    {
        if [ -f "$PREAMBLE" ]; then
            cat "$PREAMBLE"
            printf "\n\n"
        fi

        cat <<'PROMPT_RULES'

Additional non-interactive execution rules:
- Do not ask the user to choose between alternatives.
- Do not stop for clarification.
- Make the best engineering decision yourself and proceed.
- If information is missing, make a reasonable assumption, document it, and continue.
- Do not present numbered options to the user.
- Implement, build, test, and summarize changed files.
- Keep ROS 2 Jazzy compatibility.
- Prefer C++ for core ROS 2 nodes.
- Python is acceptable for simulation-only detector/oracle/helper nodes.
- Do not use global pip.
- Do not rewrite the whole repository.
- Do not remove existing working launch flow.
- Do not fake final research results.
- Ground truth is allowed only in evaluation nodes or explicit oracle debug mode.
- Every sprint must end with colcon build if feasible.
- Every scientific module must expose debug topics or diagnostics.

PROMPT_RULES

        cat "$prompt_file"
    } > "$combined_prompt"

    echo
    echo "============================================================"
    echo "[RUNNING] PROMPT $n: $prompt_name"
    echo "============================================================"
    echo "[INFO] Prompt file: $prompt_file"
    echo "[INFO] Combined prompt: $combined_prompt"
    echo "[INFO] Log file: $log_file"
    echo

    codex exec \
        --cd "$REPO" \
        --full-auto \
        --sandbox workspace-write \
        --config sandbox_workspace_write.network_access=true \
        - \
        < "$combined_prompt" \
        2>&1 | tee "$log_file"

    echo
    echo "[INFO] Git status after PROMPT $n:"
    git status --short | tee "$status_file"

    echo
    echo "[INFO] Finished PROMPT $n: $prompt_name"
done

echo
echo "============================================================"
echo "[DONE] PROMPT 01 -> PROMPT 12 chain completed."
echo "============================================================"
echo
echo "[INFO] Final git status:"
git status --short || true

echo
echo "[INFO] Logs:"
echo "$LOG_DIR"

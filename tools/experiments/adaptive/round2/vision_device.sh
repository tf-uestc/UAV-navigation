#!/usr/bin/env bash
# Launch from the existing Jetson simulation build root. No vehicle interfaces.
set +x
set -eo pipefail
umask 077
base="$(pwd -P)"
dst="$base/round2-v"
test -d "$dst"
test -f "$base/budget.jsonl"
test ! -e "$dst/provider.jsonl"
test ! -e "$dst/results.jsonl"
test ! -e "$base/pause"
test ! -e "$dst/pause"
test "$(sha256sum "$dst/vision_checked.py" | cut -d' ' -f1)" = "$1"
(
  source "$base/runtime.env"
  set -a
  source "$UAV_SECRET_ENV"
  set +a
  test -n "$VLM_API_KEY"
  export VLM_MODEL=qwen3.8-omni-flash
  export PHASE2_CALL_LEDGER="$dst/provider.jsonl" PHASE2_CALL_LIMIT=112
  export UAV_SIM_BUDGET_FILE="$base/budget.jsonl"
  export PYTHONPATH="$base/project/tools/phase2/trial_meter:$base/latest"
  export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
  set -C
  : >"$PHASE2_CALL_LEDGER"
  /usr/bin/python3 "$dst/vision_checked.py" run "$dst/plan.json" --seal "$2" --root "$base/replay-a4" \
    --out "$dst/results.jsonl" --requests "$3" >"$dst/status.txt" 2>"$dst/errors.txt"
) >/dev/null 2>&1
tail -n 1 "$dst/status.txt"

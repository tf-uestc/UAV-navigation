#!/usr/bin/env bash
# Only run after separate authorization for a new paid session.
set -eu
: "${UAV_ON_KEY_FILE:?Private key file required}" "${DATA:?annotation root}" "${ENGINE:?UE executable}"
: "${SETTINGS:?settings.json}" "${OUT:?new absolute output directory}"
export UAV_ON_KEY_FILE
export UAV_ON_REVISION="$(git rev-parse HEAD)"
test -z "$(git status --porcelain --untracked-files=no)" || { echo "freeze tracked changes first"; exit 2; }
export PYTHONUTF8=1
if [ "$#" -gt 1 ] || { [ "$#" -eq 1 ] && [ "$1" != --resume ]; }; then exit 2; fi
python3 tools/experiments/adaptive/online.py check --data "$DATA" --out "$OUT"
rc=0
python3 run.py --platform airsim --scene CabinLake --data "$DATA" --mode official4 --tasks 51 \
    --model qwen3.8-omni-flash --workers 3 --schedule dynamic --variants B0 B9 B8 --seed 42 \
    --call-limit 32 --max-actions 150 --cores "${CORES:-12}" --port 41451 --out "$OUT" \
    --ue-user "${UE_USER:-uavsim}" --ue-bin "$ENGINE" --ue-settings "$SETTINGS" "$@" || rc=$?
if [ -s "$OUT/trials.csv" ]; then
    python3 tools/experiments/adaptive/online.py audit --campaign "$OUT" --out "$OUT/report" || rc=1
else
    rc=1
fi
exit "$rc"

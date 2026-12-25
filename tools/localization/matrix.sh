#!/bin/bash
# Cold-start, paired Gazebo runs. This script never starts a hardware controller.
set -euo pipefail
group=${1:?L0,L1,L2,L3}
out=${2:?new absolute directory}
case "${3:-both}" in
 both) seeds=(241 242);;
 --left-only) seeds=(241);;
 *) exit 2;;
esac
case "$group" in
 L0) flags=();;
 L1) flags=(--localization mavros);;
 L2) flags=(--localization fast_livo);;
 L3) flags=(--localization fast_livo --camera d435i);;
 *) exit 2;;
esac
test "${out:0:1}" = /
export UAV_RUNTIME_CONFIG="${PHASE2_SITL_INSTALL:?}/runtime.env" UAV_GUI=0
entry="$PHASE2_SITL_INSTALL/UAV-navigation/tools/deployment/uav_runtime.sh"
cd "$PHASE2_SITL_INSTALL/UAV-navigation"
if pgrep -x 'gzserver|px4|rosmaster|mavros_node|fastlivo_mappin' >/dev/null; then
  echo "Start with idle SITL" >&2; exit 2
fi
mkdir -m 700 "$out"
git rev-parse HEAD > "$out/commit"
bash "$entry" check > "$out/check.json"
for scene in warehouse two_room_backpacks; do
 for seed in "${seeds[@]}"; do
  if [[ "$seed" = 241 ]]; then extra=(); side=left; else extra=(--mirror); side=right; fi
  key="$scene-$seed"
  d="$out/$scene/A/clear-$side/seed-$seed"
  echo "$(date -Is) begin $key"
  start=$(date +%s)
  monitor=""
  if command -v tegrastats >/dev/null; then
    tegrastats --interval 1000 >"$out/$key.stats" 2>&1 &
    monitor=$!
  fi
  rc=0
  python3 -u run.py --platform gazebo --scene "$scene" --policy A --out "$out" \
     --condition clear --seed "$seed" --tasks 1 --call-limit 32 "${extra[@]}" "${flags[@]}" \
     >"$out/$key.log" 2>&1 || rc=$?
  if test -n "$monitor"; then kill -TERM "$monitor" 2>/dev/null || true; wait "$monitor" || true; fi
  echo "$rc" > "$out/$key.rc"
  echo "$(($(date +%s)-start))" > "$out/$key.seconds"
  echo "$(date -Is) end $key $rc $(($(date +%s)-start))"
  grep -q 'landed and disarmed' "$d/ground.txt"
  test -s "$d/run/flight.json" && test -s "$d/physics-contacts.json" && test -s "$d/provider.jsonl" || exit 3
  if test "$scene" = two_room_backpacks; then
    python3 - "$d" "$side" "$seed" "$rc" <<'PY'
from pathlib import Path
import json, sys
from benchmarks.gazebo.backpack_grade import score
d=Path(sys.argv[1])
result=score(d,'A','clear',sys.argv[2],int(sys.argv[3]),int(sys.argv[4]))
(d/'grade.json').write_text(json.dumps(result,indent=2))
PY
  fi
 done
done
bash "$entry" stop
echo "$(date -Is) complete $group"

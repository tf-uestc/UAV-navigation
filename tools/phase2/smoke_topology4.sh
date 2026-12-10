#!/usr/bin/env bash
# Fourth smoke round: rebuilt T4 (alcove) + T3 near F, after core self-recovery fix.
set -uo pipefail
export PHASE2_SITL_INSTALL=/home/nx206/.local/share/uav-sim
cd /home/nx206/UAV-navigation-sitl-unified/tools/phase2 || exit 1
R=/home/nx206/.local/share/uav-sim/trials/smoke-topology4
mkdir -p "$R"
: > "$R/smoke-progress.txt"
run(){
  name="$1"; scene="$2"; cond="$3"; pol="$4"
  /usr/bin/python3 experiment.py "$R/$name" --policy "$pol" --scene "$scene" --condition "$cond" --seed 20261210 >"$R/$name.wrapper.log" 2>&1
  rc=$?
  echo "$name exit=$rc" >> "$R/smoke-progress.txt"
  /usr/bin/python3 - "$R/$name" "$pol" "$cond" "$scene" "$rc" <<'PY' >> "$R/smoke-progress.txt" 2>&1
import sys, json
from pathlib import Path
sys.path.insert(0, ".")
from backpack_grade import score
folder, pol, cond, scene, rc = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4], int(sys.argv[5])
d = score(Path(folder), pol, cond, "left", 20261210, rc, scene=scene)
r = d["row"]
print("GRADE", folder.split("/")[-1], r["status"], r["success"], r["reason"],
      "elapsed", r["elapsed_s"], "calls", r["vlm_calls"], "path", r["path_length_m"])
Path(folder + ".grade.json").write_text(json.dumps(d, indent=1))
PY
}
run t4high-A blind_corner_backpacks high A
run t4high-G blind_corner_backpacks high G
run t4low-G blind_corner_backpacks low G
run t3near-F same_room_backpacks near F
echo SMOKE4_ALL_DONE >> "$R/smoke-progress.txt"
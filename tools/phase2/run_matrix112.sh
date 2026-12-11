#!/usr/bin/env bash
# Freeze and run the 112-trial paired A-G matrix on the Jetson SITL (sitl branch).
set -uo pipefail
B=/home/nx206/.local/share/uav-sim
export PHASE2_SITL_INSTALL=$B
cd /home/nx206/UAV-navigation-sitl-unified/tools/phase2 || exit 1
set -a; source "$B/runtime.env"; set +a
R=$B/trials/matrix112-formal
mkdir -p "$R"
QUAL=$(ls "$B"/trials/*/qualification.json 2>/dev/null | head -1)
if [ -z "$QUAL" ]; then echo "no qualification json found" >> "$R/matrix-progress.txt"; exit 1; fi
echo "QUAL=$QUAL MODEL=$VLM_MODEL" >> "$R/matrix-progress.txt"
/usr/bin/python3 backpack_matrix.py "$R" matrix112-plan.json "$QUAL" >>"$R/matrix.log" 2>&1
echo "MATRIX_EXIT=$?" >> "$R/matrix-progress.txt"
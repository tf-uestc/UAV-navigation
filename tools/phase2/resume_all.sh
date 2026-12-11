#!/usr/bin/env bash
# One-shot resume on the Jetson once SSH access is restored:
# assumes staging files already copied into tools/phase2 and committed.
set -uo pipefail
B=/home/nx206/.local/share/uav-sim
export PHASE2_SITL_INSTALL=$B
cd /home/nx206/UAV-navigation-sitl-unified/tools/phase2 || exit 1
R=$B/trials
bash smoke_topology5.sh           # T4 widened doorway + relaxed entered; inspect smoke-topology5/smoke-progress.txt
bash run_matrix112.sh             # 112 paired trials, resume + infra retry + core self-recovery
/usr/bin/python3 analyze_matrix.py "$R/matrix112-formal"
/usr/bin/python3 report_matrix112.py "$R/matrix112-formal"
echo RESUME_ALL_DONE
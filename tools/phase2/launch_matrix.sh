#!/usr/bin/env bash
# Detached launcher so the matrix survives SSH session limits.
cd /home/nx206/UAV-navigation-sitl-unified/tools/phase2 || exit 1
setsid nohup bash run_matrix112.sh >/home/nx206/.local/share/uav-sim/trials/matrix112.log 2>&1 </dev/null &
sleep 3
echo DETACHED_LAUNCHED
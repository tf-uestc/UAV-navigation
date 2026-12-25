#!/bin/bash
# Only writes a new simulation overlay, never sources the real aircraft stack.
set -eo pipefail
x=${PHASE2_SITL_INSTALL:?select an isolated installation}
p=$(cd "$(dirname "$0")/../.." && pwd)
b=${SITL_BASE:-"$HOME/.local/share/uav-sim"}
export LIVOX_WORKSPACE=${LIVOX_WORKSPACE:-"$HOME/UAV_control"}
test -f "$b/runtime.env"
test ! "$x" -ef "$b"
mkdir -p "$x"
if test ! -e "$x/UAV-navigation"; then ln -s "$p" "$x/UAV-navigation"; fi
test "$x/UAV-navigation" -ef "$p"
if ! test -e "$x/runtime.env"; then
  {
    printf 'source %q\n' "$b/runtime.env"
    printf 'export UAV_RUNTIME_HOME=%q\n' "$x"
    printf 'export UAV_PROJECT_DIR=%q\n' "$p"
    printf 'export LIVOX_WORKSPACE=%q\n' "$LIVOX_WORKSPACE"
    echo 'export UAV_ROOT="$UAV_RUNTIME_HOME" UAV_GUI=0'
    echo 'export UAV_RUNTIME_CONFIG="$UAV_ROOT/runtime.env"'
    echo 'export UAV_BUSINESS_INSTALL="$UAV_ROOT/business-install"'
    echo 'export UAV_BUSINESS_SETUP="$UAV_BUSINESS_INSTALL/setup.bash"'
  } > "$x/runtime.env"
  chmod 600 "$x/runtime.env"
fi
source "$x/runtime.env"
test "$UAV_RUNTIME_HOME" -ef "$x"
source /opt/ros/noetic/setup.bash
if ! test -s "$x/scan.csv"; then
  curl -fLsS --max-time 90 https://raw.githubusercontent.com/Livox-SDK/livox_laser_simulation/main/scan_mode/mid360.csv -o "$x/scan.csv"
fi
cmake -S "$p/simulation/localization" -B "$x/plugin" -DCMAKE_BUILD_TYPE=Release
cmake --build "$x/plugin" -j2
source "$UAV_EGO_SETUP"
cd "$p/ws"
catkin_make --build "$x/business-build" install -j3 -l4 \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCATKIN_DEVEL_PREFIX="$x/business-devel" \
  -DCMAKE_INSTALL_PREFIX="$x/business-install"
bash "$p/tools/deployment/uav_runtime.sh" check

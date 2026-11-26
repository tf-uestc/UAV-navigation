#!/usr/bin/env bash
# Experiment wrapper for the existing install06 Gazebo SITL fixture on AutoDL.
set -eo pipefail
proj="$(cd "$(dirname "$0")/../.." && pwd)"
build="${PHASE2_SITL_INSTALL:-/root/autodl-tmp/uav/validation/combined-20261126/install06}"
dest="${1:?new experiment directory}"
shift
mkdir "$dest"
export UAV_RUNTIME_CONFIG="$build/runtime.env"
entry="$build/UAV-navigation/tools/deployment/uav_runtime.sh"
export PATH=/usr/sbin:/usr/bin:/sbin:/bin
unset PYTHONHOME PYTHONPATH CMAKE_PREFIX_PATH ROS_PACKAGE_PATH
source /opt/ros/noetic/setup.bash
source "$build/business-install/setup.bash"
export ROS_MASTER_URI=http://127.0.0.1:11311 ROS_IP=127.0.0.1
ground() {
  timeout 6 rostopic echo -n1 /mavros/state | grep -q '^armed: False' &&
  timeout 6 rostopic echo -n1 /mavros/extended_state | grep -q '^landed_state: 1'
}
if ! ground; then echo 'Start only from a verified grounded Gazebo instance'; exit 1; fi
bash "$entry" stop >"$dest/stop.json"
bash "$entry" start >"$dest/start.json"
px4log="$(/usr/bin/python3 -c 'import json,sys,pathlib; print(pathlib.Path(json.load(open(sys.argv[1]))["owner"]["log"]).with_name("px4.log"))' "$dest/start.json")"
ready=0
for i in {1..90}; do if grep -q "Ready for takeoff" "$px4log"; then ready=1; break; fi; sleep 1; done
test "$ready" = 1
source "$build/runtime.env"
set -a
source "$UAV_SECRET_ENV"
set +a
case "${PHASE2_LAYOUT:-right}" in
  right) layout_args=(--held-out --mirror);;
  left) layout_args=(--held-out);;
  *) echo "Unknown experiment layout" >&2; exit 2;;
esac
printf "%s\n" "${PHASE2_LAYOUT:-right}" > "$dest/layout.txt"
/usr/bin/python3 "$proj/tools/phase2/install_scene.py" "${layout_args[@]}" >"$dest/world.log"
roslaunch uav_vln_bringup segment_verified.launch with_detector:=true standoff:=2.4 height:=1.6 require_known_space:=true require_sitl_heading:=true >"$dest/launch.log" 2>&1 &
launch=$!
contacts=""; images=""
cleanup() {
  trap - EXIT
  if ! ground; then
    bash "$entry" land >"$dest/cleanup-land.json" 2>&1 || true
    for i in {1..20}; do if ground; then break; fi; sleep 1; done
  fi
  if ground; then
    kill -TERM "$launch" 2>/dev/null || true
    wait "$launch" || true
    echo 'landed and disarmed' >"$dest/ground.txt"
  else
    echo 'Landing unconfirmed, leaving executor running' >&2
  fi
  for proc in "$contacts" "$images"; do if test -n "$proc"; then kill -TERM "$proc" 2>/dev/null || true; wait "$proc" || true; fi; done
}
trap cleanup EXIT
/usr/bin/python3 "$proj/tools/deployment/record_physics_contacts.py" --out "$dest" --model carton_shelf >"$dest/contact.log" 2>&1 &
contacts=$!
/usr/bin/python3 "$proj/tools/deployment/record_detection_frames.py" --out "$dest/detections" >"$dest/frames.log" 2>&1 &
images=$!
for i in {1..60}; do test -e "$dest/contacts-ready.json" && break; sleep .25; done
test -f "$dest/contacts-ready.json"
/usr/bin/python3 -u "$proj/tools/phase2/flight_trial.py" "$dest/run" "$@" >"$dest/trial.log" 2>&1

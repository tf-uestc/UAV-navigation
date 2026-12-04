#!/usr/bin/env bash
# Dedicated sensor-only Gazebo instance for paired comparisons, isolated from the flight stack.
set -eo pipefail
project="$(cd "$(dirname "$0")/../.." && pwd)"
output="${1:?output directory}"
shift
mkdir -p "$output"
source /opt/ros/noetic/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11423 GAZEBO_MASTER_URI=http://127.0.0.1:11424
export LD_LIBRARY_PATH="/usr/lib/x86_64-linux-gnu/gazebo-11/plugins:/opt/ros/noetic/lib:${LD_LIBRARY_PATH:-}"
export GAZEBO_PLUGIN_PATH="/opt/ros/noetic/lib:/usr/lib/x86_64-linux-gnu/gazebo-11/plugins:${GAZEBO_PLUGIN_PATH:-}"
export ROS_IP=127.0.0.1 DISPLAY=:1 XAUTHORITY=/root/.Xauthority GAZEBO_MODEL_DATABASE_URI=''
if rostopic list >/dev/null 2>&1; then echo 'Fixture master already in use' >&2; exit 1; fi
rooms=0
if [[ "${1:-}" == "--rooms" ]]; then
  rooms=1
  shift
  /usr/bin/python3 "$project/tools/phase2/room_world.py" generate "$output/fixture.world" "$@"
else
  /usr/bin/python3 "$project/tools/phase2/make_world.py" "$output/fixture.world" --fixture "$@"
fi
gz sdf -k "$output/fixture.world"
roscore -p 11423 >"$output/roscore.log" 2>&1 &
master=$!
server=''
cleanup() {
  if [[ -n "$server" ]]; then kill -TERM "$server" 2>/dev/null || true; fi
  kill -TERM "$master" 2>/dev/null || true
  wait "$master" 2>/dev/null || true
}
trap cleanup EXIT
for i in {1..30}; do if rostopic list >/dev/null 2>&1; then break; fi; sleep 1; done
rosparam set /use_sim_time true
/opt/VirtualGL/bin/vglrun -d egl0 gzserver --verbose -s libgazebo_ros_api_plugin.so "$output/fixture.world" >"$output/gazebo.log" 2>&1 &
server=$!
if [[ "$rooms" == 1 ]]; then
  /usr/bin/python3 "$project/tools/phase2/room_world.py" probe "$output" "$@"
  exit $?
fi
/usr/bin/python3 "$project/tools/phase2/capture_views.py" "$output/start"
/usr/bin/python3 "$project/tools/phase2/capture_views.py" "$output/north" --pose 2.9 3.75 1.65
/usr/bin/python3 "$project/tools/phase2/capture_views.py" "$output/south" --pose 2.9 -1.75 1.65

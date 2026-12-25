#!/usr/bin/env bash
# PX4 v1.14.0 + project RGB-D model; does not arm or command movement.
set -e -o pipefail
export PATH=/usr/sbin:/usr/bin:/sbin:/bin
unset PYTHONHOME PYTHONPATH
source /opt/ros/noetic/setup.bash
ROOT="${UAV_ROOT:-/root/autodl-tmp/uav}"
PROJECT="${UAV_PROJECT_DIR:-$ROOT/UAV-navigation}"
PX4="${PX4_AUTOPILOT_DIR:-$ROOT/PX4-Autopilot}"
OUT="${UAV_RUN_DIR:-$ROOT/logs/project-rgbd-$(date +%Y%m%d-%H%M%S)}"
EGO_SETUP="$(printenv UAV_EGO_SETUP || true)"
BUSINESS_SETUP="$(printenv UAV_BUSINESS_SETUP || true)"
if test -z "$EGO_SETUP";then EGO_SETUP="$ROOT/ego-planner/install/setup.bash";fi
if test -z "$BUSINESS_SETUP";then BUSINESS_SETUP="$PROJECT/ws/install/setup.bash";fi
test -r "$EGO_SETUP" && test -r "$BUSINESS_SETUP"
source "$EGO_SETUP"
source "$BUSINESS_SETUP"
mkdir -p "$OUT"
echo "RUN_DIRECTORY=$OUT"
if pgrep -x px4 >/dev/null || pgrep -x gzserver >/dev/null; then
  echo 'A PX4/Gazebo instance is already running; refusing a duplicate.' >&2
  exit 1
fi
echo $$ > "$OUT/supervisor.pid"
render=()
if [[ "${UAV_RENDER_BACKEND:-virtualgl}" == native ]]; then
  export DISPLAY="${DISPLAY:-:0}"
else
  export DISPLAY=:1 XAUTHORITY=/root/.Xauthority
  render=(/opt/VirtualGL/bin/vglrun -d egl0)
fi
libdir="/usr/lib/$(gcc -print-multiarch)"
export GAZEBO_MODEL_DATABASE_URI=''
source "$PX4/Tools/simulation/gazebo-classic/setup_gazebo.bash" "$PX4" "$PX4/build/px4_sitl_default"
export GAZEBO_MODEL_PATH="$PROJECT/simulation/px4_gazebo_classic/models:$GAZEBO_MODEL_PATH"
iris_file="$PX4/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/iris_depth_camera/iris_depth_camera.sdf"
if [[ "${UAV_LOCALIZATION:-legacy}" != legacy ]]; then
  /usr/bin/python3 "$PROJECT/tools/localization/render_rig.py" "$OUT" "$iris_file" "$UAV_RUNTIME_HOME"
  iris_file="$OUT/iris.sdf"
  export GAZEBO_MODEL_PATH="$OUT/models:$GAZEBO_MODEL_PATH"
  export UAV_MAVROS_TF=false
  export UAV_CAM_POSE="$(/usr/bin/python3 -c 'import json,sys; a=json.load(open(sys.argv[1]))["body_camera"]; print(*a[:3],*a[3:][::-1])' "$OUT/rig.json")"
fi
export GAZEBO_PLUGIN_PATH="/opt/ros/noetic/lib:$libdir/gazebo-11/plugins:$GAZEBO_PLUGIN_PATH"
export LD_LIBRARY_PATH="$libdir/gazebo-11/plugins:/opt/ros/noetic/lib:$LD_LIBRARY_PATH"
export PX4_SIM_MODEL=gazebo-classic_iris_depth_camera
export PX4_SYS_AUTOSTART=10015 PX4_SIM_SPEED_FACTOR=1
export ROS_MASTER_URI=http://localhost:11311 ROS_IP=127.0.0.1
GUI_PID=""
MAVROS_PID=""
PX4_PID=""
GAZEBO_PID=""
MASTER_PID=""
cleanup() {
  trap - EXIT INT TERM
  for pid in "$GUI_PID" "$MAVROS_PID" "$PX4_PID" "$GAZEBO_PID" "$MASTER_PID";do
    test -n "$pid" || continue
    kill -TERM "$pid" 2>/dev/null || true
  done
  for _ in $(seq 1 150);do
    alive=0
    for pid in "$GUI_PID" "$MAVROS_PID" "$PX4_PID" "$GAZEBO_PID" "$MASTER_PID";do
      test -n "$pid" || continue
      if kill -0 "$pid" 2>/dev/null;then alive=1;fi
    done
    if test "$alive" = 0;then break;fi
    sleep .1
  done
  for pid in "$GUI_PID" "$MAVROS_PID" "$PX4_PID" "$GAZEBO_PID" "$MASTER_PID";do
    test -n "$pid" || continue
    if kill -0 "$pid" 2>/dev/null;then
      echo "Owned child did not exit after TERM: $pid" >&2
    else
      wait "$pid" 2>/dev/null || true
    fi
  done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
if ! rostopic list >/dev/null 2>&1; then
  roscore > "$OUT/roscore.log" 2>&1 &
  MASTER_PID=$!
fi
for attempt in $(seq 1 30); do
  if rostopic list >/dev/null 2>&1; then break; fi
  sleep 1
done
rosparam set /use_sim_time true
for plugin in libgazebo_ros_openni_kinect.so libgazebo_ros_api_plugin.so; do
  if ldd "/opt/ros/noetic/lib/$plugin" | grep 'not found'; then exit 1; fi
done
"${render[@]}" gzserver --verbose \
  -s libgazebo_ros_api_plugin.so \
  "$PROJECT/simulation/px4_gazebo_classic/worlds/search_rescue.world" \
  > "$OUT/gzserver.log" 2>&1 &
GAZEBO_PID=$!
/usr/bin/python3 - <<'PY'
import rospy
rospy.init_node('wait_project_gazebo', anonymous=True, disable_signals=True)
rospy.wait_for_service('/gazebo/get_world_properties', timeout=60)
PY
timeout 45 gz model --spawn-file="$iris_file" \
  --model-name=iris_depth_camera -x 1.01 -y 0.98 -z 0.83 -Y "${UAV_SPAWN_YAW:-0}"
(
  sitl="$PX4/build/px4_sitl_default"
  args=()
  if [[ "${UAV_LOCALIZATION:-legacy}" != legacy ]]; then
    mkdir "$OUT/px4-root"
    cd "$OUT/px4-root"
    if [[ "$UAV_LOCALIZATION" == fast_livo ]]; then
      # Apply to this new SITL instance only. GPS initializes the ground anchor.
      sed '/^\. px4-rc.params$/a param set EKF2_EV_CTRL 3\nparam set EKF2_HGT_REF 3' "$sitl/etc/init.d-posix/rcS" > "$OUT/rcS"
      grep -qx 'param set EKF2_EV_CTRL 3' "$OUT/rcS"
      grep -qx 'param set EKF2_HGT_REF 3' "$OUT/rcS"
      args=(-s "$OUT/rcS")
    fi
  else
    cd "$sitl/rootfs"
  fi
  exec "$sitl/bin/px4" -d "${args[@]}" "$sitl/etc"
) > "$OUT/px4.log" 2>&1 &
PX4_PID=$!
roslaunch uav_vln_bringup mavros_px4_sitl.launch \
  fcu_url:='udp://:14540@127.0.0.1:14580' > "$OUT/mavros.log" 2>&1 &
MAVROS_PID=$!
gui="$(printenv UAV_GUI || true)"
if test "$gui" != 0;then
  "${render[@]}" gzclient --verbose > "$OUT/gzclient.log" 2>&1 &
  GUI_PID=$!
fi
printf 'PX4=%s GAZEBO=%s MAVROS=%s GUI=%s\n' "$PX4_PID" "$GAZEBO_PID" "$MAVROS_PID" "$GUI_PID"
wait "$PX4_PID"

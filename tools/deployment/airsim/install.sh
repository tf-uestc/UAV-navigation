#!/usr/bin/env bash
# Future Ubuntu 20.04 x86_64 instance only. No cloud management, simulator start or driver changes.
set -eo pipefail
cd "$(dirname "$0")/../../.."
repo="$PWD"
prefix="${SIM_PREFIX:-/root/autodl-tmp/uav-continuous}"
if [[ "$1" == --dry-run || $# == 0 ]]; then
  printf '%s\n' "Target $prefix on Ubuntu Focal x86_64" \
    'reuse existing ROS Noetic, MAVROS, PX4 v1.14.0 and source caches, build EGO + catkin' \
    'make isolated Python 3.8 environment, read cached scene/annotations in place, no UE or model launch'
  exit 0
fi
[[ "$1" == --execute && "$(uname -m)" == x86_64 ]]
source /etc/os-release
[[ "$ID" == ubuntu && "$VERSION_ID" == 20.04 ]] || { echo 'Use a Focal image or Focal container'; exit 2; }
test "$(id -u)" = 0 || { echo 'Install as container root'; exit 2; }
mkdir -p "$prefix"
test "$(df -Pm "$prefix" | tail -1 | awk '{print $4}')" -gt 10240 || { echo 'Need free build space'; exit 2; }
log="$prefix/install-$(date +%s).log"
exec > >(tee -a "$log") 2>&1
export DEBIAN_FRONTEND=noninteractive
command -v git >/dev/null && command -v curl >/dev/null || {
    apt-get update && apt-get install --no-install-recommends -y ca-certificates git curl gnupg
}
if [[ ! -f /opt/ros/noetic/setup.bash ]] && ! grep -qs 'packages.ros.org/ros/ubuntu' /etc/apt/sources.list /etc/apt/sources.list.d/*; then
  test ! -e /etc/apt/sources.list.d/uav-simulation.list || exit 2
  curl --fail --show-error --location https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o "$prefix/ros.key"
  install -m 0644 "$prefix/ros.key" /usr/share/keyrings/uav-ros-archive.gpg
  echo 'deb [arch=amd64 signed-by=/usr/share/keyrings/uav-ros-archive.gpg] https://packages.ros.org/ros/ubuntu focal main' \
    > /etc/apt/sources.list.d/uav-simulation.list
fi
packages=(build-essential cmake ninja-build ccache git curl wget rsync unzip pkg-config python3-dev python3-pip
 python3-venv python3-numpy python3-opencv python3-catkin-pkg python3-empy python3-rosdep python3-rosinstall
 libeigen3-dev libpcl-dev libopencv-dev libxml2-dev libxslt1-dev libgstreamer1.0-dev libvulkan1 vulkan-tools
 libasound2 libxrandr2 libxi6 libxcursor1 libxinerama1 libxkbcommon0 libgl1 libsm6 libgtk-3-0
 ros-noetic-ros-base ros-noetic-catkin ros-noetic-mavros ros-noetic-mavros-extras ros-noetic-mavros-msgs
 ros-noetic-vision-msgs ros-noetic-cv-bridge ros-noetic-tf ros-noetic-tf2-ros ros-noetic-gazebo-msgs
 ros-noetic-pcl-ros ros-noetic-pcl-conversions ros-noetic-message-filters ros-noetic-message-generation
 ros-noetic-nav-msgs ros-noetic-visualization-msgs ros-noetic-image-transport)
need=()
for package in "${packages[@]}"; do
  dpkg-query -W -f='${Status}' "$package" 2>/dev/null | grep -q 'ok installed' || need+=("$package")
done
if (( ${#need[@]} )); then
  apt-get update
  apt-get install -y --no-install-recommends --no-upgrade "${need[@]}"
fi
if [[ ! -f /usr/share/GeographicLib/geoids/egm96-5.pgm ]]; then
  bash /opt/ros/noetic/lib/mavros/install_geographiclib_datasets.sh
fi
id -u uavsim >/dev/null 2>&1 || useradd --system --create-home --shell /bin/bash uavsim
test "$(id -u uavsim)" -ne 0
export OPENBLAS_NUM_THREADS=1
# No global pip or Python changes. Keep PX4 build packages separate from ROS Python.
if [[ ! -f "$prefix/buildenv/bin/python" ]]; then python3 -m venv "$prefix/buildenv"; fi
if [[ ! -f "$prefix/client/bin/python" ]]; then python3 -m venv --system-site-packages "$prefix/client"; fi
"$prefix/client/bin/python" -m pip install --upgrade 'pip<25.1' 'setuptools<76' 'wheel<0.46'
"$prefix/client/bin/python" -m pip install -r tools/phase2/requirements-uavon.txt 'msgpack-rpc-python==0.4.1'
"$prefix/client/bin/python" -m pip install --no-build-isolation --no-deps 'airsim==1.8.1'

ensure_source() {
  local dest="$1" url="$2" ref="$3" rev="$4"
  if [[ ! -e "$dest" ]]; then git clone --branch "$ref" --single-branch "$url" "$dest"; fi
  if [[ "$(git -C "$dest" rev-parse HEAD)" != "$rev" ]]; then
    echo "Pin mismatch in $dest. Select a dedicated checkout at $rev"; exit 3
  fi
}
px4="${PX4_SOURCE:-$prefix/PX4-Autopilot}"
ego="${EGO_SOURCE:-$prefix/ego-upstream}"
ensure_source "$px4" https://github.com/PX4/PX4-Autopilot.git v1.14.0 b8c541dd7277ed735139d7d1bfb829d61fbe29fb
if [[ ! -x "$px4/build/px4_sitl_default/bin/px4" ]]; then
  git -C "$px4" submodule update --init --recursive
  (
    source "$prefix/buildenv/bin/activate"
    python -m pip install 'pip<25.1' 'setuptools<76' 'wheel<0.46'
    python -m pip install 'empy==3.3.4' 'numpy==1.24.4' 'jinja2<3.2' 'pyros-genmsg' kconfiglib \
      packaging toml jsonschema pyyaml future lxml pyserial cerberus catkin_pkg
    cd "$px4"
    DONT_RUN=1 make -j4 px4_sitl_default
  )
fi
readelf -h "$px4/build/px4_sitl_default/bin/px4" | grep -q 'X86-64'
pin=bfda51284c8c1b476043255a8145ef925a3778a5
if [[ ! -e "$ego" ]]; then
  git clone https://github.com/ZJU-FAST-Lab/ego-planner.git "$ego"
  git -C "$ego" checkout --detach "$pin"
fi
git -C "$ego" cat-file -e "$pin^{commit}"
# Fresh source and build per patch set. Never patch a reused upstream checkout.
patch_id=$(sha256sum external/ego-planner/*.patch | sha256sum | cut -c1-12)
work="$prefix/ego-$patch_id"
source /opt/ros/noetic/setup.bash
if [[ ! -x "$work/install/lib/ego_planner/ego_planner_node" ]]; then
  if [[ ! -e "$work" ]]; then
    git clone --no-checkout --local "$ego" "$work"
    git -C "$work" checkout --detach "$pin"
  fi
  test "$(git -C "$work" rev-parse HEAD)" = "$pin"
  for patch in managed-integration known-space-guard dependency-manifest depth-pixel ray-origin short-legs lidar-fusion end-settle; do
    file="$repo/external/ego-planner/$patch.patch"
    if ! git -C "$work" apply --reverse --check "$file" 2>/dev/null; then
      git -C "$work" apply --check "$file"
      git -C "$work" apply "$file"
    fi
  done
  (
    cd "$work"
    packages=$(python3 "$repo/tools/deployment/airsim/packages.py" src)
    catkin_make install -j4 -l5 -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCATKIN_WHITELIST_PACKAGES="$packages"
  )
fi
source "$work/install/setup.bash" --extend
# Dedicated source overlay avoids creating build products in the research checkout.
project="$prefix/project-$(git rev-parse --short=12 HEAD)"
if [[ ! -d "$project/src" ]]; then mkdir -p "$project"; cp -a "$repo/ws/src" "$project/src"; fi
(cd "$project" && catkin_make install -j3 -l4 -DPYTHON_EXECUTABLE=/usr/bin/python3)
{
  printf 'source /opt/ros/noetic/setup.bash\n'
  printf 'source %q --extend\n' "$work/install/setup.bash"
  printf 'source %q --extend\n' "$project/install/setup.bash"
  printf 'source %q\n' "$prefix/client/bin/activate"
  printf 'export SITL_BUILD=%q OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1\n' "$px4/build/px4_sitl_default"
} > "$prefix/environment.bash"
source "$prefix/environment.bash"
python -c 'import airsim,cv2,numpy,rospy,tf,mavros_msgs;from ego_planner.msg import Bspline; print(numpy.__version__,cv2.__version__)'
echo 'Ready for cached assets and a separate health check.'

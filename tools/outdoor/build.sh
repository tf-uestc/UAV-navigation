#!/usr/bin/env bash
# Build a fresh, patch-hash-keyed overlay against the pinned upstream source.
# Usage: bash code/tools/outdoor/build.sh base|laser|rolling
set -eo pipefail
cd "$(dirname "$(readlink -f "$0")")/../../.."
root=$PWD
src="$root/sim/ego-planner-bfda51284c8c1b476043255a8145ef925a3778a5"
cd "$root/code"
patches=(managed-integration known-space-guard dependency-manifest depth-pixel ray-origin short-legs lidar-fusion end-settle)
case "$1" in
  base) ;;
  laser) patches+=(outdoor-grid);;
  rolling) patches+=(outdoor-grid outdoor-rolling outdoor-witness outdoor-prefix outdoor-odom-cause outdoor-clock-wait outdoor-detour outdoor-detour-extent outdoor-detour-bend outdoor-detour-hold outdoor-detour-shift);;
  *) exit 2;;
esac
digest=$(for patch in "${patches[@]}"; do sha256sum "external/ego-planner/$patch.patch"; done | sha256sum | cut -c1-14)
work="$root/sim/ego-$digest"
echo "EGO $work"
if ! test -d "$work"; then
  t=$(mktemp -d "$root/sim/prep.XXXXXX")
  cp -a "$src/." "$t"
  for patch in "${patches[@]}"; do
    file="$root/code/external/ego-planner/$patch.patch"
    (cd "$t"; git apply --check "$file"; git apply "$file")
    echo "Applied $patch"
  done
  mv -T "$t" "$work"
fi
source /opt/ros/noetic/setup.bash
if ! test -x "$work/install/lib/ego_planner/ego_planner_node"; then
  (cd "$work"
    packages=$(python3 "$root/code/tools/deployment/airsim/packages.py" src)
    catkin_make install -j5 -l8 -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCATKIN_WHITELIST_PACKAGES="$packages")
fi
source "$work/install/setup.bash" --extend
project="$root/sim/project-$digest"
mkdir -p "$project"
mkdir -p "$project/src"
rsync -a --exclude=/CMakeLists.txt ws/src/ "$project/src/"
(cd "$project"; catkin_make install -j3 -l6 -DPYTHON_EXECUTABLE=/usr/bin/python3)
sha256sum "$work/install/lib/ego_planner/ego_planner_node"
{
  printf 'source /opt/ros/noetic/setup.bash\n'
  printf 'source %q --extend\n' "$work/install/setup.bash" "$project/install/setup.bash"
  printf 'source %q\n' "$root/sim/flightenv/bin/activate"
  printf 'export SITL_BUILD=%q OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1\n' "$root/sim/px4/build/px4_sitl_default"
  printf 'export PYTHONPATH=%q:"$PYTHONPATH"\n' "$root/code"
  echo 'export ROS_IP=127.0.0.1 ROS_HOSTNAME=127.0.0.1'
} >"$root/sim/env-$1.sh"
echo READY

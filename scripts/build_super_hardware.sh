#!/usr/bin/env bash
# Build only. Never starts ROS nodes, sensors, UART connections or flight.
set -eo pipefail
argo_super_ws=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo 'Run this script inside the argo ROS 2 Humble container.' >&2
  exit 1
fi
source /opt/ros/humble/setup.bash
if [[ -f "$argo_super_ws/install/setup.bash" ]]; then
  source "$argo_super_ws/install/setup.bash"
fi
mkdir -p "$argo_super_ws/.deps"
touch "$argo_super_ws/.deps/COLCON_IGNORE"
argo_osqp_revision=0dd00a578cf1c2691c5c379965d504c75bf6cfad
argo_osqp_source="$argo_super_ws/.deps/osqp"
if [[ ! -d "$argo_osqp_source/.git" ]]; then
  git clone --branch v0.6.3 --depth 1 --recurse-submodules https://github.com/osqp/osqp.git "$argo_osqp_source"
fi
# The bind mount belongs to radxa on the host and root in the container.
# Scope Git's ownership exception to these two dependency repositories only.
argo_osqp_git=(git -c "safe.directory=$argo_osqp_source" \
  -c "safe.directory=$argo_osqp_source/lin_sys/direct/qdldl/qdldl_sources")
if [[ $("${argo_osqp_git[@]}" -C "$argo_osqp_source" rev-parse HEAD) != "$argo_osqp_revision" ]]; then
  echo 'Unexpected OSQP revision in .deps/osqp; refusing to replace it.' >&2
  exit 1
fi
"${argo_osqp_git[@]}" -C "$argo_osqp_source" submodule update --init --recursive
cmake -S "$argo_osqp_source" -B "$argo_super_ws/.deps/osqp-build" \
  -DCMAKE_BUILD_TYPE=Release -DUNITTESTS=OFF -DPRINTING=OFF \
  -DENABLE_MKL_PARDISO=OFF -DCMAKE_INSTALL_PREFIX="$argo_super_ws/.deps/install"
cmake --build "$argo_super_ws/.deps/osqp-build" --parallel 2
cmake --install "$argo_super_ws/.deps/osqp-build"
cd "$argo_super_ws"
MAKEFLAGS='-j2 -l2' CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build \
  --packages-select mars_quadrotor_msgs rog_map super_planner ommpc_core \
  --executor sequential \
  --cmake-args -DAMENT_CMAKE_SYMLINK_INSTALL=OFF -DCMAKE_BUILD_TYPE=Release \
  -Dosqp_DIR="$argo_super_ws/.deps/install/lib/cmake/osqp"
source "$argo_super_ws/install/setup.bash"
MAKEFLAGS='-j2 -l2' CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build \
  --packages-select epic_ros2 zav_real_control zav_super --executor sequential --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -Dosqp_DIR="$argo_super_ws/.deps/install/lib/cmake/osqp"
echo 'Build complete. Source install/setup.bash in each terminal before launching.'

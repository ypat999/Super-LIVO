#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="/home/ywj/git/Super-LIVO"
JOBS="${JOBS:-2}"
PREFIX="${PAPER_PORT_PREFIX:-/tmp/paper_ports/superlio}"
BUILD_TYPE="${BUILD_TYPE:-Release}"
mkdir -p "$PREFIX"
set +u
source /opt/ros/humble/setup.bash
if [ -f /home/ywj/git/xtd2_ws/install/setup.bash ]; then
  source /home/ywj/git/xtd2_ws/install/setup.bash
fi
if [ -f "$ROOT/solution_d_fastlivo2/.deps/install/setup.bash" ]; then
  source "$ROOT/solution_d_fastlivo2/.deps/install/setup.bash"
fi
set -u
cd "$HERE"
MAKEFLAGS="-j$JOBS" colcon build --base-paths src --packages-select super_lio \
  --build-base "$PREFIX/build" --install-base "$PREFIX/install" \
  --cmake-args "-DCMAKE_BUILD_TYPE=$BUILD_TYPE" -DBUILD_TESTING=ON
echo "[paper-port/superlio] setup: $PREFIX/install/setup.bash"

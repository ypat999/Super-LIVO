#!/usr/bin/env bash
# Independent Release build for the paper-port FL2 tree.
# It writes only build/paper_ports_fl2/port_build and port_install.
set -eo pipefail
# ROS setup scripts historically reference unset variables; enable nounset only
# after the environment has been sourced.

FL2_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SUPER_LIVO_ROOT="$(cd "${FL2_DIR}/../../.." && pwd)"
DEPS_DIR="${SUPER_LIVO_ROOT}/solution_d_fastlivo2/.deps"
BUILD_DIR="${FL2_BUILD_DIR:-${SUPER_LIVO_ROOT}/build/paper_ports_fl2/port_build}"
INSTALL_DIR="${FL2_INSTALL_DIR:-${SUPER_LIVO_ROOT}/build/paper_ports_fl2/port_install}"
LIVOX_PREFIX="${LIVOX_PREFIX:-${HOME}/git/3d_dog_navi_ros2/install/livox_ros_driver2}"
JOBS="${FL2_BUILD_JOBS:-2}"

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "ERROR: /opt/ros/humble/setup.bash not found" >&2
  exit 2
fi
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [[ -f "${HOME}/git/Super-LIVO/build/fastlivo2_ws/install/setup.bash" ]]; then
  # Provides vikit_common/vikit_ros and Sophus in this environment.
  # shellcheck disable=SC1091
  source "${HOME}/git/Super-LIVO/build/fastlivo2_ws/install/setup.bash"
fi
if [[ -f "${LIVOX_PREFIX}/setup.bash" ]]; then
  # Accept either a workspace install prefix or a package prefix.
  # shellcheck disable=SC1091
  source "${LIVOX_PREFIX}/setup.bash"
elif [[ -f "$(dirname "${LIVOX_PREFIX}")/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "$(dirname "${LIVOX_PREFIX}")/setup.bash"
fi
export CMAKE_PREFIX_PATH="${LIVOX_PREFIX}${CMAKE_PREFIX_PATH:+:${CMAKE_PREFIX_PATH}}"
set -u

if [[ ! -d "${DEPS_DIR}" ]]; then
  echo "WARNING: reusable DEPS_DIR not found: ${DEPS_DIR}" >&2
fi
if [[ ! -f "${LIVOX_PREFIX}/share/livox_ros_driver2/cmake/livox_ros_driver2Config.cmake" ]]; then
  echo "ERROR: livox_ros_driver2 CMake package not found under LIVOX_PREFIX=${LIVOX_PREFIX}" >&2
  echo "Set LIVOX_PREFIX to a workspace install containing livox_ros_driver2." >&2
  exit 2
fi

CMAKE_ARGS=(
  -S "${FL2_DIR}"
  -B "${BUILD_DIR}"
  -DCMAKE_BUILD_TYPE=Release
  -DCMAKE_INSTALL_PREFIX="${INSTALL_DIR}"
  -DBUILD_TESTING=ON
  -DFL2_BUILD_RS_TESTS=ON
  -DUSE_PRECOMPILED_HEADERS=OFF
)
if [[ -d "${DEPS_DIR}/sophus" ]]; then
  # The existing dependency cache may be empty; system/ROS Sophus still wins
  # if no config is present here.
  if compgen -G "${DEPS_DIR}/sophus/*Config.cmake" >/dev/null; then
    CMAKE_ARGS+=("-DSophus_DIR=${DEPS_DIR}/sophus")
  fi
fi
if [[ -n "${VIKIT_COMMON_LIB:-}" ]]; then
  CMAKE_ARGS+=("-DVIKIT_COMMON_LIB=${VIKIT_COMMON_LIB}")
fi

cmake "${CMAKE_ARGS[@]}"
cmake --build "${BUILD_DIR}" --parallel "${JOBS}"
ctest --test-dir "${BUILD_DIR}" --output-on-failure -R '^rs_'
cmake --install "${BUILD_DIR}"

echo
echo "FL2 port build OK"
echo "  build:   ${BUILD_DIR}"
echo "  install: ${INSTALL_DIR}"
if [[ -f "${INSTALL_DIR}/share/fast_livo/local_setup.bash" ]]; then
  echo "  source:  ${INSTALL_DIR}/share/fast_livo/local_setup.bash"
fi

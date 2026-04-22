#!/bin/bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
TEST_SOURCE_DIR="${WORKSPACE_ROOT}/test"
BUILD_DIR="${WORKSPACE_ROOT}/build/robo_deploy_test"
INSTALL_PREFIX="${WORKSPACE_ROOT}/install"

CLEAN_BUILD=0
EXTRA_CMAKE_ARGS=()

usage() {
  cat <<'EOF'
Usage: script/build_test.sh [--clean] [cmake args...]

Configure and build src/deploy/robo_deploy/test as a standalone CMake project.
Test executables are installed to:
  install/bin/test

Options:
  --clean    Remove build/robo_deploy_test and install/bin/test before building
  -h, --help Show this help message

Examples:
  script/build_test.sh
  script/build_test.sh --clean
  script/build_test.sh -DCMAKE_BUILD_TYPE=Debug
EOF
}

while (($# > 0)); do
  case "$1" in
    --clean)
      CLEAN_BUILD=1
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      EXTRA_CMAKE_ARGS+=("$1")
      shift
      ;;
  esac
done

echo "=== DexForce Robo Deploy Test Build ==="
echo "Workspace Root: ${WORKSPACE_ROOT}"
echo "Source Dir    : ${TEST_SOURCE_DIR}"
echo "Build Dir     : ${BUILD_DIR}"
echo "Install Prefix: ${INSTALL_PREFIX}"
echo "======================================="

if [ -z "${ROS_DISTRO:-}" ]; then
  if [ -f "/opt/ros/humble/setup.bash" ]; then
    echo "Sourcing ROS 2 Humble from /opt/ros/humble/setup.bash"
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
  else
    echo "Error: ROS 2 Humble not found at /opt/ros/humble/setup.bash" >&2
    exit 1
  fi
fi

if ! command -v cmake >/dev/null 2>&1; then
  echo "Error: cmake is not available in PATH" >&2
  exit 1
fi

if [ ! -d "${TEST_SOURCE_DIR}" ]; then
  echo "Error: test source directory does not exist: ${TEST_SOURCE_DIR}" >&2
  exit 1
fi

if [ "${CLEAN_BUILD}" -eq 1 ]; then
  echo "Cleaning ${BUILD_DIR} and ${INSTALL_PREFIX}/bin/test"
  rm -rf "${BUILD_DIR}" "${INSTALL_PREFIX}/bin/test"
fi

cmake -S "${TEST_SOURCE_DIR}" \
      -B "${BUILD_DIR}" \
      -DCMAKE_BUILD_TYPE=RelWithDebInfo \
      -DCMAKE_INSTALL_PREFIX="${INSTALL_PREFIX}" \
      "${EXTRA_CMAKE_ARGS[@]}"

cmake --build "${BUILD_DIR}" -j"$(nproc)"
cmake --install "${BUILD_DIR}"

echo "======================================="
echo "Standalone test build complete"
echo "Installed test binaries:"
echo "  ${INSTALL_PREFIX}/bin/test"

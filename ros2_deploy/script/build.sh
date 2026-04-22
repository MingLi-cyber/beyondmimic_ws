#!/bin/bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

TARGET_PACKAGES=(
  mujoco_simulator
  robo_deploy
)

CLEAN_BUILD=0
EXTRA_ARGS=()

usage() {
  cat <<'EOF'
Usage: script/build.sh [--clean] [colcon args...]

Build the active ROS 2 packages in this workspace:
  - mujoco_simulator
  - robo_deploy

The script uses:
  colcon build --symlink-install --packages-up-to mujoco_simulator robo_deploy

Options:
  --clean    Remove workspace build/install/log before building
  -h, --help Show this help message

Any additional arguments are forwarded to colcon build.
Examples:
  script/build.sh
  script/build.sh --clean
  script/build.sh --event-handlers console_direct+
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
      EXTRA_ARGS+=("$1")
      shift
      ;;
  esac
done

echo "=== DexForce ROS 2 Build Script ==="
echo "Workspace Root : ${WORKSPACE_ROOT}"
echo "Target Packages: ${TARGET_PACKAGES[*]}"
echo "==================================="

if [ -z "${ROS_DISTRO:-}" ]; then
  if [ -f "/opt/ros/humble/setup.bash" ]; then
    echo "Sourcing ROS 2 Humble from /opt/ros/humble/setup.bash"
    # shellcheck disable=SC1091
    set +u  # ROS setup.bash uses unbound variables
    source /opt/ros/humble/setup.bash
    set -u
  else
    echo "Error: ROS 2 Humble not found at /opt/ros/humble/setup.bash" >&2
    exit 1
  fi
fi

if ! command -v colcon >/dev/null 2>&1; then
  echo "Error: colcon is not available in PATH" >&2
  exit 1
fi

DISCOVERED_PACKAGES="$(colcon list --names-only --base-paths "${WORKSPACE_ROOT}/src")"

for package_name in "${TARGET_PACKAGES[@]}"; do
  if ! printf '%s\n' "${DISCOVERED_PACKAGES}" | grep -Fxq "${package_name}"; then
    echo "Error: package '${package_name}' was not discovered by colcon under ${WORKSPACE_ROOT}/src" >&2
    exit 1
  fi
done

if [ "${CLEAN_BUILD}" -eq 1 ]; then
  echo "Cleaning ${WORKSPACE_ROOT}/build ${WORKSPACE_ROOT}/install ${WORKSPACE_ROOT}/log"
  rm -rf \
    "${WORKSPACE_ROOT}/build" \
    "${WORKSPACE_ROOT}/install" \
    "${WORKSPACE_ROOT}/log"
else
  echo "Keeping existing build artifacts for incremental compilation"
fi

cd "${WORKSPACE_ROOT}"

COLCON_CMD=(
  colcon
  build
  --symlink-install
  --packages-up-to
  "${TARGET_PACKAGES[@]}"
)

if [ "${#EXTRA_ARGS[@]}" -gt 0 ]; then
  COLCON_CMD+=("${EXTRA_ARGS[@]}")
fi

echo "Running: ${COLCON_CMD[*]}"
"${COLCON_CMD[@]}"

echo "==================================="
echo "Build complete"
echo "Source with:"
echo "  source ${WORKSPACE_ROOT}/install/setup.bash"

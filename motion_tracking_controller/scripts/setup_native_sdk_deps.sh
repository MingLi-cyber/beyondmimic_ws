#!/usr/bin/env bash

set -euo pipefail

DEFAULT_PREFIX="/opt/engineai_robotics_third_party"
DEFAULT_LCM_REF="v1.5.2"
DEFAULT_GTEST_REF="v1.15.2"

usage() {
  cat <<'EOF'
Usage:
  ./motion_tracking_controller/scripts/setup_native_sdk_deps.sh [options]

Purpose:
  Install the native_sdk third-party dependencies needed by
  motion_tracking_controller/packages/pm01_native_sdk on a new laptop.

What it does:
  1. Installs C/C++ dependencies into a conda prefix under:
       /opt/engineai_robotics_third_party/conda
  2. Exposes key headers / libraries / CMake package files under:
       /opt/engineai_robotics_third_party
  3. Builds and installs LCM from source if it is missing.

Prerequisites:
  - conda available in PATH, or pass --conda-exe
  - git / cmake / compiler toolchain available
  - ROS 2 Humble already installed at /opt/ros/humble
  - write permission to /opt/engineai_robotics_third_party

Options:
  --prefix <path>       Third-party install prefix. Default:
                        /opt/engineai_robotics_third_party
  --conda-exe <path>    Conda executable. Default: conda from PATH
  --lcm-ref <ref>       LCM git ref. Default: v1.5.2
  --gtest-ref <ref>     googletest git ref used only when system GTest is
                        missing. Default: v1.15.2
  --skip-lcm            Skip building/installing LCM
  --validate            Run a native_sdk CMake configure check after install
  -h, --help            Show this help

Examples:
  ./motion_tracking_controller/scripts/setup_native_sdk_deps.sh
  ./motion_tracking_controller/scripts/setup_native_sdk_deps.sh --validate
EOF
}

PREFIX="${DEFAULT_PREFIX}"
CONDA_EXE="conda"
LCM_REF="${DEFAULT_LCM_REF}"
GTEST_REF="${DEFAULT_GTEST_REF}"
SKIP_LCM=0
VALIDATE=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --prefix)
      PREFIX="$2"
      shift 2
      ;;
    --conda-exe)
      CONDA_EXE="$2"
      shift 2
      ;;
    --lcm-ref)
      LCM_REF="$2"
      shift 2
      ;;
    --gtest-ref)
      GTEST_REF="$2"
      shift 2
      ;;
    --skip-lcm)
      SKIP_LCM=1
      shift
      ;;
    --validate)
      VALIDATE=1
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "[ERROR] Unknown option: $1" >&2
      usage
      exit 1
      ;;
  esac
done

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
NATIVE_SDK_DIR="${WORKSPACE_ROOT}/motion_tracking_controller/packages/pm01_native_sdk"
CONDA_PREFIX_DIR="${PREFIX}/conda"

require_cmd() {
  if ! command -v "$1" >/dev/null 2>&1; then
    echo "[ERROR] Missing command: $1" >&2
    exit 1
  fi
}

echo "[INFO] workspace: ${WORKSPACE_ROOT}"
echo "[INFO] native_sdk: ${NATIVE_SDK_DIR}"
echo "[INFO] prefix: ${PREFIX}"
echo "[INFO] conda prefix: ${CONDA_PREFIX_DIR}"

require_cmd git
require_cmd cmake
require_cmd c++

if [[ ! -x "$(command -v "${CONDA_EXE}" || true)" && ! -x "${CONDA_EXE}" ]]; then
  echo "[ERROR] conda executable not found: ${CONDA_EXE}" >&2
  exit 1
fi

if [[ ! -d /opt/ros/humble ]]; then
  echo "[ERROR] ROS 2 Humble not found at /opt/ros/humble" >&2
  exit 1
fi

mkdir -p "${PREFIX}" "${PREFIX}/lib" "${PREFIX}/include" "${PREFIX}/bin"

if [[ ! -w "${PREFIX}" ]]; then
  echo "[ERROR] Prefix is not writable: ${PREFIX}" >&2
  echo "        Fix ownership first, for example:" >&2
  echo "        sudo mkdir -p ${PREFIX} && sudo chown -R \$USER:\$USER ${PREFIX}" >&2
  exit 1
fi

echo "[INFO] Installing conda dependencies..."
"${CONDA_EXE}" install -y -p "${CONDA_PREFIX_DIR}" -c conda-forge \
  python=3.10 \
  yaml-cpp \
  fmt \
  eigen \
  gflags \
  glog \
  pinocchio \
  qpoases \
  glib \
  pkg-config \
  libsodium

if [[ ! -f /usr/lib/x86_64-linux-gnu/cmake/GTest/GTestConfig.cmake && ! -f "${PREFIX}/lib/cmake/GTest/GTestConfig.cmake" ]]; then
  echo "[INFO] System GTest not found, building googletest from source (${GTEST_REF}) ..."
  TMP_GTEST_DIR="$(mktemp -d)"
  trap 'rm -rf "${TMP_GTEST_DIR}"' EXIT

  git clone --depth 1 --branch "${GTEST_REF}" https://github.com/google/googletest.git "${TMP_GTEST_DIR}/googletest"
  cmake -S "${TMP_GTEST_DIR}/googletest" -B "${TMP_GTEST_DIR}/googletest/build" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="${PREFIX}" \
    -DBUILD_GMOCK=ON \
    -DINSTALL_GTEST=ON
  cmake --build "${TMP_GTEST_DIR}/googletest/build" -j"$(nproc)"
  cmake --install "${TMP_GTEST_DIR}/googletest/build"
fi

mkdir -p "${PREFIX}/lib/cmake"

link_if_exists() {
  local src="$1"
  local dst="$2"
  if [[ -e "${src}" ]]; then
    ln -sfn "${src}" "${dst}"
  fi
}

echo "[INFO] Linking key conda packages into ${PREFIX} ..."
for dir_name in gflags glog pinocchio qpOASES; do
  link_if_exists "${CONDA_PREFIX_DIR}/lib/cmake/${dir_name}" "${PREFIX}/lib/cmake/${dir_name}"
done

for lib_pattern in \
  "${CONDA_PREFIX_DIR}/lib/libgflags.so"* \
  "${CONDA_PREFIX_DIR}/lib/libgflags_nothreads.so"* \
  "${CONDA_PREFIX_DIR}/lib/libglog.so"* \
  "${CONDA_PREFIX_DIR}/lib/libpinocchio"*.so* \
  "${CONDA_PREFIX_DIR}/lib/libqpOASES.so"* \
  "${CONDA_PREFIX_DIR}/lib/libsodium.so"*; do
  for lib_file in ${lib_pattern}; do
    if [[ -e "${lib_file}" ]]; then
      ln -sfn "${lib_file}" "${PREFIX}/lib/$(basename "${lib_file}")"
    fi
  done
done

link_if_exists "${CONDA_PREFIX_DIR}/include/gflags" "${PREFIX}/include/gflags"
link_if_exists "${CONDA_PREFIX_DIR}/include/glog" "${PREFIX}/include/glog"
link_if_exists "${CONDA_PREFIX_DIR}/include/pinocchio" "${PREFIX}/include/pinocchio"
link_if_exists "${CONDA_PREFIX_DIR}/include/qpOASES" "${PREFIX}/include/qpOASES"
link_if_exists "${CONDA_PREFIX_DIR}/include/qpOASES.hpp" "${PREFIX}/include/qpOASES.hpp"

if [[ "${SKIP_LCM}" -eq 0 ]]; then
  if [[ -f "${PREFIX}/lib/lcm/cmake/lcmConfig.cmake" ]]; then
    echo "[INFO] LCM already installed under ${PREFIX}, skip source build."
  else
    echo "[INFO] Building LCM from source (${LCM_REF}) ..."
    TMP_DIR="$(mktemp -d)"
    trap 'rm -rf "${TMP_DIR}"' EXIT

    git clone --depth 1 --branch "${LCM_REF}" https://github.com/lcm-proj/lcm.git "${TMP_DIR}/lcm"
    PKG_CONFIG_PATH="${CONDA_PREFIX_DIR}/lib/pkgconfig:${CONDA_PREFIX_DIR}/share/pkgconfig:${PKG_CONFIG_PATH:-}" \
    PATH="${CONDA_PREFIX_DIR}/bin:${PATH}" \
    cmake -S "${TMP_DIR}/lcm" -B "${TMP_DIR}/lcm/build" \
      -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_INSTALL_PREFIX="${PREFIX}" \
      -DLCM_ENABLE_EXAMPLES=OFF \
      -DLCM_ENABLE_TESTS=OFF \
      -DLCM_ENABLE_JAVA=OFF \
      -DLCM_ENABLE_LUA=OFF \
      -DLCM_ENABLE_PYTHON=OFF

    PKG_CONFIG_PATH="${CONDA_PREFIX_DIR}/lib/pkgconfig:${CONDA_PREFIX_DIR}/share/pkgconfig:${PKG_CONFIG_PATH:-}" \
    PATH="${CONDA_PREFIX_DIR}/bin:${PATH}" \
    cmake --build "${TMP_DIR}/lcm/build" -j"$(nproc)"

    cmake --install "${TMP_DIR}/lcm/build"
  fi
fi

echo "[INFO] Dependency summary:"
for path_check in \
  "${PREFIX}/lib/cmake/glog/glog-config.cmake" \
  "${PREFIX}/lib/libgflags_nothreads.so" \
  "${PREFIX}/lib/cmake/pinocchio/pinocchioConfig.cmake" \
  "${PREFIX}/lib/cmake/qpOASES/qpOASESConfig.cmake" \
  "${PREFIX}/lib/lcm/cmake/lcmConfig.cmake" \
  "/usr/lib/x86_64-linux-gnu/cmake/GTest/GTestConfig.cmake" \
  "${PREFIX}/lib/cmake/GTest/GTestConfig.cmake" \
  "${PREFIX}/lib/libsodium.so" \
  "${PREFIX}/lib/libMNN.so"; do
  if [[ -e "${path_check}" ]]; then
    echo "  [OK] ${path_check}"
  else
    echo "  [WARN] missing: ${path_check}"
  fi
done

if [[ "${VALIDATE}" -eq 1 ]]; then
  echo "[INFO] Running native_sdk CMake configure validation ..."
  mkdir -p "${NATIVE_SDK_DIR}/build"
  (
    cd "${NATIVE_SDK_DIR}/build"
    set +u
    source /opt/ros/humble/setup.sh
    set -u
    export CMAKE_PREFIX_PATH="${CONDA_PREFIX_DIR}:${CMAKE_PREFIX_PATH:-}"
    export PKG_CONFIG_PATH="${CONDA_PREFIX_DIR}/lib/pkgconfig:${CONDA_PREFIX_DIR}/share/pkgconfig:${PKG_CONFIG_PATH:-}"
    export PATH="${CONDA_PREFIX_DIR}/bin:${PATH}"
    export LD_LIBRARY_PATH="${CONDA_PREFIX_DIR}/lib:${PREFIX}/lib:${LD_LIBRARY_PATH:-}"
    cmake -DBUILD_TYPE=releasewithdebinfo -DBUILD_TESTS=OFF -DBUILD_ROS2=ON -DBUILD_DCHECK=ON ..
  )
fi

cat <<EOF

[INFO] Done.

Next steps:
  1. cd ${NATIVE_SDK_DIR}
  2. source ./env.sh
  3. ./build.sh -m pm01_wse_real

If you want to validate manually, use:
  cd ${NATIVE_SDK_DIR}/build
  source /opt/ros/humble/setup.sh
  export CMAKE_PREFIX_PATH=${CONDA_PREFIX_DIR}:\$CMAKE_PREFIX_PATH
  export PKG_CONFIG_PATH=${CONDA_PREFIX_DIR}/lib/pkgconfig:${CONDA_PREFIX_DIR}/share/pkgconfig:\$PKG_CONFIG_PATH
  export PATH=${CONDA_PREFIX_DIR}/bin:\$PATH
  export LD_LIBRARY_PATH=${CONDA_PREFIX_DIR}/lib:${PREFIX}/lib:\$LD_LIBRARY_PATH
  cmake -DBUILD_TYPE=releasewithdebinfo -DBUILD_TESTS=OFF -DBUILD_ROS2=ON -DBUILD_DCHECK=ON ..
EOF

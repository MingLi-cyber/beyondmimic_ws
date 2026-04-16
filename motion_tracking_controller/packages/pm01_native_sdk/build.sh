#!/usr/bin/env bash

set -euo pipefail

source_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
build_dir="${source_dir}/build"
mkdir -p "${build_dir}"

build_type="releasewithdebinfo"
build_tests="OFF"
module_name=""

usage() {
  cat <<'EOF'
Usage: ./build.sh [-j num_cores] [-t build_type] [-m module_name] [-T]
  build_type: release, debug, releasewithdebinfo (default: releasewithdebinfo)
  -m: compile a specific module only (example: pm01_wse_real)
  -T: enable test compilation
EOF
}

while getopts ":j:t:m:T" opt; do
  case $opt in
    j) num_cores=$OPTARG ;;
    t) build_type=$OPTARG ;;
    m) module_name=$OPTARG ;;
    T) build_tests="ON" ;;
    \?)
      echo "Invalid option: -$OPTARG" >&2
      usage >&2
      exit 1
      ;;
    :)
      echo "Option -$OPTARG requires an argument." >&2
      exit 1
      ;;
  esac
done

if [[ "${build_type}" != "release" && "${build_type}" != "debug" && "${build_type}" != "releasewithdebinfo" ]]; then
  echo "Invalid build type: ${build_type}" >&2
  echo "Valid build types: release, debug, releasewithdebinfo" >&2
  exit 1
fi

shift $((OPTIND - 1))

source "${source_dir}/env.sh"

setup_cmd=("${source_dir}/../../scripts/setup_native_sdk_deps.sh" "--validate")
hardware_runtime_lib="${ENGINEAI_ROBOTICS_HARDWARE:-/opt/engineai_robotics_hardware}/lib/libmotor.so"

print_dependency_fix() {
  echo "[ERROR] native_sdk third-party dependencies are not ready." >&2
  echo "        Missing: $1" >&2
  echo "        Run this first:" >&2
  echo "        ${setup_cmd[*]}" >&2
}

check_required_dependencies() {
  local missing=0
  local required_paths=(
    "${ENGINEAI_ROBOTICS_THIRD_PARTY_CONDA}/lib/cmake/glog/glog-config.cmake"
    "${ENGINEAI_ROBOTICS_THIRD_PARTY_CONDA}/lib/cmake/gflags/gflags-config.cmake"
    "${ENGINEAI_ROBOTICS_THIRD_PARTY}/lib/libgflags_nothreads.so"
    "${ENGINEAI_ROBOTICS_THIRD_PARTY}/lib/cmake/pinocchio/pinocchioConfig.cmake"
    "${ENGINEAI_ROBOTICS_THIRD_PARTY}/lib/cmake/qpOASES/qpOASESConfig.cmake"
    "${ENGINEAI_ROBOTICS_THIRD_PARTY}/lib/lcm/cmake/lcmConfig.cmake"
  )

  for path in "${required_paths[@]}"; do
    if [[ ! -e "${path}" ]]; then
      print_dependency_fix "${path}"
      missing=1
    fi
  done

  if [[ "${missing}" -ne 0 ]]; then
    exit 1
  fi
}

has_hardware_runtime() {
  [[ -f "${hardware_runtime_lib}" ]]
}

print_hardware_fix() {
  echo "[ERROR] native_sdk hardware runtime is not ready." >&2
  echo "        Missing: ${hardware_runtime_lib}" >&2
  echo "        Full build and src_executor require the robot hardware SDK." >&2
  echo "        On a development laptop, build only the runner module:" >&2
  echo "        ./build.sh -m pm01_wse_real" >&2
}

configure_project() {
  check_required_dependencies
  (
    cd "${build_dir}"
    set +u
    source /opt/ros/humble/setup.sh
    set -u
    cmake -DBUILD_TYPE="${build_type}" \
          -DBUILD_TESTS="${build_tests}" \
          -DBUILD_ROS2=ON \
          -DBUILD_DCHECK=ON \
          ..
  )
}

if [[ -z "${num_cores:-}" ]]; then
  num_cores=$(expr "$(nproc)" - 2)
  if [[ "${num_cores}" -lt 1 ]]; then
    num_cores="$(nproc)"
  fi
fi

echo "Using ${num_cores} cores."
echo "Build type: ${build_type}"

if [[ -z "${module_name}" ]] && ! has_hardware_runtime; then
  print_hardware_fix
  exit 1
fi

if [[ -n "${module_name}" ]]; then
  if [[ ! -f "${build_dir}/CMakeCache.txt" ]]; then
    echo "[INFO] No CMakeCache.txt found. Running configure before module build."
    configure_project
  else
    echo "Using existing cmake configuration for module compilation."
  fi
else
  configure_project
fi

cd "${build_dir}"

if [[ -n "${module_name}" ]]; then
  cmake_target="${module_name//\//_}"
  if [[ ! "${cmake_target}" == src_* ]]; then
    cmake_target="src_runner_${cmake_target}"
  fi

  cmake --build . -j"${num_cores}" --target "${cmake_target}"
  if [[ ! -x "${build_dir}/src/executor/src_executor" ]]; then
    if has_hardware_runtime; then
      echo "[INFO] src_executor is missing. Building it once so install can complete."
      cmake --build . -j"${num_cores}" --target src_executor
    else
      echo "[WARN] ${hardware_runtime_lib} is not available." >&2
      echo "[WARN] Built module target ${cmake_target}, but skipped src_executor/install because this machine does not have the robot hardware SDK." >&2
      echo "Module compilation completed: ${cmake_target}" >&2
      exit 0
    fi
  fi
  echo "Installing module: ${cmake_target}"
  cmake --install .
  echo "Module compilation completed: ${cmake_target}"
else
  cmake --build . -j"${num_cores}"
  cmake --install .
  echo "Full build completed."
fi

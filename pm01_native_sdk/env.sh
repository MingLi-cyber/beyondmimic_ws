#!/usr/bin/env bash

_engineai_prepend_path() {
    local var_name="$1"
    local new_path="$2"
    local current_value="${!var_name:-}"

    if [ -z "${new_path}" ]; then
        return
    fi

    case ":${current_value}:" in
        *":${new_path}:"*) ;;
        *)
            if [ -n "${current_value}" ]; then
                export "${var_name}=${new_path}:${current_value}"
            else
                export "${var_name}=${new_path}"
            fi
            ;;
    esac
}

_engineai_env_script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export ENGINEAI_ROBOTICS_DIR="${ENGINEAI_ROBOTICS_DIR:-${_engineai_env_script_dir}}"
echo "[INFO] ENGINEAI_ROBOTICS_DIR=${ENGINEAI_ROBOTICS_DIR}"
export ENGINEAI_ROBOTICS_COMPAT_LIB="${ENGINEAI_ROBOTICS_DIR}/build/_compat/lib"
echo "[INFO] ENGINEAI_ROBOTICS_COMPAT_LIB=${ENGINEAI_ROBOTICS_COMPAT_LIB}"

export ENGINEAI_ROBOTICS_ASSETS="${ENGINEAI_ROBOTICS_ASSETS:-${ENGINEAI_ROBOTICS_DIR}/assets}"
echo "[INFO] ENGINEAI_ROBOTICS_ASSETS=${ENGINEAI_ROBOTICS_ASSETS}"

export ENGINEAI_ROBOTICS_THIRD_PARTY="${ENGINEAI_ROBOTICS_THIRD_PARTY:-/opt/engineai_robotics_third_party}"
echo "[INFO] ENGINEAI_ROBOTICS_THIRD_PARTY=${ENGINEAI_ROBOTICS_THIRD_PARTY}"

export ENGINEAI_ROBOTICS_THIRD_PARTY_CONDA="${ENGINEAI_ROBOTICS_THIRD_PARTY_CONDA:-${ENGINEAI_ROBOTICS_THIRD_PARTY}/conda}"
echo "[INFO] ENGINEAI_ROBOTICS_THIRD_PARTY_CONDA=${ENGINEAI_ROBOTICS_THIRD_PARTY_CONDA}"

export ENGINEAI_ROBOTICS_HARDWARE="${ENGINEAI_ROBOTICS_HARDWARE:-/opt/engineai_robotics_hardware}"
echo "[INFO] ENGINEAI_ROBOTICS_HARDWARE=${ENGINEAI_ROBOTICS_HARDWARE}"

export ENGINEAI_ROBOTICS_PLATFORM="${ENGINEAI_ROBOTICS_PLATFORM:-mujoco}"
echo "[INFO] ENGINEAI_ROBOTICS_PLATFORM=${ENGINEAI_ROBOTICS_PLATFORM}"

_engineai_prepend_path CMAKE_PREFIX_PATH "${ENGINEAI_ROBOTICS_THIRD_PARTY_CONDA}"
echo "[INFO] CMAKE_PREFIX_PATH=${CMAKE_PREFIX_PATH:-}"

_engineai_prepend_path PKG_CONFIG_PATH "${ENGINEAI_ROBOTICS_THIRD_PARTY_CONDA}/share/pkgconfig"
_engineai_prepend_path PKG_CONFIG_PATH "${ENGINEAI_ROBOTICS_THIRD_PARTY_CONDA}/lib/pkgconfig"
echo "[INFO] PKG_CONFIG_PATH=${PKG_CONFIG_PATH:-}"

_engineai_prepend_path PATH "${ENGINEAI_ROBOTICS_THIRD_PARTY_CONDA}/bin"
echo "[INFO] PATH=${PATH}"

_engineai_prepend_path LD_LIBRARY_PATH "${ENGINEAI_ROBOTICS_DIR}/build/_install/lib"
_engineai_prepend_path LD_LIBRARY_PATH "${ENGINEAI_ROBOTICS_COMPAT_LIB}"
_engineai_prepend_path LD_LIBRARY_PATH "${ENGINEAI_ROBOTICS_HARDWARE}/lib"
_engineai_prepend_path LD_LIBRARY_PATH "${ENGINEAI_ROBOTICS_THIRD_PARTY}/lib"
_engineai_prepend_path LD_LIBRARY_PATH "${ENGINEAI_ROBOTICS_THIRD_PARTY_CONDA}/lib"
echo "[INFO] LD_LIBRARY_PATH=${LD_LIBRARY_PATH:-}"

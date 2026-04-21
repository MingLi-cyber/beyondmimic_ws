#!/usr/bin/env bash

set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root_dir="$(cd "${script_dir}/.." && pwd)"
compat_lib_dir="${root_dir}/build/_compat/lib"
mkdir -p "${compat_lib_dir}"

third_party="${ENGINEAI_ROBOTICS_THIRD_PARTY:-/opt/engineai_robotics_third_party}"
third_party_conda="${ENGINEAI_ROBOTICS_THIRD_PARTY_CONDA:-${third_party}/conda}"

candidate_dirs=(
  "${third_party_conda}/lib"
  "${third_party}/lib"
)

link_if_missing() {
  local target_name="$1"
  local fallback_name="$2"
  local target_path=""
  local fallback_path=""

  for dir in "${candidate_dirs[@]}"; do
    if [[ -f "${dir}/${target_name}" ]]; then
      target_path="${dir}/${target_name}"
      break
    fi
  done

  if [[ -n "${target_path}" ]]; then
    return 0
  fi

  for dir in "${candidate_dirs[@]}"; do
    if [[ -f "${dir}/${fallback_name}" ]]; then
      fallback_path="${dir}/${fallback_name}"
      break
    fi
  done

  if [[ -n "${fallback_path}" ]]; then
    ln -sfn "${fallback_path}" "${compat_lib_dir}/${target_name}"
    echo "[INFO] compat: linked ${target_name} -> ${fallback_path}"
  else
    echo "[WARN] compat: missing both ${target_name} and ${fallback_name}"
  fi
}

# Core package in this workspace may need 3.1 sonames, while locally built modules may need 4.0.
link_if_missing "libpinocchio_default.so.3.1.0" "libpinocchio_default.so.4.0.0"
link_if_missing "libpinocchio_parsers.so.3.1.0" "libpinocchio_parsers.so.4.0.0"
link_if_missing "libpinocchio_default.so.4.0.0" "libpinocchio_default.so.3.1.0"
link_if_missing "libpinocchio_parsers.so.4.0.0" "libpinocchio_parsers.so.3.1.0"


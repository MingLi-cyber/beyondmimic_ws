#!/usr/bin/env bash
set -euo pipefail

# Convert ONNX policy exported by whole_body_tracking play.py into MNN format.
# Default output route:
#   --motion wander -> assets/config/pm01_edu/wander/policies/policy.mnn
#   --motion fight  -> assets/config/pm01_edu/fight/policies/policy.mnn

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SDK_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
WORKSPACE_ROOT="$(cd "${SDK_ROOT}/.." && pwd)"

CONDA_SH_DEFAULT="/home/dex/miniconda3/etc/profile.d/conda.sh"
CONDA_ENV_DEFAULT="mnnconvert"
MNN_CONVERT_BIN_DEFAULT="/home/dex/tools/MNN/build-converter/MNNConvert"

CONDA_SH="${CONDA_SH:-$CONDA_SH_DEFAULT}"
CONDA_ENV="${CONDA_ENV:-$CONDA_ENV_DEFAULT}"
MNN_CONVERT_BIN="${MNN_CONVERT_BIN:-$MNN_CONVERT_BIN_DEFAULT}"

ONNX_INPUT=""
MOTION="wander"
OUTPUT_MNN=""
OUTPUT_DIR=""
OUTPUT_NAME=""
OUTPUT_OVERRIDDEN=0
EXTRA_ARGS=()

get_motion_default_output() {
  case "${MOTION}" in
    wander)
      echo "${SDK_ROOT}/assets/config/pm01_edu/wander/policies/policy.mnn"
      ;;
    fight)
      echo "${SDK_ROOT}/assets/config/pm01_edu/fight/policies/policy.mnn"
      ;;
    *)
      echo "[ERROR] Unsupported motion: ${MOTION}. Expected one of: wander, fight" >&2
      exit 1
      ;;
  esac
}

usage() {
  cat <<EOF
Usage:
  $(basename "$0") [options] [-- <extra MNNConvert args>]

Options:
  -i, --input-onnx <path>   Input ONNX path.
                            If omitted, auto-detect latest:
                            ${WORKSPACE_ROOT}/whole_body_tracking/logs/rsl_rl/**/exported/policy.onnx
  -m, --motion <name>       Output route selector: wander | fight (default: wander).
  -o, --output-mnn <path>   Output MNN file path.
                            Default follows --motion route.
  -d, --output-dir <dir>    Output directory (overrides -o directory).
  -n, --name <filename>     Output file name, e.g. policy.mnn
  -h, --help                Show this help.

Env overrides:
  CONDA_SH          (default: ${CONDA_SH_DEFAULT})
  CONDA_ENV         (default: ${CONDA_ENV_DEFAULT})
  MNN_CONVERT_BIN   (default: ${MNN_CONVERT_BIN_DEFAULT})

Examples:
  # Auto-pick latest play exported policy.onnx and write to SDK default policy path
  $(basename "$0")

  # Route output to fight policy dir
  $(basename "$0") --motion fight

  # Convert specific ONNX and write to wander policy dir with custom name
  $(basename "$0") -i /abs/path/policy.onnx -d ${SDK_ROOT}/assets/config/pm01_edu/wander/policies -n policy_custom.mnn

  # Pass additional MNNConvert parameters
  $(basename "$0") -i /abs/path/policy.onnx -- --fp16
EOF
}

supports_regex_search() {
  command -v rg >/dev/null 2>&1
}

contains_pattern() {
  local pattern="$1"
  local file="$2"
  if supports_regex_search; then
    rg -q --no-messages --pcre2 "${pattern}" "${file}"
  else
    grep -Eq -- "${pattern}" "${file}"
  fi
}

find_latest_onnx() {
  local logs_root="${WORKSPACE_ROOT}/whole_body_tracking/logs/rsl_rl"
  if [ ! -d "${logs_root}" ]; then
    return 1
  fi

  find "${logs_root}" -type f -path "*/exported/policy.onnx" -printf "%T@ %p\n" 2>/dev/null \
    | sort -nr \
    | head -n 1 \
    | cut -d' ' -f2-
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    -i|--input-onnx)
      ONNX_INPUT="${2:-}"
      shift 2
      ;;
    -m|--motion)
      MOTION="${2:-}"
      shift 2
      ;;
    -o|--output-mnn)
      OUTPUT_MNN="${2:-}"
      OUTPUT_OVERRIDDEN=1
      shift 2
      ;;
    -d|--output-dir)
      OUTPUT_DIR="${2:-}"
      OUTPUT_OVERRIDDEN=1
      shift 2
      ;;
    -n|--name)
      OUTPUT_NAME="${2:-}"
      OUTPUT_OVERRIDDEN=1
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    --)
      shift
      EXTRA_ARGS=("$@")
      break
      ;;
    *)
      echo "[ERROR] Unknown argument: $1" >&2
      usage
      exit 1
      ;;
  esac
done

case "${MOTION}" in
  wander|fight) ;;
  *)
    echo "[ERROR] Unsupported motion: ${MOTION}. Expected one of: wander, fight" >&2
    exit 1
    ;;
esac

if [ "${OUTPUT_OVERRIDDEN}" -eq 0 ]; then
  OUTPUT_MNN="$(get_motion_default_output)"
else
  if [ -z "${OUTPUT_MNN}" ]; then
    OUTPUT_MNN="$(get_motion_default_output)"
  fi
fi

if [ -z "${ONNX_INPUT}" ]; then
  if ! ONNX_INPUT="$(find_latest_onnx)"; then
    echo "[ERROR] --input-onnx not provided and no exported policy found." >&2
    echo "        Expected under: ${WORKSPACE_ROOT}/whole_body_tracking/logs/rsl_rl/**/exported/policy.onnx" >&2
    exit 1
  fi
  echo "[INFO] Auto-selected latest ONNX: ${ONNX_INPUT}"
fi

if [ ! -f "${ONNX_INPUT}" ]; then
  echo "[ERROR] Input ONNX not found: ${ONNX_INPUT}" >&2
  exit 1
fi

if [ -n "${OUTPUT_DIR}" ] || [ -n "${OUTPUT_NAME}" ]; then
  local_dir="${OUTPUT_DIR:-$(dirname "${OUTPUT_MNN}")}"
  local_name="${OUTPUT_NAME:-$(basename "${OUTPUT_MNN}")}"
  OUTPUT_MNN="${local_dir}/${local_name}"
fi

mkdir -p "$(dirname "${OUTPUT_MNN}")"

if [ ! -f "${CONDA_SH}" ]; then
  echo "[ERROR] conda init script not found: ${CONDA_SH}" >&2
  exit 1
fi

if [ ! -x "${MNN_CONVERT_BIN}" ]; then
  echo "[ERROR] MNNConvert binary not found: ${MNN_CONVERT_BIN}" >&2
  echo "        Build MNNConvert first or override MNN_CONVERT_BIN." >&2
  exit 1
fi

source "${CONDA_SH}"
conda activate "${CONDA_ENV}" >/dev/null 2>&1

echo "[INFO] Converting ONNX -> MNN"
echo "[INFO] Input : ${ONNX_INPUT}"
echo "[INFO] Output: ${OUTPUT_MNN}"
echo "[INFO] Tool  : ${MNN_CONVERT_BIN}"

"${MNN_CONVERT_BIN}" \
  -f ONNX \
  --modelFile "${ONNX_INPUT}" \
  --MNNModel "${OUTPUT_MNN}" \
  --bizCode MNN \
  "${EXTRA_ARGS[@]}"

if [ ! -f "${OUTPUT_MNN}" ]; then
  echo "[ERROR] Conversion finished but output file not found: ${OUTPUT_MNN}" >&2
  exit 1
fi

echo "[INFO] Verifying MNN IO signatures..."
MNN_INFO_TMP="$(mktemp)"
"${MNN_CONVERT_BIN}" -f MNN --modelFile "${OUTPUT_MNN}" --info >"${MNN_INFO_TMP}" 2>&1 || true
if contains_pattern 'Model Outputs:' "${MNN_INFO_TMP}"; then
  awk '
    /Model Outputs:/ {in_out=1; print; next}
    in_out && /^\[/ {print; next}
    in_out && !/^\[/ {in_out=0}
  ' "${MNN_INFO_TMP}"
fi
if ! contains_pattern '^[[:space:]]*\[[[:space:]]*actions[[:space:]]*\][[:space:]]*$' "${MNN_INFO_TMP}"; then
  echo "[WARN] Converted MNN model does not expose output tensor named [ actions ]." >&2
  echo "       This may cause output mismatch in SDK runtime." >&2
fi
rm -f "${MNN_INFO_TMP}"

echo "[SUCCESS] MNN policy generated: ${OUTPUT_MNN}"

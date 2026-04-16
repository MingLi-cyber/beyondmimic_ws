#!/usr/bin/env bash
set -euo pipefail

CONDA_SH="/home/dex/miniconda3/etc/profile.d/conda.sh"
CONDA_ENV="mnnconvert"
MNN_CONVERT_BIN="/home/dex/tools/MNN/build-converter/MNNConvert"

if [ ! -f "$CONDA_SH" ]; then
  echo "[ERROR] conda init script not found: $CONDA_SH" >&2
  exit 1
fi

if [ ! -x "$MNN_CONVERT_BIN" ]; then
  echo "[ERROR] MNNConvert binary not found: $MNN_CONVERT_BIN" >&2
  echo "Build it first or rerun the MNN converter environment setup." >&2
  exit 1
fi

source "$CONDA_SH"
conda activate "$CONDA_ENV" >/dev/null 2>&1

exec "$MNN_CONVERT_BIN" "$@"

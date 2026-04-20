#!/usr/bin/env bash
set -eo pipefail

WORKSPACE_ROOT="/home/dex/beyondmimic_ws"
DEFAULT_CONFIG="${WORKSPACE_ROOT}/motion_tracking_controller/config/pm01/real_play/walk_wse_mujoco.yaml"
CONFIG_PATH="${1:-${DEFAULT_CONFIG}}"
RUN_TIMEOUT_SEC="${2:-45}"

echo "[INFO] Workspace: ${WORKSPACE_ROOT}"
echo "[INFO] Config: ${CONFIG_PATH}"
echo "[INFO] Timeout: ${RUN_TIMEOUT_SEC}s"

# ROS setup scripts may reference unset vars; disable nounset during sourcing.
set +u
source /opt/ros/humble/setup.bash
if [[ -f "${WORKSPACE_ROOT}/install/setup.bash" ]]; then
  source "${WORKSPACE_ROOT}/install/setup.bash"
fi
set -u

echo "[CHECK] Python runtime dependencies..."
python - <<'PY'
import importlib.util
mods = (
    "rclpy",
    "controller_manager_msgs",
    "sensor_msgs",
    "builtin_interfaces",
    "numpy",
    "yaml",
)
missing = [m for m in mods if importlib.util.find_spec(m) is None]
if missing:
    raise SystemExit("Missing Python modules: " + ", ".join(missing))
print("OK")
PY

echo "[CHECK] ROS packages..."
ros2 pkg prefix controller_manager >/dev/null
ros2 pkg prefix controller_manager_msgs >/dev/null
echo "OK"

echo "[CHECK] Launch args include standby_target..."
ros2 launch "${WORKSPACE_ROOT}/motion_tracking_controller/launch/mujoco.launch.py" --show-args \
  | grep -q "standby_target"
echo "OK"

LOG_FILE="$(mktemp /tmp/pm01_sim2real_gate.XXXXXX.log)"
echo "[INFO] Running pm01_real_play.py (log: ${LOG_FILE})..."

set +e
timeout "${RUN_TIMEOUT_SEC}s" python "${WORKSPACE_ROOT}/motion_tracking_controller/scripts/pm01_real_play.py" \
  --config "${CONFIG_PATH}" >"${LOG_FILE}" 2>&1
RUN_RC=$?
set -e

cat "${LOG_FILE}"

echo "[CHECK] Joint-state alignment message..."
if ! grep -Eq "Initial alignment bias|Alignment joint bias is large" "${LOG_FILE}"; then
  echo "[FAIL] Did not observe joint-state alignment log."
  exit 1
fi

echo "[CHECK] Warmup process status..."
if grep -q "pm01_real_warmup.py exited with code" "${LOG_FILE}"; then
  echo "[FAIL] Warmup subprocess exited abnormally."
  exit 1
fi

echo "[CHECK] Controller handoff..."
if ! grep -q "Activated walking_controller and deactivated standby_controller" "${LOG_FILE}"; then
  echo "[FAIL] Controller handoff log not found."
  exit 1
fi

echo "[CHECK] 30s stability gate..."
if [[ "${RUN_RC}" -ne 124 ]]; then
  echo "[FAIL] Process ended before timeout (rc=${RUN_RC}). Expected timeout rc=124 for stability gate."
  exit 1
fi

echo "[PASS] Sim-to-real gate passed: warmup + switch_controller + >=${RUN_TIMEOUT_SEC}s runtime stability."

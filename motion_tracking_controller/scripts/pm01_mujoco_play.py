#!/usr/bin/env python3
from __future__ import annotations

import argparse
import time
from pathlib import Path

import mujoco
import numpy as np
import onnxruntime as ort

try:
    import mujoco.viewer
except ImportError:
    mujoco.viewer = None


WORKSPACE_ROOT = Path("/home/dex/beyondmimic_ws")
DEFAULT_XML_PATH = Path("/home/dex/engineai_ros2_workspace-community/src/simulation/mujoco/assets/resource/pm_v2.xml")
DEFAULT_POLICY_PATH = WORKSPACE_ROOT / "motion_tracking_controller" / "policy" / "pm01" / "fight" / "policy.onnx"

PM01_JOINT_NAMES = (
    "J00_HIP_PITCH_L",
    "J01_HIP_ROLL_L",
    "J02_HIP_YAW_L",
    "J03_KNEE_PITCH_L",
    "J04_ANKLE_PITCH_L",
    "J05_ANKLE_ROLL_L",
    "J06_HIP_PITCH_R",
    "J07_HIP_ROLL_R",
    "J08_HIP_YAW_R",
    "J09_KNEE_PITCH_R",
    "J10_ANKLE_PITCH_R",
    "J11_ANKLE_ROLL_R",
    "J12_WAIST_YAW",
    "J13_SHOULDER_PITCH_L",
    "J14_SHOULDER_ROLL_L",
    "J15_SHOULDER_YAW_L",
    "J16_ELBOW_PITCH_L",
    "J17_ELBOW_YAW_L",
    "J18_SHOULDER_PITCH_R",
    "J19_SHOULDER_ROLL_R",
    "J20_SHOULDER_YAW_R",
    "J21_ELBOW_PITCH_R",
    "J22_ELBOW_YAW_R",
    "J23_HEAD_YAW",
)

# ONNX / NPZ joint order follows IsaacLab articulation order, not the URDF declaration order above.
PM01_POLICY_JOINT_NAMES = (
    "J00_HIP_PITCH_L",
    "J06_HIP_PITCH_R",
    "J12_WAIST_YAW",
    "J01_HIP_ROLL_L",
    "J07_HIP_ROLL_R",
    "J13_SHOULDER_PITCH_L",
    "J18_SHOULDER_PITCH_R",
    "J23_HEAD_YAW",
    "J02_HIP_YAW_L",
    "J08_HIP_YAW_R",
    "J14_SHOULDER_ROLL_L",
    "J19_SHOULDER_ROLL_R",
    "J03_KNEE_PITCH_L",
    "J09_KNEE_PITCH_R",
    "J15_SHOULDER_YAW_L",
    "J20_SHOULDER_YAW_R",
    "J04_ANKLE_PITCH_L",
    "J10_ANKLE_PITCH_R",
    "J16_ELBOW_PITCH_L",
    "J21_ELBOW_PITCH_R",
    "J05_ANKLE_ROLL_L",
    "J11_ANKLE_ROLL_R",
    "J17_ELBOW_YAW_L",
    "J22_ELBOW_YAW_R",
)

PM01_DEFAULT_JOINT_POS = np.array(
    [
        -0.1879,
        0.0118,
        0.1306,
        0.2876,
        -0.2426,
        -0.0062,
        -0.1399,
        0.0,
        -0.4919,
        0.2638,
        -0.2623,
        0.0,
        0.0,
        -0.2364,
        1.7385,
        0.1086,
        -0.1903,
        -0.0307,
        -0.3336,
        -1.6505,
        -0.1826,
        -0.3349,
        0.3378,
        0.0,
    ],
    dtype=np.float32,
)

PM01_KP = np.array(
    [
        200.0,
        150.0,
        150.0,
        200.0,
        150.0,
        150.0,
        200.0,
        150.0,
        150.0,
        200.0,
        150.0,
        150.0,
        200.0,
        80.0,
        80.0,
        80.0,
        80.0,
        80.0,
        80.0,
        80.0,
        80.0,
        80.0,
        80.0,
        80.0,
    ],
    dtype=np.float32,
)

PM01_KD = np.array(
    [
        7.0,
        3.0,
        7.0,
        7.0,
        7.0,
        7.0,
        7.0,
        3.0,
        7.0,
        7.0,
        7.0,
        7.0,
        3.0,
        3.0,
        3.0,
        3.0,
        3.0,
        3.0,
        3.0,
        3.0,
        3.0,
        3.0,
        3.0,
        3.0,
    ],
    dtype=np.float32,
)

PM01_ACTION_SCALE = np.array(
    [
        0.205,
        0.27333334,
        0.10166667,
        0.205,
        0.10166667,
        0.10166667,
        0.205,
        0.27333334,
        0.10166667,
        0.205,
        0.10166667,
        0.10166667,
        0.07625,
        0.190625,
        0.190625,
        0.190625,
        0.190625,
        0.190625,
        0.190625,
        0.190625,
        0.190625,
        0.190625,
        0.190625,
        0.190625,
    ],
    dtype=np.float32,
)

NAME_TO_MUJOCO_INDEX = {name: idx for idx, name in enumerate(PM01_JOINT_NAMES)}
POLICY_TO_MUJOCO = np.array([NAME_TO_MUJOCO_INDEX[name] for name in PM01_POLICY_JOINT_NAMES], dtype=np.int64)
PM01_DEFAULT_JOINT_POS_POLICY = PM01_DEFAULT_JOINT_POS[POLICY_TO_MUJOCO]
PM01_ACTION_SCALE_POLICY = PM01_ACTION_SCALE[POLICY_TO_MUJOCO]


def quat_normalize(quat_wxyz: np.ndarray) -> np.ndarray:
    quat_wxyz = np.asarray(quat_wxyz, dtype=np.float64)
    norm = np.linalg.norm(quat_wxyz)
    if norm < 1e-12:
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
    return quat_wxyz / norm


def quat_to_rotmat(quat_wxyz: np.ndarray) -> np.ndarray:
    w, x, y, z = quat_normalize(quat_wxyz)
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def rotmat_to_rot6d(rotmat: np.ndarray) -> np.ndarray:
    return rotmat[:, :2].reshape(-1).astype(np.float32)


def build_motion_anchor_obs(
    robot_pos_w: np.ndarray,
    robot_quat_wxyz: np.ndarray,
    ref_pos_w: np.ndarray,
    ref_quat_wxyz: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    robot_rot = quat_to_rotmat(robot_quat_wxyz)
    ref_rot = quat_to_rotmat(ref_quat_wxyz)
    pos_b = robot_rot.T @ (ref_pos_w - robot_pos_w)
    ori_b = robot_rot.T @ ref_rot
    return pos_b.astype(np.float32), rotmat_to_rot6d(ori_b)


def quintic_interpolate(
    q0: np.ndarray,
    q1: np.ndarray,
    duration: float,
    t: float,
) -> tuple[np.ndarray, np.ndarray]:
    if duration <= 1e-8:
        return q1.astype(np.float32), np.zeros_like(q1, dtype=np.float32)

    tau = np.clip(t / duration, 0.0, 1.0)
    tau2 = tau * tau
    tau3 = tau2 * tau
    tau4 = tau3 * tau
    tau5 = tau4 * tau

    s = 10.0 * tau3 - 15.0 * tau4 + 6.0 * tau5
    ds = (30.0 * tau2 - 60.0 * tau3 + 30.0 * tau4) / duration

    q = q0 + s * (q1 - q0)
    qd = ds * (q1 - q0)
    return q.astype(np.float32), qd.astype(np.float32)


class PM01MujocoPlayer:
    def __init__(
        self,
        xml_path: Path,
        policy_path: Path,
        decimation: int,
        sim_duration: float,
        headless: bool,
        warmup_duration: float,
        warmup_bias_threshold: float,
        hang_height: float,
        lowering_speed: float,
    ):
        self.xml_path = xml_path
        self.policy_path = policy_path
        self.decimation = decimation
        self.sim_duration = sim_duration
        self.headless = headless
        self.warmup_duration = warmup_duration
        self.warmup_bias_threshold = warmup_bias_threshold

        self.model = mujoco.MjModel.from_xml_path(str(xml_path))
        self.data = mujoco.MjData(self.model)
        self.session = ort.InferenceSession(str(policy_path), providers=["CPUExecutionProvider"])

        self.num_joints = len(PM01_JOINT_NAMES)
        if self.model.nq < 7 + self.num_joints:
            raise RuntimeError(f"Unexpected nq={self.model.nq}, expected at least {7 + self.num_joints}.")
        if self.model.nv < 6 + self.num_joints:
            raise RuntimeError(f"Unexpected nv={self.model.nv}, expected at least {6 + self.num_joints}.")

        self.qpos0 = self.data.qpos.copy()
        self.qvel0 = self.data.qvel.copy()

        self.last_action = np.zeros(self.num_joints, dtype=np.float32)
        self.time_step = 0
        self.target_pos = PM01_DEFAULT_JOINT_POS.copy()
        self.target_vel = np.zeros(self.num_joints, dtype=np.float32)

        self.mode = "hang_warmup"  # hang_warmup / hang_ready / policy

        self.hang_enabled = True
        self.hang_height = hang_height
        self.hang_xy_lock = True
        self.hang_yaw_lock = True
        self.hang_pos_w = np.zeros(3, dtype=np.float64)
        self.hang_quat_wxyz = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)

        self.lowering_speed = lowering_speed
        self.lowering_command = 0.0  # -1 lower, +1 raise, 0 stop

    def initialize_hang_pose(self) -> None:
        qpos = self.data.qpos.copy()
        self.hang_pos_w = qpos[:3].astype(np.float64)
        self.hang_pos_w[2] = max(float(self.hang_pos_w[2]), self.hang_height)
        self.hang_quat_wxyz = quat_normalize(qpos[3:7]).astype(np.float64)

        self.data.qpos[:3] = self.hang_pos_w
        self.data.qpos[3:7] = self.hang_quat_wxyz
        self.data.qvel[:6] = 0.0
        mujoco.mj_forward(self.model, self.data)

    def apply_hang_constraint(self) -> None:
        if not self.hang_enabled:
            return

        if self.hang_xy_lock:
            self.data.qpos[0] = self.hang_pos_w[0]
            self.data.qpos[1] = self.hang_pos_w[1]

        self.data.qpos[2] = self.hang_pos_w[2]

        if self.hang_yaw_lock:
            self.data.qpos[3:7] = self.hang_quat_wxyz

        self.data.qvel[:6] = 0.0

    def update_hang_target(self) -> None:
        if not self.hang_enabled:
            return

        dt = self.model.opt.timestep
        self.hang_pos_w[2] += self.lowering_command * self.lowering_speed * dt
        self.hang_pos_w[2] = float(np.clip(self.hang_pos_w[2], 0.60, 1.20))

    def run_policy(self, obs: np.ndarray, time_step: int) -> dict[str, np.ndarray]:
        outputs = self.session.run(
            None,
            {
                "obs": obs.reshape(1, -1).astype(np.float32),
                "time_step": np.array([[time_step]], dtype=np.float32),
            },
        )
        names = [output.name for output in self.session.get_outputs()]
        return {name: value[0] for name, value in zip(names, outputs, strict=True)}

    def get_robot_state(self) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        qpos = self.data.qpos.copy()
        qvel = self.data.qvel.copy()

        base_pos = qpos[:3].astype(np.float32)
        base_quat = quat_normalize(qpos[3:7]).astype(np.float32)
        joint_pos = qpos[7 : 7 + self.num_joints].astype(np.float32)
        joint_vel = qvel[6 : 6 + self.num_joints].astype(np.float32)

        vel_world = qvel[:3].astype(np.float64)
        base_rot = quat_to_rotmat(base_quat)
        base_lin_vel_b = (base_rot.T @ vel_world).astype(np.float32)
        base_ang_vel_b = qvel[3:6].astype(np.float32)
        return (
            base_pos,
            base_quat,
            base_lin_vel_b,
            base_ang_vel_b,
            joint_pos[POLICY_TO_MUJOCO],
            joint_vel[POLICY_TO_MUJOCO],
        )

    def build_observation(self, reference: dict[str, np.ndarray]) -> np.ndarray:
        base_pos, base_quat, base_lin_vel_b, base_ang_vel_b, joint_pos, joint_vel = self.get_robot_state()

        ref_joint_pos = reference["joint_pos"].astype(np.float32)
        ref_joint_vel = reference["joint_vel"].astype(np.float32)
        ref_body_pos = reference["body_pos_w"].astype(np.float32)
        ref_body_quat = reference["body_quat_w"].astype(np.float32)

        motion_anchor_pos_b, motion_anchor_ori_b = build_motion_anchor_obs(
            robot_pos_w=base_pos,
            robot_quat_wxyz=base_quat,
            ref_pos_w=ref_body_pos[0],
            ref_quat_wxyz=ref_body_quat[0],
        )

        return np.concatenate(
            [
                ref_joint_pos,
                ref_joint_vel,
                motion_anchor_pos_b,
                motion_anchor_ori_b,
                base_lin_vel_b,
                base_ang_vel_b,
                joint_pos - PM01_DEFAULT_JOINT_POS_POLICY,
                joint_vel,
                self.last_action,
            ],
            dtype=np.float32,
        )

    def step_controller(self) -> None:
        reference = self.run_policy(np.zeros(135, dtype=np.float32), self.time_step)
        obs = self.build_observation(reference)
        policy_out = self.run_policy(obs, self.time_step)

        self.last_action = policy_out["actions"].astype(np.float32)
        target_pos_policy = PM01_DEFAULT_JOINT_POS_POLICY + PM01_ACTION_SCALE_POLICY * self.last_action
        self.target_pos = PM01_DEFAULT_JOINT_POS.copy()
        self.target_vel = np.zeros(self.num_joints, dtype=np.float32)
        self.target_pos[POLICY_TO_MUJOCO] = target_pos_policy
        self.time_step += 1

    def apply_pd(self) -> None:
        qpos = self.data.qpos[7 : 7 + self.num_joints]
        qvel = self.data.qvel[6 : 6 + self.num_joints]
        torque = PM01_KP * (self.target_pos - qpos) + PM01_KD * (self.target_vel - qvel)

        if self.model.nu >= self.num_joints:
            self.data.ctrl[: self.num_joints] = torque
        else:
            self.data.qfrc_applied[6 : 6 + self.num_joints] = torque

    def reset_state(self) -> None:
        self.last_action.fill(0.0)
        self.time_step = 0
        self.target_pos = PM01_DEFAULT_JOINT_POS.copy()
        self.target_vel = np.zeros(self.num_joints, dtype=np.float32)

        self.mode = "hang_warmup"
        self.hang_enabled = True
        self.lowering_command = 0.0

        self.data.qpos[:] = self.qpos0
        self.data.qvel[:] = self.qvel0
        if self.model.nu > 0:
            self.data.ctrl[:] = 0.0
        self.data.qfrc_applied[:] = 0.0

        self.initialize_hang_pose()
        mujoco.mj_forward(self.model, self.data)

    def run_warmup(self, viewer=None) -> None:
        q_init = self.data.qpos[7 : 7 + self.num_joints].copy().astype(np.float32)
        q_goal = PM01_DEFAULT_JOINT_POS.copy()

        max_bias = float(np.max(np.abs(q_init - q_goal)))
        if max_bias > self.warmup_bias_threshold:
            print(
                f"[WARN] Warmup joint bias is large: max |q_init-q_goal| = {max_bias:.3f} rad "
                f"> threshold {self.warmup_bias_threshold:.3f} rad. Continue anyway in MuJoCo."
            )

        total_steps = int(np.ceil(self.warmup_duration / self.model.opt.timestep))

        self.last_action.fill(0.0)
        self.time_step = 0
        self.mode = "hang_warmup"

        for step in range(total_steps):
            phase = min(step * self.model.opt.timestep, self.warmup_duration)
            q_cmd, qd_cmd = quintic_interpolate(q_init, q_goal, self.warmup_duration, phase)

            self.target_pos = q_cmd
            self.target_vel = qd_cmd

            if viewer is not None:
                with viewer.lock():
                    self.apply_pd()
                    mujoco.mj_step(self.model, self.data)
                    self.apply_hang_constraint()
                    mujoco.mj_forward(self.model, self.data)
                viewer.sync()
                time.sleep(self.model.opt.timestep)
            else:
                self.apply_pd()
                mujoco.mj_step(self.model, self.data)
                self.apply_hang_constraint()
                mujoco.mj_forward(self.model, self.data)

        self.target_pos = q_goal.copy()
        self.target_vel = np.zeros_like(q_goal, dtype=np.float32)
        self.mode = "hang_ready"

    def _single_step(self, sim_step: int) -> int:
        if self.mode == "hang_ready":
            self.update_hang_target()
            self.apply_pd()
            mujoco.mj_step(self.model, self.data)
            self.apply_hang_constraint()
            mujoco.mj_forward(self.model, self.data)
            return sim_step + 1

        if self.mode == "policy":
            if sim_step % self.decimation == 0:
                self.step_controller()
            self.apply_pd()
            mujoco.mj_step(self.model, self.data)
            return sim_step + 1

        return sim_step

    def run(self) -> None:
        total_steps = int(self.sim_duration / self.model.opt.timestep)

        if not self.headless and mujoco.viewer is None:
            raise RuntimeError("mujoco.viewer is not available. Use --headless or install viewer support.")

        self.reset_state()

        if self.headless:
            print("[INFO] Hanging warmup to PM01_DEFAULT_JOINT_POS...")
            self.run_warmup(viewer=None)
            print("[INFO] Warmup finished. Releasing hanger and entering policy...")

            self.hang_enabled = False
            self.lowering_command = 0.0
            self.mode = "policy"

            for sim_step in range(total_steps):
                if sim_step % self.decimation == 0:
                    self.step_controller()
                self.apply_pd()
                mujoco.mj_step(self.model, self.data)
            return

        paused = False
        request_reset = False
        request_rewarmup = False
        sim_step = 0

        def key_callback(keycode: int) -> None:
            nonlocal paused, request_reset, request_rewarmup, sim_step

            try:
                key = chr(keycode).lower()
            except ValueError:
                return

            if key == " ":
                paused = not paused
                print(f"[INFO] {'Paused' if paused else 'Running'}")

            elif key == "r":
                request_reset = True

            elif key == "w":
                request_rewarmup = True

            elif key == "j":
                self.lowering_command = -1.0
                print("[INFO] Lowering hanger")

            elif key == "k":
                self.lowering_command = +1.0
                print("[INFO] Raising hanger")

            elif key == "u":
                self.lowering_command = 0.0
                print("[INFO] Stop hanger motion")

            elif key == "h":
                self.hang_enabled = not self.hang_enabled
                print(f"[INFO] Hang {'enabled' if self.hang_enabled else 'released'}")

            elif key == "p":
                self.hang_enabled = False
                self.lowering_command = 0.0
                self.mode = "policy"
                self.time_step = 0
                self.last_action.fill(0.0)
                print("[INFO] Policy started")

            elif key == "s" and paused:
                with viewer.lock():
                    sim_step = self._single_step(sim_step)
                viewer.sync()
                print("[INFO] Step once while paused")

        with mujoco.viewer.launch_passive(self.model, self.data, key_callback=key_callback) as viewer:
            start = time.time()

            print("[INFO] Hanging warmup to PM01_DEFAULT_JOINT_POS...")
            self.run_warmup(viewer=viewer)
            print("[INFO] Warmup finished. Robot is hanging.")
            print("[INFO] Keys:")
            print("       j: lower hanger")
            print("       k: raise hanger")
            print("       u: stop hanger motion")
            print("       p: release hanger and start policy")
            print("       h: toggle hanger on/off")
            print("       r: reset and warmup again")
            print("       w: re-hang and re-warmup")
            print("       space: pause/resume")
            print("       s: single-step while paused")

            while viewer.is_running() and sim_step < total_steps:
                t0 = time.time()

                if request_reset:
                    with viewer.lock():
                        self.reset_state()
                    request_reset = False
                    print("[INFO] Reset complete, re-running warmup...")
                    self.run_warmup(viewer=viewer)
                    viewer.sync()
                    time.sleep(0.01)
                    continue

                if request_rewarmup:
                    with viewer.lock():
                        self.hang_enabled = True
                        self.lowering_command = 0.0
                        self.initialize_hang_pose()
                    request_rewarmup = False
                    print("[INFO] Re-hanging and re-running warmup...")
                    self.run_warmup(viewer=viewer)
                    viewer.sync()
                    time.sleep(0.01)
                    continue

                if not paused:
                    with viewer.lock():
                        sim_step = self._single_step(sim_step)

                viewer.sync()

                if paused:
                    time.sleep(0.01)
                    continue

                sleep_time = self.model.opt.timestep - (time.time() - t0)
                if sleep_time > 0:
                    time.sleep(sleep_time)

            print(f"[INFO] Finished {sim_step} sim steps in {time.time() - start:.2f}s.")


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Run PM01 ONNX policy in MuJoCo with hanging warmup + quintic PD interpolation."
    )
    parser.add_argument("--xml", type=Path, default=DEFAULT_XML_PATH, help="Path to PM01 MuJoCo XML.")
    parser.add_argument("--policy", type=Path, default=DEFAULT_POLICY_PATH, help="Path to PM01 ONNX policy.")
    parser.add_argument("--decimation", type=int, default=4, help="Policy update interval in sim steps.")
    parser.add_argument("--sim-duration", type=float, default=12.0, help="Policy simulation duration in seconds.")
    parser.add_argument("--warmup-duration", type=float, default=2.0, help="Quintic PD warmup duration in seconds.")
    parser.add_argument(
        "--warmup-bias-threshold",
        type=float,
        default=1.5,
        help="Max allowed |current_joint - PM01_DEFAULT_JOINT_POS| before warning.",
    )
    parser.add_argument("--hang-height", type=float, default=0.95, help="Initial hanging base height.")
    parser.add_argument("--lowering-speed", type=float, default=0.20, help="Hanger raising/lowering speed in m/s.")
    parser.add_argument("--headless", action="store_true", help="Run without viewer.")
    args = parser.parse_args()

    if not args.xml.is_file():
        raise FileNotFoundError(f"MuJoCo XML not found: {args.xml}")
    if not args.policy.is_file():
        raise FileNotFoundError(f"ONNX policy not found: {args.policy}")

    player = PM01MujocoPlayer(
        xml_path=args.xml,
        policy_path=args.policy,
        decimation=args.decimation,
        sim_duration=args.sim_duration,
        headless=args.headless,
        warmup_duration=args.warmup_duration,
        warmup_bias_threshold=args.warmup_bias_threshold,
        hang_height=args.hang_height,
        lowering_speed=args.lowering_speed,
    )
    player.run()


if __name__ == "__main__":
    main()

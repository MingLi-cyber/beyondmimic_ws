#!/usr/bin/env python3
from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

import pm01_mujoco_play as base

# PM01 MuJoCo player for WSE policies.
# The runtime path is the same as the standard player, but the observation must match
# Tracking-Flat-PM01-Wo-State-Estimation-v0: no motion_anchor_pos_b and no base_lin_vel.

DEFAULT_CONFIG_PATH = base.WORKSPACE_ROOT / "motion_tracking_controller" / "config" / "pm01" / "mujoco_play" / "walk_wse.yaml"


class PM01MujocoWSEPlayer(base.PM01MujocoPlayer):
    def __init__(self, config: base.PM01PlayConfig, headless: bool, show_ghost: bool = True):
        super().__init__(config=config, headless=headless, show_ghost=show_ghost)
        if self.obs_dim != 129:
            raise ValueError(
                f"{self.policy_path} expects obs dim {self.obs_dim}, but pm01_mujoco_play_wse.py requires a 129-dim WSE policy."
            )

    def build_observation(self, reference: dict[str, np.ndarray]) -> np.ndarray:
        base_pos, base_quat, _base_lin_vel_b, base_ang_vel_b, joint_pos, joint_vel = self.get_robot_state()

        ref_joint_pos = reference["joint_pos"].astype(np.float32)
        ref_joint_vel = reference["joint_vel"].astype(np.float32)
        ref_body_pos = reference["body_pos_w"].astype(np.float32)
        ref_body_quat = reference["body_quat_w"].astype(np.float32)

        _motion_anchor_pos_b, motion_anchor_ori_b = base.build_motion_anchor_obs(
            robot_pos_w=base_pos,
            robot_quat_wxyz=base_quat,
            ref_pos_w=ref_body_pos[0],
            ref_quat_wxyz=ref_body_quat[0],
        )

        return np.concatenate(
            [
                # command
                ref_joint_pos,
                ref_joint_vel,
                # WSE observation keeps anchor orientation, but drops anchor position
                # and base linear velocity.
                motion_anchor_ori_b,
                base_ang_vel_b,
                # robot state
                joint_pos - self.default_joint_pos_policy,
                joint_vel,
                # previous action
                self.last_action,
            ],
            dtype=np.float32,
        )


def main() -> None:
    parser = argparse.ArgumentParser(
        description=(
            "Run PM01 ONNX policy in MuJoCo for Tracking-Flat-PM01-Wo-State-Estimation-v0. "
            "Observation matches the weak-observation training setup."
        )
    )
    parser.add_argument(
        "--config",
        type=Path,
        default=DEFAULT_CONFIG_PATH,
        help="YAML config for PM01 MuJoCo play with WSE policy.",
    )
    parser.add_argument("--sim-duration", type=float, default=None, help="Override simulation duration in seconds.")
    parser.add_argument("--warmup-duration", type=float, default=None, help="Override quintic PD warmup duration.")
    parser.add_argument("--control-hz", type=float, default=None, help="Override control frequency in Hz.")
    parser.add_argument(
        "--warmup-bias-threshold",
        type=float,
        default=None,
        help="Override the warning threshold for |current_joint - configured default_joint_pos|.",
    )
    parser.add_argument(
        "--reference-yaw-offset-deg",
        type=float,
        default=None,
        help="Override the world-frame yaw offset applied to the reference motion.",
    )
    parser.add_argument("--no-ghost", action="store_true", help="Disable rendering the reference ghost robot.")
    parser.add_argument("--headless", action="store_true", help="Run without viewer.")
    args = parser.parse_args()

    config = base.load_play_config(args.config)
    if args.sim_duration is not None:
        config.sim_duration = args.sim_duration
    if args.warmup_duration is not None:
        config.warmup_duration = args.warmup_duration
    if args.control_hz is not None:
        config.control_hz = args.control_hz
    if args.warmup_bias_threshold is not None:
        config.warmup_bias_threshold = args.warmup_bias_threshold
    if args.reference_yaw_offset_deg is not None:
        config.reference_yaw_offset_deg = args.reference_yaw_offset_deg

    if not config.xml_path.is_file():
        raise FileNotFoundError(f"MuJoCo XML not found: {config.xml_path}")
    if not config.policy_path.is_file():
        raise FileNotFoundError(f"ONNX policy not found: {config.policy_path}")
    if not config.motion_file.is_file():
        raise FileNotFoundError(f"Motion file not found: {config.motion_file}")

    print(f"[INFO] Using PM01 WSE play config: {config.name}")
    print(f"[INFO]   XML: {config.xml_path}")
    print(f"[INFO]   policy: {config.policy_path}")
    print(f"[INFO]   motion: {config.motion_file}")
    print(f"[INFO]   control_hz: {config.control_hz}")

    player = PM01MujocoWSEPlayer(config=config, headless=args.headless, show_ghost=not args.no_ghost)
    player.run()


if __name__ == "__main__":
    main()

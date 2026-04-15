# Copyright (c) 2022-2024, The Isaac Lab Project Developers.
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Script to train RL agent with RSL-RL."""

"""Launch Isaac Sim Simulator first."""

import argparse
import sys

import numpy as np
from isaaclab.app import AppLauncher

# local imports
import cli_args  # isort: skip

# add argparse arguments
parser = argparse.ArgumentParser(description="Train an RL agent with RSL-RL.")
parser.add_argument("--video", action="store_true", default=False, help="Record videos during training.")
parser.add_argument("--video_length", type=int, default=200, help="Length of the recorded video (in steps).")
parser.add_argument("--video_interval", type=int, default=2000, help="Interval between video recordings (in steps).")
parser.add_argument("--num_envs", type=int, default=None, help="Number of environments to simulate.")
parser.add_argument("--task", type=str, default=None, help="Name of the task.")
parser.add_argument("--seed", type=int, default=None, help="Seed used for the environment")
parser.add_argument("--max_iterations", type=int, default=None, help="RL Policy training iterations.")
parser.add_argument("--registry_name", type=str, default=None, help="The name of the wand registry.")
parser.add_argument("--motion_file", type=str, default=None, help="Local motion npz file to train against.")

# append RSL-RL cli arguments
cli_args.add_rsl_rl_args(parser)
# append AppLauncher cli args
AppLauncher.add_app_launcher_args(parser)
args_cli, hydra_args = parser.parse_known_args()

# always enable cameras to record video
if args_cli.video:
    args_cli.enable_cameras = True

# clear out sys.argv for Hydra
sys.argv = [sys.argv[0]] + hydra_args

# launch omniverse app
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

"""Rest everything follows."""

import gymnasium as gym
import os
import pathlib
import torch
from datetime import datetime

from isaaclab.assets import ArticulationCfg
from isaaclab.envs import (
    DirectMARLEnv,
    DirectMARLEnvCfg,
    DirectRLEnvCfg,
    ManagerBasedRLEnvCfg,
    multi_agent_to_single_agent,
)
from isaaclab.utils.dict import print_dict
#from isaaclab.utils.io import dump_pickle, dump_yaml
import pickle
import yaml

# [修正] 参数顺序改为 (filename, data) 以匹配调用逻辑
def dump_pickle(filename, data):
    os.makedirs(os.path.dirname(filename), exist_ok=True)
    with open(filename, "wb") as f:
        pickle.dump(data, f)

def dump_yaml(filename, data):
    os.makedirs(os.path.dirname(filename), exist_ok=True)
    # 尝试把配置对象转为字典，如果无法直接序列化
    try:
        data = data.to_dict()
    except AttributeError:
        pass 
        
    with open(filename, "w") as f:
        yaml.dump(data, f)

from isaaclab_rl.rsl_rl import RslRlOnPolicyRunnerCfg, RslRlVecEnvWrapper
from isaaclab_tasks.utils import get_checkpoint_path
from isaaclab_tasks.utils.hydra import hydra_task_config

# Import extensions to set up environment tasks
import whole_body_tracking.tasks  # noqa: F401
from whole_body_tracking.robots.pm01 import PM01_JOINT_NAMES
from whole_body_tracking.utils.my_on_policy_runner import MotionOnPolicyRunner as OnPolicyRunner

torch.backends.cuda.matmul.allow_tf32 = True
torch.backends.cudnn.allow_tf32 = True
torch.backends.cudnn.deterministic = False
torch.backends.cudnn.benchmark = False


def _resolve_motion_file() -> str:
    if args_cli.motion_file:
        motion_file = pathlib.Path(args_cli.motion_file).expanduser()
        if not motion_file.is_file():
            raise FileNotFoundError(f"Motion file not found: {motion_file}")
        return str(motion_file)

    if args_cli.registry_name:
        registry_name = args_cli.registry_name
        if ":" not in registry_name:
            registry_name += ":latest"

        import wandb

        api = wandb.Api()
        artifact = api.artifact(registry_name)
        download_path = pathlib.Path(artifact.download()) / "motion.npz"
        if not download_path.is_file():
            raise FileNotFoundError(f"Artifact {registry_name} did not contain motion.npz")
        return str(download_path)

    raise ValueError("Provide either --motion_file or --registry_name.")


def _configure_fight_initial_state(env_cfg: ManagerBasedRLEnvCfg, motion_file: str):
    """Align the robot's nominal initial state with the first frame of the motion file."""
    if "PM01-Fight" not in args_cli.task:
        return

    with np.load(motion_file) as motion:
        required_keys = ("body_pos_w", "body_quat_w", "body_lin_vel_w", "body_ang_vel_w", "joint_pos", "joint_vel")
        missing_keys = [key for key in required_keys if key not in motion]
        if missing_keys:
            raise KeyError(f"Motion file is missing required keys: {missing_keys}")

        root_pos = tuple(float(v) for v in motion["body_pos_w"][0, 0])
        root_rot = tuple(float(v) for v in motion["body_quat_w"][0, 0])
        root_lin_vel = tuple(float(v) for v in motion["body_lin_vel_w"][0, 0])
        root_ang_vel = tuple(float(v) for v in motion["body_ang_vel_w"][0, 0])

        joint_pos_frame = motion["joint_pos"][0]
        joint_vel_frame = motion["joint_vel"][0]
        if joint_pos_frame.shape[0] != len(PM01_JOINT_NAMES):
            raise ValueError(
                f"Motion joint dimension {joint_pos_frame.shape[0]} does not match PM01 joints {len(PM01_JOINT_NAMES)}."
            )

        joint_pos = {name: float(value) for name, value in zip(PM01_JOINT_NAMES, joint_pos_frame)}
        joint_vel = {name: float(value) for name, value in zip(PM01_JOINT_NAMES, joint_vel_frame)}

    env_cfg.scene.robot.init_state = ArticulationCfg.InitialStateCfg(
        pos=root_pos,
        rot=root_rot,
        lin_vel=root_lin_vel,
        ang_vel=root_ang_vel,
        joint_pos=joint_pos,
        joint_vel=joint_vel,
    )
    print("[INFO] Fight initial state aligned to motion first frame.")


@hydra_task_config(args_cli.task, "rsl_rl_cfg_entry_point")
def main(env_cfg: ManagerBasedRLEnvCfg | DirectRLEnvCfg | DirectMARLEnvCfg, agent_cfg: RslRlOnPolicyRunnerCfg):
    """Train with RSL-RL agent."""
    # override configurations with non-hydra CLI arguments
    agent_cfg = cli_args.update_rsl_rl_cfg(agent_cfg, args_cli)
    env_cfg.scene.num_envs = args_cli.num_envs if args_cli.num_envs is not None else env_cfg.scene.num_envs
    agent_cfg.max_iterations = (
        args_cli.max_iterations if args_cli.max_iterations is not None else agent_cfg.max_iterations
    )

    # set the environment seed
    # note: certain randomizations occur in the environment initialization so we set the seed here
    env_cfg.seed = agent_cfg.seed
    env_cfg.sim.device = args_cli.device if args_cli.device is not None else env_cfg.sim.device

    env_cfg.commands.motion.motion_file = _resolve_motion_file()
    print(f"[INFO] Using motion file: {env_cfg.commands.motion.motion_file}")
    _configure_fight_initial_state(env_cfg, env_cfg.commands.motion.motion_file)
    # specify directory for logging experiments
    log_root_path = os.path.join("logs", "rsl_rl", agent_cfg.experiment_name)
    log_root_path = os.path.abspath(log_root_path)
    print(f"[INFO] Logging experiment in directory: {log_root_path}")
    # specify directory for logging runs: {time-stamp}_{run_name}
    log_dir = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    if agent_cfg.run_name:
        log_dir += f"_{agent_cfg.run_name}"
    log_dir = os.path.join(log_root_path, log_dir)

    # create isaac environment
    env = gym.make(args_cli.task, cfg=env_cfg, render_mode="rgb_array" if args_cli.video else None)
    # wrap for video recording
    if args_cli.video:
        video_kwargs = {
            "video_folder": os.path.join(log_dir, "videos", "train"),
            "step_trigger": lambda step: step % args_cli.video_interval == 0,
            "video_length": args_cli.video_length,
            "disable_logger": True,
        }
        print("[INFO] Recording videos during training.")
        print_dict(video_kwargs, nesting=4)
        env = gym.wrappers.RecordVideo(env, **video_kwargs)

    # convert to single-agent instance if required by the RL algorithm
    if isinstance(env.unwrapped, DirectMARLEnv):
        env = multi_agent_to_single_agent(env)

    # wrap around environment for rsl-rl
    env = RslRlVecEnvWrapper(env)

    # create runner from rsl-rl
    runner = OnPolicyRunner(
        env,
        agent_cfg.to_dict(),
        log_dir=log_dir,
        device=agent_cfg.device,
        registry_name=args_cli.registry_name,
    )
    # write git state to logs
    runner.add_git_repo_to_log(__file__)
    # save resume path before creating a new log_dir
    if agent_cfg.resume:
        # get path to previous checkpoint
        resume_path = get_checkpoint_path(log_root_path, agent_cfg.load_run, agent_cfg.load_checkpoint)
        print(f"[INFO]: Loading model checkpoint from: {resume_path}")
        # load previously trained model
        runner.load(resume_path)

    # dump the configuration into log-directory
    dump_yaml(os.path.join(log_dir, "params", "env.yaml"), env_cfg)
    dump_yaml(os.path.join(log_dir, "params", "agent.yaml"), agent_cfg)
    dump_pickle(os.path.join(log_dir, "params", "env.pkl"), env_cfg)
    dump_pickle(os.path.join(log_dir, "params", "agent.pkl"), agent_cfg)

    # run training
    runner.learn(num_learning_iterations=agent_cfg.max_iterations, init_at_random_ep_len=True)

    # close the simulator
    env.close()


if __name__ == "__main__":
    # run the main function
    main()
    # close sim app
    simulation_app.close()

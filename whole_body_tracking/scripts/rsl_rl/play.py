"""Script to play a checkpoint if an RL agent from RSL-RL."""

"""Launch Isaac Sim Simulator first."""

import argparse
import sys

from isaaclab.app import AppLauncher

# local imports
import cli_args  # isort: skip

# add argparse arguments
parser = argparse.ArgumentParser(description="Train an RL agent with RSL-RL.")
parser.add_argument("--video", action="store_true", default=False, help="Record videos during training.")
parser.add_argument("--video_length", type=int, default=200, help="Length of the recorded video (in steps).")
parser.add_argument(
    "--disable_fabric", action="store_true", default=False, help="Disable fabric and use USD I/O operations."
)
parser.add_argument("--num_envs", type=int, default=None, help="Number of environments to simulate.")
parser.add_argument("--task", type=str, default=None, help="Name of the task.")
parser.add_argument("--motion_file", type=str, default=None, help="Path to the motion file.")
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
import shutil
import numpy as np
import torch
from types import SimpleNamespace

from rsl_rl.runners import OnPolicyRunner

from isaaclab.envs import (
    DirectMARLEnv,
    DirectMARLEnvCfg,
    DirectRLEnvCfg,
    ManagerBasedRLEnvCfg,
    multi_agent_to_single_agent,
)
from isaaclab.utils.dict import print_dict
from isaaclab_rl.rsl_rl import RslRlOnPolicyRunnerCfg, RslRlVecEnvWrapper
from isaaclab_tasks.utils import get_checkpoint_path
from isaaclab_tasks.utils.hydra import hydra_task_config

# Import extensions to set up environment tasks
import whole_body_tracking.tasks  # noqa: F401
from whole_body_tracking.utils.exporter import (
    attach_onnx_metadata,
    export_motion_policy_as_onnx,
    export_motion_policy_as_pt,
)


def _get_export_policy(ppo_runner: OnPolicyRunner):
    policy = ppo_runner.alg.get_policy() if hasattr(ppo_runner.alg, "get_policy") else ppo_runner.alg.policy
    if hasattr(policy, "actor") or hasattr(policy, "student"):
        return policy

    export_policy = SimpleNamespace(
        actor=policy,
        is_recurrent=getattr(policy, "is_recurrent", False),
    )
    if getattr(export_policy, "is_recurrent", False) and hasattr(ppo_runner.alg, "memory_a"):
        export_policy.memory_a = ppo_runner.alg.memory_a
    return export_policy


def _resolve_wandb_motion_file(wandb_run) -> str | None:
    art = next((artifact for artifact in wandb_run.used_artifacts() if artifact.type == "motions"), None)
    if art is None:
        return None

    motion_file = pathlib.Path(art.download()) / "motion.npz"
    if motion_file.is_file():
        return str(motion_file)
    return None


def _resolve_local_checkpoint(log_root_path: str, agent_cfg: RslRlOnPolicyRunnerCfg) -> str:
    resume_path = get_checkpoint_path(log_root_path, agent_cfg.load_run, agent_cfg.load_checkpoint)
    if not os.path.isfile(resume_path):
        raise FileNotFoundError(f"Checkpoint not found: {resume_path}")
    return resume_path


def _resolve_default_pm01_motion_file(task_name: str) -> str | None:
    repo_root = pathlib.Path(__file__).resolve().parents[2]
    motion_dir = repo_root / "motions"
    if task_name.startswith("Tracking-Flat-PM01-Fight"):
        return str(motion_dir / "fight_pm01.npz")
    if task_name.startswith("Tracking-Flat-PM01-Fight_LM"):
        return str(motion_dir / "fight_lm_pm01.npz")
    if task_name.startswith("Tracking-Flat-PM01-Dance"):
        return str(motion_dir / "dance_pm01.npz")
    if task_name.startswith("Tracking-Flat-PM01-Wander"):
        return str(motion_dir / "wander_pm01.npz")
    return None


def _validate_pm01_task_motion_pair(task_name: str, motion_file: str) -> None:
    if not task_name.startswith("Tracking-Flat-PM01"):
        return
    motion_name = pathlib.Path(motion_file).name.lower()
    if task_name.startswith("Tracking-Flat-PM01-Fight") and "fight" not in motion_name:
        raise ValueError(
            f"Task [{task_name}] expects a fight motion file, got [{motion_file}]. "
            "Please pass --motion_file <.../fight_pm01.npz>."
        )
    if task_name.startswith("Tracking-Flat-PM01-Dance") and "dance" not in motion_name:
        raise ValueError(
            f"Task [{task_name}] expects a dance motion file, got [{motion_file}]. "
            "Please pass --motion_file <.../dance_pm01.npz>."
        )
    if task_name.startswith("Tracking-Flat-PM01-Fight_LM") and "fight_lm" not in motion_name:
        raise ValueError(
            f"Task [{task_name}] expects a fight_lm motion file, got [{motion_file}]. "
            "Please pass --motion_file <.../fight_lm_pm01.npz>."
        )
    if task_name.startswith("Tracking-Flat-PM01-Wander") and not any(
        key in motion_name for key in ("walk", "wander")
    ):
        raise ValueError(
            f"Task [{task_name}] expects a wander/walk motion file, got [{motion_file}]. "
            "Please pass --motion_file <.../wander_pm01.npz>."
        )


def _pm01_policy_export_dirs_from_task(task_name: str) -> tuple[str, str] | None:
    prefix = "Tracking-Flat-PM01"
    if not task_name.startswith(prefix):
        return None

    suffix = task_name[len(prefix) :]
    if suffix.startswith("-"):
        suffix = suffix[1:]
    if suffix.endswith("-v0"):
        suffix = suffix[:-3]
    if suffix.endswith("-Play"):
        suffix = suffix[:-5]

    parts = [part for part in suffix.split("-") if part]
    if parts and parts[0] == "Fight":
        category = "fight"
        parts = parts[1:]
    elif parts and parts[0] == "Dance":
        category = "dance"
        parts = parts[1:]
    elif parts and parts[0] == "Fight_LM":
        category = "fight_lm"
        parts = parts[1:]
    else:
        category = "walk"
        if parts and parts[0] == "Walk":
            parts = parts[1:]

    variant = "flat" if not parts else "_".join(part.lower() for part in parts)
    return category, variant


ASSETS_DIR = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..", "..", "..", "assets")
)


def _export_to_assets(task_name: str, export_model_dir: str) -> None:
    export_dirs = _pm01_policy_export_dirs_from_task(task_name)
    if export_dirs is None:
        return
    category, _variant = export_dirs

    target_dir = os.path.join(ASSETS_DIR, "policies", category)
    os.makedirs(target_dir, exist_ok=True)

    for filename in ("policy.pt", "policy.onnx"):
        src = os.path.join(export_model_dir, filename)
        if os.path.isfile(src):
            shutil.copy2(src, os.path.join(target_dir, filename))
            print(f"[INFO]: Exported {filename} to: {target_dir}")


@hydra_task_config(args_cli.task, "rsl_rl_cfg_entry_point")
def main(env_cfg: ManagerBasedRLEnvCfg | DirectRLEnvCfg | DirectMARLEnvCfg, agent_cfg: RslRlOnPolicyRunnerCfg):
    """Play with RSL-RL agent."""
    agent_cfg: RslRlOnPolicyRunnerCfg = cli_args.parse_rsl_rl_cfg(args_cli.task, args_cli)
    env_cfg.scene.num_envs = args_cli.num_envs if args_cli.num_envs is not None else env_cfg.scene.num_envs

    # specify directory for logging experiments
    log_root_path = os.path.join("logs", "rsl_rl", agent_cfg.experiment_name)
    log_root_path = os.path.abspath(log_root_path)

    if args_cli.wandb_path:
        import wandb

        run_path = args_cli.wandb_path

        api = wandb.Api()
        if "model" in args_cli.wandb_path:
            run_path = "/".join(args_cli.wandb_path.split("/")[:-1])
        wandb_run = api.run(run_path)
        # loop over files in the run
        files = [file.name for file in wandb_run.files() if "model" in file.name]
        # files are all model_xxx.pt find the largest filename
        if "model" in args_cli.wandb_path:
            file = args_cli.wandb_path.split("/")[-1]
        else:
            file = max(files, key=lambda x: int(x.split("_")[1].split(".")[0]))

        wandb_file = wandb_run.file(str(file))
        wandb_file.download("./logs/rsl_rl/temp", replace=True)

        print(f"[INFO]: Loading model checkpoint from: {run_path}/{file}")
        resume_path = f"./logs/rsl_rl/temp/{file}"

        if args_cli.motion_file is not None:
            print(f"[INFO]: Using motion file from CLI: {args_cli.motion_file}")
            env_cfg.commands.motion.motion_file = args_cli.motion_file
        else:
            wandb_motion_file = _resolve_wandb_motion_file(wandb_run)
            if wandb_motion_file:
                env_cfg.commands.motion.motion_file = wandb_motion_file
                print(f"[INFO]: Using motion artifact: {wandb_motion_file}")

    else:
        resume_path = _resolve_local_checkpoint(log_root_path, agent_cfg)
        print(f"[INFO]: Loading model checkpoint from: {resume_path}")

        if args_cli.motion_file is not None:
            print(f"[INFO]: Using motion file from CLI: {args_cli.motion_file}")
            env_cfg.commands.motion.motion_file = args_cli.motion_file

    if args_cli.motion_file is None:
        task_default_motion_file = _resolve_default_pm01_motion_file(args_cli.task)
        if task_default_motion_file is not None:
            env_cfg.commands.motion.motion_file = task_default_motion_file
            print(f"[INFO]: Using task default motion file: {task_default_motion_file}")

    _validate_pm01_task_motion_pair(args_cli.task, env_cfg.commands.motion.motion_file)
    if not os.path.isfile(env_cfg.commands.motion.motion_file):
        raise FileNotFoundError(
            f"Motion file not found: {env_cfg.commands.motion.motion_file}. "
            "Pass --motion_file explicitly or provide a WandB run with a motions artifact."
        )

    # auto-set episode_length_s from motion NPZ for Play tasks
    if "-Play" in args_cli.task:
        with np.load(env_cfg.commands.motion.motion_file) as data:
            num_frames = int(data["joint_pos"].shape[0])
        step_dt = env_cfg.sim.dt * env_cfg.decimation
        env_cfg.episode_length_s = num_frames * step_dt
        print(f"[INFO]: Play mode — episode_length_s = {num_frames} frames × {step_dt:.3f}s = {env_cfg.episode_length_s:.1f}s")

    # create isaac environment
    env = gym.make(args_cli.task, cfg=env_cfg, render_mode="rgb_array" if args_cli.video else None)

    log_dir = os.path.dirname(resume_path)

    # wrap for video recording
    if args_cli.video:
        video_kwargs = {
            "video_folder": os.path.join(log_dir, "videos", "play"),
            "step_trigger": lambda step: step == 0,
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

    # load previously trained model
    ppo_runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
    ppo_runner.load(resume_path)

    # obtain the trained policy for inference
    policy = ppo_runner.get_inference_policy(device=env.unwrapped.device)

    # export policy to pt/onnx
    export_model_dir = os.path.join(os.path.dirname(resume_path), "exported")
    export_policy = _get_export_policy(ppo_runner)
    normalizer = getattr(getattr(export_policy, "actor", export_policy), "obs_normalizer", None)

    try:
        export_motion_policy_as_pt(
            env.unwrapped,
            export_policy,
            normalizer=normalizer,
            path=export_model_dir,
            filename="policy.pt",
        )
        export_motion_policy_as_onnx(
            env.unwrapped,
            export_policy,
            normalizer=normalizer,
            path=export_model_dir,
            filename="policy.onnx",
        )
        try:
            attach_onnx_metadata(env.unwrapped, args_cli.wandb_path if args_cli.wandb_path else "none", export_model_dir)
        except Exception as err:
            print(f"[WARN]: Failed to attach ONNX metadata during play: {err}")
        _export_to_assets(args_cli.task, export_model_dir)
    except Exception as err:
        print(f"[WARN]: Failed to export ONNX policy during play: {err}")
    # reset environment
    obs = env.get_observations()
    timestep = 0
    # simulate environment
    while simulation_app.is_running():
        # run everything in inference mode
        with torch.inference_mode():
            # agent stepping
            actions = policy(obs)
            # env stepping
            obs, _, _, _ = env.step(actions)
        if args_cli.video:
            timestep += 1
            # Exit the play loop after recording one video
            if timestep == args_cli.video_length:
                break

    # close the simulator
    env.close()


if __name__ == "__main__":
    # run the main function
    main()
    # close sim app
    simulation_app.close()

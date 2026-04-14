import os
from types import SimpleNamespace

from rsl_rl.env import VecEnv
from rsl_rl.runners.on_policy_runner import OnPolicyRunner

from isaaclab_rl.rsl_rl import export_policy_as_onnx

import wandb
from whole_body_tracking.utils.exporter import attach_onnx_metadata, export_motion_policy_as_onnx


def _get_logger_type(runner: OnPolicyRunner) -> str | None:
    return getattr(getattr(runner, "logger", None), "logger_type", None)


def _get_export_policy(runner: OnPolicyRunner):
    policy = runner.alg.get_policy() if hasattr(runner.alg, "get_policy") else runner.alg.policy
    if hasattr(policy, "actor") or hasattr(policy, "student"):
        return policy

    export_policy = SimpleNamespace(
        actor=policy,
        is_recurrent=getattr(policy, "is_recurrent", False),
    )
    if getattr(export_policy, "is_recurrent", False) and hasattr(runner.alg, "memory_a"):
        export_policy.memory_a = runner.alg.memory_a
    return export_policy


class MyOnPolicyRunner(OnPolicyRunner):
    def save(self, path: str, infos=None):
        """Save the model and training information."""
        super().save(path, infos)
        if _get_logger_type(self) == "wandb" and wandb.run is not None:
            policy_path = path.split("model")[0]
            filename = policy_path.split("/")[-2] + ".onnx"
            try:
                policy = _get_export_policy(self)
                normalizer = getattr(getattr(policy, "actor", policy), "obs_normalizer", None)
                export_policy_as_onnx(policy, normalizer=normalizer, path=policy_path, filename=filename)
                attach_onnx_metadata(self.env.unwrapped, wandb.run.name, path=policy_path, filename=filename)
                wandb.save(policy_path + filename, base_path=os.path.dirname(policy_path))
            except Exception as exc:
                print(f"[WARN] ONNX export skipped after checkpoint save: {exc}")


class MotionOnPolicyRunner(OnPolicyRunner):
    def __init__(
        self, env: VecEnv, train_cfg: dict, log_dir: str | None = None, device="cpu", registry_name: str = None
    ):
        super().__init__(env, train_cfg, log_dir, device)
        self.registry_name = registry_name

    def save(self, path: str, infos=None):
        """Save the model and training information."""
        super().save(path, infos)
        if _get_logger_type(self) == "wandb" and wandb.run is not None:
            policy_path = path.split("model")[0]
            filename = policy_path.split("/")[-2] + ".onnx"
            try:
                policy = _get_export_policy(self)
                normalizer = getattr(getattr(policy, "actor", policy), "obs_normalizer", None)
                export_motion_policy_as_onnx(
                    self.env.unwrapped,
                    policy,
                    normalizer=normalizer,
                    path=policy_path,
                    filename=filename,
                )
                attach_onnx_metadata(self.env.unwrapped, wandb.run.name, path=policy_path, filename=filename)
                wandb.save(policy_path + filename, base_path=os.path.dirname(policy_path))
            except Exception as exc:
                print(f"[WARN] ONNX export skipped after checkpoint save: {exc}")

            # link the artifact registry to this run
            if self.registry_name is not None:
                try:
                    wandb.run.use_artifact(self.registry_name)
                except Exception as exc:
                    print(f"[WARN] WandB artifact link skipped: {exc}")
                self.registry_name = None

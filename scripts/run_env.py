#!/usr/bin/env python3
"""
Step the WB-8 DirectRLEnv scaffold (gym id ``WB8-Direct-v0``) with a policy that implements
``isaac_lab.interfaces.PolicyInterface``. This is the plug-in point for YOUR policy: no RL
algorithm is included.

    ./isaaclab.sh -p /path/to/wheeled_biped_robot/scripts/run_env.py --num_envs 64 --policy zero
    ./isaaclab.sh -p .../scripts/run_env.py --num_envs 16 --policy random --viz kit
    ./isaaclab.sh -p .../scripts/run_env.py --policy my_pkg.my_module:MyPolicy      # your class
    add  --physics newton_mjwarp  to try the Newton backend (default backend = PhysX)

STATUS: written against the Isaac Lab 3.0.0 source. NOT executed on the authoring machine.
"""
from __future__ import annotations

import argparse
import importlib
import os
import sys

from isaaclab.app import add_launcher_args, launch_simulation

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, ROOT)

parser = argparse.ArgumentParser(description="Run the WB-8 environment scaffold with a pluggable policy")
parser.add_argument("--num_envs", type=int, default=16)
parser.add_argument("--steps", type=int, default=500, help="policy steps (50 Hz)")
parser.add_argument("--policy", type=str, default="zero", help="zero | random | module.path:ClassName")
parser.add_argument("--wheel_mode", choices=["velocity", "effort"], default="velocity")
add_launcher_args(parser)
args = parser.parse_args()

import gymnasium as gym  # noqa: E402
import torch  # noqa: E402


def load_policy(spec: str, interfaces):
    if spec == "zero":
        class Zero(interfaces.PolicyInterface):
            def act(self, obs):
                return torch.zeros(obs.shape[0], interfaces.ACTION_DIM, device=obs.device)
        return Zero()
    if spec == "random":
        class Rand(interfaces.PolicyInterface):
            def act(self, obs):
                return torch.rand(obs.shape[0], interfaces.ACTION_DIM, device=obs.device) * 2 - 1
        return Rand()
    mod, cls = spec.split(":")
    return getattr(importlib.import_module(mod), cls)()


def main():
    import isaac_lab  # noqa: F401  registers WB8-Direct-v0
    from isaac_lab import interfaces
    from isaac_lab.environment_cfg import WB8EnvCfg

    cfg = WB8EnvCfg()
    cfg.scene.num_envs = args.num_envs
    cfg.wheel_control_mode = args.wheel_mode
    if args.device is not None:
        cfg.sim.device = args.device

    with launch_simulation(cfg, args):
        env = gym.make("WB8-Direct-v0", cfg=cfg)
        print("[run_env] action space :", env.action_space)
        print("[run_env] observation space :", env.observation_space)
        print("[run_env] policy observation layout:\n" + interfaces.obs_layout(cfg.policy_obs_terms))
        policy = load_policy(args.policy, interfaces)
        obs, _ = env.reset()
        policy.reset()
        n_done = 0
        for k in range(args.steps):
            with torch.inference_mode():
                act = policy.act(obs["policy"])
                obs, rew, terminated, truncated, _ = env.step(act)
            done = terminated | truncated
            if done.any():
                policy.reset(done.nonzero().flatten())
                n_done += int(done.sum())
            if k % 50 == 0:
                print(f"[run_env] step {k:5d}  obs {tuple(obs['policy'].shape)}  "
                      f"mean |obs| {obs['policy'].abs().mean():.3f}  resets so far {n_done}")
        env.close()


if __name__ == "__main__":
    main()

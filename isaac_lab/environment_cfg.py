"""
WB-8 Isaac Lab 3.0 environment SCAFFOLD (DirectRLEnv).

What is implemented (non-policy infrastructure):
  * scene + sim configuration (200 Hz physics, 50 Hz policy)
  * explicit 8-D normalised action -> joint target mapping (isaac_lab/interfaces.py)
  * observation assembly from a term registry (policy + critic groups), units/scales documented
  * velocity/height command sampling
  * terminations (base contact, excessive tilt, base too low) and resets with optional noise

What is intentionally NOT implemented (your work):
  * the RL algorithm / networks / training loop
  * the reward function -> override ``WB8Env._get_rewards`` (returns zeros here)

Registered gym id: ``WB8-Direct-v0`` (see isaac_lab/__init__.py).
"""
from __future__ import annotations

import math
import os
import sys
from collections.abc import Sequence

import torch

_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(_ROOT, "cad", "parameters"))
import robot_params as P  # noqa: E402

from isaaclab.envs import DirectRLEnv, DirectRLEnvCfg  # noqa: E402
from isaaclab.sim import SimulationCfg  # noqa: E402
from isaaclab.utils import configclass  # noqa: E402

from . import interfaces as I  # noqa: E402
from .scene_cfg import GROUND_MATERIAL, WB8SceneCfg  # noqa: E402


@configclass
class WB8EnvCfg(DirectRLEnvCfg):
    # ---- timing -----------------------------------------------------------------
    decimation: int = P.PHYSICS["control_decimation"]            # 4 -> 50 Hz policy
    episode_length_s: float = 20.0
    # ---- spaces -------------------------------------------------------------------
    action_space: int = I.ACTION_DIM                              # 8
    policy_obs_terms: list = list(I.POLICY_OBS)
    critic_obs_terms: list = list(I.CRITIC_OBS)
    observation_space: int = I.POLICY_OBS_DIM                     # 31
    state_space: int = I.CRITIC_OBS_DIM                           # 48 (set 0 to disable critic obs)
    # ---- action mapping -------------------------------------------------------------
    action_scale: dict = dict(I.ACTION_SCALE)
    wheel_control_mode: str = "velocity"                          # "velocity" | "effort"
    wheel_effort_scale: float = I.WHEEL_EFFORT_SCALE
    # ---- commands -------------------------------------------------------------------
    command_ranges: dict = dict(I.COMMAND_RANGES)
    command_resample_s: float = 5.0
    # ---- reset randomisation ----------------------------------------------------------
    reset_joint_pos_noise: float = 0.05                           # rad, uniform +-
    reset_base_yaw_range: float = math.pi                         # rad, uniform +-
    # ---- terminations ------------------------------------------------------------------
    max_tilt_rad: float = 1.0                                     # ~57 deg
    min_base_height: float = 0.06                                 # m (hip axis above ground)
    base_contact_force_threshold: float = 1.0                     # N on base_link
    # ---- simulation ---------------------------------------------------------------------
    sim: SimulationCfg = SimulationCfg(
        dt=P.PHYSICS["sim_dt"],
        render_interval=P.PHYSICS["control_decimation"],
        gravity=P.PHYSICS["gravity"],
        physics_material=GROUND_MATERIAL,
    )
    scene: WB8SceneCfg = WB8SceneCfg(num_envs=4096, env_spacing=1.5, replicate_physics=True)


class WB8Env(DirectRLEnv):
    """Direct-workflow environment scaffold for WB-8 (no reward, no learning algorithm)."""

    cfg: WB8EnvCfg

    def __init__(self, cfg: WB8EnvCfg, render_mode: str | None = None, **kwargs):
        super().__init__(cfg, render_mode, **kwargs)
        self.robot = self.scene["robot"]
        self.imu = self.scene["imu"]
        self.pva = self.scene["pva"]
        self.contacts = self.scene["contacts"]
        self.terrain = self.scene["terrain"]

        # ---- name-based index resolution (never hard-code integer joint ids) ----
        self.joint_ids, names = self.robot.find_joints(I.JOINT_ORDER, preserve_order=True)
        assert names == I.JOINT_ORDER, f"joint name mismatch: {names}"
        self.leg_ids = [self.joint_ids[I.JOINT_ORDER.index(j)] for j in P.LEG_JOINTS]
        self.wheel_ids = [self.joint_ids[I.JOINT_ORDER.index(j)] for j in P.WHEEL_JOINTS]
        self._leg_slots = [I.JOINT_ORDER.index(j) for j in P.LEG_JOINTS]
        self._wheel_slots = [I.JOINT_ORDER.index(j) for j in P.WHEEL_JOINTS]
        self.base_sensor_id, _ = self.contacts.find_sensors("base_link")
        self.wheel_sensor_ids, _ = self.contacts.find_sensors(["left_wheel_link", "right_wheel_link"],
                                                              preserve_order=True)

        dev = self.device
        self.action_scale = torch.tensor([self.cfg.action_scale[j] for j in I.JOINT_ORDER], device=dev)
        self.actions = torch.zeros(self.num_envs, I.ACTION_DIM, device=dev)
        self.last_actions = torch.zeros_like(self.actions)
        self.commands = torch.zeros(self.num_envs, 3, device=dev)
        self._cmd_timer = torch.zeros(self.num_envs, device=dev)
        self.default_joint_pos = self.robot.data.default_joint_pos.torch[:, self.joint_ids].clone()
        lim = self.robot.data.soft_joint_pos_limits.torch[:, self.joint_ids]   # [N, 8, 2]
        self.pos_lo, self.pos_hi = lim[..., 0].clone(), lim[..., 1].clone()
        self.leg_pos_target = self.default_joint_pos[:, self._leg_slots].clone()
        self.wheel_cmd = torch.zeros(self.num_envs, 2, device=dev)

    # ------------------------------------------------------------------ actions
    def _pre_physics_step(self, actions: torch.Tensor):
        self.actions = actions.clamp(-1.0, 1.0)
        a = self.actions
        tgt = self.default_joint_pos + a * self.action_scale
        tgt = torch.max(torch.min(tgt, self.pos_hi), self.pos_lo)
        self.leg_pos_target = tgt[:, self._leg_slots]
        if self.cfg.wheel_control_mode == "velocity":
            self.wheel_cmd = a[:, self._wheel_slots] * self.action_scale[self._wheel_slots]
        else:
            self.wheel_cmd = a[:, self._wheel_slots] * self.cfg.wheel_effort_scale

    def _apply_action(self):
        tc = self.robot.actuators.target_command
        tc.set_position_index(value=self.leg_pos_target, joint_ids=self.leg_ids)
        if self.cfg.wheel_control_mode == "velocity":
            tc.set_velocity_index(value=self.wheel_cmd, joint_ids=self.wheel_ids)
        else:
            tc.set_effort_index(value=self.wheel_cmd, joint_ids=self.wheel_ids)

    # -------------------------------------------------------------- observations
    def _term(self, name: str) -> torch.Tensor:
        d = self.robot.data
        if name == "base_ang_vel":
            return self.imu.data.ang_vel_b.torch
        if name == "projected_gravity":
            return self.pva.data.projected_gravity_b.torch
        if name == "base_lin_acc":
            return self.imu.data.lin_acc_b.torch
        if name == "base_quat":
            return self.pva.data.quat_w.torch
        if name == "commands":
            return self.commands
        if name == "leg_joint_pos":
            return (d.joint_pos.torch[:, self.leg_ids] - self.default_joint_pos[:, self._leg_slots])
        if name == "leg_joint_vel":
            return d.joint_vel.torch[:, self.leg_ids]
        if name == "wheel_joint_vel":
            return d.joint_vel.torch[:, self.wheel_ids]
        if name == "last_action":
            return self.last_actions
        if name == "base_lin_vel":
            return d.root_lin_vel_b.torch
        if name == "base_height":
            return (d.root_pos_w.torch[:, 2] - self.terrain.env_origins[:, 2]).unsqueeze(-1)
        if name == "root_pose":
            pos = d.root_pos_w.torch - self.terrain.env_origins
            return torch.cat([pos, d.root_quat_w.torch], dim=-1)
        if name == "joint_effort":
            return d.applied_torque.torch[:, self.joint_ids]
        if name == "wheel_contact":
            f = self.contacts.data.net_forces_w.torch[:, self.wheel_sensor_ids]
            return (torch.linalg.norm(f, dim=-1) > 1.0).float()
        raise KeyError(name)

    def _assemble(self, terms) -> torch.Tensor:
        out = []
        for t in terms:
            spec = I.OBS_TERMS[t]
            out.append(torch.clamp(self._term(t) * spec.scale, -spec.clip, spec.clip))
        return torch.cat(out, dim=-1)

    def _get_observations(self) -> dict:
        obs = {"policy": self._assemble(self.cfg.policy_obs_terms)}
        if self.cfg.state_space:
            obs["critic"] = self._assemble(self.cfg.critic_obs_terms)
        self.last_actions = self.actions.clone()
        # command resampling
        self._cmd_timer += self.step_dt
        ids = (self._cmd_timer >= self.cfg.command_resample_s).nonzero(as_tuple=False).flatten()
        if len(ids):
            self._resample_commands(ids)
        return obs

    # ------------------------------------------------------------------ rewards
    def _get_rewards(self) -> torch.Tensor:
        """YOUR reward goes here.  Subclass WB8Env and override this method."""
        return torch.zeros(self.num_envs, device=self.device)

    # --------------------------------------------------------------- terminations
    def _get_dones(self) -> tuple[torch.Tensor, torch.Tensor]:
        time_out = self.episode_length_buf >= self.max_episode_length - 1
        g = self.robot.data.projected_gravity_b.torch
        tilt = torch.acos(torch.clamp(-g[:, 2], -1.0, 1.0))
        height = self.robot.data.root_pos_w.torch[:, 2] - self.terrain.env_origins[:, 2]
        f = self.contacts.data.net_forces_w_history.torch[:, :, self.base_sensor_id]
        base_hit = torch.any(torch.max(torch.linalg.norm(f, dim=-1), dim=1)[0]
                             > self.cfg.base_contact_force_threshold, dim=1)
        died = (tilt > self.cfg.max_tilt_rad) | (height < self.cfg.min_base_height) | base_hit
        return died, time_out

    # --------------------------------------------------------------------- resets
    def _resample_commands(self, env_ids: torch.Tensor):
        n = len(env_ids)
        r = self.cfg.command_ranges
        u = lambda lo_hi: torch.empty(n, device=self.device).uniform_(*lo_hi)  # noqa: E731
        self.commands[env_ids, 0] = u(r["lin_vel_x"])
        self.commands[env_ids, 1] = u(r["ang_vel_z"])
        self.commands[env_ids, 2] = u(r["base_height"])
        self._cmd_timer[env_ids] = 0.0

    def _reset_idx(self, env_ids: Sequence[int] | torch.Tensor | None):
        if env_ids is None or len(env_ids) == self.num_envs:
            env_ids = torch.arange(self.num_envs, device=self.device)
        env_ids = torch.as_tensor(env_ids, device=self.device, dtype=torch.long)
        self.robot.reset(env_ids)
        super()._reset_idx(env_ids)

        n = len(env_ids)
        joint_pos = self.robot.data.default_joint_pos.torch[env_ids].clone()
        joint_vel = self.robot.data.default_joint_vel.torch[env_ids].clone()
        noise = (torch.rand(n, len(self.leg_ids), device=self.device) * 2 - 1) * self.cfg.reset_joint_pos_noise
        joint_pos[:, self.leg_ids] += noise
        root_pose = self.robot.data.default_root_pose.torch[env_ids].clone()   # [x y z qx qy qz qw]
        root_pose[:, :3] += self.terrain.env_origins[env_ids]
        yaw = (torch.rand(n, device=self.device) * 2 - 1) * self.cfg.reset_base_yaw_range
        root_pose[:, 3:7] = torch.stack([torch.zeros_like(yaw), torch.zeros_like(yaw),
                                         torch.sin(yaw / 2), torch.cos(yaw / 2)], dim=-1)  # xyzw
        root_vel = self.robot.data.default_root_vel.torch[env_ids].clone()
        self.robot.write_root_pose_to_sim_index(root_pose=root_pose, env_ids=env_ids)
        self.robot.write_root_velocity_to_sim_index(root_velocity=root_vel, env_ids=env_ids)
        self.robot.write_joint_position_to_sim_index(position=joint_pos, env_ids=env_ids)
        self.robot.write_joint_velocity_to_sim_index(velocity=joint_vel, env_ids=env_ids)

        self.actions[env_ids] = 0.0
        self.last_actions[env_ids] = 0.0
        self._resample_commands(env_ids)

"""
Action / observation interface specification for WB-8 (framework-agnostic, pure Python).

This module has NO Isaac Lab dependency so it can be imported by the real-robot runtime
(Raspberry Pi 5) as well as by the simulator.  It is the single contract between YOUR policy
and the robot:

    policy(obs: float32[OBS_DIM]) -> action: float32[8] in [-1, 1]

ACTION VECTOR (8, normalised, clipped to [-1, 1])
  idx  joint                    mode        mapping                                      units
  0    left_hip_roll_joint      position    q* = q_default + 0.30 * a                     rad
  1    left_hip_pitch_joint     position    q* = q_default + 1.00 * a                     rad
  2    left_knee_joint          position    q* = q_default + 1.20 * a                     rad
  3    left_wheel_joint         velocity    w* = 40.0 * a        (or effort: 3.0 * a N*m) rad/s
  4    right_hip_roll_joint     position    q* = q_default + 0.30 * a                     rad
  5    right_hip_pitch_joint    position    q* = q_default + 1.00 * a                     rad
  6    right_knee_joint         position    q* = q_default + 1.20 * a                     rad
  7    right_wheel_joint        velocity    w* = 40.0 * a        (or effort: 3.0 * a N*m) rad/s
  Position targets are clipped to the soft joint limits; wheel commands to +-max velocity / effort.
  Policy rate 50 Hz (decimation 4 x 200 Hz physics); joint PD runs at physics rate.

The observation layout is defined in OBS_TERMS below; ``obs_layout()`` prints dims, units and scales.
"""
from __future__ import annotations

import os
import sys
from dataclasses import dataclass

_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(_ROOT, "cad", "parameters"))
import robot_params as P  # noqa: E402

JOINT_ORDER = list(P.JOINT_ORDER)
ACTION_DIM = len(JOINT_ORDER)
assert ACTION_DIM == 8

# per-joint action scale and mode
ACTION_SCALE = {
    "left_hip_roll_joint": 0.30, "right_hip_roll_joint": 0.30,
    "left_hip_pitch_joint": 1.00, "right_hip_pitch_joint": 1.00,
    "left_knee_joint": 1.20, "right_knee_joint": 1.20,
    "left_wheel_joint": 40.0, "right_wheel_joint": 40.0,     # rad/s in velocity mode
}
WHEEL_EFFORT_SCALE = P.WHEEL_ACT.peak_torque                 # N*m in effort mode
ACTION_MODE = {j: ("velocity" if "wheel" in j else "position") for j in JOINT_ORDER}

POLICY_DT = P.PHYSICS["sim_dt"] * P.PHYSICS["control_decimation"]   # 0.02 s = 50 Hz
PHYSICS_DT = P.PHYSICS["sim_dt"]                                     # 0.005 s = 200 Hz


@dataclass(frozen=True)
class ObsTerm:
    name: str
    dim: int
    unit: str
    scale: float          # obs = scale * raw   (simple, deterministic normalisation)
    clip: float
    source: str           # where it comes from (sim + real robot)
    real_robot: bool      # available on hardware without external sensing?


OBS_TERMS: dict[str, ObsTerm] = {t.name: t for t in [
    ObsTerm("base_ang_vel", 3, "rad/s", 0.25, 100, "IMU gyroscope (imu.ang_vel_b)", True),
    ObsTerm("projected_gravity", 3, "-", 1.0, 1.0, "IMU attitude estimate (pva.projected_gravity_b)", True),
    ObsTerm("base_lin_acc", 3, "m/s^2", 0.1, 100, "IMU accelerometer (imu.lin_acc_b)", True),
    ObsTerm("base_quat", 4, "- (x,y,z,w)", 1.0, 1.0, "IMU attitude estimate (pva.quat_w)", True),
    ObsTerm("commands", 3, "m/s, rad/s, m", 1.0, 100, "operator command (v_x, w_z, base height)", True),
    ObsTerm("leg_joint_pos", 6, "rad", 1.0, 100, "encoders, relative to default pose", True),
    ObsTerm("leg_joint_vel", 6, "rad/s", 0.05, 100, "encoders", True),
    ObsTerm("wheel_joint_vel", 2, "rad/s", 0.05, 100, "wheel encoders", True),
    ObsTerm("last_action", 8, "-", 1.0, 1.0, "previous policy output", True),
    # privileged (critic / estimator training only)
    ObsTerm("base_lin_vel", 3, "m/s", 2.0, 100, "simulator ground truth (robot.data.root_lin_vel_b)", False),
    ObsTerm("base_height", 1, "m", 5.0, 100, "simulator ground truth (root z - terrain)", False),
    ObsTerm("root_pose", 7, "m, quat(x,y,z,w)", 1.0, 100, "simulator ground truth (env-local)", False),
    ObsTerm("joint_effort", 8, "N*m", 0.2, 100, "applied actuator torque (sim) / motor current (real)", True),
    ObsTerm("wheel_contact", 2, "-", 1.0, 1.0, "contact sensor, wheel in contact (0/1)", False),
]}

POLICY_OBS = ["base_ang_vel", "projected_gravity", "commands", "leg_joint_pos", "leg_joint_vel",
              "wheel_joint_vel", "last_action"]
CRITIC_OBS = POLICY_OBS + ["base_lin_vel", "base_height", "base_lin_acc", "joint_effort", "wheel_contact"]


def obs_dim(terms) -> int:
    return sum(OBS_TERMS[t].dim for t in terms)


POLICY_OBS_DIM = obs_dim(POLICY_OBS)   # 31
CRITIC_OBS_DIM = obs_dim(CRITIC_OBS)   # 48

# Command ranges sampled by the scaffold environment
COMMAND_RANGES = dict(
    lin_vel_x=(-1.0, 1.0),        # m/s
    ang_vel_z=(-2.0, 2.0),        # rad/s
    base_height=(P.hip_height(P.CROUCH_HIP_PITCH, P.CROUCH_KNEE) * 1e-3,
                 P.hip_height(-0.35, 0.70) * 1e-3),   # m (hip-axis height)
)


def obs_layout(terms=POLICY_OBS) -> str:
    rows, i = [], 0
    for t in terms:
        o = OBS_TERMS[t]
        rows.append(f"{i:3d}-{i + o.dim - 1:3d}  {o.name:18s} dim={o.dim:2d}  unit={o.unit:16s} "
                    f"scale={o.scale:<5g} source={o.source}")
        i += o.dim
    return "\n".join(rows) + f"\n total = {i}"


class PolicyInterface:
    """Base class for YOUR policy.  Implement ``act``; nothing else is required.

    The scaffold env / runners call ``reset(env_ids)`` on episode resets and ``act(obs)`` once per
    policy step (50 Hz).  ``obs`` is a torch tensor [num_envs, POLICY_OBS_DIM] (or numpy array on the
    real robot); return a tensor/array [num_envs, 8] in [-1, 1].
    """

    def reset(self, env_ids=None):  # noqa: D401
        pass

    def act(self, obs):
        raise NotImplementedError


if __name__ == "__main__":
    print("ACTION (8):")
    for i, j in enumerate(JOINT_ORDER):
        print(f"  {i}  {j:24s} {ACTION_MODE[j]:8s} scale={ACTION_SCALE[j]}")
    print("\nPOLICY OBS:\n" + obs_layout(POLICY_OBS))
    print("\nCRITIC OBS:\n" + obs_layout(CRITIC_OBS))

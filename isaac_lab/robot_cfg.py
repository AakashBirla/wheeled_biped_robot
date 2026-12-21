"""
Isaac Lab 3.0 ArticulationCfg for the WB-8 8-DOF wheeled biped.

* ``WB8_CFG``       - spawns the pre-built native USD asset (usd/wheeled_biped.usd).
* ``WB8_URDF_CFG``  - alternative: converts urdf/wheeled_biped_isaac.urdf on the fly with the
  Isaac Sim 6.2 URDF importer (``isaacsim.asset.importer.urdf``) via ``UrdfFileCfg``.

Conventions (Isaac Lab 3.0):
  * InitialStateCfg.rot is (x, y, z, w); identity = (0, 0, 0, 1).
  * Joint order inside the articulation follows the USD/PhysX parse order. Always resolve
    indices by name with ``robot.find_joints(JOINT_ORDER, preserve_order=True)``.
    Do not hard-code integer joint indices.
"""
from __future__ import annotations

import os
import sys

_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(_ROOT, "cad", "parameters"))
import robot_params as P  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.assets import ArticulationCfg  # noqa: E402
from isaaclab_physx.sim.schemas import PhysxArticulationCfg, PhysxRigidBodyCfg  # noqa: E402

try:  # Newton backend fragment (default backend of many 3.0 tasks); optional
    from isaaclab_newton.sim.schemas import NewtonArticulationCfg  # noqa: E402
    _NEWTON = [NewtonArticulationCfg(self_collision_enabled=True)]
except Exception:  # pragma: no cover
    _NEWTON = []

from .actuator_cfg import WB8_ACTUATORS_DCMOTOR, WB8_ACTUATORS_IMPLICIT  # noqa: E402

WB8_USD_PATH = os.path.join(_ROOT, "usd", "wheeled_biped.usd")
WB8_URDF_PATH = os.path.join(_ROOT, "urdf", "wheeled_biped_isaac.urdf")

JOINT_ORDER = list(P.JOINT_ORDER)            # canonical 8-DOF order for actions/observations
LEG_JOINTS = list(P.LEG_JOINTS)
WHEEL_JOINTS = list(P.WHEEL_JOINTS)
BODY_NAMES = ["base_link"] + [f"{s}_{l}_link" for s in ("left", "right")
                              for l in ("hip", "thigh", "shin", "wheel")]

# base_link origin sits on the hip-pitch axis line; in the stand pose it is 0.2001 m above the
# wheel contact patch.  Spawn 5 mm higher so the robot settles onto its wheels.
STAND_BASE_HEIGHT = P.hip_height(P.STAND_HIP_PITCH, P.STAND_KNEE) * 1e-3
CROUCH_BASE_HEIGHT = P.hip_height(P.CROUCH_HIP_PITCH, P.CROUCH_KNEE) * 1e-3
SPAWN_CLEARANCE = 0.005

_rigid_props = [
    sim_utils.UsdPhysicsRigidBodyCfg(rigid_body_enabled=True),
    PhysxRigidBodyCfg(
        linear_damping=0.0,
        angular_damping=0.0,
        max_linear_velocity=100.0,
        max_angular_velocity=1000.0,
        max_depenetration_velocity=10.0,
        enable_gyroscopic_forces=True,
        retain_accelerations=False,
    ),
]
_articulation_props = [
    PhysxArticulationCfg(
        articulation_enabled=True,
        enabled_self_collisions=True,    # primitives verified non-overlapping in all named poses (validation/asset_validation.md)
        solver_position_iteration_count=P.PHYSICS["solver_position_iterations"],
        solver_velocity_iteration_count=P.PHYSICS["solver_velocity_iterations"],
        sleep_threshold=0.005,
        stabilization_threshold=0.001,
    ),
    *_NEWTON,
]

_init_state = ArticulationCfg.InitialStateCfg(
    pos=(0.0, 0.0, STAND_BASE_HEIGHT + SPAWN_CLEARANCE),
    rot=(0.0, 0.0, 0.0, 1.0),                 # (x, y, z, w)
    joint_pos=dict(P.STAND_POSE),
    joint_vel={".*": 0.0},
)

WB8_CFG = ArticulationCfg(
    prim_path="/World/Robot",
    spawn=sim_utils.UsdFileCfg(
        usd_path=WB8_USD_PATH,
        activate_contact_sensors=True,
        rigid_props=_rigid_props,
        articulation_props=_articulation_props,
    ),
    init_state=_init_state,
    soft_joint_pos_limit_factor=0.95,
    actuators=WB8_ACTUATORS_IMPLICIT,
)
"""WB-8 from the native USD with implicit PD actuators (default)."""

WB8_DCMOTOR_CFG = WB8_CFG.replace(actuators=WB8_ACTUATORS_DCMOTOR)
"""WB-8 with explicit DC-motor torque/speed envelopes (sim-to-real)."""

WB8_URDF_CFG = ArticulationCfg(
    prim_path="/World/Robot",
    spawn=sim_utils.UrdfFileCfg(
        asset_path=WB8_URDF_PATH,
        usd_dir=os.path.join(_ROOT, "usd", "converted"),
        fix_base=False,
        merge_fixed_joints=True,               # folds imu_link into base_link
        self_collision=True,
        collision_type="Convex Hull",          # applies to mesh colliders only; WB-8 uses primitives
        robot_type="Wheeled",
        force_usd_conversion=True,
        joint_drive=sim_utils.UrdfConverterCfg.JointDriveCfg(
            drive_type="force",
            target_type="position",
            gains=sim_utils.UrdfConverterCfg.JointDriveCfg.PDGainsCfg(
                stiffness=P.GAINS["leg_stiffness"], damping=P.GAINS["leg_damping"]),
        ),
        activate_contact_sensors=True,
        rigid_props=_rigid_props,
        articulation_props=_articulation_props,
    ),
    init_state=_init_state,
    soft_joint_pos_limit_factor=0.95,
    actuators=WB8_ACTUATORS_IMPLICIT,
)
"""WB-8 converted from URDF at spawn time (actuator cfg overrides the importer drive gains)."""

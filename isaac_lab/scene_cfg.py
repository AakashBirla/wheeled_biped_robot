"""
Scene configuration for WB-8 (Isaac Lab 3.0): flat ground, robot, IMU, PVA (pose/velocity),
contact sensors and a dome light.

Sensors
  imu     : ImuCfg on base_link at the BMI088 location -> ang_vel_b [rad/s], lin_acc_b [m/s^2]
            (gyroscope + accelerometer, like the real chip; gravity included in lin_acc_b)
  pva     : PvaCfg at the same location -> quat_w, projected_gravity_b, lin_vel_b, ...
            (ideal "state estimator" output; use for critic/privileged obs)
  contacts: ContactSensorCfg on every link -> wheel contact, base/shin collision detection
"""
from __future__ import annotations

import os
import sys

_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(_ROOT, "cad", "parameters"))
import robot_params as P  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.assets import ArticulationCfg, AssetBaseCfg  # noqa: E402
from isaaclab.scene import InteractiveSceneCfg  # noqa: E402
from isaaclab.sensors import ContactSensorCfg, ImuCfg, PvaCfg  # noqa: E402
from isaaclab.terrains import TerrainImporterCfg  # noqa: E402
from isaaclab.utils import configclass  # noqa: E402

from .robot_cfg import WB8_CFG  # noqa: E402

PH = P.PHYSICS
IMU_OFFSET_M = tuple(v * 1e-3 for v in P.IMU_POS)

GROUND_MATERIAL = sim_utils.RigidBodyMaterialCfg(
    friction_combine_mode="multiply",
    restitution_combine_mode="multiply",
    static_friction=PH["ground_static_friction"],
    dynamic_friction=PH["ground_dynamic_friction"],
    restitution=0.0,
)


@configclass
class WB8SceneCfg(InteractiveSceneCfg):
    """Flat-ground scene with one WB-8 per environment."""

    terrain = TerrainImporterCfg(
        prim_path="/World/ground",
        terrain_type="plane",
        collision_group=-1,
        physics_material=GROUND_MATERIAL,
        debug_vis=False,
    )
    robot: ArticulationCfg = WB8_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")
    imu = ImuCfg(
        prim_path="{ENV_REGEX_NS}/Robot/base_link",
        offset=ImuCfg.OffsetCfg(pos=IMU_OFFSET_M, rot=(0.0, 0.0, 0.0, 1.0)),
        update_period=0.0,          # every physics step (200 Hz)
    )
    pva = PvaCfg(
        prim_path="{ENV_REGEX_NS}/Robot/base_link",
        offset=PvaCfg.OffsetCfg(pos=IMU_OFFSET_M, rot=(0.0, 0.0, 0.0, 1.0)),
        update_period=0.0,
    )
    contacts = ContactSensorCfg(
        prim_path="{ENV_REGEX_NS}/Robot/[^/]*_link",   # the 9 rigid links (direct children); not the nested imu_link
        history_length=3,
        update_period=0.0,
        track_air_time=True,
    )
    light = AssetBaseCfg(
        prim_path="/World/Light",
        spawn=sim_utils.DomeLightCfg(intensity=2000.0, color=(0.8, 0.8, 0.8)),
    )


# fixed-base twin used by the test harnesses (raised so the wheels never touch the ground)
FIXED_BASE_POS = (0.0, 0.8, 0.60)


@configclass
class WB8TestSceneCfg(WB8SceneCfg):
    """WB8SceneCfg + a fixed-base copy of the robot (kinematic / actuator tests in the same stage)."""

    robot_fixed: ArticulationCfg = WB8_CFG.replace(
        prim_path="{ENV_REGEX_NS}/RobotFixed",
        spawn=WB8_CFG.spawn.replace(fix_root_link=True),
        init_state=WB8_CFG.init_state.replace(pos=FIXED_BASE_POS),
    )

"""
Single source of truth for the 8-DOF wheeled bipedal robot ("WB-8").

Every generator (CAD, mass properties, URDF/Xacro/MJCF, USD, Isaac Lab cfg,
drawings, docs) imports this module.  Change a number here, re-run
`scripts/build_all.sh`, and every artefact is regenerated consistently.

UNITS
  * All geometric parameters in this file are in MILLIMETRES (CAD convention).
  * Masses in KILOGRAMS, densities in kg/m^3, angles in RADIANS, torque N*m.
  * Simulation files (URDF/USD/MJCF) are exported in SI (metres) by the generators.

COORDINATE FRAME (base_link, robot body frame, REP-103 / Isaac convention)
  +X forward, +Y left, +Z up.  Origin = midpoint between the two hip-pitch
  axes, at hip-axis height.

ZERO CONFIGURATION (all joint angles = 0)
  Legs hang straight down, wheels directly under the hip-pitch axes.  Every link
  frame is axis-aligned with base_link in this pose, so each part is modelled in
  base coordinates and simply shifted by its joint origin.

PROVENANCE TAGS used in comments
  [VID]  visually estimated from the reference video (Video-34456.mp4) - NOT measured
  [USR]  user requirement
  [DS]   manufacturer datasheet value (see engineering/motor_sizing.md for links)
  [ASM]  engineering design assumption (adjustable)
  [DER]  derived from other parameters
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, asdict

# ---------------------------------------------------------------------------
# Top-level requirements
# ---------------------------------------------------------------------------
STANDING_HEIGHT = 300.0          # [USR] ground -> top of torso shell, nominal stance

# ---------------------------------------------------------------------------
# Wheel  (reference video: wheel dia ~0.22 x height  [VID])
# ---------------------------------------------------------------------------
WHEEL_DIAMETER = 70.0            # [VID->ASM] 0.233 x H
WHEEL_RADIUS = WHEEL_DIAMETER / 2
WHEEL_WIDTH = 28.0               # [ASM] tyre width
WHEEL_RIM_DIAMETER = 50.0        # [ASM] rim OD (tyre section = 10 mm)
WHEEL_HUB_THICK = 9.0            # [ASM] aluminium hub between motor flange and rim

# ---------------------------------------------------------------------------
# Leg kinematics (sagittal)
# ---------------------------------------------------------------------------
THIGH_LENGTH = 100.0             # [ASM] hip-pitch axis -> knee axis
SHIN_LENGTH = 100.0              # [ASM] knee axis -> wheel axis

# Nominal standing pose (knee-forward).  q_hp = -0.6, q_kn = +1.2 puts the wheel
# axle exactly under the hip axis and gives hip height = 200 mm -> total 300 mm.
STAND_HIP_PITCH = -0.6           # rad [DER]
STAND_KNEE = 1.2                 # rad [DER]
CROUCH_HIP_PITCH = -1.15         # rad [ASM] lowest balancing stance
CROUCH_KNEE = 2.30               # rad [ASM]

# ---------------------------------------------------------------------------
# Actuator envelopes  [DS] Damiao 2025 selection handbook
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class ActuatorSpec:
    model: str
    diameter: float      # mm
    length: float        # mm (axial)
    mass: float          # kg
    gear_ratio: float
    rated_torque: float  # N*m (output)
    peak_torque: float   # N*m (output)
    rated_speed_rpm: float   # output rpm at rated torque, 24 V
    noload_speed_rpm: float  # output rpm, 24 V
    rated_phase_current: float  # A
    peak_phase_current: float   # A
    phase_resistance_ll: float  # ohm, line-to-line
    supply_voltage: float       # V
    rotor_inertia_est: float    # kg*m^2 at MOTOR side  [ASM estimate - not published]

    @property
    def noload_speed_rad_s(self) -> float:
        return self.noload_speed_rpm * 2 * math.pi / 60

    @property
    def rated_speed_rad_s(self) -> float:
        return self.rated_speed_rpm * 2 * math.pi / 60

    @property
    def reflected_inertia(self) -> float:
        """Armature at the output = J_rotor * N^2 (kg*m^2)."""
        return self.rotor_inertia_est * self.gear_ratio ** 2


DM_J4310 = ActuatorSpec(
    model="Damiao DM-J4310-2EC V1.1 (24 V)",
    diameter=57.0, length=46.0, mass=0.300, gear_ratio=10.0,
    rated_torque=3.0, peak_torque=7.0, rated_speed_rpm=120.0, noload_speed_rpm=200.0,
    rated_phase_current=3.7, peak_phase_current=7.2, phase_resistance_ll=0.85,
    supply_voltage=24.0,
    rotor_inertia_est=1.6e-5,   # [ASM] ~40 g rotor ring at r~20 mm
)

DM_J3507 = ActuatorSpec(
    model="Damiao DM-J3507-2EC (24 V)",
    diameter=46.0, length=37.9, mass=0.150, gear_ratio=7.0,
    rated_torque=0.8, peak_torque=3.0, rated_speed_rpm=150.0, noload_speed_rpm=460.0,
    rated_phase_current=3.0, peak_phase_current=8.3, phase_resistance_ll=0.8,
    supply_voltage=24.0,
    rotor_inertia_est=6.0e-6,   # [ASM] ~25 g rotor at r~15 mm
)

LEG_ACT = DM_J4310
WHEEL_ACT = DM_J3507

# ---------------------------------------------------------------------------
# Lateral (Y) stack-up, LEFT side (right side is the mirror image)
# ---------------------------------------------------------------------------
RING_HALF_WIDTH = 18.0           # [VID] torso hoop is ~36-40 mm wide
CHASSIS_PLATE_T = 3.0            # [ASM] 6061 side plates
CHASSIS_INNER_Y = RING_HALF_WIDTH                 # plates sit just outside the hoop
CHASSIS_OUTER_Y = CHASSIS_INNER_Y + CHASSIS_PLATE_T   # 21

HIP_ROLL_AXIS_Y = 53.0           # [ASM] roll actuator centre line: body spans y 24.5..81.5,
                                 # clears chassis side plate (21) and thigh plate (83)
HIP_ROLL_AXIS_Z = 0.0
HIP_BRACKET_T = 6.0              # [ASM] 6061 bracket plate thickness
HIP_PITCH_STATOR_Y = 36.0        # inboard (stator) face of hip-pitch actuator
HIP_PITCH_FLANGE_Y = HIP_PITCH_STATOR_Y + LEG_ACT.length      # 82 output flange
THIGH_GAP = 1.0                  # flange spacer
THIGH_Y0 = HIP_PITCH_FLANGE_Y + THIGH_GAP                     # 83
THIGH_T = 8.0                    # [ASM] 6061 plate, pocketed
THIGH_Y1 = THIGH_Y0 + THIGH_T                                 # 91
KNEE_STATOR_Y = THIGH_Y0         # knee actuator stator bolted to thigh inner face
KNEE_FLANGE_Y = KNEE_STATOR_Y - LEG_ACT.length                # 37 (output faces inboard)
SHIN_T = 7.0                     # [ASM] 6061 plate
SHIN_Y1 = KNEE_FLANGE_Y          # 37
SHIN_Y0 = SHIN_Y1 - SHIN_T       # 30
WHEEL_MOTOR_STATOR_Y = SHIN_Y1   # wheel motor stator bolted to shin outer face
WHEEL_MOTOR_FLANGE_Y = WHEEL_MOTOR_STATOR_Y + WHEEL_ACT.length  # 74.9
WHEEL_Y0 = WHEEL_MOTOR_FLANGE_Y + WHEEL_HUB_THICK + 1.1       # 85 (tyre inner face)
WHEEL_CENTER_Y = WHEEL_Y0 + WHEEL_WIDTH / 2                    # 99
TRACK_WIDTH = 2 * WHEEL_CENTER_Y                               # 198 [DER]

# ---------------------------------------------------------------------------
# Longitudinal (X) layout
# ---------------------------------------------------------------------------
HIP_PITCH_AXIS_X = 0.0           # defines base origin
ROLL_FLANGE_X = -(LEG_ACT.diameter / 2 + 4.0 + HIP_BRACKET_T + 4.5)   # -43.0
ROLL_STATOR_X = ROLL_FLANGE_X - LEG_ACT.length                        # -89.0
REAR_BULKHEAD_T = 6.0
REAR_BULKHEAD_X0 = ROLL_STATOR_X - REAR_BULKHEAD_T                    # -95.0
CHASSIS_X0 = REAR_BULKHEAD_X0
CHASSIS_X1 = 52.0
CHASSIS_Z0 = -35.0
CHASSIS_Z1 = 28.0

# ---------------------------------------------------------------------------
# Torso hoop ("halo" shell)   [VID] ring OD ~0.47 H, top ~100 mm above hip axis
# ---------------------------------------------------------------------------
RING_CENTER_X = -25.0
RING_CENTER_Z = 30.0
RING_OUTER_R = 70.0
RING_INNER_R = 56.0
RING_TOP_Z = RING_CENTER_Z + RING_OUTER_R           # 100 [DER]
RING_CUT_Z = CHASSIS_Z0                             # hoop is trimmed at chassis floor

# Electronics trays (inside the hoop, overhanging it laterally) [VID]
LOWER_TRAY_Z = 31.0
UPPER_TRAY_Z = 46.0
TRAY_T = 3.0
TRAY_HALF_WIDTH = 34.0

# Battery enclosure under the chassis  [ASM]  6S1P 18650 (2 wide x 3 high)
BATTERY_BOX_X0 = -72.0
BATTERY_BOX_X1 = 38.0
BATTERY_BOX_HALF_Y = 21.0      # inner 38 mm = 2 x 18650 (18.4) + foam
BATTERY_BOX_Z1 = CHASSIS_Z0 - 3.0                    # -38 (below 3 mm floor plate)
BATTERY_BOX_Z0 = BATTERY_BOX_Z1 - 60.0               # -98

# IMU location (on lower tray, close to the base origin)  [ASM]
IMU_POS = (-34.0, 0.0, LOWER_TRAY_Z + TRAY_T + 7.0)  # sensor chip centre (41 mm)

# ---------------------------------------------------------------------------
# Derived global dimensions
# ---------------------------------------------------------------------------
def leg_wheel_offset(q_hp: float, q_kn: float) -> tuple[float, float]:
    """Wheel-axle position (x, z) relative to hip-pitch axis, mm (sagittal plane).

    Rotation about +Y by q maps the downward vector (0,0,-1) to (-sin q, 0, -cos q).
    """
    x = -THIGH_LENGTH * math.sin(q_hp) - SHIN_LENGTH * math.sin(q_hp + q_kn)
    z = -THIGH_LENGTH * math.cos(q_hp) - SHIN_LENGTH * math.cos(q_hp + q_kn)
    return x, z


def hip_height(q_hp: float, q_kn: float) -> float:
    """Hip-axis height above flat ground (mm), zero roll, wheels on the ground."""
    return -leg_wheel_offset(q_hp, q_kn)[1] + WHEEL_RADIUS


def total_height(q_hp: float, q_kn: float) -> float:
    return hip_height(q_hp, q_kn) + RING_TOP_Z


# ---------------------------------------------------------------------------
# Joint definitions (names are the canonical order used EVERYWHERE)
# ---------------------------------------------------------------------------
@dataclass
class JointDef:
    name: str
    jtype: str            # "revolute" | "continuous"
    parent: str
    child: str
    origin_mm: tuple      # in parent frame (all frames axis-aligned at q=0)
    axis: tuple
    lower: float | None   # rad
    upper: float | None
    effort: float         # N*m  (peak actuator torque, used as sim effort limit)
    velocity: float       # rad/s (no-load output speed)
    damping: float        # N*m*s/rad  viscous (gearbox) [ASM]
    friction: float       # N*m Coulomb  (gearbox)        [ASM]
    armature: float       # kg*m^2 reflected rotor inertia [ASM]


def _side(sign: int, prefix: str):
    """Joint list for one leg.  sign=+1 left, -1 right."""
    s = sign
    J = []
    # roll: positive rotation about +X moves the foot toward +Y.
    # left leg: + = abduction ; right leg: + = adduction.  Limits mirrored.
    roll_lim = (-0.12, 0.42) if s > 0 else (-0.42, 0.12)
    J.append(JointDef(
        f"{prefix}_hip_roll_joint", "revolute", "base_link", f"{prefix}_hip_link",
        (ROLL_FLANGE_X, s * HIP_ROLL_AXIS_Y, HIP_ROLL_AXIS_Z), (1, 0, 0),
        roll_lim[0], roll_lim[1], LEG_ACT.peak_torque, LEG_ACT.noload_speed_rad_s,
        0.05, 0.08, LEG_ACT.reflected_inertia))
    J.append(JointDef(
        f"{prefix}_hip_pitch_joint", "revolute", f"{prefix}_hip_link", f"{prefix}_thigh_link",
        (HIP_PITCH_AXIS_X - ROLL_FLANGE_X, s * (THIGH_Y0 - HIP_ROLL_AXIS_Y), -HIP_ROLL_AXIS_Z),
        (0, 1, 0), -1.75, 0.85, LEG_ACT.peak_torque, LEG_ACT.noload_speed_rad_s,
        0.05, 0.08, LEG_ACT.reflected_inertia))
    J.append(JointDef(
        f"{prefix}_knee_joint", "revolute", f"{prefix}_thigh_link", f"{prefix}_shin_link",
        (0.0, s * (KNEE_FLANGE_Y - THIGH_Y0), -THIGH_LENGTH), (0, 1, 0),
        0.0, 2.45, LEG_ACT.peak_torque, LEG_ACT.noload_speed_rad_s,
        0.05, 0.08, LEG_ACT.reflected_inertia))
    J.append(JointDef(
        f"{prefix}_wheel_joint", "continuous", f"{prefix}_shin_link", f"{prefix}_wheel_link",
        (0.0, s * (WHEEL_MOTOR_FLANGE_Y - KNEE_FLANGE_Y), -SHIN_LENGTH), (0, 1, 0),
        None, None, WHEEL_ACT.peak_torque, WHEEL_ACT.noload_speed_rad_s,
        0.01, 0.02, WHEEL_ACT.reflected_inertia))
    return J


JOINTS: list[JointDef] = _side(+1, "left") + _side(-1, "right")

# Canonical actuated-joint order for action/observation vectors (8 DOF)
JOINT_ORDER = [
    "left_hip_roll_joint", "left_hip_pitch_joint", "left_knee_joint", "left_wheel_joint",
    "right_hip_roll_joint", "right_hip_pitch_joint", "right_knee_joint", "right_wheel_joint",
]
LEG_JOINTS = [j for j in JOINT_ORDER if "wheel" not in j]
WHEEL_JOINTS = [j for j in JOINT_ORDER if "wheel" in j]

STAND_POSE = {
    "left_hip_roll_joint": 0.0, "right_hip_roll_joint": 0.0,
    "left_hip_pitch_joint": STAND_HIP_PITCH, "right_hip_pitch_joint": STAND_HIP_PITCH,
    "left_knee_joint": STAND_KNEE, "right_knee_joint": STAND_KNEE,
    "left_wheel_joint": 0.0, "right_wheel_joint": 0.0,
}
CROUCH_POSE = dict(STAND_POSE, **{
    "left_hip_pitch_joint": CROUCH_HIP_PITCH, "right_hip_pitch_joint": CROUCH_HIP_PITCH,
    "left_knee_joint": CROUCH_KNEE, "right_knee_joint": CROUCH_KNEE,
})

# ---------------------------------------------------------------------------
# Materials  (densities kg/m^3)
# ---------------------------------------------------------------------------
MATERIALS = {
    "Al6061-T6": 2700.0,
    "Steel (axle)": 7850.0,
    "FR4/G10": 1850.0,
    # FDM PETG-CF printed with 3 perimeters + 25 % gyroid infill:
    # effective solid fraction ~0.45  ->  1300 * 0.45  [ASM]
    "PETG-CF (printed, eff.)": 585.0,
    "PETG (printed, eff.)": 570.0,
    "TPU 95A tyre": 1200.0,
    "Nylon PA12 rim": 1010.0,
}

# ---------------------------------------------------------------------------
# Contact / physics parameters  [ASM]  (SI)
# ---------------------------------------------------------------------------
PHYSICS = dict(
    gravity=(0.0, 0.0, -9.81),
    wheel_static_friction=1.0,      # TPU/rubber on wood/concrete, dry
    wheel_dynamic_friction=0.9,
    wheel_restitution=0.0,
    body_static_friction=0.6,
    body_dynamic_friction=0.5,
    body_restitution=0.0,
    ground_static_friction=1.0,
    ground_dynamic_friction=1.0,
    contact_offset=0.002,           # m
    rest_offset=0.0,                # m
    sim_dt=0.005,                   # 200 Hz physics
    control_decimation=4,           # 50 Hz policy
    solver_position_iterations=8,
    solver_velocity_iterations=1,
)

# Default PD gains for position-controlled leg joints and velocity-controlled
# wheels (used by Isaac Lab ImplicitActuatorCfg and the MuJoCo harness).  [ASM]
GAINS = dict(
    leg_stiffness=40.0,   # N*m/rad
    leg_damping=1.0,      # N*m*s/rad
    wheel_stiffness=0.0,
    wheel_damping=0.3,    # N*m*s/rad (velocity control)
)


def summary() -> dict:
    """Key derived numbers (used by docs and tests)."""
    return dict(
        standing_height_mm=total_height(STAND_HIP_PITCH, STAND_KNEE),
        crouched_height_mm=total_height(CROUCH_HIP_PITCH, CROUCH_KNEE),
        stand_hip_height_mm=hip_height(STAND_HIP_PITCH, STAND_KNEE),
        crouch_hip_height_mm=hip_height(CROUCH_HIP_PITCH, CROUCH_KNEE),
        max_hip_height_mm=hip_height(0.0, 0.0),
        stand_wheel_x_mm=leg_wheel_offset(STAND_HIP_PITCH, STAND_KNEE)[0],
        crouch_wheel_x_mm=leg_wheel_offset(CROUCH_HIP_PITCH, CROUCH_KNEE)[0],
        track_width_mm=TRACK_WIDTH,
        wheel_diameter_mm=WHEEL_DIAMETER,
        ground_clearance_stand_mm=hip_height(STAND_HIP_PITCH, STAND_KNEE) + BATTERY_BOX_Z0,
        ground_clearance_crouch_mm=hip_height(CROUCH_HIP_PITCH, CROUCH_KNEE) + BATTERY_BOX_Z0,
    )


if __name__ == "__main__":
    import json
    print(json.dumps(summary(), indent=2))
    for j in JOINTS:
        print(j.name, j.origin_mm, j.axis, j.lower, j.upper)

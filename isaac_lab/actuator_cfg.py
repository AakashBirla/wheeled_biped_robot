"""
Actuator configurations for WB-8 (Isaac Lab 3.0 API).

Two families are provided:

* ``WB8_ACTUATORS_IMPLICIT`` (default) - PhysX/Newton implicit PD drives.  Fast and stable,
  recommended for large-batch RL.  Torque is clipped at the actuator PEAK torque.
* ``WB8_ACTUATORS_DCMOTOR`` - explicit DC-motor model with a linear torque/speed envelope,
  recommended for sim-to-real fine-tuning.  ``saturation_effort`` is the voltage-limited stall
  torque at the 24 V bus, derived in engineering/motor_sizing.md section 6.

Numbers come from cad/parameters/robot_params.py, which holds the Damiao datasheet values:
  leg joints   DM-J4310-2EC V1.1: 3 N*m rated / 7 N*m peak, 200 rpm (20.9 rad/s) no-load @24 V
  wheel joints DM-J3507-2EC     : 0.8 N*m rated / 3 N*m peak, 460 rpm (48.2 rad/s) no-load @24 V

Field names follow Isaac Lab 3.0 (``actuator_effort_limit``, ``joint_effort_limit``,
``actuator_velocity_limit``, ``joint_velocity_limit``). The 2.x aliases ``effort_limit`` and
``effort_limit_sim`` are deprecated in 3.0 and removed in 3.1, so they are not used here.
"""
from __future__ import annotations

import os
import sys

_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(_ROOT, "cad", "parameters"))
import robot_params as P  # noqa: E402

from isaaclab.actuators import DCMotorCfg, ImplicitActuatorCfg  # noqa: E402

LEG = P.LEG_ACT
WHL = P.WHEEL_ACT
_leg_j = {j.name: j for j in P.JOINTS if "wheel" not in j.name}
_whl_j = {j.name: j for j in P.JOINTS if "wheel" in j.name}

LEG_JOINT_EXPR = [".*_hip_roll_joint", ".*_hip_pitch_joint", ".*_knee_joint"]
WHEEL_JOINT_EXPR = [".*_wheel_joint"]

# Voltage-limited stall torque at the output (see motor_sizing.md section 6):
#   T_stall = Kt_out * V_bus / R_ll,   Kt_out ~= T_peak / I_peak
LEG_STALL_TORQUE = (LEG.peak_torque / LEG.peak_phase_current) * LEG.supply_voltage / LEG.phase_resistance_ll
WHEEL_STALL_TORQUE = (WHL.peak_torque / WHL.peak_phase_current) * WHL.supply_voltage / WHL.phase_resistance_ll

LEG_COULOMB = _leg_j["left_knee_joint"].friction
LEG_VISCOUS = _leg_j["left_knee_joint"].damping
WHEEL_COULOMB = _whl_j["left_wheel_joint"].friction
WHEEL_VISCOUS = _whl_j["left_wheel_joint"].damping

WB8_ACTUATORS_IMPLICIT = {
    "legs": ImplicitActuatorCfg(
        joint_names_expr=LEG_JOINT_EXPR,
        stiffness=P.GAINS["leg_stiffness"],          # N*m/rad
        damping=P.GAINS["leg_damping"],              # N*m*s/rad
        joint_effort_limit=LEG.peak_torque,          # solver clamp, N*m
        actuator_effort_limit=LEG.peak_torque,
        joint_velocity_limit=LEG.noload_speed_rad_s,  # rad/s
        actuator_velocity_limit=LEG.noload_speed_rad_s,
        armature=LEG.reflected_inertia,              # kg*m^2 (J_rotor * N^2, estimate)
        friction=LEG_COULOMB,                        # N*m Coulomb (gear train) [assumption]
        viscous_friction=LEG_VISCOUS,                # N*m*s/rad [assumption]
    ),
    "wheels": ImplicitActuatorCfg(
        joint_names_expr=WHEEL_JOINT_EXPR,
        stiffness=P.GAINS["wheel_stiffness"],        # 0 -> pure velocity servo
        damping=P.GAINS["wheel_damping"],            # N*m*s/rad velocity gain
        joint_effort_limit=WHL.peak_torque,
        actuator_effort_limit=WHL.peak_torque,
        joint_velocity_limit=WHL.noload_speed_rad_s,
        actuator_velocity_limit=WHL.noload_speed_rad_s,
        armature=WHL.reflected_inertia,
        friction=WHEEL_COULOMB,
        viscous_friction=WHEEL_VISCOUS,
    ),
}

WB8_ACTUATORS_DCMOTOR = {
    "legs": DCMotorCfg(
        joint_names_expr=LEG_JOINT_EXPR,
        stiffness=P.GAINS["leg_stiffness"],
        damping=P.GAINS["leg_damping"],
        saturation_effort=LEG_STALL_TORQUE,          # voltage-limited stall torque
        actuator_effort_limit=LEG.peak_torque,       # current-limited peak torque
        actuator_velocity_limit=LEG.noload_speed_rad_s,
        joint_velocity_limit=LEG.noload_speed_rad_s,
        armature=LEG.reflected_inertia,
        friction=LEG_COULOMB,
        viscous_friction=LEG_VISCOUS,
    ),
    "wheels": DCMotorCfg(
        joint_names_expr=WHEEL_JOINT_EXPR,
        stiffness=P.GAINS["wheel_stiffness"],
        damping=P.GAINS["wheel_damping"],
        saturation_effort=WHEEL_STALL_TORQUE,
        actuator_effort_limit=WHL.peak_torque,
        actuator_velocity_limit=WHL.noload_speed_rad_s,
        joint_velocity_limit=WHL.noload_speed_rad_s,
        armature=WHL.reflected_inertia,
        friction=WHEEL_COULOMB,
        viscous_friction=WHEEL_VISCOUS,
    ),
}

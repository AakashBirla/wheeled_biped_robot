#!/usr/bin/env python3
"""
Actuator sizing for WB-8 from the CAD-derived mass properties.

Writes engineering/motor_sizing.md (formulas + numerical substitution + results) and
engineering/sizing_results.json (consumed by the electronics generator).

Method
  * Exact quasi-static joint torques from the multibody model: for every pose the base pitch is
    solved so the whole-body COM is over the wheel contact line, the ground reaction is split
    between both wheels, and the torque about each joint axis is the moment of (GRF + weights of
    all distal links) about that axis.
  * Dynamic load cases are applied as load factors / additional inertial terms (documented).
  * Requirements are compared with Damiao datasheet values (24 V variants).
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "cad", "parameters"))
import robot_params as P  # noqa: E402
import wb8_kinematics as K  # noqa: E402

G = 9.81
mp = K.load_mass_properties()
LINKS = K.LINKS
M_TOT = sum(mp["links"][l]["mass"] for l in LINKS)
m = {l: mp["links"][l]["mass"] for l in LINKS}

# distal subtrees per joint (links below the joint, same side)
def distal(jname):
    side = jname.split("_")[0]
    order = ["hip", "thigh", "shin", "wheel"]
    first = {"hip_roll": 0, "hip_pitch": 1, "knee": 2, "wheel": 3}
    key = jname.replace(side + "_", "").replace("_joint", "")
    return [f"{side}_{n}_link" for n in order[first[key]:]]


def static_torques(q: dict, g_eff=G, lateral_share=0.5, lateral_acc=0.0):
    """Joint torques (N*m) required to hold pose q on flat ground.

    g_eff: effective vertical acceleration (gravity + vertical body acceleration) - load factor.
    lateral_share: fraction of the normal load carried by the LEFT wheel (0.5 = symmetric).
    lateral_acc: lateral (+y) body acceleration (m/s^2), applied as d'Alembert force on all links,
                 reacted by wheel friction on both wheels in proportion to their normal load.
    Returns dict joint->torque (sign: torque the actuator must exert on the child about +axis).
    """
    B, pitch = K.balanced_base_pose(mp, q)
    T = K.forward_kinematics(q, B)
    cw = {l: v * 1e-3 for l, v in K.link_com_world(mp, T).items()}
    jf = K.joint_frames(q, B)
    N_tot = M_TOT * g_eff
    out = {}
    for j in P.JOINTS:
        if j.jtype != "revolute":
            # wheel: static torque 0 on flat ground at rest (rolling resistance handled separately)
            out[j.name] = 0.0
            continue
        p, a = jf[j.name]
        p = p * 1e-3
        side = j.name.split("_")[0]
        share = lateral_share if side == "left" else 1.0 - lateral_share
        wc = T[f"{side}_wheel_link"][:3, 3] * 1e-3
        contact = wc - np.array([0, 0, P.WHEEL_RADIUS * 1e-3])
        Fn = np.array([0.0, 0.0, share * N_tot])
        Ft = np.array([0.0, share * M_TOT * lateral_acc, 0.0])   # friction balancing lateral accel
        tau_ext = np.cross(contact - p, Fn + Ft)
        for l in distal(j.name):
            w = np.array([0.0, -m[l] * lateral_acc, -m[l] * g_eff])   # weight + d'Alembert
            tau_ext += np.cross(cw[l] - p, w)
        # actuator torque balances the external moment on the distal subtree
        out[j.name] = float(-np.dot(tau_ext, a))
    return out, pitch


def fmt(x, n=3):
    return f"{x:.{n}f}"


def main():
    L = []
    a = L.append
    LEG, WHL = P.LEG_ACT, P.WHEEL_ACT
    R = P.WHEEL_RADIUS * 1e-3
    whole = mp["whole_robot"]

    # ------------------------------------------------------------ mass summary
    m_wheels = m["left_wheel_link"] + m["right_wheel_link"]
    I_w = sum(mp["links"][l]["inertia"][1][1] for l in ("left_wheel_link", "right_wheel_link"))
    com_stand = whole["stand"]["com_height_above_ground_mm"] * 1e-3

    # ============================================================ WHEELS
    Crr = 0.015          # [ASM] rolling-resistance coefficient, TPU tyre on hard floor
    v_cont = 1.0         # m/s  continuous cruise requirement [ASM]
    v_max = 1.2          # m/s  max design speed [ASM]
    a_peak = 3.0         # m/s^2 balance-recovery / start acceleration [ASM] (> g*tan(15 deg)=2.63)
    slope_cont = math.radians(5.0)
    slope_peak = math.radians(10.0)
    eta_gb = 0.90        # [ASM] single-stage planetary efficiency (datasheet torque is output torque)
    m_eff = M_TOT + I_w / R ** 2
    F_rr = Crr * M_TOT * G
    w_cont = v_cont / R
    w_max = v_max / R
    rpm = lambda w: w * 60 / (2 * math.pi)  # noqa: E731
    # per-wheel torques
    tau_w_cont = 0.5 * R * (F_rr + M_TOT * G * math.sin(slope_cont))
    tau_w_peak = 0.5 * R * (m_eff * a_peak + F_rr + M_TOT * G * math.sin(slope_peak))
    P_w_cont = tau_w_cont * w_cont
    P_w_peak = tau_w_peak * w_max
    Kt_w = WHL.peak_torque / WHL.peak_phase_current       # N*m/A at output (linear assumption)
    I_w_cont = tau_w_cont / Kt_w
    I_w_peak = tau_w_peak / Kt_w
    tau_wm_motor_cont = tau_w_cont / (WHL.gear_ratio * eta_gb)
    tau_wm_motor_peak = tau_w_peak / (WHL.gear_ratio * eta_gb)
    # balance-specific bound: torque that tips the body (reaction) must stay below gravity moment
    tilt_hold = math.degrees(math.atan(a_peak / G))

    # ============================================================ LEGS: static
    heights = np.linspace(P.hip_height(P.CROUCH_HIP_PITCH, P.CROUCH_KNEE), P.hip_height(-0.25, 0.5), 9)
    static_rows = []
    for h in heights:
        q1, q2 = K.leg_pose_for_height(h)
        q = dict(P.STAND_POSE, left_hip_pitch_joint=q1, right_hip_pitch_joint=q1,
                 left_knee_joint=q2, right_knee_joint=q2)
        t, pitch = static_torques(q)
        static_rows.append((h, q1, q2, pitch, t))
    tau_stand, pitch_stand = static_torques(P.STAND_POSE)
    tau_crouch, pitch_crouch = static_torques(P.CROUCH_POSE)
    max_static = {k: max(abs(r[4][k]) for r in static_rows) for k in ("left_hip_roll_joint",
                                                                       "left_hip_pitch_joint",
                                                                       "left_knee_joint")}

    # ============================================================ LEGS: dynamic load cases
    # LC-D1: crouch -> stand in T=0.40 s (minimum-jerk), vertical accel peak a = 5.7735*dh/T^2
    T_up = 0.40
    dh = (P.hip_height(P.STAND_HIP_PITCH, P.STAND_KNEE) - P.hip_height(P.CROUCH_HIP_PITCH, P.CROUCH_KNEE)) * 1e-3
    a_up = 5.7735 * dh / T_up ** 2
    t_up, _ = static_torques(P.CROUCH_POSE, g_eff=G + a_up)
    dq_knee = P.STAND_KNEE - P.CROUCH_KNEE
    w_knee_pk = 1.875 * abs(dq_knee) / T_up
    al_knee_pk = 5.7735 * abs(dq_knee) / T_up ** 2
    # inertial torque of shin+wheel about the knee + reflected rotor inertia
    J_knee = LEG.reflected_inertia + sum(
        m[l] * (0.5 * P.SHIN_LENGTH * 1e-3) ** 2 for l in ("left_shin_link",)) + m["left_wheel_link"] * (
        P.SHIN_LENGTH * 1e-3) ** 2
    tau_knee_inertial = J_knee * al_knee_pk
    # LC-D2: landing / bump: 3 g total vertical load at nominal stance (2 g deceleration)
    t_land, _ = static_torques(P.STAND_POSE, g_eff=3.0 * G)
    # LC-D3: turning / lateral disturbance: 0.5 g lateral acceleration with 75 % load on one wheel
    t_lat, _ = static_torques(P.STAND_POSE, g_eff=G, lateral_share=0.75, lateral_acc=0.5 * G)
    # LC-D4: body-pitch balancing through the hips: torso pitch acceleration 30 rad/s^2
    I_torso_pitch = mp["links"]["base_link"]["inertia"][1][1]
    c_b = np.array(mp["links"]["base_link"]["com"])
    I_torso_hip = I_torso_pitch + m["base_link"] * (c_b[0] ** 2 + c_b[2] ** 2)
    tau_hp_balance = 0.5 * I_torso_hip * 30.0 + abs(tau_stand["left_hip_pitch_joint"])

    def env(jn):
        return max(abs(t_up[jn]) + (tau_knee_inertial if "knee" in jn else 0.0), abs(t_land[jn]),
                   abs(t_lat[jn]), tau_hp_balance if "hip_pitch" in jn else 0.0)

    peak_req = {k: env(k) for k in ("left_hip_roll_joint", "left_hip_pitch_joint", "left_knee_joint")}
    # RMS over a representative duty cycle: 50 % stand, 30 % deep crouch, 15 % LC-D1, 5 % LC-D2
    def rms(jn):
        return math.sqrt(0.5 * tau_stand[jn] ** 2 + 0.3 * tau_crouch[jn] ** 2 + 0.15 * t_up[jn] ** 2
                         + 0.05 * t_land[jn] ** 2)
    rms_req = {k: rms(k) for k in peak_req}
    Kt_l = LEG.peak_torque / LEG.peak_phase_current
    Rph_l = LEG.phase_resistance_ll / 2
    Rph_w = WHL.phase_resistance_ll / 2

    def p_cu(tau, Kt, Rph):   # copper loss, sinusoidal 3-phase, I = phase-current amplitude
        I = abs(tau) / Kt
        return 1.5 * I ** 2 * Rph, I

    # ------------------------------------------------- power budget / current
    p_hold = sum(p_cu(tau_stand[j], Kt_l, Rph_l)[0] for j in P.LEG_JOINTS)
    p_crouch = sum(p_cu(tau_crouch[j], Kt_l, Rph_l)[0] for j in P.LEG_JOINTS)
    driver_q = 0.6 * 8          # W, [ASM] integrated-driver quiescent ~0.6 W each (not published)
    p_logic = 7.0 + 0.6 + 0.5   # W, Pi 5 under load [ASM] + Teensy 4.1 + IMU/CAN/INA [ASM]
    eta_dcdc = 0.90
    p_wheels_cruise = 2 * (P_w_cont / eta_gb + p_cu(tau_w_cont, Kt_w, Rph_w)[0])
    p_balance_activity = 6.0    # W, [ASM] average extra electrical power for active balancing
    P_idle = p_hold + driver_q + p_logic / eta_dcdc + p_balance_activity
    P_cruise = P_idle + p_wheels_cruise
    P_crouch = p_crouch + driver_q + p_logic / eta_dcdc + p_balance_activity
    V_nom, V_min, V_max = 21.6, 18.0, 24.0
    cell_ah = 2.8
    usable_ah = 2.5            # [ASM] 4.00 V/cell charge cut-off and 3.0 V/cell discharge cut-off
    E_usable = usable_ah * V_nom
    # peak bus current: all leg actuators at peak torque & rated speed (worst-case, not simultaneous
    # in practice) + wheels at peak
    P_leg_peak_mech = LEG.peak_torque * LEG.rated_speed_rad_s
    P_leg_peak_el = P_leg_peak_mech / 0.80 + p_cu(LEG.peak_torque, Kt_l, Rph_l)[0]
    P_whl_peak_el = tau_w_peak * w_max / eta_gb + p_cu(tau_w_peak, Kt_w, Rph_w)[0]
    I_bus_worst = (6 * P_leg_peak_el + 2 * P_whl_peak_el + p_logic / eta_dcdc + driver_q) / V_min
    I_bus_realistic = (2 * P_leg_peak_el + 4 * 0.3 * P_leg_peak_el + 2 * P_whl_peak_el
                       + p_logic / eta_dcdc + driver_q) / V_min
    res = dict(
        mass_total=M_TOT, I_bus_worst=I_bus_worst, I_bus_realistic=I_bus_realistic,
        P_idle=P_idle, P_cruise=P_cruise, P_crouch=P_crouch, E_usable_Wh=E_usable,
        runtime_idle_min=E_usable / P_idle * 60, runtime_cruise_min=E_usable / P_cruise * 60,
        I_leg_side_peak=(3 * P_leg_peak_el * 0.6 + P_whl_peak_el) / V_min,
        p_logic=p_logic, I_logic_24=p_logic / eta_dcdc / V_min, I_5v=p_logic / 5.0,
        tau_static=dict(stand=tau_stand, crouch=tau_crouch), peak_req=peak_req, rms_req=rms_req,
        wheel=dict(tau_cont=tau_w_cont, tau_peak=tau_w_peak, w_max=w_max, I_cont=I_w_cont, I_peak=I_w_peak),
    )
    with open(os.path.join(ROOT, "engineering", "sizing_results.json"), "w") as fh:
        json.dump(res, fh, indent=1)

    # ================================================================ report
    a("# WB-8 Actuator Sizing Calculations")
    a("")
    a("_Generated by `scripts/motor_sizing.py` from `cad/parameters/mass_properties.json`. Re-run after any "
      "geometry or mass change._")
    a("")
    a("**Provenance:**")
    a("- **[DS]** marks a manufacturer datasheet value from the Damiao 2025 selection handbook (24 V variants).")
    a("- **[ASM]** marks a design assumption.")
    a("- **[CAD]** marks a value computed from the B-rep model.")
    a("")
    a("## 1. Inputs")
    a("")
    a("| Quantity | Symbol | Value | Source |")
    a("|---|---|---|---|")
    a(f"| Total mass | m | {fmt(M_TOT)} kg | [CAD] |")
    a(f"| Mass of both wheel links | m_w | {fmt(m_wheels)} kg | [CAD] |")
    a(f"| Wheel inertia about the axle, both wheels | I_w | {I_w:.3e} kg·m² | [CAD] |")
    a(f"| Wheel radius | r | {R} m | parameter |")
    a(f"| COM height in the stand pose | h_c | {fmt(com_stand)} m | [CAD] |")
    a(f"| Gravity | g | {G} m/s² | |")
    a(f"| Leg actuator | | {LEG.model}: rated {LEG.rated_torque} N·m, peak {LEG.peak_torque} N·m, "
      f"no-load {LEG.noload_speed_rpm:.0f} rpm, rated speed {LEG.rated_speed_rpm:.0f} rpm, N = {LEG.gear_ratio:.0f}, "
      f"rated / peak phase current {LEG.rated_phase_current} / {LEG.peak_phase_current} A, "
      f"R_LL = {LEG.phase_resistance_ll} Ω | [DS] |")
    a(f"| Wheel actuator | | {WHL.model}: rated {WHL.rated_torque} N·m, peak {WHL.peak_torque} N·m, "
      f"no-load {WHL.noload_speed_rpm:.0f} rpm, rated speed {WHL.rated_speed_rpm:.0f} rpm, N = {WHL.gear_ratio:.0f}, "
      f"rated / peak phase current {WHL.rated_phase_current} / {WHL.peak_phase_current} A, "
      f"R_LL = {WHL.phase_resistance_ll} Ω | [DS] |")
    a("")
    a("**Torque naming used throughout:**")
    a("- **τ_out** is the gearbox output (joint) torque. The datasheet rated and peak torques are output torques.")
    a("- **τ_motor** = τ_out / (N·η) is the motor-shaft torque before the gearbox.")
    a("- **Rated torque** is the continuous thermal rating.")
    a("- **Peak torque** is short-duration and current-limited.")
    a("")
    a("**Speed naming:**")
    a("- **ω_out** is the gearbox output speed.")
    a("- **ω_motor** = N·ω_out is the motor-shaft speed.")
    a("")
    a("**Torque constant:** the datasheet does not publish one, so the output torque constant is estimated as "
      "K_t,out ≈ τ_peak / I_peak. This assumes a linear torque-current curve **[ASM]**.")
    a(f"- Leg actuator: K_t,out = {LEG.peak_torque} / {LEG.peak_phase_current} = **{Kt_l:.3f} N·m/A**.")
    a(f"- Wheel actuator: K_t,out = {WHL.peak_torque} / {WHL.peak_phase_current} = **{Kt_w:.3f} N·m/A**.")
    a("")
    a("## 2. Wheel drive")
    a("")
    a("### 2.1 Requirements [ASM]")
    a("")
    a(f"- Continuous cruise: v = {v_cont} m/s on a {math.degrees(slope_cont):.0f}° slope.")
    a(f"- Maximum speed: v_max = {v_max} m/s.")
    a(f"- Peak acceleration: a = {a_peak} m/s² on a {math.degrees(slope_peak):.0f}° slope. A wheeled inverted "
      f"pendulum can only recover from a lean θ if it can accelerate at a ≥ g·tan θ, so "
      f"a = {a_peak} m/s² covers leans up to θ = atan(a/g) = **{tilt_hold:.1f}°**.")
    a(f"- Rolling resistance: C_rr = {Crr}.")
    a("")
    a("### 2.2 Speed")
    a("")
    a(f"- Cruise: ω_out = v / r = {v_cont} / {R} = **{w_cont:.1f} rad/s** = {rpm(w_cont):.0f} rpm.")
    a(f"- Maximum: ω_out = {v_max} / {R} = **{w_max:.1f} rad/s** = {rpm(w_max):.0f} rpm.")
    a(f"- Motor shaft at maximum speed: ω_motor = N·ω_out = {WHL.gear_ratio:.0f} × {rpm(w_max):.0f} = "
      f"{WHL.gear_ratio * rpm(w_max):.0f} rpm.")
    a(f"- DM-J3507 no-load output speed is {WHL.noload_speed_rpm:.0f} rpm, i.e. "
      f"{WHL.noload_speed_rad_s:.1f} rad/s or {WHL.noload_speed_rad_s * R:.2f} m/s at the ground.")
    a(f"- Speed margin at v_max: {WHL.noload_speed_rad_s / w_max:.2f}× no-load. "
      f"At its rated point ({WHL.rated_speed_rpm:.0f} rpm, {WHL.rated_torque} N·m) the motor drives "
      f"{WHL.rated_speed_rad_s * R:.2f} m/s.")
    a("")
    a("### 2.3 Torque per wheel")
    a("")
    a("Effective translational mass, including wheel rotation: "
      f"m_eff = m + I_w/r² = {fmt(M_TOT)} + {I_w:.3e}/{R}² = {fmt(m_eff)} kg.")
    a("")
    a("**Continuous:**")
    a("")
    a("```")
    a("τ_cont = ½·r·(C_rr·m·g + m·g·sin 5°)")
    a(f"       = 0.5·{R}·({Crr}·{fmt(M_TOT)}·{G} + {fmt(M_TOT)}·{G}·{math.sin(slope_cont):.4f})")
    a(f"       = {tau_w_cont:.4f} N·m")
    a("```")
    a("")
    a("**Peak:**")
    a("")
    a("```")
    a("τ_peak = ½·r·(m_eff·a + C_rr·m·g + m·g·sin 10°)")
    a(f"       = 0.5·{R}·({fmt(m_eff)}·{a_peak} + {fmt(F_rr)} + {fmt(M_TOT * G * math.sin(slope_peak))})")
    a(f"       = {tau_w_peak:.4f} N·m")
    a("```")
    a("")
    a("| | Requirement τ_out | DM-J3507 [DS] | Margin |")
    a("|---|---|---|---|")
    a(f"| Continuous (output) | {tau_w_cont:.3f} N·m | {WHL.rated_torque} N·m rated | "
      f"{WHL.rated_torque / tau_w_cont:.1f}× |")
    a(f"| Peak (output) | {tau_w_peak:.3f} N·m | {WHL.peak_torque} N·m peak | {WHL.peak_torque / tau_w_peak:.1f}× |")
    a(f"| Motor-shaft continuous, τ_out / (N·η) | {tau_wm_motor_cont:.4f} N·m | | |")
    a(f"| Motor-shaft peak | {tau_wm_motor_peak:.4f} N·m | | |")
    a("")
    a("### 2.4 Power and current per wheel")
    a("")
    a(f"- Continuous mechanical: P = τ·ω = {tau_w_cont:.4f} × {w_cont:.1f} = **{P_w_cont:.2f} W**.")
    a(f"- Peak mechanical: P = {tau_w_peak:.4f} × {w_max:.1f} = **{P_w_peak:.2f} W**.")
    a(f"- Phase current: I = τ / K_t,out. Continuous **{I_w_cont:.2f} A**, peak **{I_w_peak:.2f} A**. "
      f"The datasheet rates {WHL.rated_phase_current} A rated and {WHL.peak_phase_current} A peak.")
    a(f"- Gear ratio: the integrated 7:1 planetary is adequate because no-load output speed is "
      f"{WHL.noload_speed_rad_s / w_max:.2f}× the maximum required speed. η_gb = {eta_gb} [ASM].")
    a("")
    a("**Conclusion:** the DM-J3507-2EC meets the wheel envelope.")
    a("- Its 0.8 N·m continuous rating is "
      f"{WHL.rated_torque / tau_w_cont:.0f}× the cruise need, and its 3 N·m peak is "
      f"{WHL.peak_torque / tau_w_peak:.1f}× the 3 m/s² requirement.")
    a("- The limiting factor is **top speed**: at the rated point the robot reaches only "
      f"{WHL.rated_speed_rad_s * R:.2f} m/s; above that it runs on the voltage-limited part of the curve.")
    a("")
    a("## 3. Leg joints, quasi-static torques (exact multibody statics)")
    a("")
    a("For each pose, the base pitch θ_b is solved so the whole-body COM lies over the wheel contact line. "
      "Each wheel carries ½·m·g. The torque each joint must produce is")
    a("")
    a("```")
    a("τ_j = −â_j · [ (p_c − p_j) × F_GRF  +  Σ_{i ∈ distal(j)} (c_i − p_j) × (−m_i·g·ẑ) ]")
    a("```")
    a("")
    a("- p_j and â_j are the joint position and axis.")
    a("- p_c is the wheel contact point.")
    a("- c_i and m_i are the COM and mass of each distal link.")
    a("")
    a("| Hip height (mm) | q_hip_pitch (rad) | q_knee (rad) | θ_b (deg) | τ_hip_roll (N·m) | τ_hip_pitch (N·m) | τ_knee (N·m) |")
    a("|---|---|---|---|---|---|---|")
    for (h, q1, q2, pitch, t) in static_rows:
        a(f"| {h:.1f} | {q1:.3f} | {q2:.3f} | {math.degrees(pitch):.2f} | {t['left_hip_roll_joint']:.3f} | "
          f"{t['left_hip_pitch_joint']:.3f} | {t['left_knee_joint']:.3f} |")
    a("")
    a(f"- **Stand pose** (q_hp = {P.STAND_HIP_PITCH}, q_kn = {P.STAND_KNEE}), θ_b = {math.degrees(pitch_stand):.2f}°:")
    a(f"  - hip roll {tau_stand['left_hip_roll_joint']:.3f} N·m")
    a(f"  - hip pitch {tau_stand['left_hip_pitch_joint']:.3f} N·m")
    a(f"  - knee {tau_stand['left_knee_joint']:.3f} N·m")
    a(f"- **Deep crouch** (q_hp = {P.CROUCH_HIP_PITCH}, q_kn = {P.CROUCH_KNEE}), θ_b = {math.degrees(pitch_crouch):.2f}°:")
    a(f"  - hip roll {tau_crouch['left_hip_roll_joint']:.3f} N·m")
    a(f"  - hip pitch {tau_crouch['left_hip_pitch_joint']:.3f} N·m")
    a(f"  - knee {tau_crouch['left_knee_joint']:.3f} N·m")
    a("")
    a("The knee torque is the moment arm of half the robot weight about the knee:")
    a("")
    a("```")
    a("τ_knee ≈ ½·m·g·L_shin·sin(q_hp + q_kn)")
    a("```")
    a("")
    a("It grows toward deep crouch, which is why the crouch pose sets the holding requirement. "
      "The hip-roll torque is the lateral offset between the roll axis "
      f"(y = {P.HIP_ROLL_AXIS_Y} mm) and the wheel contact (y = {P.WHEEL_CENTER_Y} mm), times ½·m·g, "
      "minus the opposing moment of the leg's own weight.")
    a("")
    a("## 4. Leg joints, dynamic load cases")
    a("")
    a("| Case | Description | Hip roll (N·m) | Hip pitch (N·m) | Knee (N·m) |")
    a("|---|---|---|---|---|")
    a(f"| LC-D1 | Crouch → stand in {T_up} s (minimum jerk). Peak vertical acceleration a = 5.77·Δh/T² = "
      f"5.77·{dh:.3f}/{T_up}² = {a_up:.2f} m/s², so g_eff = {G + a_up:.2f} m/s². Knee row adds "
      f"J·α = {J_knee:.4f}·{al_knee_pk:.1f} = {tau_knee_inertial:.3f} N·m. | "
      f"{abs(t_up['left_hip_roll_joint']):.3f} | {abs(t_up['left_hip_pitch_joint']):.3f} | "
      f"{abs(t_up['left_knee_joint']) + tau_knee_inertial:.3f} |")
    a(f"| LC-D2 | Landing or bump: 3 g total vertical load at the stand pose | {abs(t_land['left_hip_roll_joint']):.3f} | "
      f"{abs(t_land['left_hip_pitch_joint']):.3f} | {abs(t_land['left_knee_joint']):.3f} |")
    a(f"| LC-D3 | Turn or lateral push: 0.5 g lateral, 75 % of load on one wheel | {abs(t_lat['left_hip_roll_joint']):.3f} | "
      f"{abs(t_lat['left_hip_pitch_joint']):.3f} | {abs(t_lat['left_knee_joint']):.3f} |")
    a(f"| LC-D4 | Torso pitch control: α = 30 rad/s². Torso inertia about the hip axis is {I_torso_hip:.4f} kg·m², "
      "shared by two hips, plus the static term | – | "
      f"{tau_hp_balance:.3f} | – |")
    a("")
    a("**Required angular velocity and acceleration (LC-D1, knee):**")
    a("")
    a("```")
    a(f"Δq     = {abs(dq_knee):.2f} rad")
    a(f"ω_peak = 1.875·Δq/T  = {w_knee_pk:.2f} rad/s")
    a(f"α_peak = 5.77·Δq/T²  = {al_knee_pk:.1f} rad/s²")
    a("```")
    a("")
    a("For agile manoeuvres, design to **10 rad/s at peak torque**. The DM-J4310 delivers "
      f"{LEG.rated_speed_rad_s:.1f} rad/s at rated torque and {LEG.noload_speed_rad_s:.1f} rad/s at no load.")
    a("")
    a("## 5. Leg actuator selection check")
    a("")
    a("| Joint | Static max (N·m) | Peak requirement, envelope of LC-D1..D4 (N·m) | RMS over duty cycle (N·m) | "
      "DM-J4310 rated / peak (N·m) | Peak margin | RMS margin |")
    a("|---|---|---|---|---|---|---|")
    for k, nm in (("left_hip_roll_joint", "Hip roll"), ("left_hip_pitch_joint", "Hip pitch"),
                  ("left_knee_joint", "Knee")):
        a(f"| {nm} | {max_static[k]:.3f} | {peak_req[k]:.3f} | {rms_req[k]:.3f} | {LEG.rated_torque} / "
          f"{LEG.peak_torque} | {LEG.peak_torque / peak_req[k]:.2f}× | {LEG.rated_torque / rms_req[k]:.2f}× |")
    a("")
    a("**Duty cycle used for RMS [ASM]:** 50 % stand, 30 % deep crouch, 15 % LC-D1, 5 % LC-D2.")
    a("")
    a("**Holding and thermal check (copper loss, sinusoidal commutation):**")
    a("")
    a("```")
    a("P_cu = 1.5·I²·R_ph,   I = τ / K_t,out,   R_ph = R_LL / 2")
    a("```")
    for k, nm in (("left_knee_joint", "knee"), ("left_hip_pitch_joint", "hip pitch"),
                  ("left_hip_roll_joint", "hip roll")):
        pc, Ii = p_cu(tau_crouch[k], Kt_l, Rph_l)
        a(f"- Deep-crouch {nm}: τ = {abs(tau_crouch[k]):.3f} N·m, I = {Ii:.2f} A, P_cu = {pc:.2f} W.")
    a("")
    a("These are far below the 37 W rated power. Continuous holding is thermally safe.")
    a("")
    a("**Transmission:** the integrated 10:1 planetary is kept.")
    a(f"- Motor-shaft torque at a leg-joint peak of {peak_req['left_knee_joint']:.2f} N·m: "
      f"{peak_req['left_knee_joint'] / (LEG.gear_ratio * eta_gb):.3f} N·m.")
    a(f"- Reflected rotor inertia (armature): J_r·N² ≈ {LEG.reflected_inertia:.2e} kg·m². "
      "Rotor inertia is not published, so this is an estimate [ASM].")
    a("- Harmonic drives are **not justified** at this scale. Required torques are below 3 N·m, a 10:1 "
      "planetary keeps reasonable back-drivability for impacts, and harmonic units of this size cost "
      "more and add mass.")
    a("")
    pk_margin = min(LEG.peak_torque / v for v in peak_req.values())
    rms_margin = min(LEG.rated_torque / v for v in rms_req.values())
    ok = pk_margin >= 1.0 and rms_margin >= 1.0
    a(f"**Conclusion:** one actuator type, the DM-J4310-2EC V1.1, "
      f"{'covers' if ok else 'does NOT cover'} all six leg joints.")
    a(f"- Minimum peak margin is {pk_margin:.2f}× and minimum RMS margin is {rms_margin:.2f}×.")
    a(f"- Speed at rated torque ({LEG.rated_speed_rad_s:.1f} rad/s) "
      f"{'exceeds' if LEG.rated_speed_rad_s >= 10 else 'is below'} the 10 rad/s agility target.")
    a("- If a later design adds jumping, re-run this script with an explicit jump load case. The knee "
      "is the first joint to saturate.")
    a("")
    a("## 6. Actuator models for simulation")
    a("")
    a("Isaac Lab's `DCMotorCfg` clips torque on a linear line from the stall torque at ω = 0 down to "
      "zero at the no-load speed.")
    a("")
    a("**Leg actuator:**")
    a("")
    a("```")
    a(f"τ_stall,V ≈ K_t,out·V_bus / R_LL = {Kt_l:.3f}·24 / {LEG.phase_resistance_ll} = "
      f"{Kt_l * 24 / LEG.phase_resistance_ll:.1f} N·m   (voltage-limited)")
    a("```")
    a("")
    a(f"This is clipped by the current-limited peak of {LEG.peak_torque} N·m. The corner speed, above "
      "which the actuator becomes voltage-limited, is "
      f"ω_c = ω_0·(1 − τ_peak/τ_stall) = {LEG.noload_speed_rad_s:.1f}·(1 − {LEG.peak_torque}/"
      f"{Kt_l * 24 / LEG.phase_resistance_ll:.1f}) = "
      f"{LEG.noload_speed_rad_s * (1 - LEG.peak_torque / (Kt_l * 24 / LEG.phase_resistance_ll)):.1f} rad/s.")
    a("")
    a("**Wheel actuator:**")
    a("")
    a("```")
    a(f"τ_stall,V = {Kt_w:.3f}·24 / {WHL.phase_resistance_ll} = {Kt_w * 24 / WHL.phase_resistance_ll:.1f} N·m")
    a("```")
    a("")
    a(f"This is clipped at {WHL.peak_torque} N·m.")
    a("")
    a("**Caveat [ASM]:** these envelopes ignore driver current-loop bandwidth and the supply's internal "
      "resistance. Measure the real torque–speed curve on a dynamometer before trusting sim-to-real.")
    a("")
    a("## 7. Actuator specification table")
    a("")
    a("| Joint | Motor type | Rated voltage | Rated torque | Peak torque | Rated speed (output) | "
      "No-load speed (output) | Motor-shaft speed at no load | Gear ratio | Encoder | Driver |")
    a("|---|---|---|---|---|---|---|---|---|---|---|")
    for jn in P.JOINT_ORDER:
        act = WHL if "wheel" in jn else LEG
        a(f"| {jn} | {act.model.split(' (')[0]}: PMSM + planetary | {act.supply_voltage:.0f} V | "
          f"{act.rated_torque} N·m | {act.peak_torque} N·m | {act.rated_speed_rpm:.0f} rpm | "
          f"{act.noload_speed_rpm:.0f} rpm | {act.noload_speed_rpm * act.gear_ratio:.0f} rpm | {act.gear_ratio:.0f}:1 | "
          "dual magnetic (motor + output) [DS] | integrated FOC driver, CAN/CAN-FD (MIT mode) |")
    a("")
    a("**Datasheet:** Damiao 2025 product selection handbook (manufacturer PDF), pages 6 and 8: "
      "https://www.worldrobotconference.com/profile/robot/download/2025/06/30/达妙科技DAMIAO - 2025年产品选型手册_20250630192546A441.pdf")
    a("")
    a("**Distributor page (DM-J4310):** https://www.seeedstudio.com/Damiao-4310-Actuator-Motor-p-6823.html")
    a("")
    a("**Not verified from manufacturer documents:**")
    a("- Absolute maximum supply voltage of the integrated drivers. The pack is therefore charge-limited "
      "to 4.00 V/cell = 24.0 V.")
    a("- Rotor inertia.")
    a("- Operating temperature range.")
    a("- Encoder resolution of the DM-J3507.")
    a("")
    a("**Alternatives evaluated (vendor data in `electronics/datasheets/README.md`):**")
    a("- **CubeMars AK45-10:** 2.5 / 7 N·m, 262 g, too slow at 150 rpm no-load.")
    a("- **CubeMars AK60-6 V3:** 3 / 9 N·m, 380 g, no output encoder.")
    a("- **RobStride 01:** 6 / 17 N·m, 380 g, oversized.")
    a("- **DJI M2006 P36:** out of stock, 36:1 backlash.")
    a("- **Damiao DM-H3510:** 0.45 N·m peak, too weak.")
    a("- **LK MG4010E-i10:** 320 rpm, too slow for the wheel.")
    a("")
    a("## 8. Electrical consequences (feeds electrical.md)")
    a("")
    a(f"- Idle and balancing power: {P_idle:.1f} W.")
    a(f"- Cruise at 1 m/s: {P_cruise:.1f} W.")
    a(f"- Deep-crouch hold: {P_crouch:.1f} W.")
    a(f"- Usable energy: {usable_ah} Ah × {V_nom} V = {E_usable:.1f} Wh.")
    a(f"- Runtime: about **{E_usable / P_idle * 60:.0f} min** idle and **{E_usable / P_cruise * 60:.0f} min** cruising.")
    a(f"- Bus current, theoretical worst case: all 8 actuators at peak simultaneously gives "
      f"{I_bus_worst:.1f} A at {V_min} V.")
    a(f"- Bus current, realistic peak: 2 leg joints at peak, 4 at 30 %, 2 wheels at peak gives "
      f"**{I_bus_realistic:.1f} A**. This sets the main fuse at 30 A and the BMS at ≥ 30 A.")
    open(os.path.join(ROOT, "engineering", "motor_sizing.md"), "w").write("\n".join(L) + "\n")
    print(f"[sizing] m={M_TOT:.3f} kg  stand tau: {({k: round(v, 3) for k, v in tau_stand.items()})}")
    print(f"[sizing] peak req: {({k: round(v, 3) for k, v in peak_req.items()})}  rms: "
          f"{({k: round(v, 3) for k, v in rms_req.items()})}")
    print(f"[sizing] wheel cont {tau_w_cont:.3f} peak {tau_w_peak:.3f} N*m; P_idle {P_idle:.1f} W "
          f"P_cruise {P_cruise:.1f} W; I_bus realistic {I_bus_realistic:.1f} A worst {I_bus_worst:.1f} A")


if __name__ == "__main__":
    main()

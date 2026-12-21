#!/usr/bin/env python3
"""
Offline physics validation of the WB-8 model in MuJoCo (runs on any CPU, no NVIDIA GPU needed).

The MJCF (validation/mjcf/wheeled_biped.xml) is generated from the SAME data as the URDF/USD
(inertia, frames, joint limits, collision primitives), so these tests validate the shared model.
They do NOT replace the Isaac Sim / PhysX validation (scripts/test_articulation.py) - contact
models differ between engines.

Outputs: validation/mujoco_report.json, validation/mujoco_report.md, validation/plots/*.png
"""
from __future__ import annotations

import json
import math
import os
import sys
import time

import numpy as np
import mujoco

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "cad", "parameters"))
sys.path.insert(0, os.path.dirname(__file__))
import robot_params as P  # noqa: E402
import wb8_kinematics as K  # noqa: E402
from balance_controller import WHEEL_JOINT, WIPBalancer  # noqa: E402

MJCF = os.path.join(ROOT, "validation", "mjcf", "wheeled_biped.xml")
PLOTS = os.path.join(ROOT, "validation", "plots")
KP, KD = P.GAINS["leg_stiffness"], P.GAINS["leg_damping"]
WHEEL_KD = 0.3
mp = K.load_mass_properties()
M_TOT = sum(mp["links"][l]["mass"] for l in K.LINKS)
RESULTS = []


def record(name, passed, **metrics):
    RESULTS.append(dict(test=name, passed=bool(passed), **{k: (float(v) if isinstance(v, (np.floating, float, int))
                                                              else v) for k, v in metrics.items()}))
    print(f"  [{'PASS' if passed else 'FAIL'}] {name}  " + ", ".join(
        f"{k}={v:.4g}" if isinstance(v, (float, np.floating)) else f"{k}={v}" for k, v in metrics.items()))


class Sim:
    def __init__(self, fixed_base=False, base_height=None):
        xml = open(MJCF).read()
        if fixed_base:
            xml = xml.replace('<freejoint name="root"/>', "")
            k0, k1 = xml.find("<keyframe>"), xml.find("</keyframe>")
            if k0 >= 0:                                   # keyframe qpos includes the free joint
                xml = xml[:k0] + xml[k1 + len("</keyframe>"):]
        self.m = mujoco.MjModel.from_xml_string(xml.replace('meshdir="../../meshes/visual"',
                                                            f'meshdir="{os.path.join(ROOT, "meshes", "visual")}"'))
        self.d = mujoco.MjData(self.m)
        self.fixed = fixed_base
        self.jid = {j: mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in P.JOINT_ORDER}
        self.qadr = {j: self.m.jnt_qposadr[i] for j, i in self.jid.items()}
        self.vadr = {j: self.m.jnt_dofadr[i] for j, i in self.jid.items()}
        self.act = {j: mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_ACTUATOR, j.replace("_joint", "_motor"))
                    for j in P.JOINT_ORDER}
        self.base = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, "base_link")
        self.dt = self.m.opt.timestep
        if fixed_base and base_height is not None:
            self.m.body_pos[self.base] = [0, 0, base_height]
        self.x_odo = 0.0

    def set_pose(self, q: dict, base_z=None, base_pitch=0.0):
        mujoco.mj_resetData(self.m, self.d)
        for j, v in q.items():
            self.d.qpos[self.qadr[j]] = v
        if not self.fixed:
            self.d.qpos[0:3] = [0, 0, base_z]
            self.d.qpos[3:7] = [math.cos(base_pitch / 2), 0, math.sin(base_pitch / 2), 0]
        mujoco.mj_forward(self.m, self.d)
        self.x_odo = 0.0

    def q(self, j):
        return self.d.qpos[self.qadr[j]]

    def qd(self, j):
        return self.d.qvel[self.vadr[j]]

    def leg_pd(self, target: dict):
        for j in P.LEG_JOINTS:
            self.d.ctrl[self.act[j]] = KP * (target[j] - self.q(j)) - KD * self.qd(j)

    def base_R(self):
        return self.d.xmat[self.base].reshape(3, 3)

    def pitch(self):
        R = self.base_R()
        return math.asin(max(-1.0, min(1.0, -R[2, 0])))

    def roll(self):
        R = self.base_R()
        return math.atan2(R[2, 1], R[2, 2])

    def yaw(self):
        R = self.base_R()
        return math.atan2(R[1, 0], R[0, 0])

    def omega_body(self):
        return self.d.qvel[3:6].copy()          # free-joint angular velocity is in the body frame

    def yaw_rate(self):
        return (self.base_R() @ self.omega_body())[2]

    def step(self, n=1):
        mujoco.mj_step(self.m, self.d, nstep=n)


def balance_step(sim: Sim, ctrl: WIPBalancer, leg_target, v_cmd=0.0, yaw_cmd=0.0):
    sim.leg_pd(leg_target)
    th = sim.pitch()
    thd = sim.omega_body()[1]
    wl, wr = sim.qd("left_wheel_joint"), sim.qd("right_wheel_joint")
    xd = P.WHEEL_RADIUS * 1e-3 * (0.5 * (wl + wr) + thd)
    sim.x_odo += xd * sim.dt
    tl, tr = ctrl(th, thd, sim.x_odo, xd, sim.yaw_rate(), v_cmd, yaw_cmd, sim.dt, wheel_rates=(wl, wr))
    sim.d.ctrl[sim.act["left_wheel_joint"]] = tl
    sim.d.ctrl[sim.act["right_wheel_joint"]] = tr
    sim.step()
    return th, xd


def floor_contacts(sim: Sim):
    floor = mujoco.mj_name2id(sim.m, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    fz, names = 0.0, set()
    f6 = np.zeros(6)
    for i in range(sim.d.ncon):
        c = sim.d.contact[i]
        if floor in (c.geom1, c.geom2):
            other = c.geom2 if c.geom1 == floor else c.geom1
            names.add(mujoco.mj_id2name(sim.m, mujoco.mjtObj.mjOBJ_GEOM, other))
            mujoco.mj_contactForce(sim.m, sim.d, i, f6)
            fz += f6[0]
    return fz, names


# ----------------------------------------------------------------------------------------------
def t_structure():
    s = Sim()
    m = s.m
    names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, i) for i in range(m.njnt)]
    actuated = [n for n in names if n != "root"]
    hinge = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, i) for i in range(m.njnt)
             if m.jnt_type[i] == mujoco.mjtJoint.mjJNT_HINGE]
    mass = float(np.sum(m.body_mass))
    ok = (sorted(actuated) == sorted(P.JOINT_ORDER) and len(hinge) == 8 and m.nu == 8 and m.nv == 14
          and abs(mass - M_TOT) < 1e-6 * M_TOT)
    lim_ok = True
    for j in P.JOINTS:
        i = s.jid[j.name]
        if j.jtype == "revolute":
            lim_ok &= bool(m.jnt_limited[i]) and abs(m.jnt_range[i][0] - j.lower) < 1e-9 and \
                abs(m.jnt_range[i][1] - j.upper) < 1e-9
        else:
            lim_ok &= not bool(m.jnt_limited[i])
    record("T01 structure: 8 actuated hinge DOF + floating base, names, limits, mass", ok and lim_ok,
           n_hinge=len(hinge), nu=m.nu, nv=m.nv, total_mass_kg=mass, limits_ok=lim_ok)


def t_fk():
    s = Sim(fixed_base=True, base_height=0.0)
    rng = np.random.default_rng(0)
    worst = 0.0
    for _ in range(200):
        q = {}
        for j in P.JOINTS:
            lo, hi = (j.lower, j.upper) if j.jtype == "revolute" else (-math.pi, math.pi)
            q[j.name] = rng.uniform(lo, hi)
        mujoco.mj_resetData(s.m, s.d)
        for jn, v in q.items():
            s.d.qpos[s.qadr[jn]] = v
        mujoco.mj_kinematics(s.m, s.d)
        T = K.forward_kinematics(q)
        for l in K.LINKS:
            b = mujoco.mj_name2id(s.m, mujoco.mjtObj.mjOBJ_BODY, l)
            err = np.linalg.norm(s.d.xpos[b] - T[l][:3, 3] * 1e-3)
            errR = np.abs(s.d.xmat[b].reshape(3, 3) - T[l][:3, :3]).max()
            worst = max(worst, err, errR)
    record("T02 forward kinematics: MJCF == CAD kinematics (200 random configs)", worst < 1e-6,
           max_error=worst)


def t_gravity():
    s = Sim()
    s.set_pose(P.STAND_POSE, base_z=1.0)
    z0, v0 = s.d.qpos[2], s.d.qvel[2]
    n = int(0.2 / s.dt)
    for _ in range(n):
        s.leg_pd(P.STAND_POSE)
        s.step()
    t = n * s.dt
    acc = (s.d.qvel[2] - v0) / t          # (2*dz/t^2 is biased by g/n under semi-implicit Euler)
    record("T03 gravity: free-fall acceleration of the floating base", abs(acc + 9.81) < 0.05,
           measured_m_s2=acc)


def t_contact_and_balance(plots):
    s = Sim()
    ctrl = WIPBalancer(P.STAND_POSE)
    B, _ = K.balanced_base_pose(mp, P.STAND_POSE)
    s.set_pose(P.STAND_POSE, base_z=B[2, 3] * 1e-3 + 0.002, base_pitch=ctrl.par["base_pitch_eq"])
    T, log = 10.0, []
    for k in range(int(T / s.dt)):
        th, xd = balance_step(s, ctrl, P.STAND_POSE)
        if k % 20 == 0:
            log.append((k * s.dt, th, s.d.qpos[2], s.x_odo))
    fz, names = floor_contacts(s)
    log = np.array(log)
    tail = log[log[:, 0] > 5.0]
    h = float(np.mean(tail[:, 2]))
    upright = np.max(np.abs(log[:, 1] - ctrl.par["base_pitch_eq"])) < math.radians(10)
    only_wheels = all("wheel_link_wheel" in n for n in names) and len(names) == 2
    record("T04 ground contact: normal force == m*g, wheels are the only contacts",
           abs(fz - M_TOT * 9.81) / (M_TOT * 9.81) < 0.03 and only_wheels,
           sum_normal_N=fz, weight_N=M_TOT * 9.81, contacts=sorted(names))
    record("T05 balance hold 10 s at stand pose (classical LQR test controller)", upright and
           abs(h - B[2, 3] * 1e-3) < 0.005, base_height_m=h, expected_m=B[2, 3] * 1e-3,
           pitch_rms_deg=math.degrees(float(np.std(tail[:, 1]))), x_drift_m=float(tail[-1, 3]))
    plots["balance_hold"] = log


def t_push(plots):
    s = Sim()
    ctrl = WIPBalancer(P.STAND_POSE)
    B, _ = K.balanced_base_pose(mp, P.STAND_POSE)
    s.set_pose(P.STAND_POSE, base_z=B[2, 3] * 1e-3 + 0.002, base_pitch=ctrl.par["base_pitch_eq"])
    log, peak = [], 0.0
    for k in range(int(6.0 / s.dt)):
        t = k * s.dt
        s.d.xfrc_applied[s.base] = [8.0, 0, 0, 0, 0, 0] if 2.0 <= t < 2.1 else [0] * 6   # 0.8 N*s push
        th, _ = balance_step(s, ctrl, P.STAND_POSE)
        peak = max(peak, abs(th - ctrl.par["base_pitch_eq"]))
        if k % 20 == 0:
            log.append((t, th, s.x_odo))
    final = abs(s.pitch() - ctrl.par["base_pitch_eq"])
    record("T06 disturbance: 0.8 N*s forward push recovered", final < math.radians(2) and peak < math.radians(25),
           peak_dev_deg=math.degrees(peak), final_dev_deg=math.degrees(final))
    plots["push"] = np.array(log)


def t_drive_and_turn(plots):
    s = Sim()
    ctrl = WIPBalancer(P.STAND_POSE)
    B, _ = K.balanced_base_pose(mp, P.STAND_POSE)
    s.set_pose(P.STAND_POSE, base_z=B[2, 3] * 1e-3 + 0.002, base_pitch=ctrl.par["base_pitch_eq"])
    vs, yr, log = [], [], []
    for k in range(int(8.0 / s.dt)):
        t = k * s.dt
        v_cmd = 0.5 if 1.0 <= t < 5.0 else 0.0
        w_cmd = 1.0 if 5.0 <= t < 8.0 else 0.0
        th, xd = balance_step(s, ctrl, P.STAND_POSE, v_cmd, w_cmd)
        if 3.0 <= t < 5.0:
            vs.append(xd)
        if 6.5 <= t < 8.0:
            yr.append(s.yaw_rate())
        if k % 20 == 0:
            log.append((t, th, xd, s.yaw_rate(), s.d.qpos[0], s.d.qpos[1]))
    v, w = float(np.mean(vs)), float(np.mean(yr))
    record("T07 forward drive: v_cmd 0.5 m/s while balancing", abs(v - 0.5) < 0.05, measured_m_s=v)
    record("T08 differential steering: yaw-rate cmd 1.0 rad/s (left wheel back, right fwd)",
           abs(w - 1.0) < 0.15, measured_rad_s=w)
    plots["drive"] = np.array(log)


def t_crouch(plots):
    s = Sim()
    c_st = WIPBalancer(P.STAND_POSE)
    c_cr = WIPBalancer(P.CROUCH_POSE)
    c = WIPBalancer(P.STAND_POSE)          # gain-scheduled controller (K and equilibrium blended)
    B, _ = K.balanced_base_pose(mp, P.STAND_POSE)
    Bc, _ = K.balanced_base_pose(mp, P.CROUCH_POSE)
    s.set_pose(P.STAND_POSE, base_z=B[2, 3] * 1e-3 + 0.002, base_pitch=c_st.par["base_pitch_eq"])
    log, ok, h_crouch = [], True, float("nan")
    for k in range(int(7.0 / s.dt)):
        t = k * s.dt
        a = 0.0 if t < 1.0 else (min(1.0, (t - 1.0) / 1.5) if t < 4.0 else max(0.0, 1.0 - (t - 4.0) / 1.5))
        a_s = a * a * (3 - 2 * a)
        tgt = {j: (1 - a_s) * P.STAND_POSE[j] + a_s * P.CROUCH_POSE[j] for j in P.JOINT_ORDER}
        c.K = (1 - a_s) * c_st.K + a_s * c_cr.K
        c.par["base_pitch_eq"] = (1 - a_s) * c_st.par["base_pitch_eq"] + a_s * c_cr.par["base_pitch_eq"]
        th, _ = balance_step(s, c, tgt)
        if abs(s.pitch()) > math.radians(45):
            ok = False
        if k % 20 == 0:
            log.append((t, th, s.d.qpos[2], a_s))
        if abs(t - 3.5) < s.dt / 2:
            h_crouch = s.d.qpos[2]
    record("T09 stand -> crouch -> stand while balancing", ok and abs(h_crouch - Bc[2, 3] * 1e-3) < 0.01,
           base_height_crouch_m=h_crouch, expected_m=Bc[2, 3] * 1e-3, final_height_m=s.d.qpos[2])
    plots["crouch"] = np.array(log)


def t_roll(plots):
    s = Sim()
    ctrl = WIPBalancer(P.STAND_POSE)
    B, _ = K.balanced_base_pose(mp, P.STAND_POSE)
    s.set_pose(P.STAND_POSE, base_z=B[2, 3] * 1e-3 + 0.002, base_pitch=ctrl.par["base_pitch_eq"])
    rolls = []
    for k in range(int(5.0 / s.dt)):
        t = k * s.dt
        r = 0.10 * math.sin(2 * math.pi * 0.5 * t) if t > 1.0 else 0.0
        tgt = dict(P.STAND_POSE, left_hip_roll_joint=r, right_hip_roll_joint=r)
        balance_step(s, ctrl, tgt)
        rolls.append(s.roll())
    upright = abs(s.pitch() - ctrl.par["base_pitch_eq"]) < math.radians(10)
    record("T10 hip-roll actuation (both legs +-0.10 rad, 0.5 Hz) while balancing -> body roll",
           upright and max(np.abs(rolls)) > math.radians(1.0), body_roll_amp_deg=math.degrees(max(np.abs(rolls))))


def t_joint_tracking():
    s = Sim(fixed_base=True, base_height=0.6)
    worst = 0.0
    for j in P.LEG_JOINTS:
        jd = next(x for x in P.JOINTS if x.name == j)
        tgt = dict(P.STAND_POSE)
        tgt[j] = min(jd.upper - 0.05, max(jd.lower + 0.05, P.STAND_POSE[j] + 0.3))
        s.set_pose(P.STAND_POSE)
        for _ in range(int(1.0 / s.dt)):
            s.leg_pd(tgt)
            s.step()
        worst = max(worst, abs(s.q(j) - tgt[j]))
    record("T11 leg joint PD tracking (fixed base, +0.3 rad steps, gravity loaded)", worst < 0.06,
           worst_error_rad=worst)


def t_wheels_and_axes():
    s = Sim(fixed_base=True, base_height=0.6)
    s.set_pose(P.STAND_POSE)
    integ = {"left_wheel_joint": 0.0, "right_wheel_joint": 0.0}
    D, F = WHEEL_JOINT.damping, WHEEL_JOINT.friction
    for _ in range(int(1.0 / s.dt)):
        s.leg_pd(P.STAND_POSE)
        for j, w in (("left_wheel_joint", 20.0), ("right_wheel_joint", -20.0)):
            e = w - s.qd(j)                                 # velocity PI + friction feed-forward
            integ[j] += e * s.dt
            s.d.ctrl[s.act[j]] = np.clip(0.02 * e + 0.2 * integ[j] + D * w + F * np.sign(w), -3, 3)
        s.step()
    wl, wr = s.qd("left_wheel_joint"), s.qd("right_wheel_joint")
    # axis direction: +wheel rotation must move the contact-point surface backwards => robot forward
    jl = mujoco.mj_name2id(s.m, mujoco.mjtObj.mjOBJ_JOINT, "left_wheel_joint")
    axis_w = s.d.xaxis[jl]
    record("T12 wheel rotation & differential (fixed base: L +20, R -20 rad/s)",
           abs(wl - 20) < 1.0 and abs(wr + 20) < 1.0 and np.allclose(axis_w, [0, 1, 0], atol=0.2),
           left_rad_s=wl, right_rad_s=wr, wheel_axis_world=np.round(axis_w, 3).tolist())


def t_limits():
    s = Sim(fixed_base=True, base_height=0.6)
    worst = 0.0
    for j in P.LEG_JOINTS:
        jd = next(x for x in P.JOINTS if x.name == j)
        for bound, push in ((jd.upper, 1.0), (jd.lower, -1.0)):
            s.set_pose(P.STAND_POSE)
            for _ in range(int(1.0 / s.dt)):
                s.leg_pd(P.STAND_POSE)
                s.d.ctrl[s.act[j]] = push * P.LEG_ACT.peak_torque
                s.step()
            over = (s.q(j) - bound) * push
            worst = max(worst, over)
    record("T13 joint limits hold against peak actuator torque", worst < 0.03, worst_overshoot_rad=worst)


def t_imu():
    s = Sim()
    ctrl = WIPBalancer(P.STAND_POSE)
    B, _ = K.balanced_base_pose(mp, P.STAND_POSE)
    s.set_pose(P.STAND_POSE, base_z=B[2, 3] * 1e-3 + 0.002, base_pitch=ctrl.par["base_pitch_eq"])
    for _ in range(int(3.0 / s.dt)):
        balance_step(s, ctrl, P.STAND_POSE)
    acc = s.d.sensor("imu_acc").data.copy()
    gyro = s.d.sensor("imu_gyro").data.copy()
    quat = s.d.sensor("imu_quat").data.copy()
    ok = abs(np.linalg.norm(acc) - 9.81) < 0.3 and np.linalg.norm(gyro) < 0.2 and abs(np.linalg.norm(quat) - 1) < 1e-6
    record("T14 IMU outputs (accelerometer ~ +g, gyro ~ 0 at balance, unit quaternion)", ok,
           acc=np.round(acc, 3).tolist(), gyro=np.round(gyro, 4).tolist(), quat_wxyz=np.round(quat, 4).tolist())


def save_plots(plots):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    os.makedirs(PLOTS, exist_ok=True)
    fig, ax = plt.subplots(2, 2, figsize=(12, 7))
    L = plots["balance_hold"]
    ax[0, 0].plot(L[:, 0], np.degrees(L[:, 1]))
    ax[0, 0].set_title("T05 balance hold: base pitch [deg]")
    L = plots["push"]
    ax[0, 1].plot(L[:, 0], np.degrees(L[:, 1]), label="pitch [deg]")
    ax[0, 1].plot(L[:, 0], L[:, 2] * 100, label="x [cm]")
    ax[0, 1].axvspan(2.0, 2.1, color="r", alpha=0.3)
    ax[0, 1].legend()
    ax[0, 1].set_title("T06 push recovery (8 N x 0.1 s)")
    L = plots["drive"]
    ax[1, 0].plot(L[:, 0], L[:, 2], label="v [m/s]")
    ax[1, 0].plot(L[:, 0], L[:, 3], label="yaw rate [rad/s]")
    ax[1, 0].legend()
    ax[1, 0].set_title("T07/T08 drive 0.5 m/s, then turn 1 rad/s")
    L = plots["crouch"]
    ax[1, 1].plot(L[:, 0], L[:, 2] * 1000, label="base height [mm]")
    ax[1, 1].plot(L[:, 0], np.degrees(L[:, 1]) * 10, label="pitch [deg x10]")
    ax[1, 1].legend()
    ax[1, 1].set_title("T09 stand -> crouch -> stand")
    for a in ax.flat:
        a.grid(alpha=0.3)
        a.set_xlabel("t [s]")
    fig.tight_layout()
    fig.savefig(os.path.join(PLOTS, "mujoco_dynamic_tests.png"), dpi=110)


def main():
    t0 = time.time()
    print(f"[mujoco] MuJoCo {mujoco.__version__}, model {MJCF}")
    plots = {}
    t_structure()
    t_fk()
    t_gravity()
    t_contact_and_balance(plots)
    t_push(plots)
    t_drive_and_turn(plots)
    t_crouch(plots)
    t_roll(plots)
    t_joint_tracking()
    t_wheels_and_axes()
    t_limits()
    t_imu()
    save_plots(plots)
    n_pass = sum(r["passed"] for r in RESULTS)
    out = dict(engine=f"MuJoCo {mujoco.__version__}", passed=n_pass, total=len(RESULTS), results=RESULTS,
               runtime_s=time.time() - t0)
    with open(os.path.join(ROOT, "validation", "mujoco_report.json"), "w") as fh:
        json.dump(out, fh, indent=1, default=lambda o: o.item() if hasattr(o, "item") else str(o))
    md = ["# MuJoCo physics validation report", "",
          f"Engine: MuJoCo {mujoco.__version__}. Model: `validation/mjcf/wheeled_biped.xml`, generated from "
          "the same data as the URDF and USD.", "",
          f"**{n_pass} / {len(RESULTS)} tests passed.**", "",
          "Tests T05–T10 use a classical WIP-LQR *test* controller (`scripts/balance_controller.py`). They "
          "show the model supports balance-related motion. They do **not** validate an RL policy or PhysX "
          "behaviour.", "",
          "| Test | Result | Metrics |", "|---|---|---|"]
    for r in RESULTS:
        mets = ", ".join(f"{k}={v:.4g}" if isinstance(v, float) else f"{k}={v}" for k, v in r.items()
                         if k not in ("test", "passed"))
        md.append(f"| {r['test']} | {'PASS' if r['passed'] else 'FAIL'} | {mets} |")
    md += ["", "![dynamic tests](plots/mujoco_dynamic_tests.png)"]
    open(os.path.join(ROOT, "validation", "mujoco_report.md"), "w").write("\n".join(md) + "\n")
    print(f"[mujoco] {n_pass}/{len(RESULTS)} passed in {time.time() - t0:.1f}s")
    return 0 if n_pass == len(RESULTS) else 1


if __name__ == "__main__":
    sys.exit(main())

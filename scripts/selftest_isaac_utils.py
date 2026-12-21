#!/usr/bin/env python3
"""
Executable check of the Isaac-independent logic used by isaac_lab/validation.py and
scripts/test_articulation.py: quaternion (x,y,z,w) maths, FK-at-root-pose, balanced spawn pose,
and the BalanceLoop wrapper. MuJoCo stands in for PhysX, and the data are fed in Isaac Lab's
conventions (xyzw quaternions, body-frame angular velocity).

This proves the harness logic is correct before it reaches Isaac. It does not prove anything
about PhysX itself.

    python scripts/selftest_isaac_utils.py
"""
from __future__ import annotations

import math
import os
import sys

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.dirname(__file__))
from isaac_lab import test_utils as U  # noqa: E402
import mujoco  # noqa: E402
import mujoco_harness as H  # noqa: E402

P = U.P
ok_all = True


def check(name, ok, **m):
    global ok_all
    ok_all &= bool(ok)
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}  " + ", ".join(f"{k}={v}" for k, v in m.items()))


def wxyz_to_xyzw(q):
    return (q[1], q[2], q[3], q[0])


# 1. quaternion -> rotation matrix vs MuJoCo
rng = np.random.default_rng(3)
worst = 0.0
for _ in range(500):
    q = rng.normal(size=4)
    q /= np.linalg.norm(q)
    M = np.zeros(9)
    mujoco.mju_quat2Mat(M, q)
    worst = max(worst, np.abs(U.quat_xyzw_to_R(wxyz_to_xyzw(q)) - M.reshape(3, 3)).max())
check("quat_xyzw_to_R == mju_quat2Mat (500 random)", worst < 1e-12, max_err=f"{worst:.1e}")
th = 0.3
check("pitch_quat_xyzw/pitch_from_R round trip", abs(U.pitch_from_R(U.quat_xyzw_to_R(U.pitch_quat_xyzw(th))) - th) < 1e-12)

# 2. FK at an arbitrary root pose vs MuJoCo body poses (validation check 8 logic)
s = H.Sim()
worst_p = worst_R = 0.0
for _ in range(100):
    q = {j.name: rng.uniform(j.lower, j.upper) if j.jtype == "revolute" else rng.uniform(-3, 3) for j in P.JOINTS}
    pos = rng.uniform(-1, 1, 3)
    quat = rng.normal(size=4)
    quat /= np.linalg.norm(quat)
    mujoco.mj_resetData(s.m, s.d)
    s.d.qpos[0:3] = pos
    s.d.qpos[3:7] = quat
    for j, v in q.items():
        s.d.qpos[s.qadr[j]] = v
    mujoco.mj_kinematics(s.m, s.d)
    T = U.expected_body_poses(q, pos, wxyz_to_xyzw(quat))
    for l in U.K.LINKS:
        b = mujoco.mj_name2id(s.m, mujoco.mjtObj.mjOBJ_BODY, l)
        worst_p = max(worst_p, np.linalg.norm(s.d.xpos[b] * 1e3 - T[l][:3, 3]))
        worst_R = max(worst_R, np.abs(s.d.xmat[b].reshape(3, 3) - T[l][:3, :3]).max())
check("expected_body_poses == MuJoCo FK at random root poses (100)", worst_p < 1e-6 and worst_R < 1e-9,
      pos_err_mm=f"{worst_p:.1e}", rot_err=f"{worst_R:.1e}")

# 3. BalanceLoop fed Isaac-convention data drives the MuJoCo robot
pos, quat_xyzw, pitch = U.balanced_spawn(P.STAND_POSE)
s = H.Sim()
s.set_pose(P.STAND_POSE, base_z=pos[2] + 0.002, base_pitch=pitch)
loop = U.BalanceLoop(P.STAND_POSE, s.dt)
vs, ws, peak = [], [], 0.0
for k in range(int(8.0 / s.dt)):
    t = k * s.dt
    v_cmd = 0.5 if 1.0 <= t < 5.0 else 0.0
    w_cmd = 1.0 if 5.0 <= t < 8.0 else 0.0
    q_xyzw = wxyz_to_xyzw(s.d.qpos[3:7])
    w_b = s.d.qvel[3:6]
    wheel_v = (s.qd("left_wheel_joint"), s.qd("right_wheel_joint"))
    (tl, tr), st = loop(q_xyzw, w_b, wheel_v, v_cmd, w_cmd)
    s.leg_pd(P.STAND_POSE)
    s.d.ctrl[s.act["left_wheel_joint"]] = tl
    s.d.ctrl[s.act["right_wheel_joint"]] = tr
    s.step()
    peak = max(peak, abs(st["pitch"] - pitch))
    if 3.0 <= t < 5.0:
        vs.append(s.d.qvel[0])                 # TRUE base velocity (world x), not odometry
    if t >= 6.5:
        ws.append(s.yaw_rate())
check("BalanceLoop (xyzw path): stays upright, drives 0.5 m/s (true velocity), turns 1 rad/s",
      peak < math.radians(15) and abs(np.mean(vs) - 0.5) < 0.075 and abs(np.mean(ws) - 1.0) < 0.15,
      peak_dev_deg=round(math.degrees(peak), 2), v_true=round(float(np.mean(vs)), 3),
      yaw_rate=round(float(np.mean(ws)), 3))

# 4. balanced_spawn puts the wheel contact at z = 0
s = H.Sim()
s.set_pose(P.STAND_POSE, base_z=pos[2], base_pitch=pitch)
wz = [s.d.xpos[mujoco.mj_name2id(s.m, mujoco.mjtObj.mjOBJ_BODY, f"{x}_wheel_link")][2] for x in ("left", "right")]
check("balanced_spawn: wheel centres at z = wheel radius", all(abs(z - U.WHEEL_R) < 1e-6 for z in wz),
      wheel_z=[round(z, 6) for z in wz])

print("[selftest] ALL PASS" if ok_all else "[selftest] FAILURES")
sys.exit(0 if ok_all else 1)

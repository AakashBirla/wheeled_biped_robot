"""
Classical (NON-RL) balance controller used ONLY as test equipment by the validation harnesses
(MuJoCo here, Isaac Lab in scripts/test_articulation.py).  It is a wheeled-inverted-pendulum (WIP)
LQR on the reduced planar model, with legs held by joint PD at a fixed pose, plus a yaw-rate
P-loop for differential steering.

It exists to show the asset can produce balance-related motion. It is NOT a deliverable
controller and is NOT a substitute for your RL policy.

Planar WIP model (x = wheel-centre position, θ = lean of axle->COM line from vertical, +forward;
τ = total wheel torque, +Y):
    a·ẍ + b·cosθ·θ̈ − b·sinθ·θ̇² = τ / r
    b·cosθ·ẍ + c·θ̈ − b·g·sinθ   = −τ
    a = m_w + M_b + I_w/r²,  b = M_b·l,  c = I_b + M_b·l²
"""
from __future__ import annotations

import math
import os
import sys

import numpy as np
from scipy.linalg import solve_continuous_are

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "cad", "parameters"))
import robot_params as P  # noqa: E402
import wb8_kinematics as K  # noqa: E402

G = 9.81


def wip_parameters(q_pose: dict, mp=None) -> dict:
    """Reduced WIP parameters for a symmetric leg pose (SI)."""
    mp = mp or K.load_mass_properties()
    B, pitch_eq = K.balanced_base_pose(mp, q_pose)
    T = K.forward_kinematics(q_pose, B)
    wheels = ("left_wheel_link", "right_wheel_link")
    body = [l for l in K.LINKS if l not in wheels]
    cw = {l: v * 1e-3 for l, v in K.link_com_world(mp, T).items()}
    axle = T["left_wheel_link"][:3, 3] * 1e-3
    axle_c = np.array([axle[0], 0.0, axle[2]])
    M_b = sum(mp["links"][l]["mass"] for l in body)
    c_b = sum(mp["links"][l]["mass"] * cw[l] for l in body) / M_b
    d = c_b - axle_c
    l = math.hypot(d[0], d[2])
    I_b = 0.0
    for lk in body:
        R = T[lk][:3, :3]
        Iw = R @ np.array(mp["links"][lk]["inertia"]) @ R.T
        r = cw[lk] - c_b
        I_b += Iw[1, 1] + mp["links"][lk]["mass"] * (r[0] ** 2 + r[2] ** 2)
    m_w = sum(mp["links"][w]["mass"] for w in wheels)
    I_w = sum(mp["links"][w]["inertia"][1][1] for w in wheels)
    # base pitch at equilibrium and offset of base pitch vs. lean angle
    return dict(M_b=M_b, l=l, I_b=I_b, m_w=m_w, I_w=I_w, r=P.WHEEL_RADIUS * 1e-3,
                base_pitch_eq=pitch_eq, com_height=c_b[2])   # balanced_base_pose puts ground at z = 0


def lqr_gain(par: dict, Q=(40.0, 150.0, 20.0, 3.0), Rw=4.0) -> np.ndarray:
    a = par["m_w"] + par["M_b"] + par["I_w"] / par["r"] ** 2
    b = par["M_b"] * par["l"]
    c = par["I_b"] + par["M_b"] * par["l"] ** 2
    Minv = np.linalg.inv(np.array([[a, b], [b, c]]))
    # state s = [x, θ, ẋ, θ̇]
    A = np.zeros((4, 4))
    A[0, 2] = A[1, 3] = 1.0
    A[2:, 1] = Minv @ np.array([0.0, b * G])
    Bm = np.zeros((4, 1))
    Bm[2:, 0] = Minv @ np.array([1.0 / par["r"], -1.0])
    S = solve_continuous_are(A, Bm, np.diag(Q), np.array([[Rw]]))
    Kg = np.linalg.solve(np.array([[Rw]]), Bm.T @ S)
    return Kg.ravel(), A, Bm


WHEEL_JOINT = next(j for j in P.JOINTS if j.name == "left_wheel_joint")


class WIPBalancer:
    """u = -K (s - s_ref);  τ_L = u/2 - τ_yaw + τ_f(φ̇_L),  τ_R = u/2 + τ_yaw + τ_f(φ̇_R).

    τ_f is model-based compensation of the wheel-joint viscous + Coulomb friction (the identified
    values in robot_params.JOINTS - on hardware, identify them with a spin-down test). τ_yaw is a
    yaw-rate PI loop with differential feed-forward."""

    def __init__(self, q_pose: dict, yaw_kp=0.15, yaw_ki=1.0, tau_max=None, mp=None, Q=(40.0, 150.0, 20.0, 3.0),
                 Rw=4.0, friction_comp=True):
        self.par = wip_parameters(q_pose, mp)
        self.K, self.A, self.B = lqr_gain(self.par, Q, Rw)
        self.yaw_kp, self.yaw_ki = yaw_kp, yaw_ki
        self.tau_max = tau_max or P.WHEEL_ACT.peak_torque
        self.x_ref = 0.0
        self.yaw_int = 0.0
        self.fc = friction_comp
        self.D, self.F = WHEEL_JOINT.damping, WHEEL_JOINT.friction

    def friction(self, w):
        return self.D * w + self.F * math.tanh(w / 0.2) if self.fc else 0.0

    def __call__(self, base_pitch, base_pitch_rate, x, xdot, yaw_rate, v_cmd=0.0, yaw_rate_cmd=0.0, dt=0.0,
                 wheel_rates=(0.0, 0.0)):
        self.x_ref += v_cmd * dt
        th = base_pitch - self.par["base_pitch_eq"]
        s = np.array([x - self.x_ref, th, xdot - v_cmd, base_pitch_rate])
        u = float(-self.K @ s)
        e = yaw_rate_cmd - yaw_rate
        self.yaw_int = float(np.clip(self.yaw_int + e * dt, -1.0, 1.0))
        t_yaw = self.yaw_kp * e + self.yaw_ki * self.yaw_int * self.yaw_kp
        tl = np.clip(0.5 * u - t_yaw + self.friction(wheel_rates[0]), -self.tau_max, self.tau_max)
        tr = np.clip(0.5 * u + t_yaw + self.friction(wheel_rates[1]), -self.tau_max, self.tau_max)
        return float(tl), float(tr)


if __name__ == "__main__":
    b = WIPBalancer(P.STAND_POSE)
    print("WIP params:", {k: round(v, 5) for k, v in b.par.items()})
    print("LQR K:", np.round(b.K, 4))
    print("closed-loop eig:", np.round(np.linalg.eigvals(b.A - b.B @ b.K[None, :]), 3))

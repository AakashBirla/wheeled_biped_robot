"""
Helpers shared by isaac_lab/validation.py and scripts/test_articulation.py.

Nothing here imports Isaac Sim, so the maths can be unit-tested on any machine
(see scripts/selftest_isaac_utils.py).  Conventions follow Isaac Lab 3.0:
quaternions are (x, y, z, w); every data buffer is a ProxyArray whose ``.torch`` view is used.
"""
from __future__ import annotations

import math
import os
import sys

import numpy as np

_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
for _p in (os.path.join(_ROOT, "cad", "parameters"), os.path.join(_ROOT, "scripts")):
    if _p not in sys.path:
        sys.path.insert(0, _p)
import robot_params as P  # noqa: E402
import wb8_kinematics as K  # noqa: E402
from balance_controller import WIPBalancer  # noqa: E402

WHEEL_R = P.WHEEL_RADIUS * 1e-3
MASS_PROPS = K.load_mass_properties()
TOTAL_MASS = sum(MASS_PROPS["links"][l]["mass"] for l in K.LINKS)


def t(x):
    """ProxyArray / tensor -> numpy (first env if batched)."""
    x = getattr(x, "torch", x)
    return x.detach().cpu().numpy()


def quat_xyzw_to_R(q) -> np.ndarray:
    x, y, z, w = (float(v) for v in q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def pitch_quat_xyzw(theta: float) -> tuple:
    """Rotation about +Y by theta (positive = nose down / leaning forward)."""
    return (0.0, math.sin(theta / 2), 0.0, math.cos(theta / 2))


def pitch_from_R(R: np.ndarray) -> float:
    return math.asin(max(-1.0, min(1.0, -R[2, 0])))


def roll_from_R(R: np.ndarray) -> float:
    return math.atan2(R[2, 1], R[2, 2])


def pose_matrix_mm(pos_m, quat_xyzw) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = quat_xyzw_to_R(quat_xyzw)
    T[:3, 3] = np.asarray(pos_m, dtype=float) * 1e3
    return T


def expected_body_poses(q: dict, base_pos_m, base_quat_xyzw) -> dict:
    """FK of the CAD kinematics (mm) placed at the given root pose -> {link: 4x4 (mm)}."""
    return K.forward_kinematics(q, pose_matrix_mm(base_pos_m, base_quat_xyzw))


def balanced_spawn(q_pose: dict):
    """Root position (m) and orientation (xyzw) that put the COM over the axle with wheels on z=0."""
    B, pitch = K.balanced_base_pose(MASS_PROPS, q_pose)
    return B[:3, 3] * 1e-3, pitch_quat_xyzw(pitch), pitch


class BalanceLoop:
    """Wraps WIPBalancer for a single Isaac Lab env (env 0).

    Reads   root_quat_w, root_ang_vel_b, wheel joint velocities
    Writes  wheel efforts (wheel drives must have stiffness = damping = 0)
            leg position targets (implicit PD)."""

    def __init__(self, q_pose: dict, dt: float):
        self.ctrl = WIPBalancer(q_pose)
        self.dt = dt
        self.x = 0.0

    def state(self, quat_xyzw, ang_vel_b, wheel_vel):
        R = quat_xyzw_to_R(quat_xyzw)
        th = pitch_from_R(R)
        thd = float(ang_vel_b[1])
        yaw_rate = float((R @ np.asarray(ang_vel_b, dtype=float))[2])
        wl, wr = float(wheel_vel[0]), float(wheel_vel[1])
        xd = WHEEL_R * (0.5 * (wl + wr) + thd)
        return th, thd, yaw_rate, xd, wl, wr

    def __call__(self, quat_xyzw, ang_vel_b, wheel_vel, v_cmd=0.0, yaw_cmd=0.0):
        th, thd, yaw_rate, xd, wl, wr = self.state(quat_xyzw, ang_vel_b, wheel_vel)
        self.x += xd * self.dt
        tl, tr = self.ctrl(th, thd, self.x, xd, yaw_rate, v_cmd, yaw_cmd, self.dt, wheel_rates=(wl, wr))
        return (tl, tr), dict(pitch=th, pitch_rate=thd, yaw_rate=yaw_rate, xdot=xd)


class Report:
    def __init__(self, title):
        self.title = title
        self.rows = []

    def add(self, name, passed, **metrics):
        clean = {}
        for k, v in metrics.items():
            if isinstance(v, (np.floating, np.integer)):
                v = v.item()
            elif isinstance(v, np.ndarray):
                v = np.round(v, 5).tolist()
            clean[k] = v
        self.rows.append(dict(check=name, passed=bool(passed), **clean))
        print(f"  [{'PASS' if passed else 'FAIL'}] {name}  " + ", ".join(
            f"{k}={v:.4g}" if isinstance(v, float) else f"{k}={v}" for k, v in clean.items()), flush=True)

    def fail(self, name, err):
        self.add(name, False, error=f"{type(err).__name__}: {err}")

    @property
    def n_pass(self):
        return sum(r["passed"] for r in self.rows)

    def write(self, stem, extra=None):
        import json
        out_dir = os.path.join(_ROOT, "validation")
        os.makedirs(out_dir, exist_ok=True)
        data = dict(title=self.title, passed=self.n_pass, total=len(self.rows), results=self.rows, **(extra or {}))
        with open(os.path.join(out_dir, stem + ".json"), "w") as fh:
            json.dump(data, fh, indent=1, default=str)
        md = [f"# {self.title}", "", f"**{self.n_pass} / {len(self.rows)} passed.**", "",
              "| # | Check | Result | Metrics |", "|---|---|---|---|"]
        for i, r in enumerate(self.rows, 1):
            m = {k: v for k, v in r.items() if k not in ("check", "passed")}
            md.append(f"| {i} | {r['check']} | {'PASS' if r['passed'] else 'FAIL'} | "
                      f"{str(m).replace('|', '/')[:400]} |")
        with open(os.path.join(out_dir, stem + ".md"), "w") as fh:
            fh.write("\n".join(md) + "\n")
        print(f"[{stem}] {self.n_pass}/{len(self.rows)} passed -> validation/{stem}.json|.md")

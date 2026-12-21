"""
Shared kinematics / mass-property helpers for WB-8 (pure numpy, no CAD dependency).

Units: millimetres for transforms (CAD convention) unless a function name says _si.
"""
from __future__ import annotations

import json
import math
import os

import numpy as np

import robot_params as P

_HERE = os.path.dirname(os.path.abspath(__file__))
LINKS = ["base_link"] + [f"{s}_{l}_link" for s in ("left", "right") for l in ("hip", "thigh", "shin", "wheel")]


def rot(axis, q) -> np.ndarray:
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K


def roty(q):
    return rot((0, 1, 0), q)


def forward_kinematics(q: dict, base_T: np.ndarray | None = None) -> dict:
    """4x4 transform (mm) of every link frame in the world (= base frame if base_T is None)."""
    T = {"base_link": np.eye(4) if base_T is None else base_T}
    for j in P.JOINTS:
        A = np.eye(4)
        A[:3, 3] = j.origin_mm
        R = np.eye(4)
        R[:3, :3] = rot(j.axis, q.get(j.name, 0.0))
        T[j.child] = T[j.parent] @ A @ R
    return T


def joint_frames(q: dict, base_T=None) -> dict:
    """World position (mm) and axis (unit) of every joint."""
    T = forward_kinematics(q, base_T)
    out = {}
    for j in P.JOINTS:
        Tc = T[j.child]
        out[j.name] = (Tc[:3, 3].copy(), Tc[:3, :3] @ np.asarray(j.axis, float))
    return out


def load_mass_properties(path=None) -> dict:
    path = path or os.path.join(_HERE, "mass_properties.json")
    with open(path) as fh:
        return json.load(fh)


def link_com_world(mp: dict, T: dict) -> dict:
    """World COM (mm) of each link."""
    return {l: T[l][:3, :3] @ (np.array(mp["links"][l]["com"]) * 1e3) + T[l][:3, 3] for l in LINKS}


def total_com(mp: dict, T: dict) -> tuple[float, np.ndarray]:
    cw = link_com_world(mp, T)
    M = sum(mp["links"][l]["mass"] for l in LINKS)
    c = sum(mp["links"][l]["mass"] * cw[l] for l in LINKS) / M
    return M, c


def balanced_base_pose(mp: dict, q: dict, iters: int = 30) -> tuple[np.ndarray, float]:
    """Base transform (mm) for the robot standing on flat ground with both wheels touching and the
    whole-body COM exactly above the wheel contact line (static balance), found by iterating the
    base pitch.  Returns (base_T, pitch_rad).  Assumes symmetric leg poses."""
    pitch = 0.0
    for _ in range(iters):
        B = np.eye(4)
        B[:3, :3] = roty(pitch)
        T = forward_kinematics(q, B)
        wl = T["left_wheel_link"][:3, 3]
        _, c = total_com(mp, T)
        dx = c[0] - wl[0]
        h = c[2] - wl[2]
        pitch -= math.atan2(dx, h)       # rotate the body about the axle to remove dx
        if abs(dx) < 1e-6:
            break
    B = np.eye(4)
    B[:3, :3] = roty(pitch)
    T = forward_kinematics(q, B)
    ground = T["left_wheel_link"][:3, 3][2] - P.WHEEL_RADIUS
    B[2, 3] = -ground
    return B, pitch


def leg_pose_for_height(hip_h_mm: float) -> tuple[float, float]:
    """Symmetric knee-forward pose (wheel directly below hip axis) giving the requested hip height."""
    d = hip_h_mm - P.WHEEL_RADIUS
    c = d / (P.THIGH_LENGTH + P.SHIN_LENGTH)
    c = max(-1.0, min(1.0, c))
    a = math.acos(c)            # valid for THIGH_LENGTH == SHIN_LENGTH
    return -a, 2 * a

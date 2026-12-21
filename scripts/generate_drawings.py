#!/usr/bin/env python3
"""
Mechanical drawings of WB-8 (rendered from the exported CAD meshes, dimensions from the
parametric source - so drawings, CAD, URDF and USD can never disagree).

Outputs (cad/drawings/):
  WB8_GA_drawing.pdf / .png         general arrangement: front, side, top, isometric + key dimensions (mm)
  WB8_crouch_and_fold.png           side views of stand / crouch / fold configurations
  WB8_exploded_view.pdf / .png      exploded assembly with balloon labels
  WB8_leg_detail.pdf / .png         leg kinematic dimensions + lateral stack-up
  WB8_part_drawings.pdf             one sheet per fabricated part (3 views, overall dims, holes)

Renderer: flat-shaded orthographic painter's algorithm in matplotlib (no GPU required).
"""
from __future__ import annotations

import json
import math
import os
import re
import sys

import numpy as np
import trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402
from matplotlib.collections import PolyCollection  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "cad", "parameters"))
import robot_params as P  # noqa: E402
import wb8_kinematics as K  # noqa: E402

OUT = os.path.join(ROOT, "cad", "drawings")
MAN = json.load(open(os.path.join(ROOT, "meshes", "visual", "manifest.json")))
MESH = {m["name"]: trimesh.load(os.path.join(ROOT, m["mesh"]), force="mesh") for m in MAN}
LIGHT = np.array([0.4, -0.5, 0.75])
LIGHT /= np.linalg.norm(LIGHT)

# view definitions: (right, up) screen axes in world coordinates; viewer looks along -(right x up)
VIEWS = {
    "front": (np.array([0, 1, 0.]), np.array([0, 0, 1.])),      # viewer at +X
    "side": (np.array([1, 0, 0.]), np.array([0, 0, 1.])),       # viewer at -Y (robot faces right)
    "top": (np.array([1, 0, 0.]), np.array([0, 1, 0.])),        # viewer at +Z
}


def iso_axes(az=-55, el=25):
    a, e = math.radians(az), math.radians(el)
    d = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])   # toward viewer
    right = np.cross([0, 0, 1], d)
    right /= np.linalg.norm(right)
    up = np.cross(d, right)
    return right, up


def posed_world(q, base_T=None, offsets=None):
    """List of (name, vertices_mm[N,3], faces, color) in world coords."""
    T = K.forward_kinematics(q, base_T)
    out = []
    for m in MAN:
        tm = MESH[m["name"]]
        Tl = T[m["link"]]
        v = (Tl[:3, :3] @ (tm.vertices * 1e3).T).T + Tl[:3, 3]
        if offsets is not None:
            v = v + offsets(m)
        out.append((m["name"], v, tm.faces, np.array(m["color"])))
    return out


def render(ax, items, right, up, alpha=1.0, edge=False):
    d = np.cross(right, up)            # toward viewer
    polys, cols, depth = [], [], []
    for name, v, f, c in items:
        tri = v[f]                     # [n,3,3]
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        nn = np.linalg.norm(n, axis=1) + 1e-12
        n = n / nn[:, None]
        facing = n @ d > -0.05
        tri, n = tri[facing], n[facing]
        s = np.stack([tri @ right, tri @ up], axis=-1)
        shade = 0.35 + 0.65 * np.clip(np.abs(n @ LIGHT), 0, 1)
        polys.append(s)
        cols.append(np.clip(c[None, :] * shade[:, None], 0, 1))
        depth.append((tri @ d).mean(axis=1))
    polys = np.concatenate(polys)
    cols = np.concatenate(cols)
    depth = np.concatenate(depth)
    o = np.argsort(depth)
    pc = PolyCollection(polys[o], facecolors=cols[o], edgecolors=cols[o] if not edge else "k",
                        linewidths=0.15 if not edge else 0.05, alpha=alpha)
    ax.add_collection(pc)
    allp = polys.reshape(-1, 2)
    return allp.min(axis=0), allp.max(axis=0)


def dim_h(ax, x0, x1, y, text, off=0.0, fs=8, col="#C00000"):
    ax.annotate("", xy=(x0, y), xytext=(x1, y), arrowprops=dict(arrowstyle="<->", color=col, lw=0.8))
    ax.text((x0 + x1) / 2, y + off, text, ha="center", va="bottom", fontsize=fs, color=col,
            bbox=dict(fc="white", ec="none", pad=0.3))


def dim_v(ax, x, y0, y1, text, fs=8, col="#C00000", side="right"):
    ax.annotate("", xy=(x, y0), xytext=(x, y1), arrowprops=dict(arrowstyle="<->", color=col, lw=0.8))
    ax.text(x + (3 if side == "right" else -3), (y0 + y1) / 2, text, ha="left" if side == "right" else "right",
            va="center", fontsize=fs, color=col, rotation=90, bbox=dict(fc="white", ec="none", pad=0.3))


def ext(ax, p0, p1, col="#C00000"):
    ax.plot([p0[0], p1[0]], [p0[1], p1[1]], color=col, lw=0.4, ls="-")


def title_block(fig, title, sheet, scale="1:2 (A3)"):
    fig.text(0.985, 0.02, f"{title}\nWB-8 8-DOF wheeled biped | sheet {sheet} | scale {scale} | units: mm\n"
             "Generated from cad/parameters/robot_params.py - do not scale; dims are parametric",
             ha="right", va="bottom", fontsize=7.5, family="monospace",
             bbox=dict(fc="#F4F4F4", ec="k", lw=0.6, pad=4))


def stand_items():
    mp = K.load_mass_properties()
    B, pitch = K.balanced_base_pose(mp, P.STAND_POSE)
    return posed_world(P.STAND_POSE, B), B, pitch, mp


def ga_drawing():
    items, B, pitch, mp = stand_items()
    allv = np.concatenate([v for _, v, _, _ in items])
    lo, hi = allv.min(axis=0), allv.max(axis=0)
    fig = plt.figure(figsize=(16.54, 11.69))
    fig.suptitle("WB-8 General Arrangement - nominal STANDING configuration (balanced: COM over wheel axle)",
                 fontsize=13, weight="bold", x=0.02, ha="left")
    sub = {"front": [0.03, 0.40, 0.30, 0.52], "side": [0.36, 0.40, 0.30, 0.52],
           "top": [0.03, 0.04, 0.30, 0.33], "iso": [0.68, 0.40, 0.30, 0.52]}
    wheel_l = B @ K.forward_kinematics(P.STAND_POSE)["left_wheel_link"]
    # front
    ax = fig.add_axes(sub["front"])
    r, u = VIEWS["front"]
    render(ax, items, r, u)
    ax.set_title("FRONT VIEW (from +X)", fontsize=10)
    H = hi[2] - lo[2]
    dim_v(ax, hi[1] + 25, lo[2], hi[2], f"STANDING HEIGHT {H:.1f} (balanced) / {P.summary()['standing_height_mm']:.1f} "
          f"(level base)", side="right")
    hip_z = B[2, 3]
    dim_v(ax, lo[1] - 20, 0, hip_z, f"hip axis {hip_z:.1f}", side="left")
    wy = P.WHEEL_CENTER_Y
    dim_h(ax, -wy, wy, -18, f"TRACK {2 * wy:.0f}")
    dim_h(ax, lo[1], hi[1], hi[2] + 12, f"OVERALL WIDTH {hi[1] - lo[1]:.1f}")
    dim_h(ax, P.WHEEL_Y0, P.WHEEL_Y0 + P.WHEEL_WIDTH, P.WHEEL_DIAMETER + 8, f"{P.WHEEL_WIDTH:.0f}", fs=7)
    ax.axhline(0, color="k", lw=0.8)
    ax.set_aspect("equal")
    ax.set_xlim(lo[1] - 60, hi[1] + 60)
    ax.set_ylim(-40, hi[2] + 40)
    ax.axis("off")
    # side
    ax = fig.add_axes(sub["side"])
    r, u = VIEWS["side"]
    render(ax, items, r, u)
    ax.set_title("RIGHT SIDE VIEW (from -Y, robot faces right)", fontsize=10)
    ax.axhline(0, color="k", lw=0.8)
    dim_h(ax, lo[0], hi[0], hi[2] + 12, f"OVERALL DEPTH {hi[0] - lo[0]:.1f}")
    wc = wheel_l[:3, 3]
    circ = plt.Circle((wc[0], wc[2]), P.WHEEL_RADIUS, fill=False, ec="#C00000", lw=0.6, ls="--")
    ax.add_patch(circ)
    ax.text(wc[0] + 40, wc[2] - 25, f"Ø{P.WHEEL_DIAMETER:.0f} wheel", fontsize=8, color="#C00000")
    clr = hip_z + P.BATTERY_BOX_Z0 * math.cos(pitch)
    _, c = K.total_com(mp, K.forward_kinematics(P.STAND_POSE, B))
    ax.plot(c[0], c[2], marker="o", ms=7, mfc="w", mec="k")
    ax.plot(c[0], c[2], marker="+", ms=7, color="k")
    ax.text(c[0] + 8, c[2] + 8, f"COM h={c[2]:.0f}", fontsize=8)
    ax.plot([wc[0], wc[0]], [0, hi[2]], color="#888", lw=0.5, ls="-.")
    dim_v(ax, lo[0] - 20, 0, hi[2], f"{hi[2]:.1f}", side="left")
    ax.text(lo[0], -28, f"body pitch at balance {math.degrees(pitch):+.2f} deg; ground clearance "
            f"(battery box) ~{clr:.0f} mm", fontsize=7.5)
    ax.set_aspect("equal")
    ax.set_xlim(lo[0] - 60, hi[0] + 60)
    ax.set_ylim(-40, hi[2] + 40)
    ax.axis("off")
    # top
    ax = fig.add_axes(sub["top"])
    r, u = VIEWS["top"]
    render(ax, items, r, u)
    ax.set_title("TOP VIEW (from +Z, front = right)", fontsize=10)
    dim_v(ax, hi[0] + 15, -wy, wy, f"track {2 * wy:.0f}")
    ax.set_aspect("equal")
    ax.set_xlim(lo[0] - 30, hi[0] + 60)
    ax.set_ylim(lo[1] - 20, hi[1] + 20)
    ax.axis("off")
    # iso
    ax = fig.add_axes(sub["iso"])
    r, u = iso_axes()
    render(ax, items, r, u)
    ax.set_title("ISOMETRIC", fontsize=10)
    ax.set_aspect("equal")
    ax.autoscale_view()
    ax.axis("off")
    # key table
    s = P.summary()
    tab = [["Standing height (ground -> hoop top)", f"{s['standing_height_mm']:.1f}"],
           ["Standing height at balance pitch", f"{H:.1f}"],
           ["Crouched height", f"{s['crouched_height_mm']:.1f}"],
           ["Max height (legs straight)", f"{P.total_height(0, 0):.1f}"],
           ["Overall width / depth (stand)", f"{hi[1] - lo[1]:.1f} / {hi[0] - lo[0]:.1f}"],
           ["Track width (wheel centres)", f"{P.TRACK_WIDTH:.1f}"],
           ["Wheel Ø x width", f"{P.WHEEL_DIAMETER:.0f} x {P.WHEEL_WIDTH:.0f}"],
           ["Thigh / shin length (axis-axis)", f"{P.THIGH_LENGTH:.0f} / {P.SHIN_LENGTH:.0f}"],
           ["Hip-roll axis offset (y)", f"±{P.HIP_ROLL_AXIS_Y:.0f}"],
           ["Hip-pitch axis to roll flange (x)", f"{-P.ROLL_FLANGE_X:.0f}"],
           ["Torso hoop OD / ID / width", f"{2 * P.RING_OUTER_R:.0f} / {2 * P.RING_INNER_R:.0f} / {2 * P.RING_HALF_WIDTH:.0f}"],
           ["Battery box (x * y * z)", f"{P.BATTERY_BOX_X1 - P.BATTERY_BOX_X0:.0f} x {2 * P.BATTERY_BOX_HALF_Y:.0f} x "
                                       f"{P.BATTERY_BOX_Z1 - P.BATTERY_BOX_Z0:.0f}"],
           ["Ground clearance stand / crouch", f"{s['ground_clearance_stand_mm']:.0f} / {s['ground_clearance_crouch_mm']:.0f}"],
           ["Total mass", f"{sum(mp['links'][l]['mass'] for l in K.LINKS):.3f} kg"]]
    tax = fig.add_axes([0.36, 0.04, 0.40, 0.33])
    tax.axis("off")
    t = tax.table(cellText=tab, colLabels=["Key dimension", "mm"], loc="upper left", cellLoc="left",
                  colWidths=[0.7, 0.3])
    t.auto_set_font_size(False)
    t.set_fontsize(8.5)
    t.scale(1, 1.35)
    title_block(fig, "GENERAL ARRANGEMENT", "1/5")
    fig.savefig(os.path.join(OUT, "WB8_GA_drawing.pdf"))
    fig.savefig(os.path.join(OUT, "WB8_GA_drawing.png"), dpi=110)
    plt.close(fig)


def config_views():
    mp = K.load_mass_properties()
    fold = dict(P.STAND_POSE, left_hip_pitch_joint=-1.57, right_hip_pitch_joint=-1.57, left_knee_joint=2.40,
                right_knee_joint=2.40)
    fig, axs = plt.subplots(1, 4, figsize=(18, 6))
    for ax, (nm, q) in zip(axs, [("ZERO (all joints 0)", {}), ("STAND", P.STAND_POSE), ("CROUCH", P.CROUCH_POSE),
                                 ("FOLD (compact drive pose)", fold)]):
        B, pitch = K.balanced_base_pose(mp, q) if q else (None, 0.0)
        if B is None:
            B = np.eye(4)
            B[2, 3] = P.hip_height(0, 0)
        items = posed_world(q, B)
        r, u = VIEWS["side"]
        lo, hi = render(ax, items, r, u)
        allv = np.concatenate([v for _, v, _, _ in items])
        ax.axhline(min(0, allv[:, 2].min()), color="k", lw=0.8)
        body_lo = min(v[:, 2].min() for n_, v, _, _ in items if n_.startswith(("battery", "chassis")))
        ax.set_title(f"{nm}\nheight {allv[:, 2].max() - min(0, allv[:, 2].min()):.0f} mm, "
                     f"body clearance {body_lo:.0f} mm", fontsize=10)
        ax.set_aspect("equal")
        ax.set_xlim(-150, 180)
        ax.set_ylim(-60, 360)
        ax.axis("off")
    fig.suptitle("WB-8 configurations (right side view, mm), each drawn at its balance pitch (COM over axle). "
                 "Fold = compact drive pose resembling the reference video's folded mode", fontsize=11)
    fig.savefig(os.path.join(OUT, "WB8_crouch_and_fold.png"), dpi=110)
    plt.close(fig)


def exploded():
    groups = {
        "base_link": np.array([0, 0, 0.0]),
        "hip": np.array([0, 60, 0.0]), "thigh": np.array([0, 110, -20.0]), "shin": np.array([0, 150, -60.0]),
        "wheel": np.array([0, 210, -90.0]),
    }
    cat_off = {"electronics": np.array([0, 0, 90.0]), "battery": np.array([0, 0, -110.0])}

    def off(m):
        l = m["link"]
        s = -1.0 if l.startswith("right") else 1.0
        o = np.zeros(3)
        for k, v in groups.items():
            if k in l and k != "base_link":
                o = v * np.array([1, s, 1])
        if l == "base_link":
            n = m["name"]
            if m["category"] in cat_off:
                o = cat_off[m["category"]].copy()
            if n.startswith("battery_enclosure"):
                o = np.array([0, 0, -70.0])
            if n.startswith("torso_hoop"):
                o = np.array([0, 0, 45.0])
            if "electronics_plate_upper" in n or n.startswith("sbc"):
                o = np.array([0, 0, 150.0])
            if "hip_roll_actuator" in n:
                o = np.array([-60, 0, 0.0])
        return o

    B = np.eye(4)
    B[2, 3] = P.hip_height(0, 0)
    items = posed_world({}, B, off)
    fig = plt.figure(figsize=(16.54, 11.69))
    ax = fig.add_axes([0.02, 0.06, 0.96, 0.88])
    r, u = iso_axes(-60, 22)
    render(ax, items, r, u)
    labels = {}  # one label per distinct left-side part
    for name, v, f, c in items:
        if name.startswith("right_") or "fastener" in name or name.endswith("_right"):
            continue
        key = re.sub(r"_\d+$", " (xN)", name.replace("left_", "").replace("_left", ""))
        if key in labels:
            continue
        cpt = v.mean(axis=0)
        labels[key] = (cpt @ r, cpt @ u)
    allp = np.concatenate([np.stack([v @ r, v @ u], 1) for _, v, _, _ in items])
    (x0, y0), (x1, y1) = allp.min(0), allp.max(0)
    xc = 0.5 * (x0 + x1)
    for side, xs in ((-1, x0 - 0.35 * (x1 - x0)), (1, x1 + 0.35 * (x1 - x0))):
        grp = sorted([(k, p) for k, p in labels.items() if (p[0] - xc) * side >= 0], key=lambda kv: -kv[1][1])
        ys = np.linspace(y1, y0, max(len(grp), 2))
        for (k, (x, y)), yl in zip(grp, ys):
            ax.annotate(k, xy=(x, y), xytext=(xs, yl), fontsize=7, ha="right" if side < 0 else "left", va="center",
                        arrowprops=dict(arrowstyle="-", lw=0.35, color="#777"), color="#003366")
            ax.plot(x, y, ".", ms=2.5, color="#003366")
    ax.set_xlim(x0 - 0.75 * (x1 - x0), x1 + 0.75 * (x1 - x0))
    ax.set_ylim(y0 - 20, y1 + 20)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.suptitle("WB-8 exploded assembly (left side labelled; right side is the mirror image)", fontsize=13,
                 x=0.02, ha="left", weight="bold")
    title_block(fig, "EXPLODED VIEW", "2/5", "NTS")
    fig.savefig(os.path.join(OUT, "WB8_exploded_view.pdf"))
    fig.savefig(os.path.join(OUT, "WB8_exploded_view.png"), dpi=110)
    plt.close(fig)


def leg_detail():
    fig = plt.figure(figsize=(16.54, 11.69))
    fig.suptitle("WB-8 leg kinematics & lateral stack-up (left leg; right leg mirrored)", fontsize=13, x=0.02,
                 ha="left", weight="bold")
    ax = fig.add_axes([0.03, 0.08, 0.42, 0.82])
    q = P.STAND_POSE
    T = K.forward_kinematics(q)
    items = [it for it in posed_world(q) if "left_" in it[0] and ("thigh" in it[0] or "shin" in it[0] or
                                                                  "wheel" in it[0] or "knee" in it[0])]
    r, u = VIEWS["side"]
    render(ax, items, r, u, alpha=0.55)
    hip = T["left_thigh_link"][:3, 3]
    knee = T["left_shin_link"][:3, 3]
    wh = T["left_wheel_link"][:3, 3]
    ax.plot([hip[0], knee[0], wh[0]], [hip[2], knee[2], wh[2]], "k-o", lw=1.6, ms=5)
    ax.text(hip[0] + 6, hip[2] + 6, "hip pitch axis", fontsize=8)
    ax.text(knee[0] + 6, knee[2], "knee axis", fontsize=8)
    ax.text(wh[0] + 6, wh[2] - 12, "wheel axis", fontsize=8)
    ax.text((hip[0] + knee[0]) / 2 + 8, (hip[2] + knee[2]) / 2, f"L_thigh = {P.THIGH_LENGTH:.0f}", fontsize=9,
            color="#C00000")
    ax.text((knee[0] + wh[0]) / 2 + 8, (knee[2] + wh[2]) / 2, f"L_shin = {P.SHIN_LENGTH:.0f}", fontsize=9,
            color="#C00000")
    fig.text(0.04, 0.12, f"q_hip_pitch = {q['left_hip_pitch_joint']:.2f} rad\n"
            f"q_knee = {q['left_knee_joint']:.2f} rad\n"
            f"hip->wheel vertical = {hip[2] - wh[2]:.1f}\nwheel x offset = {wh[0] - hip[0]:.1f}", fontsize=8.5)
    ax.set_aspect("equal")
    ax.autoscale_view()
    ax.axis("off")
    ax.set_title("Sagittal kinematics, stand pose (side view)")
    ax2 = fig.add_axes([0.50, 0.42, 0.47, 0.48])
    rows = [("hoop / chassis side plate", 0, P.CHASSIS_OUTER_Y),
            ("hip-roll actuator body (axis X)", P.HIP_ROLL_AXIS_Y - P.LEG_ACT.diameter / 2,
             P.HIP_ROLL_AXIS_Y + P.LEG_ACT.diameter / 2),
            ("hip bracket plate", P.HIP_PITCH_STATOR_Y - P.HIP_BRACKET_T, P.HIP_PITCH_STATOR_Y),
            ("hip-pitch actuator (axis Y)", P.HIP_PITCH_STATOR_Y, P.HIP_PITCH_FLANGE_Y),
            ("thigh plate", P.THIGH_Y0, P.THIGH_Y1),
            ("knee actuator (on thigh)", P.KNEE_FLANGE_Y, P.KNEE_STATOR_Y),
            ("shin plate", P.SHIN_Y0, P.SHIN_Y1),
            ("wheel motor DM-J3507", P.WHEEL_MOTOR_STATOR_Y, P.WHEEL_MOTOR_FLANGE_Y),
            ("wheel hub", P.WHEEL_MOTOR_FLANGE_Y, P.WHEEL_Y0),
            ("tyre Ø70", P.WHEEL_Y0, P.WHEEL_Y0 + P.WHEEL_WIDTH)]
    for i, (nm, y0, y1) in enumerate(rows):
        ax2.barh(i, y1 - y0, left=y0, color=plt.cm.tab10(i % 10), alpha=0.8)
        ax2.text(y1 + 1.5, i, f"{nm}: y {y0:.1f} .. {y1:.1f}", va="center", fontsize=8)
    ax2.set_yticks([])
    ax2.set_xlim(0, 175)
    ax2.set_xlabel("lateral position y from body centre plane [mm]")
    ax2.axvline(P.HIP_ROLL_AXIS_Y, ls="--", color="k", lw=0.6)
    ax2.text(P.HIP_ROLL_AXIS_Y + 1, len(rows) - 0.4, "roll axis", fontsize=7)
    ax2.axvline(P.WHEEL_CENTER_Y, ls="--", color="k", lw=0.6)
    ax2.text(P.WHEEL_CENTER_Y + 1, len(rows) - 0.4, "wheel centre", fontsize=7)
    ax2.set_title("Lateral (Y) stack-up - parts overlapping in Y are separated in X/Z")
    ax3 = fig.add_axes([0.50, 0.06, 0.47, 0.30])
    ax3.axis("off")
    jt = [["Joint", "Origin in parent (mm)", "Axis", "Limits (rad)"]]
    for j in P.JOINTS[:4]:
        jt.append([j.name, "(" + ", ".join(f"{v:.1f}" for v in j.origin_mm) + ")", str(j.axis),
                   "continuous" if j.lower is None else f"[{j.lower:.2f}, {j.upper:.2f}]"])
    t = ax3.table(cellText=jt[1:], colLabels=jt[0], loc="upper left", cellLoc="left")
    t.auto_set_font_size(False)
    t.set_fontsize(9)
    t.scale(1, 1.6)
    title_block(fig, "LEG DETAIL", "3/5")
    fig.savefig(os.path.join(OUT, "WB8_leg_detail.pdf"))
    fig.savefig(os.path.join(OUT, "WB8_leg_detail.png"), dpi=110)
    plt.close(fig)


def part_sheets():
    parts = [m for m in MAN if not m["name"].startswith("right_") and m["category"] in ("structure", "wheel",
                                                                                        "cosmetic", "cable", "bearing")
             and m["material"] != "purchased"]
    path = os.path.join(OUT, "WB8_part_drawings.pdf")
    with PdfPages(path) as pdf:
        for i, m in enumerate(parts):
            tm = MESH[m["name"]]
            v = tm.vertices * 1e3
            lo, hi = v.min(axis=0), v.max(axis=0)
            fig = plt.figure(figsize=(11.69, 8.27))
            fig.suptitle(f"PART: {m['name']}   material: {m['material']}", fontsize=12, x=0.02, ha="left",
                         weight="bold")
            for k, (nm, (r, u), rect) in enumerate([("front (YZ)", VIEWS["front"], [0.03, 0.50, 0.30, 0.40]),
                                                     ("side (XZ)", VIEWS["side"], [0.36, 0.50, 0.30, 0.40]),
                                                     ("top (XY)", VIEWS["top"], [0.03, 0.06, 0.30, 0.40])]):
                ax = fig.add_axes(rect)
                render(ax, [(m["name"], v, tm.faces, np.array([0.75, 0.78, 0.82]))], r, u, edge=True)
                p = v @ r
                q = v @ u
                dim_h(ax, p.min(), p.max(), q.max() + 0.06 * (np.ptp(q) + 10), f"{np.ptp(p):.2f}", fs=7)
                dim_v(ax, p.max() + 0.06 * (np.ptp(p) + 10), q.min(), q.max(), f"{np.ptp(q):.2f}", fs=7)
                ax.set_title(nm, fontsize=9)
                ax.set_aspect("equal")
                pad = 0.25 * max(np.ptp(p), np.ptp(q)) + 5
                ax.set_xlim(p.min() - pad, p.max() + pad)
                ax.set_ylim(q.min() - pad, q.max() + pad)
                ax.axis("off")
            ax = fig.add_axes([0.36, 0.06, 0.30, 0.40])
            r, u = iso_axes()
            render(ax, [(m["name"], v, tm.faces, np.array([0.75, 0.78, 0.82]))], r, u)
            ax.set_aspect("equal")
            ax.autoscale_view()
            ax.axis("off")
            ax.set_title("isometric", fontsize=9)
            mpj = json.load(open(os.path.join(ROOT, "cad", "parameters", "mass_properties.json")))
            pr = next(x for x in mpj["parts"] if x["name"] == m["name"])
            info = (f"link: {m['link']}\nbounding box (link frame, mm):\n  x {lo[0]:.2f} .. {hi[0]:.2f}\n"
                    f"  y {lo[1]:.2f} .. {hi[1]:.2f}\n  z {lo[2]:.2f} .. {hi[2]:.2f}\n"
                    f"volume {pr['volume_cm3']:.2f} cm^3\nmass {pr['mass_kg'] * 1e3:.1f} g\n"
                    f"process: {pr['process']}\n\nSTEP: cad/step_parts/{m['name']}.step\n"
                    "Holes: M3 clearance Ø3.2 on PCD 32 (6x, actuator output)\n"
                    "       and PCD 44 (4x, actuator stator) where present.\n"
                    "VERIFY bolt circles against the Damiao\n2-D drawings before machining.\n"
                    "General tolerance ISO 2768-m; edges 0.5x45°.")
            fig.text(0.70, 0.88, info, fontsize=8.5, va="top", family="monospace")
            title_block(fig, m["name"], f"P{i + 1}/{len(parts)}", "NTS")
            pdf.savefig(fig)
            plt.close(fig)
    return len(parts)


def main():
    os.makedirs(OUT, exist_ok=True)
    ga_drawing()
    config_views()
    exploded()
    leg_detail()
    n = part_sheets()
    print(f"[drawings] GA, configurations, exploded, leg detail, {n} part sheets -> {OUT}")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""
Generate all CAD-derived artefacts of WB-8 from the parametric source.

Outputs
  cad/step_parts/<part>.step              every non-fastener component (mm, base frame, zero pose)
  cad/assembly/wb8_assembly_<pose>.step   coloured STEP assemblies (zero, stand, crouch, fold)
  meshes/visual/components/<part>.stl     per-component visual meshes (METRES, link frame)
  meshes/visual/<link>.stl                one merged visual mesh per rigid link (METRES, link frame)
  meshes/collision/<link>.stl             collision primitives as meshes (METRES, link frame)
  meshes/visual/manifest.json             component -> link / colour / material manifest
  cad/parameters/mass_properties.json     per-part and per-link mass, COM, full inertia tensor (SI)
  cad/parameters/collision_primitives.json
  cad/assembly/parts_list.csv             mechanical parts list

Mass properties are computed EXACTLY from the B-rep solids with OpenCASCADE
(BRepGProp volume integrals): uniform density per part; purchased parts use
their datasheet/estimated mass distributed uniformly over their envelope.

Usage:  python scripts/generate_cad.py
"""
from __future__ import annotations

import csv
import json
import math
import os
import sys
import time

import numpy as np
import trimesh
import cadquery as cq
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.gp import gp_Trsf

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "cad", "parameters"))
sys.path.insert(0, os.path.join(ROOT, "cad", "source"))
import robot_params as P  # noqa: E402
import wb8_cad as W  # noqa: E402
from wb8_kinematics import forward_kinematics  # noqa: E402

TESS_TOL, TESS_ANG = 0.08, 0.25   # mm, rad


# ---------------------------------------------------------------------------
def mass_props(shape: cq.Shape):
    """Volume (mm^3), centroid (mm), inertia about centroid for unit density (mm^5)."""
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape.wrapped, props)
    v = props.Mass()
    c = props.CentreOfMass()
    m = props.MatrixOfInertia()
    I = np.array([[m.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)])
    return v, np.array([c.X(), c.Y(), c.Z()]), I


def shape_to_trimesh(shape: cq.Shape, offset_mm=(0, 0, 0), scale=1e-3) -> trimesh.Trimesh:
    verts, tris = shape.tessellate(TESS_TOL, TESS_ANG)
    v = np.array([[p.x, p.y, p.z] for p in verts]) - np.asarray(offset_mm)
    m = trimesh.Trimesh(v * scale, np.array(tris), process=True)
    trimesh.repair.fix_normals(m)
    return m


POSES = {
    "zero": {},
    "stand": P.STAND_POSE,
    "crouch": P.CROUCH_POSE,
    "fold": dict(P.STAND_POSE, left_hip_pitch_joint=-1.57, right_hip_pitch_joint=-1.57,
                 left_knee_joint=2.40, right_knee_joint=2.40),
}


def to_location(T: np.ndarray) -> cq.Location:
    tr = gp_Trsf()
    tr.SetValues(*T[0, :4], *T[1, :4], *T[2, :4])
    return cq.Location(tr)


# ---------------------------------------------------------------------------
def main():
    t0 = time.time()
    parts = W.build_all()
    links = sorted({p.link for p in parts}, key=lambda n: list(W.LINK_ORIGINS_ZERO).index(n))
    print(f"[cad] built {len(parts)} parts on {len(links)} links in {time.time() - t0:.1f}s")

    dirs = {k: os.path.join(ROOT, *v) for k, v in dict(
        step=("cad", "step_parts"), asm=("cad", "assembly"), comp=("meshes", "visual", "components"),
        vis=("meshes", "visual"), col=("meshes", "collision"), par=("cad", "parameters")).items()}
    for d in dirs.values():
        os.makedirs(d, exist_ok=True)

    # ----------------------------------------------------------- mass props
    part_rows, manifest = [], []
    link_parts: dict[str, list] = {l: [] for l in links}
    for p in parts:
        v, c, Iu = mass_props(p.shape)
        if v <= 0:
            raise RuntimeError(f"non-positive volume for {p.name}")
        if p.mass_override is not None:
            mass = p.mass_override
            rho = mass / (v * 1e-9)
            src = p.mass_source
        else:
            rho = P.MATERIALS[p.material]
            mass = rho * v * 1e-9
            src = f"{p.material} @ {rho:.0f} kg/m^3 x CAD volume"
        I_com = rho * Iu * 1e-15                 # kg m^2
        o = np.array(W.LINK_ORIGINS_ZERO[p.link])
        com_link = (c - o) * 1e-3               # m, link frame
        link_parts[p.link].append((p, mass, com_link, I_com))
        part_rows.append(dict(name=p.name, link=p.link, category=p.category,
                              material=p.material or "purchased", mass_kg=mass,
                              volume_cm3=v / 1000.0, density=rho, mass_source=src,
                              com_link_m=com_link.tolist(), inertia_com_kgm2=I_com.tolist(),
                              description=p.description, process=p.process, qty_group=p.qty_group))

    link_props = {}
    for l, lst in link_parts.items():
        m = sum(x[1] for x in lst)
        com = sum(x[1] * x[2] for x in lst) / m
        I = np.zeros((3, 3))
        for (_, mi, ci, Ii) in lst:
            d = ci - com
            I += Ii + mi * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
        I = 0.5 * (I + I.T)
        ev = np.linalg.eigvalsh(I)
        link_props[l] = dict(mass=m, com=com.tolist(), inertia=I.tolist(), principal=ev.tolist(),
                             n_parts=len(lst))
        assert m > 0 and np.all(ev > 0), f"invalid inertia on {l}"
        assert ev[0] + ev[1] >= ev[2] - 1e-12, f"triangle inequality violated on {l}"

    # ------------------------------------------------- whole-robot properties
    def whole_body(pose_name):
        T = forward_kinematics(POSES[pose_name])
        M = 0.0
        S = np.zeros(3)
        for l, lp in link_props.items():
            Tl = T[l]
            c_w = Tl[:3, :3] @ (np.array(lp["com"]) * 1e3) + Tl[:3, 3]
            M += lp["mass"]
            S += lp["mass"] * c_w
        com = S / M
        I = np.zeros((3, 3))
        for l, lp in link_props.items():
            Tl = T[l]
            R = Tl[:3, :3]
            c_w = (R @ (np.array(lp["com"]) * 1e3) + Tl[:3, 3]) * 1e-3
            d = c_w - com * 1e-3
            I += R @ np.array(lp["inertia"]) @ R.T + lp["mass"] * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
        # wheel axle (left) in base frame
        wl = T["left_wheel_link"][:3, 3]
        ground_z = wl[2] - P.WHEEL_RADIUS
        return dict(mass=M, com_base_mm=com.tolist(), inertia_about_com=I.tolist(),
                    com_height_above_ground_mm=float(com[2] - ground_z),
                    wheel_axle_base_mm=wl.tolist(),
                    com_minus_axle_x_mm=float(com[0] - wl[0]),
                    top_above_ground_mm=float(P.RING_TOP_Z - ground_z))

    whole = {k: whole_body(k) for k in POSES}

    out = dict(units=dict(mass="kg", length="m (com), mm where suffixed", inertia="kg*m^2"),
               note="Link COM and inertia are expressed in the LINK frame (URDF convention, inertia about COM).",
               links=link_props, whole_robot=whole, parts=part_rows)
    with open(os.path.join(dirs["par"], "mass_properties.json"), "w") as f:
        json.dump(out, f, indent=1)

    # --------------------------------------------------------------- meshes
    link_meshes: dict[str, list] = {l: [] for l in links}
    fastener_meshes: dict[str, list] = {l: [] for l in links}
    for p in parts:
        o = W.LINK_ORIGINS_ZERO[p.link]
        tm = shape_to_trimesh(p.shape, o)
        link_meshes[p.link].append(tm)
        if p.category == "fastener":
            fastener_meshes[p.link].append(tm)
            continue
        fn = f"{p.name}.stl"
        tm.export(os.path.join(dirs["comp"], fn))
        manifest.append(dict(name=p.name, link=p.link, mesh=f"meshes/visual/components/{fn}",
                             color=list(p.color), material=p.material or "purchased",
                             category=p.category))
        cq.exporters.export(cq.Workplane().add(p.shape), os.path.join(dirs["step"], f"{p.name}.step"))
    for l, ms in fastener_meshes.items():
        if ms:
            fn = f"{l}_fasteners.stl"
            trimesh.util.concatenate(ms).export(os.path.join(dirs["comp"], fn))
            manifest.append(dict(name=f"{l}_fasteners", link=l, mesh=f"meshes/visual/components/{fn}",
                                 color=list(W.STEEL), material="steel", category="fastener"))
    for l, ms in link_meshes.items():
        trimesh.util.concatenate(ms).export(os.path.join(dirs["vis"], f"{l}.stl"))
    with open(os.path.join(dirs["vis"], "manifest.json"), "w") as f:
        json.dump(manifest, f, indent=1)

    # collision primitives -> json + mesh
    prims = W.collision_primitives()
    with open(os.path.join(dirs["par"], "collision_primitives.json"), "w") as f:
        json.dump(prims, f, indent=1)
    for l, lst in prims.items():
        ms = []
        for pr in lst:
            c = np.array(pr["center"]) * 1e-3
            if pr["type"] == "box":
                m = trimesh.creation.box(extents=np.array(pr["size"]) * 1e-3)
            else:
                m = trimesh.creation.cylinder(radius=pr["radius"] * 1e-3, height=pr["length"] * 1e-3,
                                              sections=48)
                if pr["axis"] == "x":
                    m.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [0, 1, 0]))
                elif pr["axis"] == "y":
                    m.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))
            m.apply_translation(c)
            ms.append(m)
        trimesh.util.concatenate(ms).export(os.path.join(dirs["col"], f"{l}.stl"))

    # ----------------------------------------------------------- assemblies
    for pose, q in POSES.items():
        T = forward_kinematics(q)
        assy = cq.Assembly(name=f"WB8_{pose}")
        for p in parts:
            o = np.array(W.LINK_ORIGINS_ZERO[p.link])
            Tl = T[p.link].copy()
            Tp = Tl @ np.block([[np.eye(3), -o[:, None]], [np.zeros((1, 3)), np.ones((1, 1))]])
            assy.add(p.shape, name=p.name, loc=to_location(Tp), color=cq.Color(*p.color))
        path = os.path.join(dirs["asm"], f"wb8_assembly_{pose}.step")
        assy.export(path) if hasattr(assy, "export") else assy.save(path)

    # ------------------------------------------------------------ parts list
    with open(os.path.join(dirs["asm"], "parts_list.csv"), "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["part", "link", "category", "material", "mass_g", "volume_cm3", "process",
                     "bom_group", "description", "mass_source"])
        for r in part_rows:
            wr.writerow([r["name"], r["link"], r["category"], r["material"], f"{r['mass_kg'] * 1e3:.2f}",
                         f"{r['volume_cm3']:.2f}", r["process"], r["qty_group"], r["description"],
                         r["mass_source"]])

    tot = sum(lp["mass"] for lp in link_props.values())
    print(f"[cad] total mass {tot:.3f} kg")
    for l, lp in link_props.items():
        print(f"   {l:22s} m={lp['mass']:.4f} kg  com(mm)={np.round(np.array(lp['com']) * 1e3, 1)}")
    for k, w in whole.items():
        print(f"   pose {k:6s}: COM base(mm)={np.round(w['com_base_mm'], 1)}  "
              f"COM height={w['com_height_above_ground_mm']:.1f} mm  top={w['top_above_ground_mm']:.1f} mm  "
              f"COM-axle dx={w['com_minus_axle_x_mm']:.1f} mm")
    print(f"[cad] done in {time.time() - t0:.1f}s")


if __name__ == "__main__":
    main()

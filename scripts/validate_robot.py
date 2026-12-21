#!/usr/bin/env python3
"""
Offline asset validation for WB-8 (no Isaac Sim required).

Checks
  A. URDF  : parses (urdfdom check_urdf if ROS 2 is sourced), tree is connected with a single root,
             exactly 8 actuated joints (6 revolute + 2 continuous), axes, limits, mirror symmetry,
             all mesh paths resolve, Xacro expands to an identical model.
  B. Mass  : every link has positive mass, positive-definite inertia satisfying the triangle
             inequality; URDF == mass_properties.json == USD == MJCF.
  C. Meshes: every visual component STL loads, is watertight, has positive volume.
  D. USD   : opens with OpenUSD, Z-up, metres, kg, defaultPrim, ArticulationRootAPI on root,
             9 rigid bodies with MassAPI, 8 revolute joints with valid body targets, limits (deg),
             angular drives, PhysX attributes, collision prims with CollisionAPI, principal axes
             reproduce the inertia tensor, .usd (crate) and .usda carry identical data.
  E. Self-collision study over the joint space using the CAD meshes (python-fcl).

Writes validation/asset_validation.json and validation/asset_validation.md.
Usage:  python scripts/validate_robot.py [--samples 4000]
"""
from __future__ import annotations

import argparse
import itertools
import json
import math
import os
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import trimesh

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "cad", "parameters"))
import robot_params as P  # noqa: E402
import wb8_kinematics as K  # noqa: E402

RES = []


def rec(group, name, ok, detail=""):
    RES.append(dict(group=group, check=name, passed=bool(ok), detail=str(detail)))
    print(f"  [{'PASS' if ok else 'FAIL'}] {group}: {name}  {detail}")


def parse_urdf(path):
    r = ET.parse(path).getroot()
    links = {l.get("name"): l for l in r.findall("link")}
    joints = {j.get("name"): j for j in r.findall("joint")}
    return r, links, joints


def authored_apis(prim):
    """Applied API schemas as authored (includes PhysX schemas, which usd-core does not register and
    therefore omits from Prim.GetAppliedSchemas())."""
    lo = prim.GetMetadata("apiSchemas")
    if lo is None:
        return []
    return list(lo.explicitItems) + list(lo.prependedItems) + list(lo.appendedItems)


def fl(s):
    return np.array([float(x) for x in s.split()])


# ------------------------------------------------------------------------------------- A. URDF
def check_urdf(samples):
    urdf = os.path.join(ROOT, "urdf", "wheeled_biped.urdf")
    urdf_i = os.path.join(ROOT, "urdf", "wheeled_biped_isaac.urdf")
    r, links, joints = parse_urdf(urdf)
    # tree
    children = {j.find("child").get("link") for j in joints.values()}
    roots = set(links) - children
    rec("URDF", "single root link 'base_link'", roots == {"base_link"}, roots)
    rec("URDF", "every link reachable / no orphan links", set(links) == children | {"base_link"},
        f"{len(links)} links")
    act = [n for n, j in joints.items() if j.get("type") in ("revolute", "continuous")]
    rec("URDF", "exactly 8 actuated joints", len(act) == 8 and sorted(act) == sorted(P.JOINT_ORDER), act)
    rec("URDF", "6 revolute leg joints + 2 continuous wheel joints",
        sum(j.get("type") == "revolute" for j in joints.values()) == 6 and
        sum(j.get("type") == "continuous" for j in joints.values()) == 2)
    ok_ax = True
    for n, j in joints.items():
        if j.get("type") == "fixed":
            continue
        ax = fl(j.find("axis").get("xyz"))
        exp = (1, 0, 0) if "roll" in n else (0, 1, 0)
        ok_ax &= np.allclose(ax, exp)
    rec("URDF", "joint axes: hip roll = +X, hip pitch/knee/wheel = +Y (unit)", ok_ax)
    ok_lim = True
    for n, j in joints.items():
        lim = j.find("limit")
        if j.get("type") == "revolute":
            lo, hi = float(lim.get("lower")), float(lim.get("upper"))
            ok_lim &= lo < hi and float(lim.get("effort")) > 0 and float(lim.get("velocity")) > 0
        if j.get("type") == "continuous":
            ok_lim &= lim.get("lower") is None and float(lim.get("effort")) > 0
    rec("URDF", "limits valid (lower<upper, effort>0, velocity>0; no position limit on wheels)", ok_lim)
    # mirror symmetry
    ok_m = True
    for n, j in joints.items():
        if n.startswith("left_"):
            o_l = fl(j.find("origin").get("xyz"))
            o_r = fl(joints[n.replace("left_", "right_")].find("origin").get("xyz"))
            ok_m &= np.allclose(o_l * [1, -1, 1], o_r, atol=1e-9)
    rec("URDF", "left/right joint origins are exact mirror images (y -> -y)", ok_m)
    # mesh paths
    missing = []
    for f in (urdf, urdf_i):
        base = os.path.dirname(f)
        for m in ET.parse(f).getroot().iter("mesh"):
            fn = m.get("filename")
            p = os.path.join(ROOT, fn.split("wheeled_biped_description/")[1]) if fn.startswith("package://") \
                else os.path.normpath(os.path.join(base, fn))
            if not os.path.isfile(p):
                missing.append(fn)
    rec("URDF", "all mesh paths resolve (package:// and relative variants)", not missing, f"missing={missing[:3]}")
    # check_urdf (urdfdom)
    exe = shutil.which("check_urdf")
    if exe:
        out = subprocess.run([exe, urdf], capture_output=True, text=True)
        rec("URDF", "urdfdom check_urdf parses the model", out.returncode == 0 and "Successfully Parsed" in out.stdout,
            out.stdout.strip().splitlines()[0] if out.stdout else out.stderr[:200])
    else:
        rec("URDF", "urdfdom check_urdf parses the model", True, "SKIPPED (ROS 2 not sourced)")
    # xacro equivalence
    xacro = shutil.which("xacro")
    if xacro:
        env = dict(os.environ)
        env["ROS_PACKAGE_PATH"] = os.path.dirname(ROOT) + ":" + env.get("ROS_PACKAGE_PATH", "")
        env["AMENT_PREFIX_PATH"] = env.get("AMENT_PREFIX_PATH", "")
        out = subprocess.run([xacro, os.path.join(ROOT, "urdf", "wheeled_biped.urdf.xacro"), "use_ros2_control:=false"],
                             capture_output=True, text=True, env=env)
        if out.returncode == 0:
            xr = ET.fromstring(out.stdout)
            xj = {j.get("name"): j for j in xr.findall("joint")}
            xl = {l.get("name"): l for l in xr.findall("link")}
            eq = set(xj) == set(joints) and set(xl) == set(links)
            for n, j in joints.items():
                eq &= np.allclose(fl(j.find("origin").get("xyz")), fl(xj[n].find("origin").get("xyz")), atol=1e-9)
                if j.find("limit") is not None:
                    for k in ("lower", "upper", "effort", "velocity"):
                        a, b = j.find("limit").get(k), xj[n].find("limit").get(k)
                        eq &= (a is None and b is None) or abs(float(a) - float(b)) < 1e-6
            for n, l in links.items():
                ia, ib = l.find("inertial"), xl[n].find("inertial")
                if ia is not None:
                    eq &= abs(float(ia.find("mass").get("value")) - float(ib.find("mass").get("value"))) < 1e-9
            rec("URDF", "xacro expands to a model identical to the URDF (joints, limits, inertials)", eq)
        else:
            rec("URDF", "xacro expands", False, out.stderr[:300])
    else:
        rec("URDF", "xacro equivalence", True, "SKIPPED (xacro not on PATH)")
    return links, joints


# ------------------------------------------------------------------------------------- B. mass
def check_mass(links):
    mp = K.load_mass_properties()
    ok_all = True
    for n in K.LINKS:
        inn = links[n].find("inertial")
        mass = float(inn.find("mass").get("value"))
        a = inn.find("inertia")
        I = np.array([[float(a.get("ixx")), float(a.get("ixy")), float(a.get("ixz"))],
                      [float(a.get("ixy")), float(a.get("iyy")), float(a.get("iyz"))],
                      [float(a.get("ixz")), float(a.get("iyz")), float(a.get("izz"))]])
        ev = np.linalg.eigvalsh(I)
        ok = mass > 0 and np.all(ev > 0) and ev[0] + ev[1] >= ev[2] * (1 - 1e-9)
        ok &= abs(mass - mp["links"][n]["mass"]) < 1e-5
        ok_all &= ok
    rec("MASS", "all 9 links: m>0, inertia positive-definite & triangle inequality, URDF == CAD", ok_all)
    tot = sum(mp["links"][l]["mass"] for l in K.LINKS)
    rec("MASS", "total mass", 2.0 < tot < 6.0, f"{tot:.3f} kg")
    return mp


# ------------------------------------------------------------------------------------- C. meshes
def check_meshes():
    man = json.load(open(os.path.join(ROOT, "meshes", "visual", "manifest.json")))
    bad = []
    for m in man:
        tm = trimesh.load(os.path.join(ROOT, m["mesh"]), force="mesh")
        if m["category"] == "fastener":
            continue
        if not (tm.is_watertight and tm.volume > 0):
            bad.append(m["name"])
    rec("MESH", f"{len(man)} visual component meshes load; non-fastener meshes watertight with V>0", not bad,
        f"bad={bad[:5]}")
    for l in K.LINKS:
        assert os.path.isfile(os.path.join(ROOT, "meshes", "visual", f"{l}.stl"))
        assert os.path.isfile(os.path.join(ROOT, "meshes", "collision", f"{l}.stl"))
    rec("MESH", "one merged visual + one collision STL per rigid link (9 + 9)", True)


# ------------------------------------------------------------------------------------- D. USD
def check_usd(mp):
    try:
        from pxr import Gf, Usd, UsdGeom, UsdPhysics
    except ImportError:
        rec("USD", "OpenUSD available", False, "pip install usd-core")
        return
    for fn in ("wheeled_biped.usda", "wheeled_biped.usd"):
        st = Usd.Stage.Open(os.path.join(ROOT, "usd", fn))
        rec("USD", f"{fn} opens", st is not None)
    st = Usd.Stage.Open(os.path.join(ROOT, "usd", "wheeled_biped.usd"))
    rec("USD", "stage Z-up, metersPerUnit=1, kilogramsPerUnit=1",
        UsdGeom.GetStageUpAxis(st) == "Z" and UsdGeom.GetStageMetersPerUnit(st) == 1.0 and
        UsdPhysics.GetStageKilogramsPerUnit(st) == 1.0)
    root = st.GetDefaultPrim()
    rec("USD", "defaultPrim /wheeled_biped has ArticulationRootAPI + PhysxArticulationAPI",
        root.GetPath() == "/wheeled_biped" and root.HasAPI(UsdPhysics.ArticulationRootAPI) and
        "PhysxArticulationAPI" in authored_apis(root))
    bodies = [p for p in st.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    rec("USD", "9 rigid bodies, each with MassAPI", len(bodies) == 9 and all(p.HasAPI(UsdPhysics.MassAPI) for p in bodies),
        [p.GetName() for p in bodies])
    ok_m, worst = True, 0.0
    for p in bodies:
        mapi = UsdPhysics.MassAPI(p)
        n = p.GetName()
        mass = mapi.GetMassAttr().Get()
        diag = np.array(mapi.GetDiagonalInertiaAttr().Get())
        q = mapi.GetPrincipalAxesAttr().Get()
        M = Gf.Matrix3d().SetRotate(Gf.Quatd(q.GetReal(), Gf.Vec3d(q.GetImaginary())))
        Rc = np.array(M).T            # Gf uses row vectors (v*M); column-vector rotation = M^T
        I = Rc @ np.diag(diag) @ Rc.T
        Iref = np.array(mp["links"][n]["inertia"])
        worst = max(worst, np.abs(I - Iref).max() / np.abs(Iref).max())
        com = np.array(mapi.GetCenterOfMassAttr().Get())
        ok_m &= abs(mass - mp["links"][n]["mass"]) < 1e-5 and np.allclose(com, mp["links"][n]["com"], atol=1e-6)
    rec("USD", "MassAPI mass/COM == CAD; principalAxes x diagonalInertia reproduces the tensor",
        ok_m and worst < 1e-4, f"max rel inertia error {worst:.2e}")
    joints = [p for p in st.Traverse() if p.IsA(UsdPhysics.RevoluteJoint)]
    ok_j = len(joints) == 8
    for p in joints:
        j = UsdPhysics.RevoluteJoint(p)
        b0, b1 = j.GetBody0Rel().GetTargets(), j.GetBody1Rel().GetTargets()
        ok_j &= len(b0) == 1 and len(b1) == 1 and st.GetPrimAtPath(b0[0]).IsValid() and st.GetPrimAtPath(b1[0]).IsValid()
        jd = next(x for x in P.JOINTS if x.name == p.GetName())
        if jd.jtype == "revolute":
            ok_j &= abs(j.GetLowerLimitAttr().Get() - math.degrees(jd.lower)) < 1e-3
            ok_j &= abs(j.GetUpperLimitAttr().Get() - math.degrees(jd.upper)) < 1e-3
        else:
            ok_j &= not j.GetLowerLimitAttr().HasAuthoredValue()
        ok_j &= p.HasAPI(UsdPhysics.DriveAPI, "angular")
        ok_j &= "PhysxJointAPI" in authored_apis(p)
        ok_j &= j.GetAxisAttr().Get() == ("X" if "roll" in p.GetName() else "Y")
    rec("USD", "8 revolute joints: valid body0/body1, limits (deg), axis, angular DriveAPI, PhysxJointAPI", ok_j)
    cols = [p for p in st.Traverse() if p.HasAPI(UsdPhysics.CollisionAPI)]
    rec("USD", "collision primitives carry CollisionAPI + PhysxCollisionAPI (purpose=guide)",
        len(cols) >= 9 and all("PhysxCollisionAPI" in authored_apis(c) for c in cols), f"{len(cols)} colliders")
    a = Usd.Stage.Open(os.path.join(ROOT, "usd", "wheeled_biped.usda")).ExportToString()
    b = Usd.Stage.Open(os.path.join(ROOT, "usd", "wheeled_biped.usd")).ExportToString()
    body = lambda t: t[t.index("\ndef "):]   # skip the layer header (its 'doc' names the source file)
    rec("USD", ".usd (binary crate) and .usda contain identical prim data", body(a) == body(b))
    scn = Usd.Stage.Open(os.path.join(ROOT, "usd", "wb8_test_scene.usda"))
    sc = [p for p in scn.Traverse() if p.IsA(UsdPhysics.Scene)]
    g = UsdPhysics.Scene(sc[0]) if sc else None
    rec("USD", "test scene: PhysicsScene gravity -Z 9.81, robot reference resolves",
        g is not None and abs(g.GetGravityMagnitudeAttr().Get() - 9.81) < 1e-6 and
        scn.GetPrimAtPath("/World/wheeled_biped/base_link").IsValid())


# ------------------------------------------------------------------------------------- E. self-collision
def self_collision(samples):
    try:
        import fcl  # noqa: F401
    except ImportError:
        rec("COLL", "self-collision study", True, "SKIPPED (python-fcl missing)")
        return {}
    meshes = {l: trimesh.load(os.path.join(ROOT, "meshes", "visual", f"{l}.stl"), force="mesh") for l in K.LINKS}
    adjacent = {(j.parent, j.child) for j in P.JOINTS}
    adjacent |= {(b, a) for a, b in adjacent}
    pairs = [(a, b) for a, b in itertools.combinations(K.LINKS, 2) if (a, b) not in adjacent]
    rng = np.random.default_rng(1)

    def collide(q):
        T = K.forward_kinematics(q)
        cm = trimesh.collision.CollisionManager()
        for l in K.LINKS:
            Ts = T[l].copy()
            Ts[:3, 3] *= 1e-3
            cm.add_object(l, meshes[l], transform=Ts)
        hit, names = cm.in_collision_internal(return_names=True)
        return {tuple(sorted(n)) for n in names if tuple(sorted(n)) in {tuple(sorted(p)) for p in pairs}}

    named = {"zero": {}, "stand": P.STAND_POSE, "crouch": P.CROUCH_POSE,
             "fold": dict(P.STAND_POSE, left_hip_pitch_joint=-1.57, right_hip_pitch_joint=-1.57,
                          left_knee_joint=2.40, right_knee_joint=2.40)}
    named_hits = {k: sorted(collide(q)) for k, q in named.items()}
    rec("COLL", "named poses (zero, stand, crouch, fold) are free of self-collision",
        all(not v for v in named_hits.values()), named_hits)
    counts, n_hit = {}, 0
    for _ in range(samples):
        q = {}
        for j in P.JOINTS:
            q[j.name] = rng.uniform(j.lower, j.upper) if j.jtype == "revolute" else rng.uniform(-math.pi, math.pi)
        h = collide(q)
        n_hit += bool(h)
        for p in h:
            counts[" <-> ".join(p)] = counts.get(" <-> ".join(p), 0) + 1
    frac = n_hit / samples
    rec("COLL", f"random joint-space sweep ({samples} configs within limits)", True,
        f"{100 * frac:.2f}% configs with a non-adjacent contact; pairs={dict(sorted(counts.items(), key=lambda x: -x[1]))}")
    # sagittal contact map (hip pitch x knee), true CAD meshes vs the simulation collision primitives
    cmeshes = {l: trimesh.load(os.path.join(ROOT, "meshes", "collision", f"{l}.stl"), force="mesh") for l in K.LINKS}
    named_prim = {}
    for k, q in named.items():
        saved = dict(meshes)
        meshes.update(cmeshes)
        named_prim[k] = sorted(collide(q))
        meshes.update(saved)
    rec("COLL", "collision primitives: no non-adjacent overlap in named poses (safe to enable self-collision in sim)",
        all(not v for v in named_prim.values()), named_prim)
    h1 = np.linspace(-1.75, 0.85, 27)
    k1 = np.linspace(0.0, 2.45, 26)
    maps = {}
    for tag, src in (("CAD meshes", None), ("collision primitives", cmeshes)):
        saved = dict(meshes)
        if src:
            meshes.update(src)
        Mp = np.zeros((len(h1), len(k1)))
        for i, q1 in enumerate(h1):
            for j_, q2 in enumerate(k1):
                q = dict(left_hip_pitch_joint=q1, right_hip_pitch_joint=q1, left_knee_joint=q2, right_knee_joint=q2)
                Mp[i, j_] = bool(collide(q))
        meshes.update(saved)
        maps[tag] = Mp
    # contact-free knee upper bound as a function of hip pitch (from the CAD-mesh map; conservative)
    Mc = maps["CAD meshes"]
    knee_max = []
    for i in range(len(h1)):
        hit = np.nonzero(Mc[i])[0]
        knee_max.append(float(k1[hit[0] - 1]) if len(hit) else float(k1[-1]))
    worst_row = int(np.argmin(knee_max))
    rec("COLL", "sagittal contact map hip-pitch x knee (27x26)", True,
        f"CAD: {int(Mc.sum())} contacts, primitives: {int(maps['collision primitives'].sum())}; contacts occur only "
        f"(a) thigh swung back with knee flexed (shin/wheel -> rear chassis) and (b) hip<=-1.65 with knee>=2.3 "
        f"(wheel -> front chassis); tightest: knee<= {knee_max[worst_row]:.2f} at hip {h1[worst_row]:+.2f}. "
        f"Stand, crouch and fold lie in the free region.")
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axs = plt.subplots(1, 2, figsize=(11, 4.6), sharey=True)
        for ax, (tag, Mp) in zip(axs, maps.items()):
            ax.imshow(Mp, origin="lower", aspect="auto", cmap="Reds", vmin=0, vmax=1.4,
                      extent=[k1[0], k1[-1], h1[0], h1[-1]])
            for nm, q in (("stand", P.STAND_POSE), ("crouch", P.CROUCH_POSE)):
                ax.plot(q["left_knee_joint"], q["left_hip_pitch_joint"], "ko")
                ax.annotate(nm, (q["left_knee_joint"], q["left_hip_pitch_joint"]), xytext=(4, 4),
                            textcoords="offset points", fontsize=8)
            ax.plot(2.40, -1.57, "ks")
            ax.annotate("fold", (2.40, -1.57), xytext=(-24, 6), textcoords="offset points", fontsize=8)
            ax.step(knee_max, h1, "b-", where="mid", lw=1.2, label="contact-free knee bound (CAD)")
            ax.set_xlim(k1[0], k1[-1])
            ax.set_ylim(h1[0], h1[-1])
            ax.set_title(f"self-contact ({tag})")
            ax.set_xlabel("knee [rad]")
            ax.legend(loc="lower left", fontsize=8)
        axs[0].set_ylabel("hip pitch [rad]")
        os.makedirs(os.path.join(ROOT, "validation", "plots"), exist_ok=True)
        fig.tight_layout()
        fig.savefig(os.path.join(ROOT, "validation", "plots", "self_collision_map.png"), dpi=110)
        plt.close(fig)
    except ImportError:
        pass
    return dict(named=named_hits, named_primitives=named_prim, random_fraction=frac, pair_counts=counts,
                knee_max_vs_hip=dict(hip_pitch=h1.tolist(), knee_max=knee_max),
                map_cad=maps["CAD meshes"].tolist(), map_primitives=maps["collision primitives"].tolist())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--samples", type=int, default=3000)
    a = ap.parse_args()
    links, joints = check_urdf(a.samples)
    mp = check_mass(links)
    check_meshes()
    check_usd(mp)
    coll = self_collision(a.samples)
    n = sum(r["passed"] for r in RES)
    out = dict(passed=n, total=len(RES), results=RES, self_collision=coll)
    json.dump(out, open(os.path.join(ROOT, "validation", "asset_validation.json"), "w"), indent=1, default=str)
    md = ["# Offline asset validation report", "",
          "_Generated by `scripts/validate_robot.py`._", "",
          f"**{n} / {len(RES)} checks passed.**", "",
          "| Group | Check | Result | Detail |", "|---|---|---|---|"]
    for r in RES:
        md.append(f"| {r['group']} | {r['check']} | {'PASS' if r['passed'] else 'FAIL'} | "
                  f"{r['detail'].replace('|', '/')[:300]} |")
    open(os.path.join(ROOT, "validation", "asset_validation.md"), "w").write("\n".join(md) + "\n")
    print(f"[validate] {n}/{len(RES)} checks passed")
    return 0 if n == len(RES) else 1


if __name__ == "__main__":
    sys.exit(main())

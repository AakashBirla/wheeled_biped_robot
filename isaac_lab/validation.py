#!/usr/bin/env python3
"""
WB-8 runtime validation in Isaac Sim 6.2 / Isaac Lab 3.0 - the 14 asset checks.

    # Linux (from the Isaac Lab repo root, with its environment active)
    ./isaaclab.sh -p /path/to/wheeled_biped_robot/isaac_lab/validation.py
    # Windows 11
    isaaclab.bat -p C:\\path\\to\\wheeled_biped_robot\\isaac_lab\\validation.py
    # add  --viz kit  to watch it in the GUI (headless is the default in Isaac Lab 3.0)

Checks
   1 USD loads                    8 no disconnected links (FK of sim == CAD FK)
   2 robot spawns in the scene    9 wheel axes correct
   3 articulation initialises    10 collision geometry functional
   4 exactly 8 actuated DOF      11 ground contacts work (sum of wheel normal forces = m*g)
   5 joint names resolve         12 gravity behaves correctly
   6 joint limits valid          13 robot accepts safe test commands
   7 mass and inertia valid      14 IMU and joint-state outputs accessible

These are ASSET checks. They are not a claim of balancing performance. Checks 10, 11 and 14
hold the free robot upright with the classical LQR test controller (scripts/balance_controller.py),
because a wheeled biped cannot stand passively. Balance performance is reported separately by
scripts/test_articulation.py.

Results: validation/isaac_validation.json and .md
STATUS: written against the Isaac Lab 3.0.0 source (API verified). It was NOT executed on the
authoring machine (no NVIDIA GPU). Run it on the RTX 5090 workstation.
"""
from __future__ import annotations

import argparse
import math
import os
import sys

from isaaclab.app import add_launcher_args, launch_simulation

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, ROOT)

parser = argparse.ArgumentParser(description="WB-8 Isaac Lab runtime validation (14 checks)")
parser.add_argument("--num_envs", type=int, default=2)
add_launcher_args(parser)
args = parser.parse_args()

import numpy as np  # noqa: E402
import torch  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.scene import InteractiveScene  # noqa: E402
from isaaclab.sim import SimulationContext  # noqa: E402


def main():
    from pxr import Usd, UsdPhysics

    from isaac_lab import test_utils as U
    from isaac_lab.robot_cfg import BODY_NAMES, JOINT_ORDER, WB8_USD_PATH
    from isaac_lab.scene_cfg import FIXED_BASE_POS, WB8TestSceneCfg

    P = U.P
    R = U.Report("WB-8 Isaac Lab runtime validation (14 asset checks)")
    sim_cfg = sim_utils.SimulationCfg(dt=P.PHYSICS["sim_dt"], device=args.device, gravity=P.PHYSICS["gravity"])

    with launch_simulation(sim_cfg, args):
        sim = SimulationContext(sim_cfg)
        sim.set_camera_view([1.2, -1.2, 0.6], [0.0, 0.3, 0.15])
        dt = sim.get_physics_dt()

        # ---- 1. USD loads ------------------------------------------------------------------
        try:
            st = Usd.Stage.Open(WB8_USD_PATH)
            root = st.GetDefaultPrim()
            n_joints = sum(p.IsA(UsdPhysics.RevoluteJoint) for p in st.Traverse())
            ok = st is not None and root.HasAPI(UsdPhysics.ArticulationRootAPI) and n_joints == 8
            R.add("1 USD loads (defaultPrim with ArticulationRootAPI, 8 revolute joints)", ok,
                  path=WB8_USD_PATH, default_prim=str(root.GetPath()), revolute_joints=n_joints)
        except Exception as e:  # noqa: BLE001
            R.fail("1 USD loads", e)

        scene = InteractiveScene(WB8TestSceneCfg(num_envs=args.num_envs, env_spacing=2.0))
        sim.reset()
        robot, fixed = scene["robot"], scene["robot_fixed"]
        imu, pva, contacts = scene["imu"], scene["pva"], scene["contacts"]
        origins = scene.env_origins
        N = scene.num_envs

        # ---- 2. spawns ---------------------------------------------------------------------
        stage = sim.stage
        paths = [f"/World/envs/env_{i}/Robot/{b}" for i in range(N) for b in BODY_NAMES]
        missing = [p for p in paths if not stage.GetPrimAtPath(p).IsValid()]
        R.add("2 robot spawns in the scene (all link prims exist in every env)", not missing,
              envs=N, missing=missing[:4])

        # ---- 3. articulation initialises -----------------------------------------------------
        R.add("3 articulation initialises", robot.is_initialized and fixed.is_initialized and
              robot.num_instances == N, num_instances=robot.num_instances, fixed_base=fixed.is_fixed_base)

        # ---- 4. eight DOF -------------------------------------------------------------------
        R.add("4 exactly 8 actuated DOF", robot.num_joints == 8 and robot.num_bodies == 9,
              num_joints=robot.num_joints, num_bodies=robot.num_bodies)

        # ---- 5. joint names ---------------------------------------------------------------------
        jid, jnames = robot.find_joints(JOINT_ORDER, preserve_order=True)
        fid, _ = fixed.find_joints(JOINT_ORDER, preserve_order=True)
        bid = {n: i for i, n in enumerate(robot.body_names)}
        fbid = {n: i for i, n in enumerate(fixed.body_names)}
        R.add("5 joint and body names resolve", list(jnames) == JOINT_ORDER and set(robot.body_names) == set(BODY_NAMES),
              sim_joint_order=robot.joint_names, body_names=robot.body_names)
        leg_idx = [jid[JOINT_ORDER.index(j)] for j in P.LEG_JOINTS]
        whl_idx = [jid[JOINT_ORDER.index(j)] for j in P.WHEEL_JOINTS]
        f_leg_idx = [fid[JOINT_ORDER.index(j)] for j in P.LEG_JOINTS]
        f_whl_idx = [fid[JOINT_ORDER.index(j)] for j in P.WHEEL_JOINTS]

        # ---- 6. joint limits -------------------------------------------------------------------
        lim = U.t(robot.data.joint_pos_limits)[0]
        bad = []
        for k, j in enumerate(JOINT_ORDER):
            jd = next(x for x in P.JOINTS if x.name == j)
            lo, hi = lim[jid[k]]
            if jd.jtype == "revolute":
                if abs(lo - jd.lower) > 1e-3 or abs(hi - jd.upper) > 1e-3:
                    bad.append((j, float(lo), float(hi)))
            elif not (lo < -1e3 and hi > 1e3):
                bad.append((j, float(lo), float(hi)))
        vel_lim = U.t(robot.data.joint_vel_limits)[0][jid]
        eff_lim = U.t(robot.data.joint_effort_limits)[0][jid]
        R.add("6 joint limits valid (match robot_params; wheels unlimited)", not bad, mismatches=bad,
              vel_limits=np.round(vel_lim, 2), effort_limits=np.round(eff_lim, 2))

        # ---- 7. mass & inertia ---------------------------------------------------------------
        m_sim = U.t(robot.data.body_mass)[0]
        I_sim = U.t(robot.data.body_inertia)[0].reshape(-1, 3, 3)
        worst_m, worst_I, ok_pd = 0.0, 0.0, True
        for b in BODY_NAMES:
            ref = U.MASS_PROPS["links"][b]
            worst_m = max(worst_m, abs(m_sim[bid[b]] - ref["mass"]) / ref["mass"])
            Iref = np.array(ref["inertia"])
            Is = I_sim[bid[b]]
            ev = np.linalg.eigvalsh(0.5 * (Is + Is.T))
            ok_pd &= bool(np.all(ev > 0) and ev[0] + ev[1] >= ev[2] * (1 - 1e-6))
            worst_I = max(worst_I, np.abs(Is - Iref).max() / np.abs(Iref).max())
        R.add("7 mass & inertia valid (== CAD to 0.1 %, positive-definite, triangle inequality)",
              worst_m < 1e-3 and worst_I < 1e-3 and ok_pd, total_mass_kg=float(m_sim.sum()),
              cad_mass_kg=U.TOTAL_MASS, worst_mass_rel=worst_m, worst_inertia_rel=worst_I)

        # helpers -------------------------------------------------------------------------------
        def step(n=1):
            for _ in range(n):
                scene.write_data_to_sim()
                sim.step(render=False)
                scene.update(dt)

        stand_pos, stand_quat, pitch_eq = U.balanced_spawn(P.STAND_POSE)
        q_stand = torch.tensor([[P.STAND_POSE[j] for j in JOINT_ORDER]], device=sim.device).repeat(N, 1)
        q_leg_stand = torch.tensor([[P.STAND_POSE[j] for j in P.LEG_JOINTS]], device=sim.device).repeat(N, 1)
        leg_cols = [JOINT_ORDER.index(j) for j in P.LEG_JOINTS]

        def reset_free(height_offset=0.002, pos=None, quat=None):
            pose = torch.zeros(N, 7, device=sim.device)
            pose[:, :3] = torch.tensor(pos if pos is not None else stand_pos, device=sim.device,
                                       dtype=torch.float32) + origins
            pose[:, 2] += height_offset
            pose[:, 3:] = torch.tensor(quat if quat is not None else stand_quat, device=sim.device)
            robot.write_root_pose_to_sim_index(root_pose=pose)
            robot.write_root_velocity_to_sim_index(root_velocity=torch.zeros(N, 6, device=sim.device))
            robot.write_joint_position_to_sim_index(position=q_stand, joint_ids=jid)
            robot.write_joint_velocity_to_sim_index(velocity=torch.zeros_like(q_stand), joint_ids=jid)
            robot.reset()

        # free robot: wheels in pure effort mode for the balance controller
        robot.write_joint_stiffness_to_sim_index(stiffness=torch.zeros(N, 2, device=sim.device), joint_ids=whl_idx)
        robot.write_joint_damping_to_sim_index(damping=torch.zeros(N, 2, device=sim.device), joint_ids=whl_idx)
        loops = [U.BalanceLoop(P.STAND_POSE, dt) for _ in range(N)]

        def balance(n, v_cmd=0.0, yaw_cmd=0.0):
            for _ in range(n):
                quat = U.t(robot.data.root_quat_w)
                w_b = U.t(robot.data.root_ang_vel_b)
                wv = U.t(robot.data.joint_vel)[:, whl_idx]
                tau = torch.zeros(N, 2, device=sim.device)
                for i in range(N):
                    (tl, tr), _ = loops[i](quat[i], w_b[i], wv[i], v_cmd, yaw_cmd)
                    tau[i, 0], tau[i, 1] = tl, tr
                robot.actuators.target_command.set_position_index(value=q_leg_stand, joint_ids=leg_idx)
                robot.actuators.target_command.set_effort_index(value=tau, joint_ids=whl_idx)
                fixed.actuators.target_command.set_position_index(value=q_leg_stand, joint_ids=f_leg_idx)
                step()

        # ---- 8 & 9: kinematics on the fixed-base twin ----------------------------------------------
        rng = np.random.default_rng(0)
        worst_p, worst_R, worst_ax, axis_dirs = 0.0, 0.0, 0.0, []
        try:
            for trial in range(5):
                q = {}
                for j in P.JOINTS:
                    lo, hi = (j.lower, j.upper) if j.jtype == "revolute" else (-math.pi, math.pi)
                    q[j.name] = float(rng.uniform(lo + 0.05, hi - 0.05)) if j.jtype == "revolute" else \
                        float(rng.uniform(lo, hi))
                qv = torch.tensor([[q[j] for j in JOINT_ORDER]], device=sim.device).repeat(N, 1)
                fixed.write_joint_position_to_sim_index(position=qv, joint_ids=fid)
                fixed.write_joint_velocity_to_sim_index(velocity=torch.zeros_like(qv), joint_ids=fid)
                fixed.actuators.target_command.set_position_index(value=qv[:, leg_cols], joint_ids=f_leg_idx)
                fixed.actuators.target_command.set_velocity_index(value=torch.zeros(N, 2, device=sim.device),
                                                                  joint_ids=f_whl_idx)
                step(1)
                qs = U.t(fixed.data.joint_pos)[0][fid]
                qsim = {j: float(qs[k]) for k, j in enumerate(JOINT_ORDER)}
                bp = U.t(fixed.data.body_link_pose_w)[0]          # (B, 7) pos + quat xyzw
                org = U.t(origins)[0]
                T = U.expected_body_poses(qsim, np.array(FIXED_BASE_POS), (0, 0, 0, 1))
                for b in BODY_NAMES:
                    p = (bp[fbid[b], :3] - org) * 1e3
                    Rb = U.quat_xyzw_to_R(bp[fbid[b], 3:])
                    worst_p = max(worst_p, float(np.linalg.norm(p - T[b][:3, 3])))
                    worst_R = max(worst_R, float(np.abs(Rb - T[b][:3, :3]).max()))
                for side in ("left", "right"):
                    Rs = U.quat_xyzw_to_R(bp[fbid[f"{side}_shin_link"], 3:])
                    Rw = U.quat_xyzw_to_R(bp[fbid[f"{side}_wheel_link"], 3:])
                    qw = qsim[f"{side}_wheel_joint"]
                    Ry = np.array([[math.cos(qw), 0, math.sin(qw)], [0, 1, 0], [-math.sin(qw), 0, math.cos(qw)]])
                    worst_ax = max(worst_ax, float(np.abs(Rs.T @ Rw - Ry).max()))
                    axis_dirs.append((Rw @ np.array([0, 1.0, 0])).round(3).tolist())
            R.add("8 no disconnected links: every body pose == CAD FK (5 random configs)",
                  worst_p < 1.0 and worst_R < 2e-3, worst_pos_err_mm=worst_p, worst_rot_err=worst_R)
            same_dir = all(a[1] > 0.8 for a in axis_dirs)     # both wheels spin about +Y (not mirrored)
            R.add("9 wheel axes correct (R_shin^T R_wheel = Ry(q); both wheel axes point +Y in the base frame)",
                  worst_ax < 2e-3 and same_dir, worst_axis_err=worst_ax, wheel_axis_world=axis_dirs[:2])
        except Exception as e:  # noqa: BLE001
            R.fail("8/9 kinematic checks", e)

        # ---- 10, 11, 14: free robot standing on its wheels --------------------------------------
        try:
            reset_free()
            balance(int(2.0 / dt))
            z = U.t(robot.data.root_pos_w)[:, 2]
            bp = U.t(robot.data.body_link_pose_w)
            wheel_z = [float(bp[i, bid[f"{s}_wheel_link"], 2]) for i in range(N) for s in ("left", "right")]
            upright = all(abs(U.pitch_from_R(U.quat_xyzw_to_R(q)) - pitch_eq) < math.radians(10)
                          for q in U.t(robot.data.root_quat_w))
            n_col = sum(p.HasAPI(UsdPhysics.CollisionAPI) for p in Usd.PrimRange(stage.GetPrimAtPath(
                "/World/envs/env_0/Robot")))
            R.add("10 collision geometry functional (robot rests on its wheels, no ground penetration)",
                  upright and np.all(np.abs(z - stand_pos[2]) < 0.01) and
                  all(abs(w - U.WHEEL_R) < 0.004 for w in wheel_z),
                  collision_prims=n_col, base_z=z, expected_base_z=float(stand_pos[2]), wheel_centre_z=wheel_z[:2])

            F = U.t(contacts.data.net_forces_w)                     # (N, n_sensor_bodies, 3)
            names = contacts.body_names
            wheel_ids = [names.index(f"{s}_wheel_link") for s in ("left", "right")]
            fz_w = F[:, wheel_ids, 2].sum(axis=1)
            others = np.delete(F, wheel_ids, axis=1)
            mg = U.TOTAL_MASS * 9.81
            R.add("11 ground contacts work (sum wheel normal force = m*g, no other link touching)",
                  np.all(np.abs(fz_w - mg) / mg < 0.05) and np.abs(others).max() < 0.5,
                  wheel_fz_N=fz_w, weight_N=mg, max_other_link_force_N=float(np.abs(others).max()))

            acc = U.t(imu.data.lin_acc_b)
            gyr = U.t(imu.data.ang_vel_b)
            quat = U.t(pva.data.quat_w)
            jp = U.t(robot.data.joint_pos)
            jv = U.t(robot.data.joint_vel)
            ok14 = (acc.shape == (N, 3) and gyr.shape == (N, 3) and jp.shape == (N, 8) and jv.shape == (N, 8)
                    and np.all(np.isfinite(acc)) and np.all(np.abs(np.linalg.norm(acc, axis=1) - 9.81) < 0.5)
                    and np.all(np.linalg.norm(gyr, axis=1) < 0.2)
                    and np.all(np.abs(np.linalg.norm(quat, axis=1) - 1) < 1e-4))
            R.add("14 IMU and joint-state outputs accessible and physical (|acc|~g, gyro~0, unit quat)", ok14,
                  imu_acc=acc[0], imu_gyro=gyr[0], pva_quat_xyzw=quat[0], joint_pos=jp[0][jid],
                  projected_gravity=U.t(pva.data.projected_gravity_b)[0])
        except Exception as e:  # noqa: BLE001
            R.fail("10/11/14 standing checks", e)

        # ---- 12. gravity -----------------------------------------------------------------------
        try:
            reset_free(height_offset=1.0)
            step(2)
            v0 = U.t(robot.data.root_com_lin_vel_w)[:, 2].copy()
            n = int(0.15 / dt)
            for _ in range(n):
                robot.actuators.target_command.set_effort_index(value=torch.zeros(N, 2, device=sim.device),
                                                                joint_ids=whl_idx)
                step()
            v1 = U.t(robot.data.root_com_lin_vel_w)[:, 2]
            g_meas = (v1 - v0) / (n * dt)
            R.add("12 gravity behaves correctly (free-fall dv/dt of the root COM)", np.all(np.abs(g_meas + 9.81) < 0.1),
                  measured_m_s2=g_meas)
        except Exception as e:  # noqa: BLE001
            R.fail("12 gravity", e)

        # ---- 13. safe test commands (fixed-base twin) ------------------------------------------
        try:
            q0 = q_leg_stand
            fixed.write_joint_position_to_sim_index(position=q_stand, joint_ids=fid)
            fixed.write_joint_velocity_to_sim_index(velocity=torch.zeros_like(q_stand), joint_ids=fid)
            tgt = q0 + 0.05
            wv = torch.tensor([[2.0, -2.0]], device=sim.device).repeat(N, 1)
            for _ in range(int(1.0 / dt)):
                fixed.actuators.target_command.set_position_index(value=tgt, joint_ids=f_leg_idx)
                fixed.actuators.target_command.set_velocity_index(value=wv, joint_ids=f_whl_idx)
                step()
            q = U.t(fixed.data.joint_pos)[:, f_leg_idx]
            w = U.t(fixed.data.joint_vel)[:, f_whl_idx]
            tau = U.t(fixed.data.applied_torque)[:, fid]
            lim = np.array([P.WHEEL_ACT.peak_torque if "wheel" in j else P.LEG_ACT.peak_torque for j in JOINT_ORDER])
            ok13 = (np.abs(q - U.t(tgt)).max() < 0.04 and np.all(np.sign(w) == np.sign(U.t(wv))) and
                    np.all(np.abs(tau) <= lim[None] + 1e-3) and np.all(np.isfinite(q)))
            R.add("13 robot accepts safe test commands (+0.05 rad leg steps, +-2 rad/s wheels; torques within limits)",
                  ok13, max_pos_err_rad=float(np.abs(q - U.t(tgt)).max()), wheel_vel=w[0],
                  max_abs_torque=float(np.abs(tau).max()))
        except Exception as e:  # noqa: BLE001
            R.fail("13 safe test commands", e)

        R.write("isaac_validation", extra=dict(isaac_lab="3.0", physics_dt=dt, num_envs=N,
                                                device=str(sim.device)))


if __name__ == "__main__":
    main()

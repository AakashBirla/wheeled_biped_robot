#!/usr/bin/env python3
"""
WB-8 non-RL articulation test harness for Isaac Sim 6.2 / Isaac Lab 3.0.

    ./isaaclab.sh -p /path/to/wheeled_biped_robot/scripts/test_articulation.py            # headless
    ./isaaclab.sh -p /path/to/wheeled_biped_robot/scripts/test_articulation.py --viz kit  # watch it
    (Windows: isaaclab.bat -p ...)

Tests (requirement section 12):
  H1 standing configuration   free robot held upright for 5 s by the classical LQR test controller
  H2 crouched configuration   stand -> crouch -> stand while balancing (gain-scheduled LQR)
  H3 wheel rotation           fixed-base twin: both wheels +20 rad/s (velocity servo)
  H4 individual joint motion  fixed-base twin: each of the 6 leg joints stepped +0.3 rad in turn
  H5 differential wheels      fixed twin L +15 / R -15 rad/s; free robot yaw-rate command 1 rad/s
  H6 balance-related motion   drive 0.5 m/s, 0.8 N*s push recovery, hip-roll sway while balancing

The balance controller (scripts/balance_controller.py) is TEST EQUIPMENT ONLY. It shows that the
asset produces physically sensible balance dynamics. It is NOT the policy you will train. The same
controller passes the same tests in MuJoCo (validation/mujoco_report.md); compare the two reports.

Results: validation/isaac_articulation_tests.json|.md, validation/plots/isaac_articulation_tests.png
STATUS: written against the Isaac Lab 3.0.0 source (API verified) and NOT executed on the
authoring machine (no NVIDIA GPU).
"""
from __future__ import annotations

import argparse
import math
import os
import sys

from isaaclab.app import add_launcher_args, launch_simulation

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, ROOT)

parser = argparse.ArgumentParser(description="WB-8 non-RL articulation tests")
parser.add_argument("--skip_balance", action="store_true", help="run only the fixed-base tests")
add_launcher_args(parser)
args = parser.parse_args()

import numpy as np  # noqa: E402
import torch  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.scene import InteractiveScene  # noqa: E402
from isaaclab.sim import SimulationContext  # noqa: E402


def main():
    from isaac_lab import test_utils as U
    from isaac_lab.robot_cfg import JOINT_ORDER
    from isaac_lab.scene_cfg import WB8TestSceneCfg
    from balance_controller import WIPBalancer

    P = U.P
    R = U.Report("WB-8 Isaac Lab non-RL articulation tests")
    sim_cfg = sim_utils.SimulationCfg(dt=P.PHYSICS["sim_dt"], device=args.device, gravity=P.PHYSICS["gravity"])
    logs = {}

    with launch_simulation(sim_cfg, args):
        sim = SimulationContext(sim_cfg)
        sim.set_camera_view([1.0, -1.4, 0.5], [0.0, 0.3, 0.15])
        dt = sim.get_physics_dt()
        scene = InteractiveScene(WB8TestSceneCfg(num_envs=1, env_spacing=3.0))
        sim.reset()
        dev = sim.device
        robot, fixed = scene["robot"], scene["robot_fixed"]
        org = scene.env_origins

        jid, _ = robot.find_joints(JOINT_ORDER, preserve_order=True)
        fid, _ = fixed.find_joints(JOINT_ORDER, preserve_order=True)
        sel = lambda ids, names: [ids[JOINT_ORDER.index(j)] for j in names]  # noqa: E731
        leg, whl = sel(jid, P.LEG_JOINTS), sel(jid, P.WHEEL_JOINTS)
        fleg, fwhl = sel(fid, P.LEG_JOINTS), sel(fid, P.WHEEL_JOINTS)
        base_body = robot.find_bodies("base_link")[0]

        def vec(values):
            return torch.tensor([list(values)], device=dev, dtype=torch.float32)

        def step(n=1):
            for _ in range(n):
                scene.write_data_to_sim()
                sim.step()
                scene.update(dt)

        def leg_targets(pose):
            return vec(pose[j] for j in P.LEG_JOINTS)

        # =============================== fixed-base twin tests ===============================
        stand = dict(P.STAND_POSE)

        def hold_fixed(pose, wheel_vel=(0.0, 0.0), seconds=1.0):
            for _ in range(int(seconds / dt)):
                fixed.actuators.target_command.set_position_index(value=leg_targets(pose), joint_ids=fleg)
                fixed.actuators.target_command.set_velocity_index(value=vec(wheel_vel), joint_ids=fwhl)
                step()

        fixed.write_joint_position_to_sim_index(position=vec(stand[j] for j in JOINT_ORDER), joint_ids=fid)
        hold_fixed(stand, seconds=0.5)

        # H3 wheel rotation
        try:
            hold_fixed(stand, (20.0, 20.0), 1.5)
            w = U.t(fixed.data.joint_vel)[0][fwhl]
            # velocity servo: D_drive (w* - w) = viscous*w + Coulomb -> steady state slightly below 20
            D = P.GAINS["wheel_damping"]
            jw = next(j for j in P.JOINTS if j.name == "left_wheel_joint")
            w_ss = (D * 20.0 - jw.friction) / (D + jw.damping)
            R.add("H3 wheel rotation: both wheels +20 rad/s (fixed base)", np.all(np.abs(w - w_ss) < 0.1 * w_ss),
                  measured_rad_s=w, expected_steady_state_rad_s=w_ss)
        except Exception as e:  # noqa: BLE001
            R.fail("H3 wheel rotation", e)

        # H5a differential on the fixed base
        try:
            hold_fixed(stand, (15.0, -15.0), 1.5)
            w = U.t(fixed.data.joint_vel)[0][fwhl]
            R.add("H5a differential wheel motion (fixed base, L +15 / R -15 rad/s)",
                  w[0] > 12 and w[1] < -12, measured_rad_s=w)
            hold_fixed(stand, (0.0, 0.0), 1.0)
        except Exception as e:  # noqa: BLE001
            R.fail("H5a differential (fixed)", e)

        # H4 individual joint motion
        try:
            errs, track = {}, []
            for j in P.LEG_JOINTS:
                jd = next(x for x in P.JOINTS if x.name == j)
                tgt = dict(stand)
                tgt[j] = float(np.clip(stand[j] + 0.3, jd.lower + 0.05, jd.upper - 0.05))
                hold_fixed(tgt, seconds=1.0)
                q = U.t(fixed.data.joint_pos)[0][fid]
                errs[j] = float(abs(q[JOINT_ORDER.index(j)] - tgt[j]))
                others = max(abs(q[JOINT_ORDER.index(k)] - stand[k]) for k in P.LEG_JOINTS if k != j)
                track.append(others)
                hold_fixed(stand, seconds=0.6)
            R.add("H4 individual joint motion: each leg joint +0.3 rad step, error < 0.06 rad after 1 s",
                  max(errs.values()) < 0.06 and max(track) < 0.06, errors_rad=errs, max_coupled_motion_rad=max(track))
        except Exception as e:  # noqa: BLE001
            R.fail("H4 individual joint motion", e)

        # also confirm stand <-> crouch on the fixed base (pure kinematics + gravity load)
        try:
            hold_fixed(P.CROUCH_POSE, seconds=1.5)
            q = U.t(fixed.data.joint_pos)[0][fid]
            e_cr = max(abs(q[JOINT_ORDER.index(j)] - P.CROUCH_POSE[j]) for j in P.LEG_JOINTS)
            hold_fixed(stand, seconds=1.5)
            q = U.t(fixed.data.joint_pos)[0][fid]
            e_st = max(abs(q[JOINT_ORDER.index(j)] - stand[j]) for j in P.LEG_JOINTS)
            R.add("H2a stand/crouch poses reached on the fixed base", e_cr < 0.06 and e_st < 0.06,
                  crouch_err_rad=e_cr, stand_err_rad=e_st)
        except Exception as e:  # noqa: BLE001
            R.fail("H2a stand/crouch fixed", e)

        if args.skip_balance:
            R.write("isaac_articulation_tests")
            return

        # =============================== free robot: balance tests ===============================
        # wheels -> pure effort (the WIP controller computes torques)
        robot.write_joint_stiffness_to_sim_index(stiffness=torch.zeros(1, 2, device=dev), joint_ids=whl)
        robot.write_joint_damping_to_sim_index(damping=torch.zeros(1, 2, device=dev), joint_ids=whl)

        def reset_free(pose=stand):
            pos, quat, _ = U.balanced_spawn(pose)
            p = torch.zeros(1, 7, device=dev)
            p[0, :3] = torch.tensor(pos, device=dev, dtype=torch.float32) + org[0]
            p[0, 2] += 0.002
            p[0, 3:] = torch.tensor(quat, device=dev)
            robot.write_root_pose_to_sim_index(root_pose=p)
            robot.write_root_velocity_to_sim_index(root_velocity=torch.zeros(1, 6, device=dev))
            robot.write_joint_position_to_sim_index(position=vec(pose[j] for j in JOINT_ORDER), joint_ids=jid)
            robot.write_joint_velocity_to_sim_index(velocity=torch.zeros(1, 8, device=dev), joint_ids=jid)
            robot.reset()
            return U.BalanceLoop(pose, dt)

        def run(loop, seconds, profile, push=None, name=None):
            """profile(t) -> (leg_pose, v_cmd, yaw_cmd, K, pitch_eq or None)"""
            log = []
            for k in range(int(seconds / dt)):
                t_ = k * dt
                pose, v, wz, Kg, peq = profile(t_)
                if Kg is not None:
                    loop.ctrl.K = Kg
                    loop.ctrl.par["base_pitch_eq"] = peq
                (tl, tr), st = loop(U.t(robot.data.root_quat_w)[0], U.t(robot.data.root_ang_vel_b)[0],
                                    U.t(robot.data.joint_vel)[0][whl], v, wz)
                robot.actuators.target_command.set_position_index(value=leg_targets(pose), joint_ids=leg)
                robot.actuators.target_command.set_effort_index(value=vec((tl, tr)), joint_ids=whl)
                if push is not None:
                    f = push(t_)
                    robot.instantaneous_wrench_composer.set_forces_and_torques_index(
                        forces=torch.tensor([[[f, 0.0, 0.0]]], device=dev), body_ids=base_body, is_global=True)
                step()
                Rm = U.quat_xyzw_to_R(U.t(robot.data.root_quat_w)[0])
                log.append([t_, st["pitch"], U.t(robot.data.root_pos_w)[0][2], st["xdot"], st["yaw_rate"],
                            U.roll_from_R(Rm), tl, tr, U.t(robot.data.root_lin_vel_b)[0][0]])
            log = np.array(log)
            if name:
                logs[name] = log
            return log

        const = lambda pose, v=0.0, wz=0.0: (lambda t_: (pose, v, wz, None, None))  # noqa: E731
        _, _, peq_stand = U.balanced_spawn(stand)

        # H1 standing
        try:
            L = run(reset_free(), 5.0, const(stand), name="stand")
            tail = L[L[:, 0] > 2.0]
            exp_z = U.balanced_spawn(stand)[0][2]
            ok = np.abs(L[:, 1] - peq_stand).max() < math.radians(10) and abs(tail[:, 2].mean() - exp_z) < 0.01
            R.add("H1 standing configuration held 5 s (LQR test controller)", ok,
                  base_height_m=float(tail[:, 2].mean()), expected_m=float(exp_z),
                  pitch_std_deg=math.degrees(float(tail[:, 1].std())), peak_wheel_torque=float(np.abs(L[:, 6:]).max()))
        except Exception as e:  # noqa: BLE001
            R.fail("H1 standing", e)

        # H2 crouch while balancing (gain-scheduled)
        try:
            c_st, c_cr = WIPBalancer(stand), WIPBalancer(P.CROUCH_POSE)

            def crouch_profile(t_):
                a = 0.0 if t_ < 1.0 else (min(1.0, (t_ - 1.0) / 1.5) if t_ < 4.0 else max(0.0, 1.0 - (t_ - 4.0) / 1.5))
                s = a * a * (3 - 2 * a)
                pose = {j: (1 - s) * stand[j] + s * P.CROUCH_POSE[j] for j in JOINT_ORDER}
                return pose, 0.0, 0.0, (1 - s) * c_st.K + s * c_cr.K, \
                    (1 - s) * c_st.par["base_pitch_eq"] + s * c_cr.par["base_pitch_eq"]

            L = run(reset_free(), 7.0, crouch_profile, name="crouch")
            z_cr = float(L[np.argmin(np.abs(L[:, 0] - 3.5)), 2])
            exp_cr = U.balanced_spawn(P.CROUCH_POSE)[0][2]
            ok = np.abs(L[:, 1]).max() < math.radians(45) and abs(z_cr - exp_cr) < 0.015
            R.add("H2 crouched configuration reached and left while balancing", ok, base_height_crouch_m=z_cr,
                  expected_m=float(exp_cr), final_height_m=float(L[-1, 2]))
        except Exception as e:  # noqa: BLE001
            R.fail("H2 crouch while balancing", e)

        # H6a forward drive, H5b yaw
        try:
            prof = lambda t_: (stand, 0.5 if 1.0 <= t_ < 5.0 else 0.0, 1.0 if 5.0 <= t_ < 8.0 else 0.0,  # noqa: E731
                               None, None)
            L = run(reset_free(), 8.0, prof, name="drive")
            win = (L[:, 0] >= 3.0) & (L[:, 0] < 5.0)
            v = float(L[win, 3].mean())
            v_true = float(L[win, 8].mean())
            w = float(L[(L[:, 0] >= 6.5), 4].mean())
            R.add("H6a forward drive 0.5 m/s while balancing (odometry and true base velocity agree, +x)",
                  abs(v - 0.5) < 0.075 and abs(v_true - v) < 0.05, odometry_m_s=v, base_lin_vel_b_x=v_true)
            R.add("H5b differential steering while balancing: yaw-rate command 1 rad/s", abs(w - 1.0) < 0.15,
                  measured_rad_s=w)
        except Exception as e:  # noqa: BLE001
            R.fail("H6a/H5b drive & turn", e)

        # H6b push recovery
        try:
            L = run(reset_free(), 6.0, const(stand), push=lambda t_: 8.0 if 2.0 <= t_ < 2.1 else 0.0, name="push")
            peak = float(np.abs(L[:, 1] - peq_stand).max())
            final = float(abs(L[-1, 1] - L[L[:, 0] < 2.0][-1, 1]))
            R.add("H6b 0.8 N*s forward push recovered", peak < math.radians(25) and final < math.radians(2),
                  peak_dev_deg=math.degrees(peak), final_dev_deg=math.degrees(final))
        except Exception as e:  # noqa: BLE001
            R.fail("H6b push", e)

        # H6c hip-roll sway
        try:
            def roll_prof(t_):
                r = 0.10 * math.sin(2 * math.pi * 0.5 * t_) if t_ > 1.0 else 0.0
                return dict(stand, left_hip_roll_joint=r, right_hip_roll_joint=r), 0.0, 0.0, None, None
            L = run(reset_free(), 5.0, roll_prof, name="roll")
            amp = float(np.abs(L[:, 5]).max())
            R.add("H6c hip-roll actuation (+-0.10 rad, 0.5 Hz) while balancing -> body roll",
                  amp > math.radians(1.0) and abs(L[-1, 1] - peq_stand) < math.radians(10), body_roll_amp_deg=math.degrees(amp))
        except Exception as e:  # noqa: BLE001
            R.fail("H6c hip roll", e)

        R.write("isaac_articulation_tests", extra=dict(note="balance tests use the classical LQR test controller"))
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            fig, ax = plt.subplots(2, 3, figsize=(15, 7))
            for a, (k, col, lab) in zip(ax.flat, [("stand", 1, "pitch [rad]"), ("crouch", 2, "base z [m]"),
                                                 ("drive", 3, "v [m/s]"), ("drive", 4, "yaw rate [rad/s]"),
                                                 ("push", 1, "pitch [rad]"), ("roll", 5, "roll [rad]")]):
                if k in logs:
                    a.plot(logs[k][:, 0], logs[k][:, col])
                a.set_title(f"{k}: {lab}")
                a.grid(alpha=0.3)
            fig.tight_layout()
            os.makedirs(os.path.join(ROOT, "validation", "plots"), exist_ok=True)
            fig.savefig(os.path.join(ROOT, "validation", "plots", "isaac_articulation_tests.png"), dpi=100)
        except Exception as e:  # noqa: BLE001
            print("[plots] skipped:", e)


if __name__ == "__main__":
    main()

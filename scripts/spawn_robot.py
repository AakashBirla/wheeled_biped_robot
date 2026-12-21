#!/usr/bin/env python3
"""
Spawn WB-8 in Isaac Lab 3.0 and inspect its eight DOFs.

    ./isaaclab.sh -p /path/to/wheeled_biped_robot/scripts/spawn_robot.py --viz kit                  # 1 robot, GUI
    ./isaaclab.sh -p .../scripts/spawn_robot.py --viz kit --fixed_base --sweep                    # hang & sweep joints
    ./isaaclab.sh -p .../scripts/spawn_robot.py --num_envs 64 --steps 2000                       # headless batch
    ./isaaclab.sh -p .../scripts/spawn_robot.py --viz kit --balance                              # stand on wheels (LQR test ctrl)
    (Windows 11: isaaclab.bat -p ...)

  --usd PATH  spawns a different USD instead, e.g. one converted with scripts/import_usd.py.
  Without --balance or --fixed_base the free robot is passive: it will fall over. A wheeled biped
  cannot stand without a controller, and that is expected behaviour.
STATUS: written against the Isaac Lab 3.0.0 source (API verified). NOT executed on the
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

parser = argparse.ArgumentParser(description="Spawn and inspect the WB-8 wheeled biped")
parser.add_argument("--num_envs", type=int, default=1)
parser.add_argument("--fixed_base", action="store_true", help="fix base_link in the air")
parser.add_argument("--sweep", action="store_true", help="sinusoidal sweep of all 8 joints (with --fixed_base)")
parser.add_argument("--balance", action="store_true", help="stand on the wheels with the LQR test controller")
parser.add_argument("--dcmotor", action="store_true", help="use the DC-motor actuator model")
parser.add_argument("--usd", type=str, default=None, help="alternative USD file")
parser.add_argument("--steps", type=int, default=0, help="number of physics steps (0 = until window closed)")
add_launcher_args(parser)
args = parser.parse_args()

import torch  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.scene import InteractiveScene  # noqa: E402
from isaaclab.sim import SimulationContext  # noqa: E402


def main():
    from isaac_lab import test_utils as U
    from isaac_lab.robot_cfg import JOINT_ORDER, WB8_CFG, WB8_DCMOTOR_CFG
    from isaac_lab.scene_cfg import WB8SceneCfg

    P = U.P
    base = WB8_DCMOTOR_CFG if args.dcmotor else WB8_CFG
    spawn = base.spawn
    if args.usd:
        spawn = spawn.replace(usd_path=os.path.abspath(args.usd))
    init = base.init_state
    if args.fixed_base:
        spawn = spawn.replace(fix_root_link=True)
        init = init.replace(pos=(0.0, 0.0, 0.6))
    elif args.balance:
        pos, quat, _ = U.balanced_spawn(P.STAND_POSE)
        init = init.replace(pos=(float(pos[0]), float(pos[1]), float(pos[2]) + 0.002), rot=tuple(quat))
    scene_cfg = WB8SceneCfg(num_envs=args.num_envs, env_spacing=1.0)
    scene_cfg.robot = base.replace(prim_path="{ENV_REGEX_NS}/Robot", spawn=spawn, init_state=init)

    sim_cfg = sim_utils.SimulationCfg(dt=P.PHYSICS["sim_dt"], device=args.device, gravity=P.PHYSICS["gravity"])
    with launch_simulation(sim_cfg, args):
        sim = SimulationContext(sim_cfg)
        sim.set_camera_view([0.9, -0.9, 0.5], [0.0, 0.0, 0.15])
        scene = InteractiveScene(scene_cfg)
        sim.reset()
        robot = scene["robot"]
        dt = sim.get_physics_dt()
        N, dev = scene.num_envs, sim.device

        # ---------------- inspection printout ----------------
        jid, jn = robot.find_joints(JOINT_ORDER, preserve_order=True)
        lim = U.t(robot.data.joint_pos_limits)[0]
        vlim = U.t(robot.data.joint_vel_limits)[0]
        elim = U.t(robot.data.joint_effort_limits)[0]
        print("\n================ WB-8 articulation ================")
        print(f"envs={N}  joints={robot.num_joints}  bodies={robot.num_bodies}  fixed_base={robot.is_fixed_base}")
        print(f"sim joint order : {robot.joint_names}")
        print(f"bodies          : {robot.body_names}")
        print(f"{'joint (canonical order)':24s} {'sim idx':>7s} {'lower':>8s} {'upper':>8s} {'vel lim':>8s} {'eff lim':>8s}")
        for k, j in enumerate(jn):
            i = jid[k]
            print(f"{j:24s} {i:7d} {lim[i, 0]:8.3f} {lim[i, 1]:8.3f} {vlim[i]:8.2f} {elim[i]:8.2f}")
        m = U.t(robot.data.body_mass)[0]
        print("masses [kg]     :", {b: round(float(m[i]), 4) for i, b in enumerate(robot.body_names)},
              f" total={m.sum():.3f}")
        print("actuator groups :", list(robot.actuators.keys()) if hasattr(robot.actuators, "keys") else robot.actuators)
        print("===================================================\n")

        leg = [jid[JOINT_ORDER.index(j)] for j in P.LEG_JOINTS]
        whl = [jid[JOINT_ORDER.index(j)] for j in P.WHEEL_JOINTS]
        q_leg = torch.tensor([[P.STAND_POSE[j] for j in P.LEG_JOINTS]], device=dev).repeat(N, 1)
        loops = None
        if args.balance and not args.fixed_base:
            robot.write_joint_stiffness_to_sim_index(stiffness=torch.zeros(N, 2, device=dev), joint_ids=whl)
            robot.write_joint_damping_to_sim_index(damping=torch.zeros(N, 2, device=dev), joint_ids=whl)
            loops = [U.BalanceLoop(P.STAND_POSE, dt) for _ in range(N)]

        k = 0
        while sim.is_running() and (args.steps == 0 or k < args.steps):
            t = k * dt
            tgt = q_leg.clone()
            wheel_cmd = torch.zeros(N, 2, device=dev)
            if args.sweep:
                for c, j in enumerate(P.LEG_JOINTS):
                    jd = next(x for x in P.JOINTS if x.name == j)
                    mid, amp = 0.5 * (jd.lower + jd.upper), 0.4 * (jd.upper - jd.lower)
                    tgt[:, c] = mid + amp * math.sin(2 * math.pi * 0.25 * t + c)
                wheel_cmd[:] = torch.tensor([10.0 * math.sin(0.5 * t), -10.0 * math.sin(0.5 * t)], device=dev)
            robot.actuators.target_command.set_position_index(value=tgt, joint_ids=leg)
            if loops is not None:
                quat = U.t(robot.data.root_quat_w)
                wb = U.t(robot.data.root_ang_vel_b)
                wv = U.t(robot.data.joint_vel)[:, whl]
                for i in range(N):
                    (tl, tr), _ = loops[i](quat[i], wb[i], wv[i])
                    wheel_cmd[i, 0], wheel_cmd[i, 1] = tl, tr
                robot.actuators.target_command.set_effort_index(value=wheel_cmd, joint_ids=whl)
            else:
                robot.actuators.target_command.set_velocity_index(value=wheel_cmd, joint_ids=whl)
            scene.write_data_to_sim()
            sim.step()
            scene.update(dt)
            if k % 200 == 0:
                q = U.t(robot.data.joint_pos)[0][jid]
                print(f"t={t:6.2f}s base_z={U.t(robot.data.root_pos_w)[0][2]:.3f} m  q=" +
                      " ".join(f"{v:+.2f}" for v in q))
            k += 1


if __name__ == "__main__":
    main()

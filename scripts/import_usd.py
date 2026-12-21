#!/usr/bin/env python3
"""
Convert urdf/wheeled_biped_isaac.urdf to USD INSIDE Isaac Sim 6.2 / Isaac Lab 3.0 with
NVIDIA's own URDF importer, as an alternative to the pre-built usd/wheeled_biped.usd
(which is authored with OpenUSD by scripts/generate_usd.py).

Run from the Isaac Lab root (so `isaaclab.sh` / `isaaclab.bat` resolve), e.g.

  Linux  : ./isaaclab.sh -p /path/to/wheeled_biped_robot/scripts/import_usd.py
  Windows: isaaclab.bat -p C:\\path\\to\\wheeled_biped_robot\\scripts\\import_usd.py

Add `--viz kit` to open the GUI and inspect the result.

Output: usd/converted/wheeled_biped_isaac/wheeled_biped_isaac.usda (+ payloads/), instanceable.
Equivalent CLI (Isaac Lab tool):
  ./isaaclab.sh -p scripts/tools/convert_urdf.py <repo>/urdf/wheeled_biped_isaac.urdf <repo>/usd/converted \
      --joint_stiffness 40 --joint_damping 1.0 --joint_target_type position
"""
from __future__ import annotations

import argparse
import os
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))

from isaaclab.app import add_launcher_args, launch_simulation  # noqa: E402

parser = argparse.ArgumentParser(description="Convert WB-8 URDF to USD with the Isaac Sim URDF importer.")
parser.add_argument("--urdf", default=os.path.join(ROOT, "urdf", "wheeled_biped_isaac.urdf"))
parser.add_argument("--out", default=os.path.join(ROOT, "usd", "converted"))
add_launcher_args(parser)
args = parser.parse_args()

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.sim.converters import UrdfConverter, UrdfConverterCfg  # noqa: E402

sys.path.insert(0, os.path.join(ROOT, "cad", "parameters"))
import robot_params as P  # noqa: E402


def main():
    with launch_simulation(sim_utils.SimulationCfg(device="cpu"), args):
        cfg = UrdfConverterCfg(
            asset_path=args.urdf,
            usd_dir=args.out,
            fix_base=False,
            merge_fixed_joints=True,
            self_collision=True,
            collision_type="Convex Hull",
            robot_type="Wheeled",
            force_usd_conversion=True,
            joint_drive=UrdfConverterCfg.JointDriveCfg(
                drive_type="force",
                # non-overlapping regexes; for velocity targets the importer uses `stiffness` as
                # the velocity gain and forces damping to 0 (Isaac Lab 3.0 UrdfConverterCfg doc).
                target_type={".*_wheel_joint": "velocity", ".*_(hip_roll|hip_pitch|knee)_joint": "position"},
                gains=UrdfConverterCfg.JointDriveCfg.PDGainsCfg(
                    stiffness={".*_wheel_joint": P.GAINS["wheel_damping"],
                               ".*_(hip_roll|hip_pitch|knee)_joint": P.GAINS["leg_stiffness"]},
                    damping={".*_wheel_joint": 0.0,
                             ".*_(hip_roll|hip_pitch|knee)_joint": P.GAINS["leg_damping"]},
                ),
            ),
        )
        conv = UrdfConverter(cfg)
        print(f"[import_usd] URDF : {args.urdf}")
        print(f"[import_usd] USD  : {conv.usd_path}")


if __name__ == "__main__":
    main()

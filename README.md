# WB-8: 8-DOF wheeled bipedal robot (30 cm), Isaac Sim 6.2 / Isaac Lab 3.0 ready

A wheel-legged self-balancing robot reverse-engineered from `Video-34456.mp4`. The package holds a parametric CAD model, URDF/Xacro/ros2_control, USD, an Isaac Lab integration and an electronics design, plus offline validation and documentation. Everything is generated from one parameter file: `cad/parameters/robot_params.py`.

| | |
|---|---|
| Standing height | **300.1 mm** (level base; 301.1 mm at the +3.27° balance pitch). Crouch 216.7 mm. |
| Mass | **4.372 kg** (CAD-integrated, 144 parts) |
| DOF | **8**: per side, hip roll, hip pitch, knee (revolute) + wheel (continuous) |
| Actuators | 6× Damiao DM-J4310-2EC V1.1 (legs, 7 N·m peak), 2× DM-J3507-2EC (wheels, 3 N·m peak) |
| Compute | Raspberry Pi 5 (policy) + Teensy 4.1 (500 Hz real-time, 2× CAN) + BMI088 IMU |
| Power | 6S1P Molicel P28A, charged to 24.0 V; 121–148 min estimated runtime |
| BOM | ₹1,70,184 (India-sourced where possible) |

Labels used throughout:
- **[VID]** measured from the video;
- **[DS]** datasheet;
- **[ASM]** engineering assumption;
- **UNVERIFIED** could not be confirmed.

## Status: what is verified and what is not

| Item | Status |
|---|---|
| CAD → STEP (74 parts + 4 assemblies), STL visual (83) + collision (9), mass properties | **Generated + verified.** OCC vs trimesh inertia ≤ 0.28 %; meshes watertight. |
| URDF / Xacro / ros2_control | **Verified:** `check_urdf` passes; xacro output equals the URDF; ROS 2 Jazzy mock launch activates 3 controllers. |
| USD (`.usda` + binary `.usd`) + test scene | **Verified offline with OpenUSD:** 28/28 asset checks (`validation/asset_validation.md`) |
| Dynamics, 14 tests in MuJoCo (stand, crouch, push, drive, yaw, roll, wheels, limits, IMU) | **Executed: 14/14 PASS** (`validation/mujoco_report.md`) |
| Isaac-side helper maths (quaternions, FK, balance loop) | **Executed:** `scripts/selftest_isaac_utils.py` passes |
| Drawings, BOM.xlsx, wiring and power PDFs, motor sizing | **Generated + checked** (BOM formulas re-evaluated, layouts inspected) |
| `isaac_lab/*.py`, `scripts/{spawn_robot,test_articulation,run_env,import_usd}.py`, `isaac_lab/validation.py` | **Written against the Isaac Lab 3.0.0 source; NOT EXECUTED.** The build machine has no NVIDIA GPU. Run §Quick start step 2 on your workstation. |
| Hardware | Not built. UNVERIFIED items: actuator bolt PCDs, driver absolute-max voltage, rotor inertia, BMS / anti-spark switch models, printed-part densities. See `engineering/`. |

**Asset validation is not balance performance.** The LQR controller in the tests is a test fixture, not the product. The RL algorithm is deliberately not included.

## Quick start

1. **Install Isaac Lab 3.0 + Isaac Sim 6.2** (Windows 11 or Ubuntu): see [docs/isaac_setup.md](docs/isaac_setup.md).
2. **Validate on your GPU:**
   ```bash
   ./isaaclab.sh -p <WB8>/isaac_lab/validation.py              # 14 checks -> validation/isaac_validation.md
   ./isaaclab.sh -p <WB8>/scripts/test_articulation.py         # non-RL motion harness
   ./isaaclab.sh -p <WB8>/scripts/spawn_robot.py --viz kit --balance
   ```
3. **Start RL:**
   - gym id `WB8-Direct-v0`;
   - action 8, policy observations 31, critic observations 48 (tables in [docs/isaac_setup.md](docs/isaac_setup.md) §6–8);
   - write `_get_rewards` and plug in your learner.

Without Isaac Lab, open `usd/wb8_test_scene.usda` directly in Isaac Sim.

## Package map

```
cad/parameters/robot_params.py   single source of truth (geometry, joints, actuators, materials, physics, gains)
cad/source/wb8_cad.py            CadQuery part library;  cad/step_parts/, cad/assembly/  STEP outputs
cad/drawings/                    GA (front/side/top/iso, dimensioned), exploded, leg detail, 28 part sheets
meshes/visual|collision/         STL per link + per component
urdf/                            wheeled_biped.urdf (ROS), wheeled_biped_isaac.urdf, *.xacro
config/, launch/, package.xml    ROS 2 package `wheeled_biped_description` (RViz + mock ros2_control)
usd/                             wheeled_biped.usd(a), wb8_test_scene.usda
isaac_lab/                       robot_cfg, actuator_cfg, scene_cfg, environment_cfg (DirectRLEnv), interfaces, validation
scripts/                         generators, validators, Isaac runners, build_all.sh
engineering/                     mechanical, dimensions, mass properties, motor sizing, dynamics, electrical
electronics/                     BOM.xlsx, wiring_diagram.pdf, power_architecture.pdf, datasheets/
validation/                      reports (asset, MuJoCo, summary), plots, MJCF
docs/                            video analysis, Isaac setup, model formats, assembly, safety
reference/frames/                frames extracted from the video
```

## Documentation index

| # | Topic | Where |
|---|---|---|
| 1 | System architecture | [engineering/mechanical_design.md](engineering/mechanical_design.md) §1, [engineering/electrical.md](engineering/electrical.md) §1 |
| 2 | DOF distribution | [engineering/mechanical_design.md](engineering/mechanical_design.md) §2, [docs/video_analysis.md](docs/video_analysis.md) |
| 3 | Mechanical design | [engineering/mechanical_design.md](engineering/mechanical_design.md), `cad/drawings/` |
| 4 | Dimension tables | [engineering/dimensions.md](engineering/dimensions.md) |
| 5 | Materials | [engineering/mechanical_design.md](engineering/mechanical_design.md) §4, `cad/assembly/parts_list.csv` |
| 6 | Actuator sizing | [engineering/motor_sizing.md](engineering/motor_sizing.md) |
| 7 | Electronics selection | [engineering/electrical.md](engineering/electrical.md), [electronics/datasheets/README.md](electronics/datasheets/README.md) |
| 8 | Wiring | `electronics/wiring_diagram.pdf`, [engineering/electrical.md](engineering/electrical.md) |
| 9 | Power budget | `electronics/power_architecture.pdf`, [engineering/motor_sizing.md](engineering/motor_sizing.md), [engineering/electrical.md](engineering/electrical.md) |
| 10 | Mass properties | [engineering/mass_properties.md](engineering/mass_properties.md) |
| 11 | Dynamic model | [engineering/dynamics.md](engineering/dynamics.md) |
| 12 | URDF structure | [docs/model_formats.md](docs/model_formats.md) §1 |
| 13 | USD configuration | [docs/model_formats.md](docs/model_formats.md) §2 |
| 14 | Isaac Lab integration | [docs/isaac_setup.md](docs/isaac_setup.md) |
| 15 | Simulation validation results | [validation/VALIDATION_SUMMARY.md](validation/VALIDATION_SUMMARY.md) |
| 16 | Hardware assembly | [docs/assembly.md](docs/assembly.md) |
| 17 | BOM | `electronics/BOM.xlsx` |
| 18 | Safety | [docs/safety.md](docs/safety.md) |

## Toolchain (to regenerate everything)

```bash
conda create -n wbr python=3.11 && conda activate wbr
pip install cadquery trimesh manifold3d rtree networkx lxml python-fcl usd-core mujoco numpy scipy matplotlib pyyaml openpyxl
source /opt/ros/jazzy/setup.bash      # optional: enables check_urdf / xacro checks
bash scripts/build_all.sh             # CAD -> URDF -> USD -> sizing -> BOM/PDFs -> drawings -> validation -> docs
```

To change the robot, edit `robot_params.py` and rerun `build_all.sh`. The CAD, URDF, USD, MJCF, Isaac configs and docs all update together, and the validators fail if they drift apart.

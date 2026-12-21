# Mechanical design

The CAD source is `cad/source/wb8_cad.py` (CadQuery, parametric) and every dimension comes from `cad/parameters/robot_params.py`. Exports:
- STEP per part: `cad/step_parts/`
- posed STEP assemblies: `cad/assembly/wb8_assembly_{zero,stand,crouch,fold}.step`
- STL per component and per link: `meshes/visual`
- primitive collision STL per link: `meshes/collision`
- drawings: `cad/drawings/`

Dimension tables are in `dimensions.md` and mass data in `mass_properties.md`.

## 1. Architecture

```
                         ┌───────────────── base_link (torso) ─────────────────┐
                         │ Al side plates + floor, PETG-CF hoop, battery box,   │
                         │ trays (Teensy, CAN, IMU / Pi 5), PDB, BMS, e-stop    │
                         │ + both HIP-ROLL actuators (stators on rear mounts)   │
                         └──────────┬───────────────────────────────┬──────────┘
                     left_hip_roll (X)                       right_hip_roll (X)
                         left_hip_link                          right_hip_link
               (roll output bracket + stub axle in 6801 + HIP-PITCH actuator stator)
                     left_hip_pitch (Y)                      right_hip_pitch (Y)
                         left_thigh_link                        right_thigh_link
                   (Al thigh plate + KNEE actuator stator, inboard)
                       left_knee (Y)                             right_knee (Y)
                         left_shin_link                         right_shin_link
                   (Al shin plate + WHEEL actuator DM-J3507 stator)
                      left_wheel (Y, ∞)                         right_wheel (Y, ∞)
                         left_wheel_link                        right_wheel_link
```

The actuator layout follows the "stator on the parent, rotor on the child" rule. Every actuator body belongs to the parent link of its joint, so the reflected rotor inertia is modelled as joint armature.

| Actuator | Rides on link | Drives |
|---|---|---|
| 2× hip roll (DM-J4310) | base_link | hip_link |
| 2× hip pitch (DM-J4310) | hip_link | thigh_link |
| 2× knee (DM-J4310) | thigh_link | shin_link |
| 2× wheel (DM-J3507) | shin_link | wheel_link |

## 2. DOF distribution

8 actuated DOF: 2 continuous wheel joints and 6 revolute leg joints (hip roll, hip pitch and knee per side). The rationale per joint is in `docs/video_analysis.md` §5.
- The sagittal pair (hip pitch + knee) gives a 2-link leg. Its planar workspace sets base height (117–235 mm hip-axis height) and the fore/aft wheel offset independently.
- In the nominal poses the wheel sits directly under the hip: q_knee = −2·q_hip_pitch, which gives **zero fore/aft offset**.
- The hip roll gives lateral leg splay (±0.42 rad outward / 0.12 rad inward). Uses: roll-plane balance on slopes, wider stance, body-roll tilt during turns.

## 3. Structure and load path

| Item | Material / process | Notes |
|---|---|---|
| Chassis side plates (2), floor, front crossmember | Al 6061-T6, 3–4 mm, CNC / laser + pocketing | primary load path: roll mounts → side plates → floor → battery box |
| Hip-roll motor mounts (rear) | Al 6061-T6, 6 mm CNC | the actuator stator bolts on PCD 44 mm (4× M3) **[ASM, verify against Damiao drawing]** |
| Hip-roll front bearing supports | Al 6061-T6 CNC, 6801-2RS (12 × 21 × 5) | second bearing of the roll axis; the Ø12 stub axle of the hip bracket rides in it |
| Hip bracket (per side) | Al 6061-T6 CNC: disk R27 + two plates | connects the roll output flange to the hip-pitch actuator stator |
| Thigh / shin plates | Al 6061-T6 8 mm / 7 mm, pocketed slot plates | 100 mm between axes; lightening holes sized for ≥ 4 mm webs |
| Torso hoop shell | PETG-CF FDM, 3 perimeters, 25 % gyroid | **non-structural**: electronics guard, e-stop + front-panel mount |
| Battery enclosure | PETG-CF FDM, 2 mm walls | open top to the floor plate; captures 6× 18650 |
| Electronics trays | G10/FR4 3 mm | lower: Teensy carrier, 2× CAN transceiver, IMU on bracket; upper: Raspberry Pi 5 |
| Wheels | PA12 rim (SLS / MJF), TPU 95A tyre | Ø70 × 28; 5-spoke rim; tyre printed or cast |
| Joint covers, cable clips | PETG FDM | cosmetic / harness retention |

**Strength check:**
- Worst static joint load: knee 1.66 N·m at deep crouch; peak case 3.3 N·m (`motor_sizing.md` §5).
- With an 8 mm 6061 thigh plate, section 23 × 8 mm at the knee boss: σ = M/W = 3.3 / (8·23²/6·1e-9) ≈ 4.7 MPa. Against 276 MPa yield that is a factor of safety > 50. Aluminium is chosen for stiffness and the bolt bearing area, not for strength.
- **Bolted joints:** M3 A2-70 SHCS into the actuator threads. Torque 0.9 N·m with Loctite 243. For plastic parts, use heat-set brass inserts.
- **Actuator bolt circles** (PCD 32 × 6 output, PCD 44 × 4 stator) are taken from typical DM-J4310 drawings. They are marked **[ASM]**: verify them against the Damiao 2-D drawing before machining.

## 4. Materials

| Material | Density used | Basis | Where |
|---|---|---|---|
| Al 6061-T6 | 2700 kg/m³ | handbook | chassis, hip brackets, thigh / shin plates |
| G10 / FR4 | 1850 kg/m³ | handbook | electronics trays |
| PETG-CF (printed) | 585 kg/m³ effective | **[ASM]** 3 perimeters + 25 % infill of 1.30 g/cm³ filament | hoop, battery box |
| PETG (printed) | 570 kg/m³ effective | **[ASM]** | covers, clips |
| TPU 95A | 1200 kg/m³ | supplier typical | tyres |
| PA12 (SLS) | 1010 kg/m³ | supplier typical | rims |
| Steel | 7850 kg/m³ | handbook | stub axles, wheel bolt |

**Purchased parts** (actuators, cells, boards, bearings) use datasheet masses **[DS]**. Weigh every printed part and update `MATERIALS` / `mass_override` in the CAD source. The regeneration script propagates the change to the URDF, USD, sizing and docs.

## 5. Joint ranges and clearances

| Joint | Range [rad] | Limiting feature |
|---|---|---|
| Hip roll (left) | −0.12 … +0.42 | inward: thigh vs chassis side plate; outward: harness slack + roll actuator flange clearance |
| Hip pitch | −1.75 … +0.85 | forward: thigh vs front crossmember (fold); backward: thigh vs rear roll actuator |
| Knee | 0 … 2.45 | straight-leg singularity at 0; wheel vs thigh at 2.45 |
| Wheel | continuous | — |

These are box limits, so some joint *combinations* still self-collide. The sweep in `validation/asset_validation.md` finds contacts only when:
- (a) the thigh is swung back (hip pitch > 0) with the knee strongly flexed, so the shin or wheel reaches the rear chassis, or
- (b) hip pitch ≤ −1.65 with knee ≥ 2.3, where the wheel touches the front chassis.

`validation/plots/self_collision_map.png` plots both regions. Stand, crouch and fold are all clear. **Self-collision is enabled** in the USD, the Isaac Lab cfg and the MJCF, so a policy cannot exploit interpenetration. The firmware should also enforce the coupled limit (see `safety.md`).

## 6. Cable routing

- Each leg carries one 4-wire harness (24 V, GND, CAN_H, CAN_L) daisy-chained hip roll → hip pitch → knee → wheel. The harness runs along the thigh and shin plates in printed clips (`*_cable_clip`), with a service loop at each joint.
- Bend allowance per joint is ≥ 3× the joint range at the loop radius (≥ 25 mm). Use silicone-insulated 20 AWG and twisted pairs for CAN.
- No slip ring is needed: every joint is range-limited except the wheels, and the wheel motor's cable leaves from the stator (shin) side.

## 7. Known limitations and possible improvements

1. **No statically stable drive mode.** Fold is a balancing pose. Adding a skid or caster under the battery box would let the robot rest folded. It is not added here because the video shows none and it would alter the contact model.
2. **Hip roll actuators at the rear** move the COM 7 mm behind the axle in a level stand. The controller balances at +3.3° base pitch, which is harmless and documented.
3. **Printed parts' effective density** is an assumption. Weigh and update.
4. **Actuator interface dimensions** need checking against the manufacturer drawing before machining.

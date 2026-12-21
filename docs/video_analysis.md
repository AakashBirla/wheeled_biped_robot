# Reference video analysis: `Video-34456.mp4`

**Source clip:**
- 21.2 s, 30 fps (636 frames), 720 × 1280 portrait.
- Indoor, on a wooden floor, with on-screen captions ("Benefits of simulating before deploying to your robot?", "You don't destroy your robot before it gets a chance to get on its feet").

**Method:**
- Every 12th frame was extracted with OpenCV into contact sheets (`reference/frames/sheet_0..4.jpg`; the frames themselves are in `reference/frames/sampled/`).
- Detail crops of the folded and standing states were taken (`detail_a.jpg`, `detail_b.jpg`).
- Proportions were read with grid overlays (`grid270.jpg`, `grid580.jpg`).
- No camera calibration is available, and perspective varies through the clip. **Every length below is a ratio, not a measurement.** Absolute sizes come only from the requirement that the robot stands **300 mm** tall.

## 1. Observations: what the video shows

| # | Observation | Frames |
|---|---|---|
| O1 | Two-wheeled robot with **two legs, each ending in one wheel**. No feet, casters or third ground contact in the standing phase. | 560–636 |
| O2 | The torso is built around a **vertical ring / "halo" hoop** lying in the sagittal plane. Electronics (boards, wiring, a small SBC-like board) are exposed inside and around it. | 0–636 |
| O3 | A **front panel on the hoop** carries a small camera-like module and a **red sensor board** (two small lenses, red PCB). | 72–132, 576–624 |
| O4 | A **rectangular box under the torso**, between the legs (battery-box-like). | 72–132 |
| O5 | **Black cylinders mounted laterally** at the hip, one per side, axis left–right. A grey link is bolted to each on a multi-bolt flange (6 bolts visible on the outer face). | 0–60 |
| O6 | **Cyan cylinders** sit close to the body centre, one per side. In the front views their round faces point forward, so their axes run roughly fore–aft. | 72–132, 576–624 |
| O7 | Each leg has a **mid-leg joint** (knee) with a black housing. A small light/LED is visible on one leg. | 560–636 |
| O8 | The distal segment ends in a **hub housing with the wheel mounted outboard**. One leg's distal segment is cyan and the other black: mixed print colours. | 560–636 |
| O9 | **Two configurations:** (a) a **folded "drive" mode** — low, legs folded forward along the body, robot drives on its wheels; (b) an **upright standing mode** — knee-forward legs, torso high, balancing on two wheels. The clip shows the transition from (a) to (b). | 0–200 vs 560–636 |
| O10 | In standing mode the **wheel stance is wide**, about the hoop width plus both actuators. The wheels are roughly under the hips with a small fore/aft offset. | 576–624 |
| O11 | Tyres are black rubber with a tread pattern and printed lettering; the hubs are black. | 0–60 |

## 2. Proportions extracted (ratios to standing height H)

| Quantity | Estimate from video | WB-8 (H = 300 mm) | Basis |
|---|---|---|---|
| Wheel diameter | ≈ 0.22 H | 70 mm = 0.233 H | visual estimate [VID] |
| Hip-axis height (standing) | ≈ 0.67 H | 200 mm = 0.667 H | visual estimate [VID] |
| Track width (wheel centres) | ≈ 0.6 H | 198 mm = 0.66 H | visual estimate [VID], widened slightly for roll stability |
| Thigh ≈ shin | ratio ≈ 1 | 100 / 100 mm | [VID] + [ASM] |
| Hoop outer diameter | ≈ 0.45–0.5 H | 140 mm = 0.47 H | [VID] |

The uncertainty of each ratio is roughly ±15 % (perspective, motion blur and the lack of a scale reference in the frame).

## 3. Interpretations and assumptions

| # | Assumption | Why | Risk |
|---|---|---|---|
| A1 | The black lateral cylinders (O5) are the **hip-pitch actuators**. | Axis left–right and directly at the hip; the thigh is bolted to their output flange. | Low |
| A2 | The cyan cylinders (O6) are the **hip-roll actuators** (axis fore–aft). | Orientation and position match a roll joint feeding the hip-pitch module. **Ambiguous**: they could be gear covers or the battery. | Medium |
| A3 | The knee actuator sits **at the distal end of the thigh** (black housing, O7). | Visible housing at the knee. | Low |
| A4 | The wheel motor is a **hub motor at the end of the shin** (O8). | The hub housing is co-axial with the wheel. | Low |
| A5 | Actuators are **integrated quasi-direct-drive modules** (motor + small planetary + driver). | Size and the cylinder form factor; common practice in hobby and research legged robots. | Low |
| A6 | The box under the torso (O4) is the **battery**. | Typical placement: low COM, and it protects the drive-mode underside. | Low |
| A7 | The red board (O3) is a **depth / ToF / camera sensor**. | Appearance only. WB-8 provides a camera mount and keeps the sensor optional. | Low (non-structural) |

## 4. Design decisions that deviate from the video (and why)

1. **Hip-roll actuators placed *behind* the hip-pitch axis (rear bulkhead)** rather than in front of it as the video suggests (A2).
   - At 300 mm scale, front-mounted roll motors collide with the thigh when it folds forward into the drive pose and when it reaches the knee-forward stand.
   - A front **6801 bearing + Ø12 stub axle** supports the roll axis at the front, so the hip module sits between two bearings.
2. **Torso hoop kept, but sized as a non-structural PETG-CF shell.** The load path runs through 3 mm Al 6061 side plates, and the hoop only carries electronics and the e-stop.
3. **Both wheels on the shin outboard side (O8) with the same +Y spin axis.** Equal wheel speeds then mean straight-line motion in software, which simplifies the action space.
4. **Drive (fold) pose:** the video robot appears to rest low while driving. WB-8's fold pose (hip −1.57 rad, knee 2.40 rad) is compact, but it is **still a balancing pose** (COM 20 mm behind the axle at a level base, so it balances at +20° pitch). A truly statically stable drive mode would need a passive skid under the battery box. That is not added, to keep 8 DOF and a clean asset (see `engineering/mechanical_design.md` §7).

## 5. Joint allocation (exactly 8 actuated DOF)

| # | Joint | Axis | Video evidence | Purpose |
|---|---|---|---|---|
| 1 | left_hip_roll_joint | +X (fore–aft) | O6 (cyan, interpreted) | lateral balance, leg splay, terrain roll compensation |
| 2 | left_hip_pitch_joint | +Y (lateral) | O5 | leg swing, height control (with knee), fold / unfold |
| 3 | left_knee_joint | +Y | O7 | height control, crouch / stand, fold |
| 4 | left_wheel_joint | +Y, continuous | O8 | propulsion, balance (WIP), steering |
| 5 | right_hip_roll_joint | +X | O6 | as 1 |
| 6 | right_hip_pitch_joint | +Y | O5 | as 2 |
| 7 | right_knee_joint | +Y | O7 | as 3 |
| 8 | right_wheel_joint | +Y, continuous | O8 | as 4 |

No passive joints, no yaw joint at the hip, and no ankle. The video shows none, and the requirement fixes 8 actuated DOF.

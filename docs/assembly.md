# Hardware assembly instructions

**References:**
- parts: `cad/assembly/parts_list.csv`, `electronics/BOM.xlsx`;
- drawings: `cad/drawings/` (`WB8_GA_drawing.pdf`, `WB8_exploded_view.pdf`, `WB8_leg_detail.pdf`, 28 part sheets in `WB8_part_drawings.pdf`);
- STEP: `cad/step_parts/`, `cad/assembly/wb8_assembly_stand.step`.

**Tools:**
- 2.5 mm hex driver with a torque limiter (0.9 N·m for M3);
- soldering iron with a heat-set insert tip;
- crimpers for XT30 / JST-GH;
- multimeter;
- bench supply with current limit.

**Thread-locker:** Loctite 243 on every M3 into metal.

## 0. Before you start

1. **Verify interface dimensions** of the actuators against the Damiao 2-D drawings:
   - DM-J4310: output flange PCD 32, 6× M3; stator PCD 44, 4× M3;
   - DM-J3507: output PCD 26, 4× M3; stator PCD 36, 4× M3.

   These are **[ASM]** in the CAD. If they differ, edit `OUT_PCD_*` / `STATOR_PCD_*` at the top of `cad/source/wb8_cad.py` and regenerate before machining.
2. Fabricate the parts:
   - aluminium (CNC / laser): side plates, floor, crossmember, roll mounts, front bearing supports, hip brackets, thigh and shin plates;
   - G10 trays;
   - prints: hoop (PETG-CF), battery box (PETG-CF), covers and clips (PETG), rims (PA12), tyres (TPU 95A).
3. **Weigh every part.** Update the model so the simulation matches *your* robot:
   - printed parts: adjust the effective densities in `P.MATERIALS` (`cad/parameters/robot_params.py`); they are [ASM] for the infill used;
   - purchased parts: set `mass_override` in `cad/source/wb8_cad.py`;
   - then run `scripts/build_all.sh`.
4. Bench-configure each actuator with the Damiao tool, on a current-limited supply set to 24 V / 1 A:
   - CAN ID (0x01–0x08) and master ID (0x11–0x18) — see `engineering/electrical.md` §6;
   - 1 Mbit/s;
   - MIT mode;
   - zero position.

   Label each motor.

## 1. Chassis

1. Press heat-set inserts into the printed battery box and hoop.
2. Bolt the floor plate between the two side plates. Add the front crossmember (M3 × 8). Check squareness on a flat plate.
3. Mount both **hip-roll motor mounts** to the rear of the side plates, then the **front bearing supports**. Press the **6801-2RS** bearings in with a soft drift on the outer race only.
4. Bolt the **hip-roll actuators** (stator) into the rear mounts. Output flanges face forward. Route the two motor leads inboard.

## 2. Hip modules (×2, mirrored)

1. Bolt the **hip bracket** to the roll actuator output flange (6× M3 × 8, 0.9 N·m, Loctite).
2. Press the **Ø12 h6 stub axle** into the bracket and slide it into the front 6801 bearing. Fit the printed roll-axis cover (`hip_roll_bearing_cap`).
3. Check the roll axis turns freely by hand, motor unpowered, through −0.12 … +0.42 rad (left) without binding. If it binds, shim the front support.
4. Bolt the **hip-pitch actuator** stator to the bracket plate (4× M3). Its output flange faces outward.

## 3. Legs (×2)

1. Thigh: bolt the thigh plate to the hip-pitch output flange (6× M3). Mount the **knee actuator** stator on the inboard face of the thigh's distal end.
2. Shin: bolt the shin plate to the knee output flange. Mount the **DM-J3507** stator on the shin's distal end (4× M3) and fit the printed drive housing/guard. Add the knee joint cover.
3. Wheel: bolt the hub adapter to the DM-J3507 output. Fit the PA12 rim with the TPU tyre (press-fit or bonded) onto the hub. Retain it with the M8 centre bolt and M8 nyloc flange nut.
4. Run each joint by hand through its full range (the table in `engineering/dimensions.md`). Confirm the cable service loops do not snag at either end.

## 4. Electronics and power

1. **Battery pack** (6S1P P28A):
   - spot-weld nickel strip; do not solder cells;
   - fit the BMS balance leads in order B0…B6;
   - test the pack voltage and that the BMS output turns on;
   - insulate with fish paper and Kapton;
   - insert into the battery box with foam.
2. **PDB:**
   - INA228 + shunt;
   - fuse holders F1–F4;
   - XT30 outputs;
   - TVS + 470 µF;
   - star ground.

   Continuity-check before any power.
3. Mount on the lower tray: the Teensy 4.1 carrier, 2× CAN Pal (120 Ω switches ON), and the BMI088 on its bracket.

   **The IMU orientation must match the URDF `imu_link`** (x forward, z up, at (−34, 0, 41) mm). Mark the axes on the bracket.
4. Mount the Raspberry Pi 5 + active cooler on the upper tray, the 5 V buck beside the PDB, and the anti-spark switch + e-stop in the hoop.
5. Wire per `electronics/wiring_diagram.pdf`:
   - 14 AWG pack → BMS → F0 → switch → PDB;
   - 18 AWG trunks per leg;
   - 20 AWG drops to each motor;
   - JST-GH twisted pairs for CAN;
   - USB Teensy ↔ Pi;
   - e-stop NC into the anti-spark latch loop, NO to Teensy pin 4.

## 5. First power-up (in this order)

1. Robot on a stand, **wheels off the ground**. Bench supply at 24 V with a **2 A current limit** instead of the battery.
2. Power on. Check the 5 V rail (4.9–5.2 V) and that the Pi boots and enumerates the Teensy.
3. Teensy firmware in "listen" mode: confirm feedback frames from all 8 IDs on the right buses.
4. **E-stop test:** press it and confirm the bus drops (anti-spark opens) and Teensy pin 4 reports it. Release, re-arm, repeat 3×.
5. One joint at a time:
   - command ±0.1 rad at K_p = 5, K_d = 0.2;
   - verify the direction matches the URDF sign conventions (`engineering/dimensions.md`);
   - if a direction is inverted, fix it in firmware, **not** in the model.
6. Calibrate the joint zeros:
   - put the legs in the straight zero pose with a printed jig;
   - set the zero in each motor;
   - verify the stand pose: hip −0.6, knee 1.2 must put the wheel under the hip.
7. IMU: robot level, record the bias and check that gravity reads +9.81 on z.
8. Only then switch to the battery, and test balancing with a tether or a hand-held safety strap.

## 6. Re-checks after the first runs

- Re-torque all M3 into the actuators after 30 min of operation.
- Inspect cable loops for wear at the hip roll.
- Log temperatures; actuators should stay below 60 °C in normal balancing.

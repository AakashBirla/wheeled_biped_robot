"""
WB-8 parametric CAD source (CadQuery / OpenCASCADE).

Builds every rigid component of the robot as a B-rep solid in BASE coordinates
(millimetres) at the ZERO configuration (legs straight down), tags it with the
kinematic link it belongs to, its material (or datasheet mass for purchased
parts), colour and BOM metadata.

All dimensions come from cad/parameters/robot_params.py.

The module is imported by scripts/generate_cad.py (exports STEP/STL, mass
properties, assemblies) and can be opened directly in CQ-editor
(`cq-editor cad/source/wb8_cad.py`) - the `show_object` hook at the bottom
displays the full zero-pose assembly.

FreeCAD users: open the exported STEP files (cad/assembly/*.step, cad/step_parts/*.step);
they are standard AP214 B-rep solids and are fully editable there.
"""
from __future__ import annotations

import math
import os
import sys
from dataclasses import dataclass, field

import cadquery as cq

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(_HERE, "..", "parameters"))
import robot_params as P  # noqa: E402

V = cq.Vector

# ---------------------------------------------------------------------------
# Colours (RGB 0..1) - chosen to mimic the reference robot
# ---------------------------------------------------------------------------
GREY_SHELL = (0.45, 0.47, 0.50)
ALU = (0.70, 0.72, 0.75)
BLACK = (0.08, 0.08, 0.09)
CYAN = (0.10, 0.78, 0.80)
DARK = (0.18, 0.18, 0.20)
PCB_GREEN = (0.05, 0.40, 0.20)
PCB_RED = (0.75, 0.10, 0.12)
STEEL = (0.55, 0.56, 0.58)
BATTERY_BLUE = (0.15, 0.30, 0.65)
TYRE = (0.05, 0.05, 0.05)
ORANGE = (0.95, 0.45, 0.05)
YELLOW = (0.95, 0.80, 0.10)


@dataclass
class Part:
    name: str
    link: str                  # kinematic link this part is rigidly attached to
    shape: cq.Shape            # base coordinates, mm, zero configuration
    material: str | None       # key into P.MATERIALS, or None if purchased
    mass_override: float | None = None   # kg, for purchased parts (datasheet / estimate)
    mass_source: str = ""      # provenance of the mass number
    color: tuple = ALU
    category: str = "structure"          # structure|actuator|electronics|fastener|cosmetic|wheel|battery|bearing
    description: str = ""
    process: str = ""          # manufacturing process
    qty_group: str = ""        # BOM grouping key (left/right parts share it)


# ---------------------------------------------------------------------------
# Primitive helpers (all mm)
# ---------------------------------------------------------------------------
def box(x0, x1, y0, y1, z0, z1) -> cq.Shape:
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def cyl(r, p0, p1) -> cq.Shape:
    p0, p1 = V(*p0), V(*p1)
    d = p1 - p0
    return cq.Solid.makeCylinder(r, d.Length, p0, d.normalized())


def tube(ro, ri, p0, p1) -> cq.Shape:
    return cyl(ro, p0, p1).cut(cyl(ri, p0, p1))


def slot_y(p_a, r_a, p_b, r_b, y0, y1) -> cq.Shape:
    """Rounded link plate between two points in the XZ plane, thickness y0..y1.

    p_a, p_b: (x, z) centres; r_a, r_b: end radii.  Assumes the segment is
    vertical (same x), which is true for all leg plates at zero pose.
    """
    (xa, za), (xb, zb) = p_a, p_b
    a = cyl(r_a, (xa, y0, za), (xa, y1, za))
    b = cyl(r_b, (xb, y0, zb), (xb, y1, zb))
    # tapered web as a loft-free hull: trapezoid prism built from a polyline
    zt, zbm = max(za, zb), min(za, zb)
    rt, rb = (r_a, r_b) if za > zb else (r_b, r_a)
    wp = (cq.Workplane("XZ", origin=(0, y1, 0))
          .polyline([(xa - rt, zt), (xa + rt, zt), (xb + rb, zbm), (xb - rb, zbm)]).close()
          .extrude(y1 - y0))   # XZ normal is -Y: extrudes from y1 toward y0
    web = wp.val()
    return a.fuse(b).fuse(web).clean()


def holes_y(shape, centers_xz, d, y0, y1):
    for (x, z) in centers_xz:
        shape = shape.cut(cyl(d / 2, (x, y0 - 1, z), (x, y1 + 1, z)))
    return shape


def pcd(cx, cz, diameter, n, phase=0.0):
    return [(cx + diameter / 2 * math.cos(phase + 2 * math.pi * k / n),
             cz + diameter / 2 * math.sin(phase + 2 * math.pi * k / n)) for k in range(n)]


def mirror_y(shape: cq.Shape) -> cq.Shape:
    return shape.mirror("XZ")


# ---------------------------------------------------------------------------
# Purchased actuator envelopes (Damiao) - simplified external geometry
# ---------------------------------------------------------------------------
def actuator_body(spec: P.ActuatorSpec, p_stator, p_flange) -> cq.Shape:
    """Cylinder from stator face to output face with a 4 mm output flange boss
    and a connector block (power XT30 + CAN GH1.25) on the housing."""
    p0, p1 = V(*p_stator), V(*p_flange)
    axis = (p1 - p0).normalized()
    L = (p1 - p0).Length
    body = cq.Solid.makeCylinder(spec.diameter / 2, L - 4.0, p0, axis)
    flange = cq.Solid.makeCylinder(spec.diameter * 0.36, 4.0, p0 + axis * (L - 4.0), axis)
    s = body.fuse(flange)
    return s.clean()


# Bolt-circle assumptions  [ASM]  -- VERIFY against the Damiao 2-D drawings
# (handbook p.6 / p.8 "尺寸图") before machining.
OUT_PCD_4310, OUT_N_4310 = 32.0, 6
STATOR_PCD_4310, STATOR_N_4310 = 44.0, 4
OUT_PCD_3507, OUT_N_3507 = 26.0, 4
STATOR_PCD_3507, STATOR_N_3507 = 36.0, 4
M3_CLEAR = 3.2
M3_HEAD_D, M3_HEAD_H = 5.5, 3.0
M3_SHCS_MASS = 0.0010    # kg, M3x8..10 steel socket head [ASM, typical]


def screw_heads_y(centers_xz, y_face, outward: int, link, tag) -> list[Part]:
    parts = []
    for i, (x, z) in enumerate(centers_xz):
        y1 = y_face + outward * M3_HEAD_H
        sh = cyl(M3_HEAD_D / 2, (x, min(y_face, y1), z), (x, max(y_face, y1), z))
        parts.append(Part(f"{tag}_m3_{i}", link, sh, None, M3_SHCS_MASS,
                          "ISO 4762 M3 SHCS, typical", STEEL, "fastener",
                          "M3 socket head cap screw", "purchased", "fastener_m3_shcs"))
    return parts


def screw_heads_x(centers_yz, x_face, outward: int, link, tag) -> list[Part]:
    parts = []
    for i, (y, z) in enumerate(centers_yz):
        x1 = x_face + outward * M3_HEAD_H
        sh = cyl(M3_HEAD_D / 2, (min(x_face, x1), y, z), (max(x_face, x1), y, z))
        parts.append(Part(f"{tag}_m3_{i}", link, sh, None, M3_SHCS_MASS,
                          "ISO 4762 M3 SHCS, typical", STEEL, "fastener",
                          "M3 socket head cap screw", "purchased", "fastener_m3_shcs"))
    return parts


# ---------------------------------------------------------------------------
# BASE LINK (torso)
# ---------------------------------------------------------------------------
def build_base() -> list[Part]:
    L = "base_link"
    parts: list[Part] = []
    x0, x1 = P.CHASSIS_X0, P.CHASSIS_X1
    z0, z1 = P.CHASSIS_Z0, P.CHASSIS_Z1
    yi, yo = P.CHASSIS_INNER_Y, P.CHASSIS_OUTER_Y

    # --- main chassis: side plates, floor, front crossmember -----------------
    side = box(x0, x1, yi, yo, z0, z1)
    for cx in (-62.0, -22.0, 18.0):
        side = side.cut(cyl(10.0, (cx, yi - 1, -4.0), (cx, yo + 1, -4.0)))
    for nm, sh in (("left", side), ("right", mirror_y(side))):
        parts.append(Part(f"chassis_side_plate_{nm}", L, sh, "Al6061-T6", color=ALU,
                          description="Main chassis side plate, 3 mm, pocketed",
                          process="CNC / laser-cut 6061-T6", qty_group="chassis_side_plate"))
    floor = box(x0, x1, -yo, yo, z0 - 3.0, z0)
    for cx in (-55.0, -5.0, 35.0):
        floor = floor.cut(cyl(7.0, (cx, 0, z0 - 4), (cx, 0, z0 + 1)))
    parts.append(Part("chassis_floor_plate", L, floor, "Al6061-T6", color=ALU,
                      description="Chassis floor / battery-box interface, 3 mm",
                      process="CNC / laser-cut 6061-T6", qty_group="chassis_floor_plate"))
    parts.append(Part("chassis_front_crossmember", L, box(x1 - 4, x1, -yi, yi, z0, z1),
                      "Al6061-T6", color=ALU, description="Front crossmember 4 mm",
                      process="CNC 6061-T6", qty_group="chassis_front_crossmember"))

    # --- hip-roll motor mounts (rear bulkheads) + front roll bearing supports --
    yr = P.HIP_ROLL_AXIS_Y
    mount = box(P.REAR_BULKHEAD_X0, P.ROLL_STATOR_X, yo, yr + 33.0, -30.0, 30.0)
    mount = mount.cut(cyl(9.0, (P.REAR_BULKHEAD_X0 - 1, yr, 0), (P.ROLL_STATOR_X + 1, yr, 0)))
    for (y, z) in pcd(yr, 0.0, STATOR_PCD_4310, STATOR_N_4310, math.pi / 4):
        mount = mount.cut(cyl(M3_CLEAR / 2, (P.REAR_BULKHEAD_X0 - 1, y, z), (P.ROLL_STATOR_X + 1, y, z)))
    fsup = box(44.0, 50.0, yo, yr + 13.0, -12.0, 12.0)
    fsup = fsup.cut(cyl(10.5, (43.0, yr, 0), (51.0, yr, 0)))          # 6801 bearing OD 21
    brg = tube(10.5, 6.0, (45.0, yr, 0), (50.0, yr, 0))               # 6801-2RS 12x21x5
    cap = cyl(12.0, (50.0, yr, 0), (53.0, yr, 0))
    for nm, sgn in (("left", 1), ("right", -1)):
        f = (lambda s: s) if sgn > 0 else mirror_y
        parts.append(Part(f"{nm}_hip_roll_motor_mount", L, f(mount), "Al6061-T6", color=ALU,
                          description="Hip-roll actuator stator mount (rear bulkhead), 6 mm",
                          process="CNC 6061-T6", qty_group="hip_roll_motor_mount"))
        parts.append(Part(f"{nm}_hip_roll_front_bearing_support", L, f(fsup), "Al6061-T6", color=ALU,
                          description="Front bearing support of hip-roll axis (6801 housing)",
                          process="CNC 6061-T6", qty_group="hip_roll_front_bearing_support"))
        parts.append(Part(f"{nm}_hip_roll_bearing_6801", L, f(brg), None, 0.006,
                          "6801-2RS 12x21x5 typical catalogue mass", STEEL, "bearing",
                          "Deep-groove ball bearing 6801-2RS (12x21x5)", "purchased",
                          "bearing_6801_2rs"))
        parts.append(Part(f"{nm}_hip_roll_bearing_cap", L, f(cap), "PETG (printed, eff.)",
                          color=CYAN, category="cosmetic", description="Roll-axis joint cover",
                          process="FDM PETG", qty_group="hip_roll_bearing_cap"))
        act = actuator_body(P.LEG_ACT, (P.ROLL_STATOR_X, sgn * yr, 0), (P.ROLL_FLANGE_X, sgn * yr, 0))
        parts.append(Part(f"{nm}_hip_roll_actuator", L, act, None, P.LEG_ACT.mass,
                          "Damiao handbook 2025 p.8: ~300 g", CYAN, "actuator",
                          P.LEG_ACT.model + " - hip roll (stator side; rotor modelled as armature)",
                          "purchased", "actuator_dm_j4310"))
        parts += screw_heads_x([(sgn * y, z) for (y, z) in pcd(yr, 0.0, STATOR_PCD_4310, STATOR_N_4310, math.pi / 4)],
                               P.REAR_BULKHEAD_X0, -1, L, f"{nm}_roll_stator")

    # --- torso hoop (halo shell) ---------------------------------------------
    cx, cz = P.RING_CENTER_X, P.RING_CENTER_Z
    hy = P.RING_HALF_WIDTH
    hoop = tube(P.RING_OUTER_R, P.RING_INNER_R, (cx, -hy, cz), (cx, hy, cz))
    hoop = hoop.cut(box(cx - 80, cx + 80, -hy - 1, hy + 1, cz - 80, P.RING_CUT_Z))
    # e-stop pass-through at the rear, cable slot at the top
    hoop = hoop.cut(cyl(12.0, (cx - 75, 0, 58.0), (cx - 50, 0, 58.0)))
    parts.append(Part("torso_hoop_shell", L, hoop, "PETG-CF (printed, eff.)", color=GREY_SHELL,
                      category="structure", description="Upper torso 'halo' hoop shell (Ø140/Ø112 x 36)",
                      process="FDM PETG-CF, 3 perimeters, 25 % gyroid", qty_group="torso_hoop_shell"))

    # --- electronics trays ------------------------------------------------------
    tw = P.TRAY_HALF_WIDTH
    lt = box(-75.0, 25.0, -tw, tw, P.LOWER_TRAY_Z, P.LOWER_TRAY_Z + P.TRAY_T)
    ut = box(-62.0, 12.0, -tw, tw, P.UPPER_TRAY_Z, P.UPPER_TRAY_Z + P.TRAY_T)
    parts.append(Part("electronics_plate_lower", L, lt, "FR4/G10", color=DARK,
                      description="Lower electronics mounting plate (MCU, CAN, IMU)",
                      process="CNC G10 3 mm", qty_group="electronics_plate_lower"))
    parts.append(Part("electronics_plate_upper", L, ut, "FR4/G10", color=DARK,
                      description="Upper electronics mounting plate (SBC)",
                      process="CNC G10 3 mm", qty_group="electronics_plate_upper"))
    so = None
    for (x, y) in ((-55, 28), (-55, -28), (5, 28), (5, -28)):
        c = cyl(3.0, (x, y, P.LOWER_TRAY_Z + P.TRAY_T), (x, y, P.UPPER_TRAY_Z))
        so = c if so is None else so.fuse(c)
    parts.append(Part("tray_standoffs", L, so, "Al6061-T6", color=ALU,
                      description="4x M3 hex standoffs 12 mm", process="purchased",
                      qty_group="standoff_m3_12"))

    # --- battery enclosure + pack -------------------------------------------
    bx0, bx1 = P.BATTERY_BOX_X0, P.BATTERY_BOX_X1
    by = P.BATTERY_BOX_HALF_Y
    bz0, bz1 = P.BATTERY_BOX_Z0, P.BATTERY_BOX_Z1
    w = 2.0
    bbox = box(bx0, bx1, -by, by, bz0, bz1).cut(box(bx0 + w, bx1 - w, -by + w, by - w, bz0 + w, bz1 + 1))
    bbox = bbox.cut(box(bx1 - 1 - w, bx1 + 1, -8, 8, bz1 - 16, bz1 - 4))   # cable exit
    parts.append(Part("battery_enclosure", L, bbox, "PETG-CF (printed, eff.)", color=GREY_SHELL,
                      description="Battery enclosure, 2 mm walls, open top to floor plate",
                      process="FDM PETG-CF", qty_group="battery_enclosure"))
    cell_d, cell_l = 18.4, 65.0
    for iy, yc in enumerate((-9.3, 9.3)):
        for iz in range(3):
            zc = bz0 + w + 0.5 + cell_d / 2 + iz * cell_d
            c = cyl(cell_d / 2, (bx0 + w + 1.0, yc, zc), (bx0 + w + 1.0 + cell_l, yc, zc))
            parts.append(Part(f"battery_cell_{iy}{iz}", L, c, None, 0.046,
                              "Molicel INR-18650-P28A datasheet: 46 g typ.", BATTERY_BLUE, "battery",
                              "Molicel INR-18650-P28A Li-ion cell (6S1P pack)", "purchased",
                              "cell_molicel_p28a"))
    bms = box(bx0 + w + 1.0 + cell_l + 2.0, bx1 - w - 1.0, -17.0, 17.0, bz0 + 20.0, bz0 + 32.0)
    parts.append(Part("bms_6s", L, bms, None, 0.030, "estimate (6S 30 A hardware BMS)", PCB_GREEN,
                      "electronics", "6S 30 A Li-ion BMS (balance + protection)", "purchased", "bms_6s_30a"))

    # --- power electronics inside the hoop (between chassis side plates) -------
    pdb = box(-55.0, -15.0, -16.0, 16.0, -12.0, 4.0)
    parts.append(Part("power_distribution_board", L, pdb, None, 0.045,
                      "estimate: 2-layer 2 oz PCB + 4 fuse holders + INA228", PCB_RED, "electronics",
                      "Power distribution board: fuses, INA228 monitor, XT30 outputs", "custom PCB",
                      "pdb"))
    asw = box(-55.0, -15.0, -14.0, 14.0, 6.0, 22.0)
    parts.append(Part("anti_spark_switch", L, asw, None, 0.040, "estimate", DARK, "electronics",
                      "Anti-spark main switch (E-stop interrupts its control loop)", "purchased",
                      "anti_spark_switch"))
    dcdc = box(-10.0, 15.0, -12.5, 12.5, 8.0, 18.0)
    parts.append(Part("dcdc_5v", L, dcdc, None, 0.012, "estimate (Pololu D36V50F5 class module)",
                      PCB_GREEN, "electronics", "24 V -> 5 V 5.5 A buck (SBC + logic)", "purchased",
                      "dcdc_5v"))
    harness = box(-70.0, 20.0, -4.0, 4.0, 23.0, 28.0)
    parts.append(Part("base_wiring_harness", L, harness, None, 0.060,
                      "estimate: 16/20/26 AWG silicone wire + XT30/GH connectors", ORANGE, "electronics",
                      "Torso wiring harness (lumped)", "assembled", "harness"))

    # --- controller, IMU, SBC ------------------------------------------------
    zl = P.LOWER_TRAY_Z + P.TRAY_T
    parts.append(Part("controller_board", L, box(-20.0, 22.0, -32.0, 32.0, zl, zl + 10.0), None, 0.035,
                      "estimate: Teensy 4.1 (carrier) + 2x CAN FD transceivers", PCB_GREEN, "electronics",
                      "Real-time controller carrier: Teensy 4.1 + 2x TJA1051T/3", "custom PCB",
                      "controller_board"))
    ix, iy_, iz = P.IMU_POS
    parts.append(Part("imu_bracket", L, box(ix - 12, ix + 12, -12, 12, zl, iz - 1.0), "PETG (printed, eff.)",
                      color=CYAN, description="IMU mounting bracket (vibration-isolating pads)",
                      process="FDM PETG", qty_group="imu_bracket"))
    parts.append(Part("imu_board", L, box(ix - 10, ix + 10, -10, 10, iz - 1.0, iz + 1.0), None, 0.003,
                      "estimate (Grove BMI088 20x20 mm)", PCB_RED, "electronics",
                      "Bosch BMI088 IMU breakout", "purchased", "imu_bmi088"))
    zu = P.UPPER_TRAY_Z + P.TRAY_T
    parts.append(Part("sbc_raspberry_pi5", L, box(-53.0, 3.0, -42.5, 42.5, zu, zu + 20.0), None, 0.065,
                      "estimate: Pi 5 board + Active Cooler", PCB_GREEN, "electronics",
                      "Raspberry Pi 5 8 GB + Active Cooler (policy inference)", "purchased", "sbc_rpi5"))

    # --- front sensor panel + camera, rear e-stop -----------------------------
    parts.append(Part("front_sensor_panel", L, box(44.0, 47.0, -16.0, 16.0, 5.0, 50.0),
                      "PETG (printed, eff.)", color=GREY_SHELL, category="cosmetic",
                      description="Front sensor/status panel (camera, status LED)",
                      process="FDM PETG", qty_group="front_sensor_panel"))
    parts.append(Part("front_camera", L, box(47.0, 52.0, -12.5, 12.5, 26.0, 50.0), None, 0.004,
                      "Raspberry Pi Camera Module 3 (~4 g)", PCB_GREEN, "electronics",
                      "Optional camera module", "purchased", "camera"))
    parts.append(Part("estop_bracket", L, box(-97.0, -92.0, -18.0, 18.0, 40.0, 72.0),
                      "PETG (printed, eff.)", color=GREY_SHELL, description="E-stop mounting bracket",
                      process="FDM PETG", qty_group="estop_bracket"))
    es = cyl(20.0, (-117.0, 0, 58.0), (-107.0, 0, 58.0)).fuse(cyl(14.0, (-107.0, 0, 58.0), (-97.0, 0, 58.0)))
    parts.append(Part("estop_button", L, es, None, 0.060, "estimate (22 mm mushroom head + NC block)",
                      PCB_RED, "electronics", "Emergency stop, 40 mm mushroom, latching, NC",
                      "purchased", "estop"))

    # --- cable management --------------------------------------------------
    for nm, sgn in (("left", 1), ("right", -1)):
        for i, xc in enumerate((-30.0, 30.0)):
            clip = box(xc - 5, xc + 5, sgn * yo if sgn > 0 else -yo - 4, yo + 4 if sgn > 0 else -yo,
                       -24.0, -14.0)
            parts.append(Part(f"{nm}_chassis_cable_guide_{i}", L, clip, "PETG (printed, eff.)",
                              color=CYAN, category="cable", description="Snap-in cable guide",
                              process="FDM PETG", qty_group="cable_guide_chassis"))
    return parts


# ---------------------------------------------------------------------------
# HIP LINK (roll output -> hip-pitch stator)
# ---------------------------------------------------------------------------
def build_hip(sgn: int) -> list[Part]:
    nm = "left" if sgn > 0 else "right"
    L = f"{nm}_hip_link"
    f = (lambda s: s) if sgn > 0 else mirror_y
    yr = P.HIP_ROLL_AXIS_Y
    parts = []
    a = cyl(27.0, (P.ROLL_FLANGE_X, yr, 0), (P.ROLL_FLANGE_X + P.HIP_BRACKET_T, yr, 0))
    xb0 = P.ROLL_FLANGE_X + P.HIP_BRACKET_T
    b = box(xb0, 37.0, P.HIP_PITCH_STATOR_Y - P.HIP_BRACKET_T, P.HIP_PITCH_STATOR_Y, -22.0, 22.0)
    b = b.cut(cyl(9.0, (0, 20, 0), (0, 40, 0)))
    c = box(31.0, 37.0, P.HIP_PITCH_STATOR_Y - P.HIP_BRACKET_T, yr + 13.0, -14.0, 14.0)
    brk = a.fuse(b).fuse(c).clean()
    for (y, z) in pcd(yr, 0.0, OUT_PCD_4310, OUT_N_4310):
        brk = brk.cut(cyl(M3_CLEAR / 2, (P.ROLL_FLANGE_X - 1, y, z), (xb0 + 1, y, z)))
    parts.append(Part(f"{nm}_hip_bracket", L, f(brk), "Al6061-T6", color=ALU,
                      description="Hip bracket: roll output flange -> hip-pitch stator + front roll stub",
                      process="CNC 6061-T6 (3 plates, bolted or welded)", qty_group="hip_bracket"))
    axle = cyl(6.0, (37.0, yr, 0), (50.0, yr, 0))
    parts.append(Part(f"{nm}_hip_roll_stub_axle", L, f(axle), "Steel (axle)", color=STEEL,
                      category="bearing", description="Ø12 front roll stub axle (h6) into 6801",
                      process="turned 20MnCr5 / EN8", qty_group="hip_roll_stub_axle"))
    act = actuator_body(P.LEG_ACT, (0, P.HIP_PITCH_STATOR_Y, 0), (0, P.HIP_PITCH_FLANGE_Y, 0))
    parts.append(Part(f"{nm}_hip_pitch_actuator", L, f(act), None, P.LEG_ACT.mass,
                      "Damiao handbook 2025 p.8: ~300 g", BLACK, "actuator",
                      P.LEG_ACT.model + " - hip pitch", "purchased", "actuator_dm_j4310"))
    parts += [Part(p.name, p.link, f(p.shape), p.material, p.mass_override, p.mass_source, p.color,
                   p.category, p.description, p.process, p.qty_group)
              for p in screw_heads_x(pcd(yr, 0.0, OUT_PCD_4310, OUT_N_4310), xb0, +1, L, f"{nm}_roll_out")]
    parts += [Part(p.name, p.link, f(p.shape), p.material, p.mass_override, p.mass_source, p.color,
                   p.category, p.description, p.process, p.qty_group)
              for p in screw_heads_y(pcd(0.0, 0.0, STATOR_PCD_4310, STATOR_N_4310, math.pi / 4),
                                     P.HIP_PITCH_STATOR_Y - P.HIP_BRACKET_T, -1, L, f"{nm}_hp_stator")]
    return parts


# ---------------------------------------------------------------------------
# THIGH LINK
# ---------------------------------------------------------------------------
def build_thigh(sgn: int) -> list[Part]:
    nm = "left" if sgn > 0 else "right"
    L = f"{nm}_thigh_link"
    f = (lambda s: s) if sgn > 0 else mirror_y
    parts = []
    y0, y1 = P.THIGH_Y0, P.THIGH_Y1
    kz = -P.THIGH_LENGTH
    pl = slot_y((0.0, 0.0), 23.0, (0.0, kz), 26.0, y0, y1)
    pl = pl.cut(cyl(8.0, (0, y0 - 1, kz * 0.5), (0, y1 + 1, kz * 0.5)))     # lightening
    pl = holes_y(pl, pcd(0.0, 0.0, OUT_PCD_4310, OUT_N_4310), M3_CLEAR, y0, y1)
    pl = holes_y(pl, pcd(0.0, kz, STATOR_PCD_4310, STATOR_N_4310, math.pi / 4), M3_CLEAR, y0, y1)
    parts.append(Part(f"{nm}_thigh_plate", L, f(pl), "Al6061-T6", color=GREY_SHELL,
                      description="Upper-leg (thigh) plate 8 mm, 100 mm hip-knee",
                      process="CNC 6061-T6, anodised grey", qty_group="thigh_plate"))
    act = actuator_body(P.LEG_ACT, (0, P.KNEE_STATOR_Y, kz), (0, P.KNEE_FLANGE_Y, kz))
    parts.append(Part(f"{nm}_knee_actuator", L, f(act), None, P.LEG_ACT.mass,
                      "Damiao handbook 2025 p.8: ~300 g", BLACK, "actuator",
                      P.LEG_ACT.model + " - knee", "purchased", "actuator_dm_j4310"))
    cover = cyl(17.0, (0, y1, kz), (0, y1 + 3.0, kz))
    parts.append(Part(f"{nm}_knee_joint_cover", L, f(cover), "PETG (printed, eff.)", color=CYAN,
                      category="cosmetic", description="Knee joint cover / status-LED window",
                      process="FDM PETG", qty_group="knee_joint_cover"))
    clip = box(20.0, 27.0, y0 + 1.0, y1 - 1.0, -62.0, -52.0)
    parts.append(Part(f"{nm}_thigh_cable_clip", L, f(clip), "PETG (printed, eff.)", color=CYAN,
                      category="cable", description="Thigh cable clip (knee + wheel harness)",
                      process="FDM PETG", qty_group="cable_clip_leg"))
    parts.append(Part(f"{nm}_thigh_harness", L, f(box(21.0, 25.0, y0 - 5.0, y0 - 1.0, -95.0, -10.0)), None, 0.012,
                      "estimate: 2x 20 AWG + CAN twisted pair", ORANGE, "cable",
                      "Thigh harness segment", "assembled", "harness"))
    for p in (screw_heads_y(pcd(0.0, 0.0, OUT_PCD_4310, OUT_N_4310), y1, +1, L, f"{nm}_hp_out")
              + screw_heads_y(pcd(0.0, kz, STATOR_PCD_4310, STATOR_N_4310, math.pi / 4), y1, +1, L,
                              f"{nm}_kn_stator")):
        p.shape = f(p.shape)
        parts.append(p)
    return parts


# ---------------------------------------------------------------------------
# SHIN LINK
# ---------------------------------------------------------------------------
def build_shin(sgn: int) -> list[Part]:
    nm = "left" if sgn > 0 else "right"
    L = f"{nm}_shin_link"
    f = (lambda s: s) if sgn > 0 else mirror_y
    parts = []
    y0, y1 = P.SHIN_Y0, P.SHIN_Y1
    kz = -P.THIGH_LENGTH
    wz = kz - P.SHIN_LENGTH
    pl = slot_y((0.0, kz), 21.0, (0.0, wz), 22.0, y0, y1)
    pl = pl.cut(cyl(7.0, (0, y0 - 1, (kz + wz) / 2), (0, y1 + 1, (kz + wz) / 2)))
    pl = holes_y(pl, pcd(0.0, kz, OUT_PCD_4310, OUT_N_4310), M3_CLEAR, y0, y1)
    pl = holes_y(pl, pcd(0.0, wz, STATOR_PCD_3507, STATOR_N_3507, math.pi / 4), M3_CLEAR, y0, y1)
    parts.append(Part(f"{nm}_shin_plate", L, f(pl), "Al6061-T6", color=CYAN,
                      description="Lower-leg (shin) plate 7 mm, 100 mm knee-wheel",
                      process="CNC 6061-T6, anodised cyan", qty_group="shin_plate"))
    act = actuator_body(P.WHEEL_ACT, (0, P.WHEEL_MOTOR_STATOR_Y, wz), (0, P.WHEEL_MOTOR_FLANGE_Y, wz))
    parts.append(Part(f"{nm}_wheel_motor", L, f(act), None, P.WHEEL_ACT.mass,
                      "Damiao handbook 2025 p.6: ~150 g", BLACK, "actuator",
                      P.WHEEL_ACT.model + " - wheel drive", "purchased", "actuator_dm_j3507"))
    shroud = tube(P.WHEEL_ACT.diameter / 2 + 2.5, P.WHEEL_ACT.diameter / 2 + 0.3,
                  (0, P.WHEEL_MOTOR_STATOR_Y + 1.0, wz), (0, P.WHEEL_MOTOR_FLANGE_Y - 5.0, wz))
    parts.append(Part(f"{nm}_wheel_drive_housing", L, f(shroud), "PETG (printed, eff.)", color=CYAN,
                      category="cosmetic", description="Wheel-drive gearbox housing / guard",
                      process="FDM PETG", qty_group="wheel_drive_housing"))
    clip = box(-25.0, -19.0, y0 - 4.0, y0, -160.0, -150.0)
    parts.append(Part(f"{nm}_shin_cable_clip", L, f(clip), "PETG (printed, eff.)", color=CYAN,
                      category="cable", description="Shin cable clip", process="FDM PETG",
                      qty_group="cable_clip_leg"))
    parts.append(Part(f"{nm}_shin_harness", L, f(box(-23.0, -19.0, y0 - 4.0, y0, -185.0, -115.0)), None,
                      0.010, "estimate", ORANGE, "cable", "Shin harness segment (wheel motor)",
                      "assembled", "harness"))
    for p in (screw_heads_y(pcd(0.0, kz, OUT_PCD_4310, OUT_N_4310), y0, -1, L, f"{nm}_kn_out")
              + screw_heads_y(pcd(0.0, wz, STATOR_PCD_3507, STATOR_N_3507, math.pi / 4), y0, -1, L,
                              f"{nm}_wm_stator")):
        p.shape = f(p.shape)
        parts.append(p)
    return parts


# ---------------------------------------------------------------------------
# WHEEL LINK
# ---------------------------------------------------------------------------
def build_wheel(sgn: int) -> list[Part]:
    nm = "left" if sgn > 0 else "right"
    L = f"{nm}_wheel_link"
    f = (lambda s: s) if sgn > 0 else mirror_y
    wz = -P.THIGH_LENGTH - P.SHIN_LENGTH
    yf = P.WHEEL_MOTOR_FLANGE_Y
    y0w, y1w = P.WHEEL_Y0, P.WHEEL_Y0 + P.WHEEL_WIDTH
    parts = []
    hub = cyl(17.0, (0, yf, wz), (0, y0w, wz)).fuse(cyl(9.0, (0, y0w, wz), (0, y0w + 6.0, wz)))
    hub = hub.cut(cyl(4.2, (0, yf - 1, wz), (0, y0w + 7, wz)))
    parts.append(Part(f"{nm}_wheel_hub", L, f(hub), "Al6061-T6", color=ALU, category="wheel",
                      description="Wheel hub adapter (motor flange -> rim), M8 centre bolt",
                      process="CNC turned 6061-T6", qty_group="wheel_hub"))
    rr = P.WHEEL_RIM_DIAMETER / 2
    rim = tube(rr, 9.0, (0, y0w, wz), (0, y1w, wz))
    rim = rim.cut(tube(rr - 3.0, 12.0, (0, y0w + 3.0, wz), (0, y1w - 3.0, wz)))
    for k in range(5):
        a = 2 * math.pi * k / 5
        rim = rim.cut(cyl(4.5, (16.5 * math.cos(a), y0w - 1, wz + 16.5 * math.sin(a)),
                          (16.5 * math.cos(a), y1w + 1, wz + 16.5 * math.sin(a))))
    parts.append(Part(f"{nm}_wheel_rim", L, f(rim), "Nylon PA12 rim", color=DARK, category="wheel",
                      description="Wheel rim Ø50, 5-spoke", process="MJF/SLS PA12 or FDM PA-CF",
                      qty_group="wheel_rim"))
    tyre = tube(P.WHEEL_RADIUS, rr, (0, y0w, wz), (0, y1w, wz))
    try:
        tyre = cq.Workplane().add(tyre).edges(cq.selectors.RadiusNthSelector(-1)).fillet(4.0).val()
    except Exception:  # pragma: no cover - fillet is cosmetic
        pass
    parts.append(Part(f"{nm}_wheel_tyre", L, f(tyre), "TPU 95A tyre", color=TYRE, category="wheel",
                      description="Tyre Ø70 x 28, solid TPU 95A (or moulded rubber)",
                      process="FDM TPU 95A / cast PU", qty_group="wheel_tyre"))
    cap = cyl(7.0, (0, y0w + 6.0, wz), (0, y0w + 9.0, wz))
    parts.append(Part(f"{nm}_wheel_hub_cap", L, f(cap), None, 0.005, "M8 flange nut ~5 g",
                      STEEL, "fastener", "M8 nyloc flange nut (wheel retention)", "purchased",
                      "nut_m8"))
    return parts


# ---------------------------------------------------------------------------
# Assembly helpers
# ---------------------------------------------------------------------------
LINK_ORIGINS_ZERO = {"base_link": (0.0, 0.0, 0.0)}
for _s, _n in ((1, "left"), (-1, "right")):
    LINK_ORIGINS_ZERO[f"{_n}_hip_link"] = (P.ROLL_FLANGE_X, _s * P.HIP_ROLL_AXIS_Y, P.HIP_ROLL_AXIS_Z)
    LINK_ORIGINS_ZERO[f"{_n}_thigh_link"] = (P.HIP_PITCH_AXIS_X, _s * P.THIGH_Y0, 0.0)
    LINK_ORIGINS_ZERO[f"{_n}_shin_link"] = (0.0, _s * P.KNEE_FLANGE_Y, -P.THIGH_LENGTH)
    LINK_ORIGINS_ZERO[f"{_n}_wheel_link"] = (0.0, _s * P.WHEEL_MOTOR_FLANGE_Y,
                                             -P.THIGH_LENGTH - P.SHIN_LENGTH)


def build_all() -> list[Part]:
    parts = build_base()
    for s in (1, -1):
        parts += build_hip(s) + build_thigh(s) + build_shin(s) + build_wheel(s)
    names = [p.name for p in parts]
    assert len(names) == len(set(names)), "duplicate part names"
    return parts


def collision_primitives() -> dict:
    """Simplified collision geometry per link, in LINK frame, millimetres.

    type box: size (lx, ly, lz); cylinder: radius, length, axis ('x'|'y'|'z').
    Deliberately coarse (boxes/cylinders) for fast, robust contact.
    """
    out: dict[str, list[dict]] = {}

    def add(link, **kw):
        o = LINK_ORIGINS_ZERO[link]
        c = kw.pop("center")
        kw["center"] = (c[0] - o[0], c[1] - o[1], c[2] - o[2])
        out.setdefault(link, []).append(kw)

    # base
    add("base_link", name="chassis", type="box",
        size=(P.CHASSIS_X1 - P.REAR_BULKHEAD_X0, 2 * P.CHASSIS_OUTER_Y, P.CHASSIS_Z1 - P.CHASSIS_Z0 + 3),
        center=((P.CHASSIS_X1 + P.REAR_BULKHEAD_X0) / 2, 0, (P.CHASSIS_Z1 + P.CHASSIS_Z0 - 3) / 2))
    add("base_link", name="battery", type="box",
        size=(P.BATTERY_BOX_X1 - P.BATTERY_BOX_X0, 2 * P.BATTERY_BOX_HALF_Y, P.BATTERY_BOX_Z1 - P.BATTERY_BOX_Z0),
        center=((P.BATTERY_BOX_X1 + P.BATTERY_BOX_X0) / 2, 0, (P.BATTERY_BOX_Z1 + P.BATTERY_BOX_Z0) / 2))
    add("base_link", name="hoop", type="cylinder", radius=P.RING_OUTER_R, length=2 * P.RING_HALF_WIDTH,
        axis="y", center=(P.RING_CENTER_X, 0, P.RING_CENTER_Z))
    add("base_link", name="sbc", type="box", size=(56, 85, 23),
        center=(-25.0, 0, P.UPPER_TRAY_Z + 11.5))
    for s, n in ((1, "l"), (-1, "r")):
        add("base_link", name=f"roll_act_{n}", type="cylinder", radius=P.LEG_ACT.diameter / 2,
            length=P.ROLL_FLANGE_X - P.REAR_BULKHEAD_X0, axis="x",
            center=((P.ROLL_FLANGE_X + P.REAR_BULKHEAD_X0) / 2, s * P.HIP_ROLL_AXIS_Y, 0))
    for s, n in ((1, "left"), (-1, "right")):
        hip, th, sh, wh = (f"{n}_hip_link", f"{n}_thigh_link", f"{n}_shin_link", f"{n}_wheel_link")
        add(hip, name="hip_pitch_act", type="cylinder", radius=P.LEG_ACT.diameter / 2,
            length=P.LEG_ACT.length + P.HIP_BRACKET_T, axis="y",
            center=(0, s * (P.HIP_PITCH_STATOR_Y - P.HIP_BRACKET_T + P.HIP_PITCH_FLANGE_Y) / 2, 0))
        add(th, name="thigh_plate", type="box", size=(46, P.THIGH_T + 3, P.THIGH_LENGTH),
            center=(0, s * (P.THIGH_Y0 + P.THIGH_Y1 + 3) / 2, -P.THIGH_LENGTH / 2))
        add(th, name="knee_act", type="cylinder", radius=P.LEG_ACT.diameter / 2, length=P.LEG_ACT.length,
            axis="y", center=(0, s * (P.KNEE_STATOR_Y + P.KNEE_FLANGE_Y) / 2, -P.THIGH_LENGTH))
        add(sh, name="shin_plate", type="box", size=(40, P.SHIN_T + 3, P.SHIN_LENGTH),
            center=(0, s * (P.SHIN_Y0 + P.SHIN_Y1 - 3) / 2, -P.THIGH_LENGTH - P.SHIN_LENGTH / 2))
        add(sh, name="wheel_motor", type="cylinder", radius=P.WHEEL_ACT.diameter / 2 + 2.5,
            length=P.WHEEL_ACT.length, axis="y",
            center=(0, s * (P.WHEEL_MOTOR_STATOR_Y + P.WHEEL_MOTOR_FLANGE_Y) / 2,
                    -P.THIGH_LENGTH - P.SHIN_LENGTH))
        add(wh, name="wheel", type="cylinder", radius=P.WHEEL_RADIUS, length=P.WHEEL_WIDTH, axis="y",
            center=(0, s * P.WHEEL_CENTER_Y, -P.THIGH_LENGTH - P.SHIN_LENGTH))
    return out


if "show_object" in globals():   # CQ-editor
    for _p in build_all():
        show_object(_p.shape, name=_p.name, options={"color": tuple(int(255 * c) for c in _p.color)})  # noqa

#!/usr/bin/env python3
"""
Generate the electrical deliverables of WB-8:

  electronics/BOM.xlsx                 electronics + mechanical-purchased + fabricated parts BOM
  electronics/wiring_diagram.pdf       system wiring (power + CAN + I2C + USB + E-stop), pin map
  electronics/power_architecture.pdf   power tree, fuse/wire table, power budget, grounding

Electrical design data lives in this file (ELEC dict); load-dependent numbers come from
engineering/sizing_results.json (scripts/motor_sizing.py).  Mechanical parts come from
cad/assembly/parts_list.csv (scripts/generate_cad.py).
"""
from __future__ import annotations

import csv
import json
import os
from collections import Counter, OrderedDict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402
from matplotlib.patches import FancyBboxPatch  # noqa: E402
from openpyxl import Workbook  # noqa: E402
from openpyxl.styles import Alignment, Font, PatternFill  # noqa: E402
from openpyxl.utils import get_column_letter  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
OUT = os.path.join(ROOT, "electronics")
USD_INR = 88.0   # [ASM] indicative exchange rate used only to estimate INR for imported items

with open(os.path.join(ROOT, "engineering", "sizing_results.json")) as fh:
    SZ = json.load(fh)

DM_HANDBOOK = ("https://www.worldrobotconference.com/profile/robot/download/2025/06/30/"
               "达妙科技DAMIAO - 2025年产品选型手册_20250630192546A441.pdf")

# ---------------------------------------------------------------------------------------------
# BOM rows: (section, item, exact model / PN, qty, key specs, unit USD, unit INR, supplier,
#            datasheet / product link, spec status, notes)
# unit INR: verified Indian listing if known, else USD*rate (marked "est.")
# ---------------------------------------------------------------------------------------------
B = []


def add(section, item, model, qty, specs, usd=None, inr=None, supplier="", link="", status="", notes=""):
    if inr is None and usd is not None:
        inr_v, inr_note = usd * USD_INR, "est. from USD"
    else:
        inr_v, inr_note = inr, "listed INR" if inr is not None else ""
    B.append(OrderedDict(section=section, item=item, model=model, qty=qty, specs=specs, unit_usd=usd,
                         unit_inr=inr_v, inr_basis=inr_note, supplier=supplier, link=link, status=status,
                         notes=notes))


# --- actuators
add("Actuators", "Leg actuator (hip roll, hip pitch, knee x2 sides)", "Damiao DM-J4310-2EC V1.1 (24 V)", 6,
    "3 N*m rated / 7 N*m peak, 10:1, 200 rpm no-load @24 V, 57x46 mm, ~300 g, dual encoder, CAN/CAN-FD",
    120.0, None, "Seeed Studio / Damiao (import)", "https://www.seeedstudio.com/Damiao-4310-Actuator-Motor-p-6823.html",
    "Verified [DS] Damiao handbook p.8", "No Indian stockist found 2026-12; import duty not included")
add("Actuators", "Wheel actuator", "Damiao DM-J3507-2EC (24 V)", 2,
    "0.8 N*m rated / 3 N*m peak, 7:1, 460 rpm no-load @24 V, 46x37.9 mm, ~150 g, dual encoder, CAN/CAN-FD",
    120.0, None, "Damiao distributors (import)", DM_HANDBOOK, "Verified [DS] Damiao handbook p.6",
    "Price indicative (roboticscenter.ai listing)")
# --- compute / control
add("Compute & control", "Real-time controller", "PJRC Teensy 4.1 (IMXRT1062, 600 MHz)", 1,
    "3x CAN (2 classic + 1 CAN-FD), 2x I2C used, USB 480 Mbit/s to SBC", 31.50, None, "PJRC / SparkFun / robu.in",
    "https://www.pjrc.com/store/teensy41.html", "CAN count verified (pjrc.com); price est.",
    "Alternative: ST NUCLEO-H723ZG (3x FDCAN, 550 MHz) - too large (133x70 mm) for the hoop")
add("Compute & control", "High-level computer (policy inference)", "Raspberry Pi 5, 8 GB", 1,
    "BCM2712 4x A76 2.4 GHz, needs 5 V / 5 A", None, 20001.0, "Thingbits (approved reseller)",
    "https://www.raspberrypi.com/products/raspberry-pi-5/", "Verified (price incl. GST)", "")
add("Compute & control", "SBC cooler", "Raspberry Pi Active Cooler", 1, "heatsink + PWM fan", None, 500.0,
    "Thingbits / robu.in", "https://www.raspberrypi.com/products/active-cooler/", "Price est.", "")
add("Compute & control", "microSD", "32 GB A2 microSD (SanDisk Extreme or equiv.)", 1, "OS + logs", None, 700.0,
    "any", "", "Price est.", "")
add("Compute & control", "CAN transceiver", "Adafruit CAN Pal (TJA1051T/3) #5708", 2,
    "CAN-FD capable to 5 Mbit/s, 3.3 V logic, switchable 120 ohm", 3.95, None, "Adafruit / robu.in",
    "https://www.adafruit.com/product/5708", "Verified", "Any TJA1051T/3 module equivalent; SN65HVD230 boards are classic-CAN only")
add("Compute & control", "Controller carrier PCB", "Custom 2-layer PCB 60x30 mm (Teensy socket, 2x transceiver, connectors)", 1,
    "JST-GH CAN ports x2, Grove I2C x2, E-stop sense, NTC, LED", None, 800.0, "JLCPCB / PCBPower (IN)", "", "Design est.", "")
# --- sensors
add("Sensors", "IMU", "Seeed Grove 6-Axis Accel & Gyro BMI088 (SKU 101020584)", 1,
    "Bosch BMI088: gyro +-125..2000 deg/s, accel +-3..24 g, ODR to 2 kHz; I2C on this board", 28.15, 1387.0,
    "electronicscomp.com", "https://www.bosch-sensortec.com/products/motion-sensors/imus/bmi088/",
    "Verified (INR + GST)", "Mount at IMU bracket, axes = base_link (X fwd, Y left, Z up)")
add("Sensors", "Battery temperature", "10k NTC B3950 ring/epoxy thermistor", 1, "-40..125 C", None, 30.0, "robu.in", "",
    "Price est.", "Taped to the cell pack, divider to Teensy A0")
add("Sensors", "Camera (optional)", "Raspberry Pi Camera Module 3", 1, "12 MP, CSI", None, 2600.0, "Thingbits",
    "https://www.raspberrypi.com/products/camera-module-3/", "Price est.", "Not required for balancing")
# --- power
add("Power", "Li-ion cells", "Molicel INR-18650-P28A", 6, "2.8 Ah typ, 3.6 V, 35 A max, 46 g", None, 450.0,
    "Indian Li-ion cell resellers", "https://www.molicel.com/wp-content/uploads/INR18650P28A-V1-80093.pdf",
    "Cell specs verified [DS]; price est.", "Build 6S1P with nickel strip (spot-welded), fish-paper + Kapton + heat-shrink")
add("Power", "BMS", "6S 24 V 30 A Li-ion BMS, common port (Daly-type hardware BMS)", 1,
    "30 A discharge, balance, OV/UV/OC/SC protection", None, 1159.0, "robu.in",
    "https://robu.in/product/orange-6s-24v-30a-battery-management-system/", "Retailer data (UNVERIFIED)",
    "Prefer a smart BMS with configurable OV = 4.05 V/cell if available")
add("Power", "Main fuse + holder", "ATO/ATC blade fuse 30 A 32 V + inline holder 12 AWG", 1, "slow-blow", None, 150.0,
    "Littelfuse/any (robu.in)", "https://www.littelfuse.com/products/fuses/automotive-passenger-car/blade-fuses.aspx",
    "Price est.", "F0")
add("Power", "Branch fuses", "Mini blade fuse 15 A (x2), 3 A (x1), 5 A (x1 spare)", 4, "32 V", None, 15.0, "any", "",
    "Price est.", "F1..F4 on PDB")
add("Power", "Main power switch", "Flipsky Anti-Spark Switch (Al PCB) V1.0 200A", 1,
    "<=90 V, 80 A continuous, external latching loop", None, 2500.0, "Flipsky (import)",
    "https://flipsky.net/products/anti-spark-switch-aluminum-pcb-case-v1-0-200a", "Specs from vendor snippet (UNVERIFIED)",
    "E-stop NC contact wired in series with its ON loop")
add("Power", "Emergency stop", "Schneider ZB2BS54C head + ZB2BZ102 body (1 NC) + ZBE101 (1 NO)", 1,
    "40 mm red mushroom, latching, turn-to-release", None, 650.0, "Schneider India e-shop",
    "https://eshop.se.com/in/shop-by-category/22-mm-pushbuttons.html", "Head price verified (INR 164); body/contacts est.",
    "NC -> anti-spark loop (power cut), NO -> Teensy pin 4 (status)")
add("Power", "5 V regulator (SBC + logic)", "Pololu D36V50F5 #4091", 1,
    "5 V, 5.5 A typ (thermally limited), 5.5-50 V in", 44.95, None, "Pololu / robu.in",
    "https://www.pololu.com/product/4091", "Verified", "Check derating at 24 V input; heatsink pad to chassis")
add("Power", "Power monitor", "TI INA228AIDGSR + 1 mOhm 2512 3 W 1 % shunt (on PDB)", 1,
    "0-85 V, 20-bit, I2C; +-163.84 mV range -> 160 A FS with 1 mOhm", None, 450.0, "Mouser.in / element14",
    "https://www.ti.com/product/INA228", "IC verified; shunt PN to be selected", "Adafruit #5832 board is limited to 10 A - not used on main bus")
add("Power", "Bus protection", "TVS SMDJ28A + 470 uF 35 V low-ESR electrolytic + 2x 10 uF X7R", 1,
    "clamps regen spikes, bulk storage", None, 120.0, "Mouser.in", "", "Selection [ASM]", "On PDB, after main switch")
add("Power", "Power distribution PCB", "Custom 2 oz Cu PCB 40x32 mm (fuse clips, XT30 x4, INA228)", 1, "", None, 900.0,
    "JLCPCB / PCBPower", "", "Design est.", "")
add("Power", "Charger", "Programmable CC/CV Li-ion charger set to 24.0 V / 2 A (6S @ 4.00 V/cell)", 1,
    "e.g. ToolkitRC M7 (custom cut-off) or bench PSU CC/CV via BMS", None, 5500.0, "robu.in / hobby stores", "",
    "Model to be confirmed by builder", "Never charge to 25.2 V: Damiao rated supply is 24 V")
# --- wiring / connectors
add("Wiring & connectors", "Battery connector", "Amass XT60U-M / XT60U-F pair", 2, "30 A rated, 60 A 1-min", None, 60.0,
    "robu.in", "https://www.micros.com.pl/mediaserver/Z_XT60U-M_0002.pdf", "Verified [DS]", "")
add("Wiring & connectors", "Actuator power connector", "Amass XT30UPB-M / XT30U-F", 10, "15 A rated, 30 A 1-min", None, 40.0,
    "robu.in", "https://atta.szlcsc.com/upload/public/pdf/source/20230412/7B5DFEF57C9EA5273853390C734B3AC5.pdf",
    "Verified [DS]", "Match the lead supplied with the Damiao motors (verify on delivery)")
add("Wiring & connectors", "CAN / signal connectors", "JST-GH 1.25 mm 4-pin housings + crimped leads", 12, "", None, 25.0,
    "robu.in", "", "Price est.", "")
add("Wiring & connectors", "Silicone wire 14 AWG", "Silicone, high-strand, red+black", 1, "1 m each colour", None, 250.0, "robu.in",
    "", "Price est.", "Battery -> PDB")
add("Wiring & connectors", "Silicone wire 18 AWG", "Silicone, high-strand, red+black", 1, "3 m each colour", None, 300.0, "robu.in",
    "", "Price est.", "PDB -> leg buses, 5 V to Pi")
add("Wiring & connectors", "CAN cable", "26 AWG twisted pair (CAN_H/CAN_L) + 26 AWG GND", 1, "5 m", None, 300.0, "robu.in",
    "", "Price est.", "")
add("Wiring & connectors", "Cable management", "3 mm cable ties, 4 mm PET braided sleeve, spiral wrap", 1, "", None, 300.0,
    "any", "", "Price est.", "")

# --- mechanical purchased (from CAD parts list)
parts = list(csv.DictReader(open(os.path.join(ROOT, "cad", "assembly", "parts_list.csv"))))
grp = Counter(p["bom_group"] for p in parts)
add("Mechanical (purchased)", "Deep-groove bearing", "6801-2RS (12x21x5)", grp.get("bearing_6801_2rs", 2),
    "hip-roll front support", None, 60.0, "any bearing dealer", "", "Price est.", "")
add("Mechanical (purchased)", "Socket head cap screws", "ISO 4762 M3x8 / M3x10 A2-70 (assortment)",
    grp.get("fastener_m3_shcs", 0) + 40, "actuator flanges + frame", None, 3.0, "any", "", "Price est.",
    f"{grp.get('fastener_m3_shcs', 0)} modelled in CAD + 40 frame screws")
add("Mechanical (purchased)", "Heat-set inserts", "M3 x 4 mm brass", 40, "printed parts", None, 4.0, "robu.in", "", "Price est.", "")
add("Mechanical (purchased)", "Standoffs", "M3 x 12 mm aluminium hex standoff", 4, "tray spacing", None, 15.0, "robu.in", "",
    "Price est.", "")
add("Mechanical (purchased)", "Wheel retention", "M8 nyloc flange nut + M8x30 bolt", 2, "", None, 20.0, "any", "", "Price est.", "")

# --- fabricated (from CAD)
fab = OrderedDict()
for p in parts:
    if p["material"] == "purchased":
        continue
    g = p["bom_group"]
    fab.setdefault(g, dict(n=0, mass=0.0, mat=p["material"], proc=p["process"], desc=p["description"]))
    fab[g]["n"] += 1
    fab[g]["mass"] = float(p["mass_g"])
for g, d in fab.items():
    cost = 1500.0 if "6061" in d["mat"] else (300.0 if "PETG" in d["mat"] or "TPU" in d["mat"] else 600.0)
    add("Fabricated parts", d["desc"], f"WB8-{g} (STEP: cad/step_parts)", d["n"], f"{d['mat']}, {d['mass']:.1f} g each",
        None, cost, "CNC / 3D-print service (IN)", "", "CAD verified; cost est.", d["proc"])


def write_bom():
    wb = Workbook()
    ws = wb.active
    ws.title = "BOM"
    cols = ["section", "item", "model", "qty", "specs", "unit_usd", "unit_inr", "inr_basis", "ext_inr", "supplier",
            "link", "status", "notes"]
    hdr = ["Section", "Item", "Exact model / part number", "Qty", "Key specifications", "Unit price (USD)",
           "Unit price (INR, indicative)", "INR basis", "Extended (INR)", "Supplier (India preferred)",
           "Datasheet / product page", "Spec status", "Notes"]
    ws.append(hdr)
    for c in ws[1]:
        c.font = Font(bold=True, color="FFFFFF")
        c.fill = PatternFill("solid", fgColor="1F4E78")
        c.alignment = Alignment(wrap_text=True, vertical="top")
    r = 2
    for row in B:
        ws.append([row["section"], row["item"], row["model"], row["qty"], row["specs"], row["unit_usd"],
                   row["unit_inr"], row["inr_basis"], None, row["supplier"], row["link"], row["status"], row["notes"]])
        ws.cell(r, 9).value = f"=D{r}*G{r}"
        ws.cell(r, 6).number_format = '"$"#,##0.00'
        ws.cell(r, 7).number_format = '"₹"#,##0'
        ws.cell(r, 9).number_format = '"₹"#,##0'
        for cc in range(1, 14):
            ws.cell(r, cc).alignment = Alignment(wrap_text=True, vertical="top")
        r += 1
    ws.cell(r + 1, 8).value = "TOTAL (INR, indicative)"
    ws.cell(r + 1, 8).font = Font(bold=True)
    ws.cell(r + 1, 9).value = f"=SUM(I2:I{r - 1})"
    ws.cell(r + 1, 9).number_format = '"₹"#,##0'
    ws.cell(r + 1, 9).font = Font(bold=True)
    widths = [18, 34, 40, 6, 48, 12, 14, 14, 14, 26, 50, 28, 46]
    for i, w in enumerate(widths, 1):
        ws.column_dimensions[get_column_letter(i)].width = w
    ws.freeze_panes = "A2"
    n = wb.create_sheet("Notes")
    for line in [
        "WB-8 Bill of Materials - generated by scripts/generate_electronics_docs.py",
        "Prices accessed 2026-12-21 and are INDICATIVE. Imported items: INR = USD x 88 (assumed), excluding "
        "customs duty, IGST and shipping.",
        "'Verified' = value read from a manufacturer datasheet or the named retailer page; 'est.' = engineering estimate.",
        "Fabricated-part costs are rough job-shop estimates; get quotes with the STEP files in cad/step_parts.",
        "Damiao handbook: " + DM_HANDBOOK,
    ]:
        n.append([line])
    n.column_dimensions["A"].width = 160
    wb.save(os.path.join(OUT, "BOM.xlsx"))
    total = sum((row["unit_inr"] or 0) * row["qty"] for row in B)
    return total


# ---------------------------------------------------------------------------------------------
# Drawing helpers
# ---------------------------------------------------------------------------------------------
def blk(ax, x, y, w, h, title, lines=(), fc="#EEF3FA", ec="#1F4E78", fs=7.5):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.02,rounding_size=0.15", fc=fc, ec=ec, lw=1.2))
    ax.text(x + w / 2, y + h - 0.22, title, ha="center", va="top", fontsize=fs + 0.8, weight="bold")
    for i, t in enumerate(lines):
        ax.text(x + 0.12, y + h - 0.62 - i * 0.32, t, ha="left", va="top", fontsize=fs - 0.8, family="monospace")


def wire(ax, pts, color="k", lw=1.6, label=None, lpos=0.5, ls="-", fs=6.5, off=(0, 0.12)):
    xs, ys = zip(*pts)
    ax.plot(xs, ys, color=color, lw=lw, ls=ls, solid_capstyle="round")
    if label:
        i = max(0, min(len(pts) - 2, int(lpos * (len(pts) - 1))))
        (x0, y0), (x1, y1) = pts[i], pts[i + 1]
        ax.text((x0 + x1) / 2 + off[0], (y0 + y1) / 2 + off[1], label, fontsize=fs, color=color, ha="center",
                va="bottom", bbox=dict(fc="white", ec="none", pad=0.4, alpha=0.85))


def sheet(title, subtitle):
    fig = plt.figure(figsize=(16.54, 11.69))   # A3 landscape
    ax = fig.add_axes([0.02, 0.03, 0.96, 0.90])
    ax.set_xlim(0, 32)
    ax.set_ylim(0, 21)
    ax.axis("off")
    fig.text(0.02, 0.965, title, fontsize=16, weight="bold")
    fig.text(0.02, 0.94, subtitle, fontsize=9, color="#444")
    fig.text(0.98, 0.012, "WB-8 wheeled biped | generated by scripts/generate_electronics_docs.py | "
             "verify all pinouts against current vendor documentation before wiring", ha="right", fontsize=7,
             color="#666")
    return fig, ax


def wiring_pdf():
    path = os.path.join(OUT, "wiring_diagram.pdf")
    with PdfPages(path) as pdf:
        fig, ax = sheet("WB-8 System Wiring Diagram",
                        "Power (red/black), CAN bus A (left leg, blue) and B (right leg, purple), I2C (green), "
                        "USB (orange), safety loop (red dashed)")
        # power chain
        blk(ax, 0.5, 15.5, 4.2, 3.6, "BATTERY 6S1P", ["6x Molicel P28A", "21.6 V nom", "24.0 V max (4.00 V/cell)",
                                                      "18.0 V cut-off", "2.8 Ah, 60 Wh"], fc="#E8F0FF")
        blk(ax, 5.6, 15.5, 3.6, 3.6, "BMS 6S 30 A", ["balance leads x7", "OV/UV/OC/SC", "common port",
                                                    "NTC -> Teensy A0"], fc="#E8F0FF")
        blk(ax, 10.0, 16.2, 2.6, 2.2, "F0 30 A", ["ATO blade", "14 AWG"], fc="#FFF3E0")
        blk(ax, 13.4, 15.5, 4.0, 3.6, "ANTI-SPARK SW", ["Flipsky 80 A cont.", "latching loop:", "E-stop NC in series"],
            fc="#FFF3E0")
        blk(ax, 18.3, 13.6, 5.6, 5.5, "POWER DISTRIBUTION PCB",
            ["INA228 + 1 mOhm shunt", "TVS SMDJ28A, 470 uF", "F1 15 A -> LEFT bus", "F2 15 A -> RIGHT bus",
             "F3  3 A -> 5 V buck", "F4  5 A spare", "star ground (GND)"], fc="#FFF3E0")
        wire(ax, [(4.7, 17.3), (5.6, 17.3)], "r", 2.4, "14 AWG")
        wire(ax, [(9.2, 17.3), (10.0, 17.3)], "r", 2.4)
        wire(ax, [(12.6, 17.3), (13.4, 17.3)], "r", 2.4, "XT60")
        wire(ax, [(17.4, 17.3), (18.3, 17.3)], "r", 2.4, "14 AWG")
        # E-stop
        blk(ax, 13.4, 19.4, 4.0, 1.4, "E-STOP ZB2BS54C", ["NC: power loop  NO: status"], fc="#FDE2E2", ec="#B00")
        wire(ax, [(14.4, 19.4), (14.4, 19.1)], "#B00", 1.4, ls="--")
        wire(ax, [(16.4, 19.4), (16.4, 19.1)], "#B00", 1.4, ls="--")
        # 5V
        blk(ax, 25.0, 16.8, 3.6, 2.3, "5 V BUCK", ["Pololu D36V50F5", "5.5 A typ", "out: 18 AWG -> Pi"], fc="#E8F7E8")
        wire(ax, [(23.9, 17.9), (25.0, 17.9)], "r", 1.8, "F3 18 AWG")
        blk(ax, 28.8, 15.4, 3.0, 3.7, "RASPBERRY PI 5", ["5 V / 5 A USB-C", "policy 50 Hz", "USB-A <-> Teensy",
                                                        "CSI camera (opt.)"], fc="#E8F7E8")
        wire(ax, [(28.6, 17.9), (28.8, 17.9)], "r", 1.8)
        # Teensy
        blk(ax, 24.6, 8.4, 5.0, 5.6, "TEENSY 4.1 (carrier)",
            ["CAN1  TX22 RX23 -> bus A", "CAN2  TX1  RX0  -> bus B", "CAN3  TX31 RX30 (FD spare)",
             "Wire  SDA18 SCL19 -> IMU", "Wire1 SDA17 SCL16 -> INA228", "pin4  E-stop NO (pull-up)",
             "A0    battery NTC", "pin6  status LED, pin5 buzzer", "USB   <-> Pi 5 (power+data)"], fc="#F3E8FF")
        wire(ax, [(30.3, 15.4), (30.3, 12.0), (29.6, 12.0)], "#E67E22", 1.8, "USB 2.0 HS", 0.2)
        blk(ax, 30.0, 8.4, 1.9, 2.2, "IMU", ["BMI088", "Grove I2C"], fc="#E8F7E8")
        wire(ax, [(29.6, 9.6), (30.0, 9.6)], "g", 1.6)
        ax.text(29.8, 9.95, "I2C 400k", fontsize=6, ha="center", color="g")
        wire(ax, [(21.1, 13.6), (21.1, 12.6), (24.6, 12.6)], "g", 1.4, "I2C1: INA228", 0.6)
        wire(ax, [(15.4, 15.5), (15.4, 14.8), (24.0, 14.8), (24.0, 9.0), (24.6, 9.0)], "#B00", 1.2,
             "E-stop NO -> pin 4", 0.3, ls="--")
        # CAN transceivers
        blk(ax, 24.6, 5.6, 2.4, 2.2, "XCVR A", ["TJA1051T/3", "120R ON"], fc="#E3F2FD")
        blk(ax, 27.2, 5.6, 2.4, 2.2, "XCVR B", ["TJA1051T/3", "120R ON"], fc="#EDE7F6")
        wire(ax, [(25.8, 8.4), (25.8, 7.8)], "#1565C0", 1.4)
        wire(ax, [(28.4, 8.4), (28.4, 7.8)], "#6A1B9A", 1.4)
        # leg buses
        def leg(y0, name, ids, col, fuse):
            ax.text(0.6, y0 + 3.25, f"{name} LEG POWER + CAN BUS", fontsize=9, weight="bold", color=col)
            xs = [0.6, 6.4, 12.2, 18.0]
            labels = [("HIP ROLL", "DM-J4310"), ("HIP PITCH", "DM-J4310"), ("KNEE", "DM-J4310"),
                      ("WHEEL", "DM-J3507")]
            for (x, (t, mdl), cid) in zip(xs, labels, ids):
                blk(ax, x, y0, 5.0, 2.8, f"{name[0]}_{t}", [mdl, f"CAN ID 0x{cid:02X}  (MST 0x{cid + 0x10:02X})",
                                                            "XT30 24 V, 20 AWG", "MIT mode, 1 Mbit/s"],
                    fc="#FAFAFA", ec=col)
            # power rail
            wire(ax, [(22.4, y0 + 3.0 + 0.0), (0.9, y0 + 3.0)], "r", 1.8, f"{fuse}  18 AWG trunk -> 20 AWG drops", 0.5)
            for x in xs:
                wire(ax, [(x + 1.0, y0 + 3.0), (x + 1.0, y0 + 2.8)], "r", 1.4)
            # CAN daisy chain
            wire(ax, [(5.6, y0 + 1.0), (6.4, y0 + 1.0)], col, 1.4)
            wire(ax, [(11.4, y0 + 1.0), (12.2, y0 + 1.0)], col, 1.4)
            wire(ax, [(17.2, y0 + 1.0), (18.0, y0 + 1.0)], col, 1.4)
            ax.text(23.05, y0 + 0.55, "120R\nterm.", fontsize=6, ha="center", color=col)
            wire(ax, [(23.0, y0 + 1.0), (24.2, y0 + 1.0)], col, 1.4)
            ax.text(23.6, y0 - 0.35, "CAN_H/L+GND\n26 AWG TP", fontsize=5.5, ha="center", va="top", color=col)
        leg(5.6, "LEFT", [0x01, 0x02, 0x03, 0x04], "#1565C0", "F1 15 A")
        leg(1.0, "RIGHT", [0x05, 0x06, 0x07, 0x08], "#6A1B9A", "F2 15 A")
        wire(ax, [(24.2, 6.6), (24.6, 6.6)], "#1565C0", 1.4)
        wire(ax, [(24.2, 2.0), (26.6, 2.0), (26.6, 5.0), (28.4, 5.0), (28.4, 5.6)], "#6A1B9A", 1.4)
        wire(ax, [(21.1, 13.6), (21.1, 9.6), (22.4, 9.6), (22.4, 8.6)], "r", 1.6, "F1", 0.3)
        wire(ax, [(19.4, 13.6), (19.4, 4.6), (22.4, 4.6), (22.4, 4.0)], "r", 1.6, "F2", 0.2)
        ax.text(0.6, 0.35, "Each motor lead carries 24 V/GND + CAN_H/CAN_L. The bus is a daisy chain with "
                "120 Ω terminations at the transceiver and at the wheel motor. CAN GND is referenced at the "
                "PDB star point. Use motor IDs 0x01-0x08; master/feedback IDs = ID + 0x10 (configure with "
                "Damiao debugging tool).", fontsize=7)
        pdf.savefig(fig)
        plt.close(fig)

        # page 2: tables
        fig = plt.figure(figsize=(16.54, 11.69))
        fig.text(0.02, 0.965, "WB-8 Connection Tables", fontsize=16, weight="bold")
        ax = fig.add_axes([0.02, 0.50, 0.96, 0.42])
        ax.axis("off")
        rows = [
            ["Teensy 4.1 pin", "Signal", "Connected to", "Notes"],
            ["22 / 23", "CAN1 TX / RX", "XCVR A TXD / RXD", "Bus A: left leg 0x01-0x04, 1 Mbit/s classic"],
            ["1 / 0", "CAN2 TX / RX", "XCVR B TXD / RXD", "Bus B: right leg 0x05-0x08 (Serial1 unavailable)"],
            ["31 / 30", "CAN3 TX / RX (FD)", "spare / future CAN-FD", "Damiao supports CAN-FD"],
            ["18 / 19", "Wire SDA / SCL", "Grove BMI088 (0x19 acc, 0x69 gyro)", "400 kHz, 3.3 V, 4.7k pull-ups on board"],
            ["17 / 16", "Wire1 SDA1 / SCL1", "INA228 on PDB (0x40)", "400 kHz"],
            ["4", "GPIO in (pull-up)", "E-stop NO contact -> GND", "LOW = E-stop pressed -> disable motors in FW"],
            ["14 (A0)", "ADC", "NTC 10k divider (battery)", "3.3 V ref"],
            ["6", "GPIO out", "WS2812 status LED", ""],
            ["5", "GPIO out", "Buzzer (via NPN)", "low-battery / fault"],
            ["USB (micro-B)", "USB HS", "Raspberry Pi 5 USB-A", "power the Teensy from USB; do NOT also feed VIN"],
            ["3.3V / GND", "Logic supply", "XCVR A/B, IMU", "< 150 mA total"],
        ]
        tb = ax.table(cellText=rows[1:], colLabels=rows[0], loc="upper left", cellLoc="left", colLoc="left",
                      colWidths=[0.12, 0.17, 0.30, 0.41])
        tb.auto_set_font_size(False)
        tb.set_fontsize(8.5)
        tb.scale(1, 1.55)
        ax2 = fig.add_axes([0.02, 0.05, 0.96, 0.40])
        ax2.axis("off")
        rows2 = [
            ["Connector / cable", "Type", "Rating (datasheet)", "Used for", "Wire"],
            ["J1 battery", "Amass XT60U", "30 A rated, 60 A 1 min, 500 V DC", "pack -> BMS -> F0 -> switch", "14 AWG silicone"],
            ["J2..J9 actuator power", "Amass XT30U(PB)", "15 A rated, 30 A 1 min", "PDB/bus -> each actuator", "18 AWG trunk, 20 AWG drop"],
            ["J10..J11 CAN", "JST-GH 4-pin", "1 A / contact", "CAN_H, CAN_L, GND, (n.c.)", "26 AWG twisted pair"],
            ["J12 IMU", "Grove 4-pin", "-", "I2C + 3.3 V", "26 AWG"],
            ["J13 5 V SBC", "USB-C (PD-less 5 V 5 A lead)", "5 A", "buck -> Pi 5", "18 AWG"],
            ["J14 E-stop", "2x2 JST-XH", "3 A", "NC loop + NO status", "22 AWG"],
            ["Balance lead", "JST-XH 7-pin", "3 A", "cells -> BMS", "22 AWG"],
        ]
        tb2 = ax2.table(cellText=rows2[1:], colLabels=rows2[0], loc="upper left", cellLoc="left", colLoc="left",
                        colWidths=[0.17, 0.20, 0.22, 0.24, 0.17])
        tb2.auto_set_font_size(False)
        tb2.set_fontsize(8.5)
        tb2.scale(1, 1.55)
        fig.text(0.02, 0.012, "Pin numbers per PJRC Teensy 4.1 pinout card; verify before wiring. "
                 "I2C addresses are the Bosch/TI defaults.", fontsize=7, color="#666")
        pdf.savefig(fig)
        plt.close(fig)
    return path


def power_pdf():
    path = os.path.join(OUT, "power_architecture.pdf")
    Ir = SZ["I_bus_realistic"]
    with PdfPages(path) as pdf:
        fig, ax = sheet("WB-8 Power Architecture",
                        f"24 V-class bus (6S Li-ion, 18.0-24.0 V). Realistic peak bus current {Ir:.1f} A; "
                        f"theoretical all-peak {SZ['I_bus_worst']:.1f} A")
        y = 17.0
        blk(ax, 0.6, y - 1.2, 4.2, 2.6, "6S1P PACK", ["21.6 V nom", "60 Wh, 54 Wh usable", "35 A cell max [DS]"], fc="#E8F0FF")
        blk(ax, 5.6, y - 1.2, 3.6, 2.6, "BMS", ["30 A cont.", "OV 4.05-4.25 V", "UV 2.8-3.0 V"], fc="#E8F0FF")
        blk(ax, 10.0, y - 1.2, 3.0, 2.6, "F0 30 A", ["slow blow", "14 AWG"], fc="#FFF3E0")
        blk(ax, 13.8, y - 1.2, 3.8, 2.6, "MAIN SWITCH", ["anti-spark", "E-stop opens loop"], fc="#FFF3E0")
        blk(ax, 18.4, y - 1.2, 4.0, 2.6, "BUS 18-24 V", ["INA228 V/I/P/E", "TVS 28 V, 470 uF"], fc="#FFF3E0")
        for x0, x1 in ((4.8, 5.6), (9.2, 10.0), (13.0, 13.8), (17.6, 18.4)):
            wire(ax, [(x0, y + 0.1), (x1, y + 0.1)], "r", 2.6)
        branches = [
            ("F1 15 A", "LEFT LEG BUS", [f"3x DM-J4310 + 1x DM-J3507", f"peak ~{SZ['I_leg_side_peak']:.1f} A",
                                         "18 AWG trunk"], 11.0),
            ("F2 15 A", "RIGHT LEG BUS", [f"3x DM-J4310 + 1x DM-J3507", f"peak ~{SZ['I_leg_side_peak']:.1f} A",
                                          "18 AWG trunk"], 7.4),
            ("F3 3 A", "5 V BUCK D36V50F5", [f"{SZ['p_logic']:.1f} W logic -> {SZ['I_5v']:.2f} A @5 V",
                                             f"{SZ['I_logic_24']:.2f} A @ 18 V in"], 3.8),
        ]
        for fuse, name, lines, yb in branches:
            wire(ax, [(20.4, y - 1.2), (20.4, yb + 1.3), (23.6, yb + 1.3)], "r", 1.8, fuse, 0.8)
            blk(ax, 23.6, yb, 5.0, 2.6, name, lines, fc="#FAFAFA")
        blk(ax, 29.0, 3.8, 2.8, 2.6, "LOADS", ["Pi 5 (5 V/5 A)", "Teensy via USB", "IMU, XCVR 3.3 V"], fc="#E8F7E8")
        wire(ax, [(28.6, 5.1), (29.0, 5.1)], "r", 1.6)
        # budget table
        tb_rows = [
            ["Operating mode", "Electrical power", "Bus current @21.6 V", "Runtime (54 Wh usable)"],
            ["Idle balancing (stand)", f"{SZ['P_idle']:.1f} W", f"{SZ['P_idle'] / 21.6:.2f} A",
             f"{SZ['runtime_idle_min']:.0f} min"],
            ["Cruise 1 m/s", f"{SZ['P_cruise']:.1f} W", f"{SZ['P_cruise'] / 21.6:.2f} A",
             f"{SZ['runtime_cruise_min']:.0f} min"],
            ["Deep-crouch hold", f"{SZ['P_crouch']:.1f} W", f"{SZ['P_crouch'] / 21.6:.2f} A",
             f"{54.0 / SZ['P_crouch'] * 60:.0f} min"],
            ["Realistic peak (transient)", f"{Ir * 18.0:.0f} W", f"{Ir:.1f} A @18 V", "< 1 s bursts"],
        ]
        tax = fig.add_axes([0.02, 0.06, 0.55, 0.30])
        tax.axis("off")
        t = tax.table(cellText=tb_rows[1:], colLabels=tb_rows[0], loc="upper left", cellLoc="left")
        t.auto_set_font_size(False)
        t.set_fontsize(9)
        t.scale(1, 1.7)
        fig.text(0.02, 0.37, "POWER BUDGET (from scripts/motor_sizing.py; assumptions in engineering/electrical.md)",
                 fontsize=10, weight="bold")
        g_lines = [
            "GROUNDING & PROTECTION",
            "- Single star ground at the PDB: battery '-' = system GND.",
            "- 5 V buck GND, CAN GND, Teensy GND and Pi GND all return to the PDB.",
            "  The Teensy-Pi USB ground is the same node, so there is no loop.",
            "- Aluminium chassis is NOT a return path. It bonds to GND at one point",
            "  (1 MΩ || 10 nF) for ESD.",
            "- Fusing: F0 30 A main (protects 14 AWG), F1/F2 15 A per leg (protects",
            "  18 AWG), F3 3 A for the buck.",
            "- Regeneration: integrated drivers regenerate into the bus. Charge is",
            "  capped at 24.0 V, so the pack absorbs regen; the 28 V TVS + 470 µF",
            "  clamp spikes. Firmware limits braking current.",
            "- E-stop: NC contact opens the anti-spark switch's latch loop, removing",
            "  ALL actuator power. NO contact tells the Teensy so it disables the",
            "  drivers (CAN) before power returns.",
            "- Monitoring: INA228 (bus V, I, P, energy at 1 kHz); per-motor MOSFET and",
            "  rotor temperatures over CAN; battery NTC. Shutdown < 19.2 V or > 60 °C.",
        ]
        fig.text(0.02, 0.655, "\n".join(g_lines), fontsize=8.2, va="top", family="monospace",
                 bbox=dict(fc="#FAFAFA", ec="#999", lw=0.6, pad=6))
        pdf.savefig(fig)
        plt.close(fig)
    return path


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    tot = write_bom()
    w = wiring_pdf()
    p = power_pdf()
    print(f"[elec] BOM.xlsx ({len(B)} lines, indicative total INR {tot:,.0f}); {w}; {p}")

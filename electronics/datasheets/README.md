# Datasheets: manufacturer documents used in the design

These local copies were downloaded from the manufacturer or distributor while the project was being designed. **Always re-check the live document before buying or machining.**

Tags used across the package:
- **[DS]** — the value was read from the document listed here.
- **UNVERIFIED** — the value comes from a retailer listing only.
- **[ASM]** — an engineering assumption.

## Selected components

| Component | Local copy | Source | Values used in the design [DS] |
|---|---|---|---|
| Damiao **DM-J4310-2EC V1.1** (6× leg joints) | `Damiao_2025_product_selection_handbook_DM-J4310_DM-J3507.pdf` (p.8) | Damiao 2025 selection handbook (World Robot Conference download); product page https://www.seeedstudio.com/Damiao-4310-Actuator-Motor-p-6823.html | 24 V; rated / peak torque 3 / 7 N·m; rated / no-load speed 120 / 200 rpm; reduction 10:1; Ø57 × 46 mm; ~300 g; phase current 3.7 / 7.2 A; R_LL 0.85 Ω; CAN / CAN-FD; dual encoder |
| Damiao **DM-J3507-2EC** (2× wheels) | same handbook (p.6) | same | 24 V; rated / peak torque 0.8 / 3 N·m; rated / no-load speed 150 / 460 rpm; reduction 7:1; Ø46 × 37.9 mm; ~150 g; phase current 3 / 8.3 A; R_LL 0.8 Ω |
| Molicel **INR-18650-P28A** (6S1P pack) | `Molicel_INR18650-P28A.pdf` | https://www.molicel.com/wp-content/uploads/INR18650P28A-V1-80093.pdf | 2.8 Ah; 3.6 V nominal; 35 A max continuous discharge; 46 g |
| Amass **XT30UPB / XT30U** (actuator power) | `Amass_XT30UPB.pdf`, `Amass_XT30U.pdf` | https://atta.szlcsc.com/upload/public/pdf/source/20230412/7B5DFEF57C9EA5273853390C734B3AC5.pdf | 15 A rated, 30 A for 1 min |
| Amass **XT60U** (battery) | `Amass_XT60U.pdf` | https://www.micros.com.pl/mediaserver/Z_XT60U-M_0002.pdf | 30 A rated, 60 A for 1 min, 500 V DC |
| PJRC **Teensy 4.1** | (web) | https://www.pjrc.com/store/teensy41.html | IMXRT1062 600 MHz; 3× CAN (CAN3 supports CAN-FD); pinout card |
| **Raspberry Pi 5** | (web) | https://www.raspberrypi.com/products/raspberry-pi-5/ | 5 V / 5 A USB-C supply |
| Bosch **BMI088** (Seeed Grove board) | (web) | https://www.bosch-sensortec.com/products/motion-sensors/imus/bmi088/ and https://www.seeedstudio.com/Grove-6-Axis-Accelerometer-Gyroscope-BMI088.html | I²C (Grove board), accelerometer 0x19, gyroscope 0x69 |
| Pololu **D36V50F5** | (web) | https://www.pololu.com/product/4091 | 5 V; 5.5 A typical output; input up to 50 V |
| TI **INA228** | (web) | https://www.ti.com/product/INA228 | 85 V; 20-bit; I²C |
| Adafruit **CAN Pal TJA1051T/3** #5708 | (web) | https://www.adafruit.com/product/5708 | CAN-FD capable; 3.3 V logic; switchable 120 Ω termination |
| Flipsky anti-spark switch | (web) | https://flipsky.net/products/anti-spark-switch-aluminum-pcb-case-v1-0-200a | **UNVERIFIED**: vendor page only |
| 6S 30 A BMS | (web) | https://robu.in/product/orange-6s-24v-30a-battery-management-system/ | **UNVERIFIED**: retailer listing only |
| Schneider **ZB2BS54C** emergency stop | (web) | https://eshop.se.com/in/shop-by-category/22-mm-pushbuttons.html | 22 mm mushroom head, turn to release |

## Alternatives considered (`alternatives_considered/`)

These were evaluated and rejected. The reasons are in `engineering/motor_sizing.md` §2 and `engineering/electrical.md`.

| Document | Why it was not selected |
|---|---|
| RobStride 01 manual | 6 / 17 N·m and 380 g: oversized for a 4.4 kg robot (motor_sizing.md §7) |
| CubeMars AK60-6 V3 | 3 / 9 N·m and 380 g with no output-side encoder; heavier than the DM-J4310 for the same rated torque |
| LK-Tech MG4 series | MG4010E-i10 reaches only 320 rpm, too slow for the wheel, and offers no advantage at the legs |
| DJI M2006 P36 + C610 | 36:1 reduction with backlash, needs a separate ESC, and was out of stock during the survey |
| Molicel P45B (21700) | 4.5 Ah upgrade path for longer runtime (heavier pack; the box would need re-sizing) |
| STM32H723ZG (NUCLEO-H723ZG) | 3× FDCAN, but the 133 × 70 mm board does not fit the torso tray; Teensy 4.1 chosen |

## Important open item

The DM-J4310 driver's **absolute maximum supply voltage is not published** in the handbook. The pack is therefore limited to 4.00 V/cell, which gives 24.0 V full charge (the motor's rated voltage). Do not charge to 4.20 V/cell (25.2 V) until Damiao confirms the driver tolerates it.

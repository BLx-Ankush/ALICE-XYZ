# ALICE Board 1 · Rev C · Pelvis power and locomotion

**Virtual integration only.** Use the computed decision in [gate2a_status.json](../exports/gate2a_status.json). Fabrication and energization remain on hold. The full Rev A package under [archive_revA](archive_revA/manifest.json) retains its original HOLD.

## Service and installation

The 91.4 × 66.4 mm PCB retains the 85 × 60 mm mounting grid and R3.2 ears. The four M3 clearance drills are 3.2 mm versus 3.3 mm in the placeholder. Coordinates in the review BOM start at the rear left mounting axis with X forward and Y to robot right. The stack specifies 70 µm finished copper per side, a 1.44 mm FR4 core and two 10 µm masks. Obtain fabricator confirmation of 0.16 mm features and thermal via capability on this stack.

U8 is a direct ESP32-S3-WROOM-1-N8 with a rear-edge antenna keepout on both copper layers. Keep metalwork and wiring out of the antenna field. SW1 selects BOOT0 and SW2 pulls EN low. Both are [KMR2 switches](https://www.littelfuse.com/assetdocs/littelfuse-c-k-tactile-kmr2-series-datasheet?assetguid=f782bfc7-b600-4ab5-8c8d-a2a094a642e3) with a 1.9 mm actuator height. R20 and C32 give a nominal 10 ms EN time constant.

Use J15 horizontally **during open-lid bench assembly only**. The 30 mm prism covers plug insertion and ferrule clearance. Remove the service plug before closing. The frozen 3 mm battery bulkhead remains continuous. Opening the battery door does not expose J15. Subsequent OTA or CAN updates require installed and validated firmware. USB VBUS only feeds D7, R23/R24 and Q5 for active-low presence detection. The board needs separate power. R21/R22 are 22 Ω series elements and D5/D6 protect the data lines. USB enumeration, differential impedance, RF performance and behavior with either end unpowered still need bench checks.

The [fit report](../exports/board1_fit.json) covers the populated STEP, operational plug envelopes, IMU, direct lead exits, chassis resistor allocation, frozen hip looms and service travel in standing and folded poses. Selected packages use [OCCT envelope models](../exports/board1_step_models.json). White blocks bound the mating portions outside the headers. The board and mating parts reach 7.92 mm above the top, leaving 3.88 mm under the lid. Clearance under the PCB parts is 1.96 mm. Measure actual housings and latches, and validate strain relief, cable bends and the intervening harness segments beyond the modeled handoffs before release.

## Controller assignments

| Function | GPIO | Interface |
|---|---|---|
| CAN TX / RX | 4 / 5 | SN65HVD230, TWAI at 1 Mbps, R14 terminates this end at 120 Ω |
| STS TX / RX / TXEN | 17 / 18 / 16 | UART1, 1 Mbps. High enables U5 and disables U6. Release after the last stop bit. |
| Left PWM / DIR / BRAKE | 6 / 7 / 15 | External wheel controller |
| Left encoder A / B | 38 / 39 | 3.3 V logic |
| Right PWM / DIR / BRAKE | 40 / 41 / 42 | External wheel controller |
| Right encoder A / B | 1 / 2 | 3.3 V logic |
| SCK / MOSI / MISO / CS / INT1 | 12 / 11 / 13 / 10 / 14 | SPI2 to J10 |
| SDA / SCL | 8 / 9 | I²C0 with 2.2 kΩ pull-ups, 400 kHz target |
| XSHUT FL / FR / RL / RR | 21 / 47 / 48 / 45 | Sequence ToF modules for address assignment |
| VBAT_ADC | 3 | Protected bus divided by 100 kΩ over 18 kΩ, 10 nF. Scale by 118/18 and calibrate. |
| IBAT_ALERT_N | 46 | Digital alert from INA226 at 0x40. Signed current via I²C. R2 is 2 mΩ with IN+ on SAFE and IN− on MOTOR. |
| USB D− / D+ | 19 / 20 | Native USB |
| UART0 TX / RX | 43 / 44 | 3.3 V service interface |
| USB_PRESENT | 35 | Low with VBUS present |
| BOOT | 0 | SW1 |

Leave R5 unpopulated. Configure an alert pull-up after strap sampling and validate the open-drain signal. Review GPIO3, 45 and 46 during boot, especially any external ToF pull-up. See the [ESP32-S3 GPIO reference](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/peripherals/gpio.html). GPIO35 usage assumes the specified N8 module. Recheck any memory variant.

## Harnesses

Read each row in PCB pad order starting at pin 1. MOTOR means +12V_MOTOR, TRUNK means +12V_TRUNK and SERVO means +11V6_SERVO_LEG. **J5 and J6 reverse the two power feeds.** Use side-specific keying or positive identification and continuity checks. Crossing these paths could expose a servo to raw battery voltage. The wheel signal harness uses the associated controller power return.

| Ref | Termination | Pad sequence |
|---|---|---|
| J1 | Direct 16 AWG battery leads | GND, PACK |
| J2 | Horizontal JST SH charge input | PACK, GND. Pack side of F1. Require a protected BMS and externally current-limited 4S LiFePO4 charger within contact and wire ratings. |
| J3 | Direct chassis dump leads | MOTOR, DUMP_LOW. External 2 Ω load required. |
| J4 | Horizontal REDCUBE 7466303 | TRUNK to Board 2 J1 |
| J16 | Horizontal REDCUBE 7466303 | GND to Board 2 J18 |
| J17 | Horizontal JST GH 2 | CAN_H, CAN_L to Board 2 J14 |
| J5 | Left leg and hub power | MOTOR, GND, STS_DATA, GND, SERVO |
| J6 | Right leg and hub power | SERVO, GND, STS_DATA, GND, MOTOR |
| J7 | Kickstand | SERVO, GND, STS_DATA |
| J8 / J9 | JST SH left / right hub signals | PWM, DIR, BRAKE, ENC_A, ENC_B |
| J10 | ICM-42688-P mezzanine | 3V3, GND, SCK, MOSI, MISO, CS, INT1, GND. 2×4 odd/even, 1.27 mm pitch. |
| J11 / J12 / J13 / J14 | JST SH ToF FL / FR / RL / RR | 3V3, GND, SDA, SCL, XSHUT |
| J15 | Horizontal JST GH 1.25 mm | +5V_USB_SENSE, USB_DM, USB_DP, GND, U0TXD, U0RXD |

## Power and limits

Use the [paired trunk schedule](../GATE2B.md) for the insulated 16 AWG supply and return and the twisted CAN pair. The old four-way cable is incompatible.

F1, Q1 and R2 feed the raw motor bus. R13 feeds Board 2 without regulation. Review the 20 A fuse interrupt rating and protect the individual branches separately. U7 generates 5 V through a Schottky-isolated input. U9 is the [1 A AP7361C-33E](https://s3.amazonaws.com/snapeda/datasheet/AP7361C-33E-13_Diodes_Inc..pdf) with tab at ground. Verify LDO dissipation and simultaneous sensor and RF loads.

U10 is an [LTC3891FE](https://www.analog.com/media/en/technical-documentation/data-sheets/3891fa.pdf) with [SiRA80DP switches](https://www.vishay.com/docs/76354/sira80dp.pdf), a [1.5 µH XAL1060](https://www.coilcraft.com/en-us/files/datasheet/xal1060/), 1.5 mΩ current sense and 135 kΩ / 10 kΩ feedback. The target is 0.8 × (1 + 135/10) = 11.60 V. In dropout the rail follows the loaded input less conversion losses. The underside polymer banks use [100 µF 25 V parts](https://www.tme.eu/Document/0035eb5c3a97ba0326d5fb8325ec9952/T521D107M025ATE040.pdf) in the 7343-31 package. C50–59 supply 1,000 µF on MOTOR, C60–66 supply 700 µF on SERVO and C67–71 supply 500 µF on 5 V.

U2, U3 and Q2 switch a 2 Ω chassis load at modeled thresholds near 15.38 V rising and 15.12 V falling. D2 is backup only. Disabling the active dump in the blocked-BMS diagnostic gives 17.49 V on MOTOR. Loss of 5 V bias defeats active protection. Qualify this fault before operation. The blocked case imposes about 115.4 W peak and 3.79 J in 40 ms. The [Vishay LTO 150](https://www.vishay.com/docs/50071/lto150.pdf) requires a properly cooled and clamped case for its rated power. The 6.4 mm chassis allocation includes a 0.40 mm spreader and clip allowance. Clearance to the floor is only 0.10 mm and to the USB sweep only 0.45 mm. This allocation establishes space only. Retention force, insulation, heat sinking, pulse repetition rate, switch safe operating area and actual lead routing remain open.

## Simulation and reproduction

The [transient report](../exports/board1_power_transient_report.json) compares ngspice.dll and an independent backward Euler solver using the same averaged circuit. The cases use a 35 mΩ pack, 0.4 m round-trip AWG16, 20 °C copper, 10 µs current edges, 100 ms surge and 40 ms braking. Logic load is 400 mA including 300 mA on 3V3. The 14 A servo-only check distributes current 40/40/20 at the board. The lower 98% duty limit leaves about 80 mV above the 9 V floor at the board. Connector and downstream cable loss can consume that margin. Validate at the actual actuators. Neither solver models controller silicon, switching ripple, stability, startup, contact aging or thermal extremes.

From the workspace root, run `powershell -NoProfile -File pcb/build_gate2final.ps1` to regenerate the review package. The build uses the configured local KiCad 10 and FreeCAD installations. Add `-VerifyOnly` to rerun ERC, DRC, parity, manifest and report checks with existing exports. The [review BOM](../exports/board1_bom_review.csv) gives component sides and pin order. The chassis load and harness hardware are external to the PCB BOM. The [installed assembly](../../cad/ALICE_Gate2A_With_Board1.FCStd) is a separate read-only document.

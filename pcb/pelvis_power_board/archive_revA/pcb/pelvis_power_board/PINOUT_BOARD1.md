# ALICE • Board 1 | Pelvis power and locomotion

**Engineering hold. Do not fabricate or energize this revision.** The populated stack intersects the frozen lid. The leg supply follows the unregulated pack. A 16 V motor clamp cannot enforce the [ST3215 12 V operating range](https://docs.waveshare.com/ST3215_Servo) of 6–12.6 V. Confirm the exact STS3215 variant or redesign the servo supply before release.

## Controller

Fit an ESP32-S3-DevKitC-1 v1.1 with USB at the rear. J15 takes Espressif J1 and J16 takes J3. Both first pins face forward. Pitch is 2.54 mm along each 22-pin row. The [Espressif layout, pages 1–2](https://dl.espressif.com/dl/schematics/PCB_ESP32-S3-DevKitC-1_V1.1_20220429.pdf) gives 25.40 mm PCB width and 1.27 mm edge offsets, hence 22.86 mm between rows. The stock module has Micro-B sockets. USB-C cable access is assessed as a clearance envelope only.

| Function | GPIO | Interface |
|---|---|---|
| CAN TX / RX | 4 / 5 | U4 SN65HVD230, 1 Mbps TWAI, R14 120 Ω at this end |
| STS TX / RX / TXEN | 17 / 18 / 16 | UART1, 1 Mbps. HIGH enables U5 and disables U6. Release after the last stop bit. |
| Left PWM / DIR / BRAKE | 6 / 7 / 15 | External wheel controller |
| Left encoder A / B | 38 / 39 | 3.3 V inputs |
| Right PWM / DIR / BRAKE | 40 / 41 / 42 | External wheel controller |
| Right encoder A / B | 1 / 2 | 3.3 V inputs |
| SCK / MOSI / MISO / CS / INT1 | 12 / 11 / 13 / 10 / 14 | SPI2 for ICM-42688-P mezzanine J10 |
| SDA / SCL | 8 / 9 | I²C0, 2.2 kΩ pull-ups. Start at 400 kHz. Verify rise time before increasing speed. |
| XSHUT FL / FR / RL / RR | 21 / 47 / 48 / 45 | Sequential ToF address assignment |
| VBAT_ADC | 3 | Protected bus, 100 kΩ over 18 kΩ, 10 nF. Scale by 118/18 before calibration. |
| IBAT_ALERT_N | 46 | Digital alert from U1. Read signed current over I²C, address 0x40. R2 is 2 mΩ, IN+ on SAFE, IN− on MOTOR. |
| USB D− / D+ | 19 / 20 | Remain dedicated to native USB |

[GPIO46 has no ADC](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/peripherals/gpio.html). Confirm reset states on GPIO3, 45 and 46 before any bring-up. The alert pull-up on GPIO46 may conflict with ROM download mode and an external LPn pull-up on GPIO45 may affect flash supply selection. Review both with the selected module. The [v1.1 addressable LED shares GPIO38](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32s3/esp32-s3-devkitc-1/user_guide_v1.1.html). Disable all RGB firmware writes and verify loading at encoder rate. Use a single power source when servicing the module.

## Harnesses

Order runs from pad 1 upward. All power connectors require a keyed mating and polarity review against the actual parts. No raw motor phases or unconditioned 5 V encoder outputs go to the ESP32.

| Reference | Name | Pin sequence |
|---|---|---|
| J1 | J_BAT | GND at chamfer, PACK at flat end |
| J2 | J_CHG | PACK, GND. Pack side of F1. Requires a protected, current-limited 4S LiFePO4 charge path and pack BMS. |
| J3 | J_DUMP | MOTOR, DUMP_LOW. External 2 Ω pulse-rated load. Do not substitute a short. |
| J4 | J_TORSO_TRUNK | TRUNK, GND, CAN_H, CAN_L |
| J5 / J6 / J7 | J_STS_LEG_L / J_STS_LEG_R / J_STS_KICK | SERVO_LEG, GND, STS_DATA. Custom keyed adapter required. Verify pin order and ampacity before connecting servos. |
| J8 / J9 | J_HUB_L / J_HUB_R | MOTOR, GND, PWM, DIR, BRAKE, ENC_A, ENC_B |
| J10 | ICM-42688-P module | 3V3, GND, SCK, MOSI, MISO, CS, INT1, GND. 2×4 odd/even, 1.27 mm pitch. Requires matching module or adapter. |
| J11 / J12 / J13 / J14 | J_TOF_FL / FR / RL / RR | 3V3, GND, SDA, SCL, XSHUT |
| J15 / J16 | Pelvis Spine | J15.21 supplies 5 V. J15.1 and .2 receive module-regulated 3V3. J15.22 and J16.1, .21 and .22 are ground. |

## Power assumptions

F1 is the shared 20 A main fuse. R12 and R13 are 1 mΩ links, not branch protection. Qualify the exact fuse package, DC interrupt rating and branch protection before release. Q1 uses a [P-channel DPAK](https://www.infineon.com/assets/row/public/documents/10/49/infineon-ipd90p03p4l-04-datasheet-en.pdf) with the body diode toward the protected bus. D1 limits gate stress. D4 blocks backfeed from the [5 V buck](https://www.diodes.com/part/view/AP63205). The rails share ground. The S3 regulator supplies the sensors. Verify its current and noise budget with all four ToF modules.

U2, U3 and R7–R10 drive Q2. The modeled comparator thresholds are about 15.38 V rising and 15.12 V falling. The [IRLR7843](https://www.infineon.com/assets/row/public/documents/24/49/infineon-irlr7843-datasheet-en.pdf) switches the external resistor. The modeled pulse imposes roughly 113 W peak and 3.22 J on it. Qualify transient energy, cooling, repetition rate, MOSFET safe operating area and fault response before choosing a part. Its location and leads remain outside the integrated CAD. Loss of 5 V bias disables active protection. The [SMCJ15A specification](https://www.littelfuse.com/assetdocs/tvs-diodes-smcj-datasheet?assetguid=37388813-0d6d-4329-969b-1aa8b7614ac1) allows a breakdown voltage above 16 V.

The 500 Hz loop, 1 Mbps serial buses and sub-10 ms veto are firmware and hardware validation targets. This board audit has no timing or thermal measurements.

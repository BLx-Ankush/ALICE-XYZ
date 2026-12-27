# ALICE 02 · Torso expression and manipulation

**Virtual review only. Hardware release is on hold.** The modeled lift exceeds the frozen trunk connector rating. See [the power report](../exports/board2_power_transient_report.json) before interpreting the voltage checks.

The 1.60 mm board has two 70 µm copper layers. In standing world coordinates the four M3 post centers are at X = −9.5 or 55.5 mm and Y = ±42.5 mm. The board underside is at Z = 275.15 mm. The post grid is 85 × 65 mm. The R3.2 ears extend the outline to 91.4 × 71.4 mm. J2 and J3 face up near the side looms. Each 3.8 mm harness ends in a modeled 4.4 mm sleeve at (39, ±24, 277) mm. The model checks the mated housing at each header and the frozen sleeves. The free wires joining those handoffs still need routing and pull tests.

## GPIO and interfaces

U8 is the ESP32-S3-WROOM-1-N8 with onboard flash. The numbering below refers to GPIO. Connector sequences start at pad 1. Use the [BOM](../exports/board2_bom.csv) and PCB pad numbers to identify orientation.

| Function | GPIO | Electrical path |
|---|---|---|
| TWAI 1 Mbps | TX 4, RX 5 | U4 SN65HVD230 to J1. R14 is R_TERM2, 120 Ω fitted. Remove R14 if this node ceases to be an end of the bus. |
| UART1 at 1 Mbps | TX 17, RX 18, TXEN 16 | U5 AHCT126 drives the 5 V single-wire bus when TXEN is high. U6 LVC125 receives when low. Wait for the last stop bit before releasing TXEN. |
| LD19 UART2 | RX 15, PWM 7 | Receive at 230400 baud with 3.3 V logic. Verify the scanner revision and cable order. |
| I²C | SDA 8, SCL 9 | R17 and R18 pull up to 3.3 V through 2.2 kΩ. Start at 100 kHz and check rise time with the head installed. |
| INA226 | ALERT 46 | U1 address 0x40. R26 is 1.5 mΩ across the upper servo output. This is total current, including output bank charging. It cannot identify an individual stalled motor. |
| I²S microphones | SCK 12, WS 11, FR 13, LR 14 | Two synchronous stereo receive streams. |
| I²S speaker | BCLK 40, LRCK 41, DIN 42, enable 2 | U12 MAX98357A drives a floating bridge output. Keep both speaker leads isolated from GND. |
| WS2812B | 1 | U13 AHCT125 and R38 drive the 5 V LED data line. |
| OLED write bus | SCK 36, MOSI 35 | Head U1 supplies two selects, D/C and reset. |
| Service | D− 19, D+ 20, TX 43, RX 44 | J15 native USB and 3.3 V UART0. SW1 BOOT on GPIO0 and SW2 RESET on EN. |

GPIO46 is a boot strap. R5 is DNP. Verify the low strap during download, then establish and test the pull-up needed by open-drain ALERT after boot. Poll U1 until that is proven. Validate conversion timing and independent overcurrent protection before using any current limit. At 1 mA per count the nominal INA226 calibration is 3413. Verify offset and gain against the actual shunt and sense routing.

## Harness schedule

| Ref | Connector | Order from pin 1 |
|---|---|---|
| J1 | Micro-Fit 4, pelvis trunk | +12V_TRUNK, GND, CAN_H, CAN_L |
| J2 / J3 | Micro-Fit 3, left / right arm | +11V6_SERVO_UPPER, GND, STS_DATA |
| J4 / J5 | Micro-Fit 3, Stewart A / B, three drives each | +11V6_SERVO_UPPER, GND, STS_DATA |
| J6 | GH 8, head J1 | +6V0_MICRO_SERVO, GND, SPI_SCK, SPI_MOSI, +3V3_TORSO, SDA, SCL, STS_DATA |
| J7 | SH 4, LD19 | +5V_TORSO, LIDAR_RX, LIDAR_PWM, GND |
| J8 / J9 | SH 5, front / rear mic | +3V3_TORSO, GND, MIC_SCK, MIC_WS, MIC_SD_FR |
| J10 / J11 | SH 5, left / right mic | +3V3_TORSO, GND, MIC_SCK, MIC_WS, MIC_SD_LR |
| J12 | GH 2, speaker | SPK_P, SPK_N |
| J13 | GH 3, tummy LEDs | +5V_TORSO, LED_DATA, GND |
| J15 | GH 6, service | NC, USB_DM, USB_DP, GND, U0TXD, U0RXD |
| J16 / J17 | GH 3, left / right wrist | +6V0_MICRO_SERVO, GND, STS_DATA |

Board 1 J4 uses Nano-Fit. A custom adapter loom maps pins 1 through 4 straight through to J1. The two housings differ. Use a separate twisted CAN pair. For all servo breakouts use uniquely addressed 5 V bus-compatible devices and verify the supply and signal mapping at the far end. J16 and J17 are exclusively for 6 V devices. The shared return at J6 carries both head supplies.

Remove the rear service cover. Insert the J15 housing horizontally above the sill and lower it 8 mm. Leave service pin 1 isolated. The board needs its own power. R21 and R22 are 22 Ω and D5 and D6 protect the data lines. Check cable strain and enumeration. Routed D+ and D− segment totals are about 46.3 and 39.9 mm with six and two vias respectively. USB impedance, return continuity and eye quality remain unverified.

## Audio setup

Use [both ESP32-S3 I²S peripherals](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/peripherals/i2s.html). Configure I²S0 as master with two 32-bit slots and I²S1 as synchronous full-duplex slave. R35 and R36 connect the two clock domains. GPIO40 and 41 must remain inputs with these links populated. Pair front and rear on the first SD line and left and right on the second. Strap the first mic in each pair left and its mate right at the mic boards. GPIO14 is the second peripheral's RX input. Use GPIO42 for speaker samples. Verify frame offsets and phase before computing time differences. No live array calibration is included.

## Power and limits

The [LTC3891FE](https://www.analog.com/media/en/technical-documentation/data-sheets/3891fa.pdf) drives Q3 and Q4. R27 and R28 set 11.60 V. [TPS54302](https://www.ti.com/lit/ds/symlink/tps54302.pdf) stages U11 and U7 provide 6 V and 5 V. D4 and local reservoirs filter the common-ground logic branch. U9 is the [standard SOT223 AP7361C](https://www.diodes.com/datasheet/download/AP7361C.pdf) with ground tab. Budget about 0.72 W dissipation at the modeled 425 mA. Verify temperature, output tolerance, RF peaks and transient response.

The proposed 280 mm one-way feed uses 240 mm AWG14 with 20 mm AWG18 tails at both ends of each power conductor. The simulation assumes 2 mΩ per mated contact, 0.2 mΩ per splice and no simultaneous lower-body surge. The worst required duty case leaves only 5.6 mV at the servo header before actuator cabling. A 5 mΩ contact case fails. Inspect the [voltage plot](../exports/board2_power_review.png) and [copper extraction](../exports/board2_power_copper.json).

**Do not release the 10 A operating point.** The modeled 100 ms event draws 10.74 A through the single supply and return contacts of [Board 1 J4, rated at 8 A per contact](https://www.molex.com/en-us/products/part-detail/1053131304). Check [Board 2 Micro-Fit ratings](https://www.molex.com/content/dam/molex/molex-dot-com/products/automated/en-us/productspecificationpdf/436/43650/PS-43650-001.pdf?inline=#page=7) for both loaded contacts and the exact wire and terminal. The 6.4 A servo diagnostic draws 7.08 A through the trunk. It gives no proof of 250 g lift performance. A revised feed or validated pulse and protection envelope is required.


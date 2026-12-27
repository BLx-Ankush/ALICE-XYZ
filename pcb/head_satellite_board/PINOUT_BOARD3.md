# ALICE 03 · Head satellite and crown

The 42 × 28 × 1.00 mm hub and the 15 × 12 × 1.00 mm crown breakout each use two 35 µm copper layers. Both connect to the common-ground torso controller. The [head drawing](../exports/board3_head_3d_installed.png) shows the hub on its removable carrier. The original seam bosses remain solid.

## Neck cable

J1 is the GH 8-pin mate for torso J6. Use a straight pin-number mapping. The 6 V and 3.3 V rails change names at the head. D1 through D7 protect the seven non-ground lines. C6 provides 100 µF near the antenna power distribution.

| Pin | Net | Function |
|---|---|---|
| 1 | +6V0_ANT | Two 6 V antenna actuators |
| 2 | GND | Shared power and signal return |
| 3 | SPI_SCK | Both OLED clocks from GPIO36 |
| 4 | SPI_MOSI | Both OLED data inputs from GPIO35 |
| 5 | +3V3_HEAD | Eyes, expander, IMU and touch |
| 6 | SDA | I²C data, GPIO8 |
| 7 | SCL | I²C clock, GPIO9 |
| 8 | STS_DATA | 5 V half-duplex serial bus |

**The combined current returning on pin 2 limits the head.** [JST GH](https://www.jst-mfg.com/product/pdf/eng/eGH.pdf) is rated 1 A with AWG26. Check both antenna stalls plus logic and display draw. The torso converter's 3 A target includes the two separate wrist branches. It cannot all pass through J1. Validate voltage drop and logic ground bounce before actuation.

## Local wiring and firmware

| Ref | Pins in order | Detail |
|---|---|---|
| J2, J3 | 3V3, GND, SCK, MOSI, DC, CS, OLED_RST | Left and right SH 7-pin eyes. Select one at a time. |
| J4 | 3V3, GND, SDA, SCL, IMU_INT | SH 5-pin to the existing ICM-42688-P module. Strap for I²C and check address 0x68 or 0x69. |
| J5 | 3V3, GND, SDA, SCL, TOUCH_N | SH 5-pin to crown J1. R3 pulls CHANGE high. |
| J6, J7 | +6V0_ANT, GND, STS_DATA | SH 3-pin left and right. Use separate bus IDs. |
| H5, H6 | Mechanical only | J_CAM_STEREO_PASS secures the camera flex stack. |

U1 is a [PCA9538](https://www.nxp.com/docs/en/data-sheet/PCA9538.pdf) at 7-bit address 0x70. P0 and P1 select left and right. P2 drives D/C and P3 drives shared reset. P4 and P5 read TOUCH_N and IMU_INT. P6 and P7 are spare. Initialize output register 1 to 0x03 before writing 0x30 to configuration register 3. This keeps both selects high, reset low and the spare outputs low. After the panel reset interval, raise P3. Complete each I²C select or D/C transaction before sending SPI data. Serialize both display writes. Poll register 0 for input status because the expander interrupt has no neck conductor. Use sensor timestamps and FIFO reads for gaze data.

The crown U1 is an [AT42QT1070-M](https://www.microchip.com/content/dam/mchp/documents/OTH/ProductDocuments/DataSheets/Atmel-9596-AT42-QTouch-BSW-AT42QT1070_Datasheet.pdf) in communications mode at 0x1B. Use KEY0 through R1 (4.7 kΩ) to TP1. A straight 15 mm contact envelope reaches the frozen crown electrode. Set unused channels inactive. Calibrate after closure and evaluate false triggers during radio, camera and actuator activity. Establish spring preload and compliance separately.

## Mechanical integration

The carrier locates in the existing 12 mm head floor opening with an 11.68 mm OD sleeve and an 8.6 mm bore. Clock the spine toward −X before attaching four removable 0.3 mm adhesive feet. H1 through H4 sit at (±18, ±11) mm around the deck center. Use four nylon M2 screws in the added carrier. The contact coupon sits on a rear shelf. Verify pullout, adhesive life and spine vibration. The [mass estimate](../exports/board3_mass_report.json) is 5.35 g for the populated hub and 9.69 g with crown and carrier hardware, excluding external plugs and looms. Steel screws would raise the latter estimate to 10.37 g.

The [neck section](../exports/board3_neck_section.step) reserves a 0.4 mm jacket around eight wires and two individually shielded 5.6 × 0.30 mm USB2 camera flexes. Use three AWG26 supply/return conductors up to 1.05 mm OD and five AWG30 signals up to 0.85 mm OD. Stack flexes centrally on the easy bend axis with a slip separator. The [section check](../exports/board3_neck_packing.json) gives 0.15 mm minimum nominal spacing. Feed unterminated tails through the neck before attaching housings. Provide short strain-relieved service bends on the camera side of the clamp, splitting symmetrically to the 60 mm baseline.

Each camera needs its own impedance-controlled data pair, power, return and shield to a separate synchronized host or bridge. No camera signals use the eight conductors. H5/H6 provide mechanical retention only. There is no video receiver on either board. Confirm cable availability, current, 90 Ω differential geometry, return path, eye quality, bend and twist fatigue, and pinch across motion. The straight packing section and the frozen S-shaped outer tube do not prove full moving flex clearance.


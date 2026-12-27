# ALICE Gate 2 · Electrical closure for Gate 3

Use [the computed decision](exports/gate2_complete_status.json) and [release hashes](exports/gate2_sha256.json) together. This package supports virtual integration and firmware development. Fabrication, energization and load testing remain on hold for bench qualification.

| Board | Active interfaces | Manufacturing review | Installed inspection |
|---|---|---|---|
| Pelvis Rev C | [Pinout](pelvis_power_board/PINOUT_BOARD1.md) · [BOM](exports/board1_bom_review.csv) | [Gerbers](exports/board1_pelvis_gerbers.zip) · [STEP](exports/board1_pelvis.step) | [Pelvis](exports/board1_pelvis_3d_installed.png) |
| Torso Rev B | [Pinout](torso_expression_board/PINOUT_BOARD2.md) · [BOM](exports/board2_bom.csv) | [Gerbers](exports/board2_torso_gerbers.zip) · [STEP](exports/board2_torso.step) | [Torso](exports/board2_torso_3d_installed.png) |
| Head unchanged | [BOM](exports/board3_bom.csv) | [Gerbers](exports/board3_head_gerbers.zip) · [STEP](exports/board3_head.step) | [Head and crown](exports/board3_head_3d_installed.png) |
| Crown unchanged | [BOM](exports/board3_crown_bom.csv) | [Gerbers](exports/board3_crown_gerbers.zip) · [STEP](exports/board3_crown.step) | On removable carrier |

The [pelvis Rev B archive](pelvis_power_board/archive_revB/manifest.json) and [torso Rev A archive](torso_expression_board/archive_revA/manifest.json) retain the original status reports, source and exports at workspace-relative paths. They contain 66 and 120 entries. The paired build verifies both archives, the 361 Gate 1 files and 34 protected head and crown files. It compares U8 pad maps against both prior boards.

## Trunk and shared rear rib

| Pelvis | Torso | Circuit | Construction |
|---|---|---|---|
| J4 | J1 | +12V_TRUNK | 280 mm insulated 16 AWG |
| J16 | J18 | GND | 280 mm insulated 16 AWG |
| J17 pins 1, 2 | J14 pins 1, 2 | CAN_H, CAN_L | Twisted pair, horizontal JST GH, common reference via power return |

Remove the Rev A four-contact adapter from the harness schedule. The [Würth REDCUBE 7466303](https://www.we-online.com/components/products/datasheet/7466303.pdf) right-angle M3 terminal has a catalog maximum rating of 50 A at 20 °C and a maximum torque of 0.4 N·m. This gives 4.66× the original 10.74 A and 3.11× the modeled 16.079 A loaded lift peak. The 50 A figure applies to each terminal. Continuous rating of the complete installed path still needs verification. Use 16 A continuous as the minimum assembled-path qualification point and check actual transients separately. The new harness model uses four individual joints, each limited to 3 mΩ by design. At 16 A that allows 0.768 W per joint. Measure all four by Kelvin method, including the crimp, and repeat after heat and vibration. Verify insulation, polarity, lug retention, tooling clearance, fuse coordination and temperature rise before any release.

The [section STEP](exports/board2_trunk_section.step) places two Ø2.12 mm power envelopes, a 0.12 mm separator and a Ø1.70 mm CAN twist sweep inside the frozen Ø5.30 mm bore. Two Ø0.78 mm insulated signal wires on 0.425 mm twist radii fit the sweep. The 51.35 mm straight section has 0.05 mm minimum gap between modeled elements and 0.15 mm minimum gap to the bore. Select thin-wall power wire to the envelope and resistance limits. [TE 55A0111-16-9](https://www.te.com/en/product-216016-004.html) is a candidate pending procurement checks. Check insulation tolerances, the bends beyond the handoffs, strain relief and CAN common-mode noise under switching current. The shared rib cannot provide independent EMI channels.

## Servo power

U10 uses [LT8210FE Pass-Thru](https://www.analog.com/media/en/technical-documentation/data-sheets/lt8210.pdf), with boost below the window, both high sides on in the window and buck above it. The existing +11V6_SERVO_UPPER net now operates with nominal 9.87 V and 11.40 V thresholds from 88.7 kΩ / 10 kΩ and 104 kΩ / 10 kΩ dividers. The lower upper-limit setting leaves room for ±1.45% reference and divider sensitivity under braking. The [archived feed calculation](exports/trunk_feasibility.json) explains the bypass limitation.

The bridge uses four [SiRA12DP MOSFETs](https://www.vishay.com/docs/63786/sira12dp.pdf) and a [Coilcraft XAL1060-222MEC](https://www.coilcraft.com/en-us/products/power/high-voltage-inductors/xal/xal1060/xal1060-222/) 2.2 µH inductor, 5 mΩ maximum DCR and 6 mm height. The output bank uses seven 100 µF polymer capacitors. R45 senses inductor current at 2 mΩ. R26 senses the upper output at 1.5 mΩ. The IMON resistor of 68.1 kΩ targets about 16.4 A average output limit. The trunk also feeds auxiliary branches.

At 300 kHz, four times 45 nC per cycle implies 54 mA of gate charge current. Verify the driver supply at low input voltage, D8/D9 leakage at temperature, effective bootstrap and driver capacitances under bias, feedback and gate routing, switching overshoot, shunt Kelvin error, compensation and thermal behavior. Qualify R13, traces, return pours and the 20 A fuse with concurrent loads. The 3 A micro-servo test is an aggregate rail case. It does not authorize 3 A through a wrist header or the shared head return.

## Electrical evidence

[Transient data](exports/board2_power_transient_report.json) · [Waveform comparison](exports/board2_power_review.png) · [Source resistance](exports/board2_power_upstream.json) · [Torso copper](exports/board2_power_copper.json) · [Pelvis transients](exports/board1_power_transient_report.json)

The 26 trials use KiCad ngspice.dll and an independent Python Radau integration. Both apply the same averaged power-stage assumptions. The acceptance comparison bounds extrema differences to 15 mV and 120 mA. It does not characterize the actual switching controller. The voltage checks end at board distribution headers. They exclude servo lead loss, simultaneous wheel or lower-body pulses, controller startup details, switching ripple and thermal limits.

| Measurement | Result | Virtual criterion |
|---|---:|---:|
| 10.2 V loaded, 10.74 A upper + 3 A micro, four 3 mΩ joints | 9.725 V | ≥9.20 V target |
| Minimum loaded lift, hot copper, low reference, 3 A preloaded | 9.579 V | ≥9.20 V target |
| Largest loaded lift current, hot copper, high reference | 16.079 A / 50 A = 0.322 | ≤0.72 |
| Minimum energized upper rail including diagnostic cases | 9.496 V | ≥9.00 V |
| Peak braking at 15.403 V trunk input | 11.588 V | ≤11.65 V |
| Minimum logic and MCU including diagnostic cases | 4.950 V / 3.284 V | ≥4.75 V / ≥3.25 V |
| Largest absolute trunk pulse including 7.5 V recovery | 31.312 A / 50 A = 0.626 | ≤0.72 |

Combined lift uses 10 µs edges and a 100 ms plateau, 1.25 A logic including 425 mA MCU, 250 mA pelvis idle, 55 mA bias and 14.5 mΩ/m wire. Both PCBs use 70 µm copper per side. Hot sensitivity scales copper resistance by 1.216 and increases bridge losses. Additional trials use 5 mΩ joints. The intentional off interval of soft start uses a settled-voltage check. The 7.5 V diagnostic produces −31.312 A reverse and +30.416 A forward pulses. Check reverse-current protection, input reservoir discharge and fuse I²t separately. The active dump and backup TVS still require fault and thermal testing.

**Battery boundary.** Certification assumes 10.2 V at the loaded pack terminals. In the separate 10.2 V open-circuit model, the 35 mΩ pack falls to 9.639 V during the combined lift. That sensitivity holds the BMS closed below the 10.0 V cutoff. Treat this as the depleted-pack boundary. Gate 3 must inhibit heavy lifts and enter Hungry Mode below 12% SoC, then initiate zero-watt auto-park at 5% before cutoff. These firmware behaviors and the BMS timing remain untested here.

## Installed verification and reproduction

The [installed assembly](../cad/ALICE_Gate2_Complete_3Boards.FCStd) and [fit report](exports/gate2_complete_fit.json) cover standing neutral, fold to carry and excited high lift. Modeled solids show zero overlap and maximum mounting-axis error below 0.0001 mm. Board 1 reaches 7.92 mm above its surface, with 3.88 mm lid clearance. The mating lug envelope uses a 0.6 mm formed tab with 5.7 mm outside diameter, 2.72 mm barrel and short lead. Manufactured parts, plug latches, cable elbows and installation tools need separate checks. The pelvis service connector is bench-only with lid open. The torso service connector uses the removable rear cover.

Run `powershell -NoProfile -File pcb/build_gate2final.ps1 -VerifyOnly` from the workspace root to rerun KiCad severity-all ERC and DRC with parity on Boards 1 and 2, compare prior head and crown evidence and validate the hashes. Omit `-VerifyOnly` for a new paired build and fresh release manifest. The project rule exceptions are listed in the status JSON. The hashes use workspace-relative keys and exclude the final decision and the manifest itself. The decision records the manifest digest.

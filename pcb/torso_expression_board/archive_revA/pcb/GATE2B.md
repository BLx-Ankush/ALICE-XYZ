# Gate 2B · ALICE upper-body electronics

**Virtual checks passed. Hardware release remains on hold.** Board 1 J4 carries a predicted 10.74 A during a 100 ms lift. Its [8 A per-contact rating](https://www.molex.com/en-us/products/part-detail/1053131304) does not establish pulse capability. The design keeps all frozen files intact. Gerbers are for engineering review only.

[Machine-readable status](exports/gate2_complete_status.json) · [FreeCAD integration](../cad/ALICE_Gate2_Complete_3Boards.FCStd) · [Interface survey](exports/gate2_interfaces.json) · [Pose evidence](exports/gate2_complete_fit.json)

| Assembly | Design | Review | Outputs |
|---|---|---|---|
| Torso | [KiCad](torso_expression_board/alice_torso_manip.kicad_pro) · [Pinout](torso_expression_board/PINOUT_BOARD2.md) | [Installed](exports/board2_torso_3d_installed.png) · [Schematic](exports/board2_schematic.pdf) · [BOM](exports/board2_bom.csv) | [STEP](exports/board2_torso.step) · [Gerbers](exports/board2_torso_gerbers.zip) |
| Head | [KiCad](head_satellite_board/alice_head_hub.kicad_pro) · [Pinout](head_satellite_board/PINOUT_BOARD3.md) | [Installed](exports/board3_head_3d_installed.png) · [Schematic](exports/board3_schematic.pdf) · [BOM](exports/board3_bom.csv) | [STEP](exports/board3_head.step) · [Gerbers](exports/board3_head_gerbers.zip) |
| Crown | [KiCad](head_satellite_board/crown/alice_crown_touch.kicad_pro) | [Carrier](exports/board3_carrier.step) · [Schematic](exports/board3_crown_schematic.pdf) · [BOM](exports/board3_crown_bom.csv) | [STEP](exports/board3_crown.step) · [Gerbers](exports/board3_crown_gerbers.zip) |

## Read the voltage gate with the current limits

[Power plot](exports/board2_power_review.png) · [Transient data and assumptions](exports/board2_power_transient_report.json) · [Routed copper model](exports/board2_power_copper.json)

| Case | Simulated result | Interpretation |
|---|---|---|
| Blocked BMS at 15.403 V | 11.6341 V servo and 6.0072 V micro peaks | Below 12.40 V and 6.30 V |
| 10.2 V open circuit, 10 A upper, 98% duty | 9.0056 V servo, 4.9713 V logic, 3.2838 V MCU minima | Voltage pass with 5.6 mV servo margin |
| Same lift, 99% duty | 9.0904 V servo minimum | Peak trunk current 10.7361 A |
| 5 mΩ contacts, 99% duty | 8.9618 V servo minimum | Fails |
| 3 A on the micro rail during lift, 99% duty | 8.9240 V servo minimum | Fails |
| All AWG18, 98% duty | 8.9538 V servo minimum | Fails |
| Diagnostic 6.4 A upper, 98% duty | 9.3343 V servo and 7.0816 A trunk peak | Lower demand only. No proof of lift torque. |

The two numerical solvers use the same averaged assumptions. Agreement tests numerical implementation. It does not validate converter dynamics, component tolerances, thermal performance, switch ripple, overload protection or power integrity at the actuator. The lift represents the specified electrical demand. There was no mechanical payload trial. The 15.403 V input is imposed at Board 1. All tests and the open-circuit source budget are documented in the report, including brownout and initial power-up diagnostics.

Resolve the current path and dropout margin together. Verify the power pair, terminations, fusing, pack resistance and actual contact temperatures across the full duty profile. Establish compliance with the neck connector's combined return limit. Independently review the PCB for fabrication rules on 70 µm copper, high-current loops, Kelvin sensing, EMC and interface impedance. Obtain actual package drawings, measure the cable lengths and validate flexible strain relief and physical insertion before release.

## Scope of fit

The 700-object assembly preserves the approved pelvis board. Its original static fit evidence remains in [the Board 1 report](exports/board1_fit.json). The new audit checks the added boards against every surrounding part, each other, existing looms, local fixtures and plug envelopes in standing, fold-to-carry and excited high lift. It also checks the rear service sweep with the removable cover off. Seven library model types use geometric envelopes. The arm and neck cables end at modeled handoffs. The [cross-sections](exports/board3_neck_packing.json) demonstrate nominal packing only. Verify dynamic wiring and the passive camera flex with actual cables. The [hub mass](exports/board3_mass_report.json) is a volume estimate.

## Reproduction

Run in a private PowerShell process from the workspace root on this workstation.

~~~powershell
powershell -NoProfile -ExecutionPolicy Bypass -File pcb/build_gate2b.ps1 -VerifyOnly
~~~

This reads the frozen assembly, reruns all three KiCad ERC and DRC jobs, verifies existing exports, cross-checks the routed GPIO map and updates the status. Omit `-VerifyOnly` to regenerate the three editable projects, route them, export the files, solve the power cases and repeat OCCT checks and renders. Full regeneration overwrites Gate 2B work. Keep the source generators in sync with any manual changes. The scripts use the local KiCad 10 installation, Studio Python, the Gate 1 FreeCAD launcher, Poppler and workspace-local caches.


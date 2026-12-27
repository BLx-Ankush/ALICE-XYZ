---
name: alice-embodied-pipeline
description: Use for Project ALICE v1.1 design, local MCP staging, CAD, dual PCBs, firmware, Cortex, RL, simulation and evidence reviews in ALICE or Robotics_Studio.
---

# ALICE engineering workflow

Resolve every project path from `D:\MODELS STORAGE\ALICE` even when opened from Studio. Read `docs\SRS_v1_1.md`, `docs\KINEMATIC_TREE.json`, `docs\ACTUATOR_AND_SENSOR_BOM.json` and `alice_paths.py` there before changing a design. Treat v1.1 as locked. Record proposals separately. Start clean, without importing any Robotic_Head assets. Put new models, CAD, boards, firmware, policies, worlds, logs, fixtures, temporary files and build caches under ALICE. Keep Studio's interpreter, staging tools and server installations as references. Use `build_env()` in child processes, `-B` for Python and the existing `D:\.platformio` core if populated. Pin espressif32@6.9.0. Do not change Windows PATH.

## Working sequence

1. Check the active gate, revision and evidence. Preserve unsaved work. Preview the required server using the full launcher path. Run at most one heavy GUI among FreeCAD, KiCad and Webots. Stage Wokwi separately. Only use `-Apply` for an authorized switch. Never expose, source or commit a token. Keep `firmware\.env` private.
2. Retain 23 driven coordinates. The seven mobility axes include the zero-hold-power kickstand, eight arm axes include both coupled two-finger grippers, and six parallel Stewart drives plus two antenna drives provide eight head axes. Keep both six-axis IMUs, compensated waist LiDAR, front/rear cliff ring, Style 2 stereo brow cameras and OLED eyes, touch, four INMP441 mics, chest speaker and diffused gauge. Preserve offline follow-me and petting. Preserve the 12% Hungry trigger, 5% auto-park priority and locked Fold-to-Carry draw below 2 W.
3. Validate the affected contracts below and attach evidence for the actual revision. Use new versioned outputs. Report missing measurements as pending. Never transfer acceptance from another model.

## Five gates

- **G1 Mechanics.** Target 520 mm standing (500–550 mm), ≤ 340 mm locked and ≤ 5.5 kg. Check the grip over folded CoM, 100–250 g payload, shielding and fenders. Model every physical connector. Run Axial Mating & Continuity Check on all mates and all six parallel paths. Require 0.1–0.5 mm running fits, reject floating gaps > 1.0 mm and check exact swept B-Rep interference. Run CalculiX with safety factor ≥ 2.0. Use OrcaSlicer PLA 0.4 mm nozzle, 3 walls and 20% infill plus purchased masses. Transfer measured inertias.
- **G2 Electronics.** Check ALICE_Pelvis_Power_Locomotion and ALICE_Torso_Expression_Manip. Resolve chemistry and voltage before hardware release. Verify MOSFET/ideal-diode and regenerative clamp transients with ngspice.dll. Require zero ERC and DRC errors including schematic parity. Check CAN/RS485 timing, 7.4 V servo supply and isolated 5 V and 3.3 V logic.
- **G3 Firmware.** Build both ESP32-S3 targets, verify Wokwi fixtures and measure balance at 500 Hz, local cliff veto < 10 ms and voice reaction < 50 ms. Measure actuator delay, saturation and deadband. Exercise offline, battery, carry, loss-of-link and veto paths with recorded power measurements.
- **G4 Parity.** Match CPU MuJoCo and headless Webots R2027a for open-loop and closed-loop ONNX trials. Keep aligned traces. Require RMSE ≤ 2°, peak divergence ≤ 5° and settling delta ≤ 100 ms.
- **G5 Staging.** Preserve the full catalog, per-destination overrides, unrelated servers and backups. Check one managed server in Studio, the user config and ALICE. Reference counts are FreeCAD 23, KiCad 47 write / 19 readonly (core,drc), MuJoCo 29 and Webots 35 (minimal). Measure actual client exposure separately. Wokwi count remains unverified.

```powershell
Set-Location -LiteralPath 'D:\MODELS STORAGE\ALICE'
& 'C:\Users\NSPIRA\Documents\Robotics_Studio\Switch-Stage.ps1' -Stage mujoco
& 'C:\Users\NSPIRA\Documents\Robotics_Studio\.venv\Scripts\python.exe' -B -S .\test_alice_spec.py
```

Valid stages are freecad, kicad, mujoco, webots and wokwi. Preview by default. Reload the client after an approved apply and examine its effective server list. Retain stage backups privately for recovery. Record tool versions, inputs, metrics, failures, next checks and evidence paths for each gate. A passing contract suite does not qualify a physical robot.

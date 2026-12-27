# Project ALICE | System requirements specification v1.1

**Locked design targets · clean-sheet baseline · implementation evidence pending**

This revision defines the machine to build. Passing `test_alice_spec.py` establishes workspace and contract consistency only. Keep gate decisions open until measurements for the actual revision exist. The controlled data files are [KINEMATIC_TREE.json](KINEMATIC_TREE.json) for physical connectivity and gate limits and [ACTUATOR_AND_SENSOR_BOM.json](ACTUATOR_AND_SENSOR_BOM.json) for drive ownership, devices and behavior thresholds.

## A01 · Storage and provenance

Use `D:\MODELS STORAGE\ALICE` for every ALICE model, asset, board, program, world, policy, export, test fixture and new cache. Begin from original designs. Import no Robotic_Head geometry, electronics, firmware, weights or test results. Use `alice_paths.py` and pass `build_env()` to child tools. Set the working directory to the relevant ALICE subsystem. Pin `espressif32@6.9.0` and reuse the populated `D:\.platformio` core. If absent use `.cache\platformio`. Keep slicing scratch in `.cache\slicer_temp` and training checkpoints in `.cache\rl_checkpoints`.

The installed Studio interpreter, staging library, server installations, launcher and mirrored skill remain Studio references. Only explicit stage applies change existing client settings. Never source or display `firmware\.env`. Use `firmware\.env.example` for distribution. Keep local configs, tokens and backups outside version control.

| Directory | Artifacts |
|---|---|
| cad | Original subassemblies, exports and FEM decks |
| pcb | Pelvis power and torso expression designs, exports and SPICE |
| firmware | Pelvis and torso spine builds, Wokwi and exports |
| rl_training | Environments, policies and exports |
| simulation | Worlds, controllers, PROTOs and exports |
| cortex | Wireless PC conversation, vision, SLAM and Hungry/Fold coordination |

## A02 · Body and carry envelope

Target **520 mm** standing, accepting **500–550 mm**. The locked Fold-to-Carry Battery Saver pod must measure **≤ 340 mm** including folded appendages. Total operating mass including the pack, fasteners, covers and cables must be **≤ 5.5 kg**. Mount the battery low in the pelvis. Place the ergonomic grip on the rear upper torso over the whole-body center of mass in the carry pose. Verify balance by measuring the loaded suspension line and tilt. Provide dust/splash-shielded joints and wheel fenders for indoor and outdoor operation. Ingress rating, test exposure and grip load case require definition before release.

## A03 · 23 controlled degrees of freedom

Use pelvis as the root. Fixed torso, collar and head mounts add no motion coordinates. Read the parallel edges in the JSON as six branches terminating on one head plate. Link and mesh IDs are design requirements. Exact transforms, travel, torque ratings, anchors and fastener dimensions await engineering.

| Subsystem | Count | Driven coordinates and function |
|---|---:|---|
| Mobility | 7 | Each side L/R drives hip_pitch, knee_pitch and wheel. Independent left/right pitch permits slope and curb leveling, active shock suspension and step/stair climbing. The seventh drive, kickstand_pitch, retracts the belly stand. Parked holding power must be 0 W. |
| Manipulation | 8 | Each side drives shoulder_pitch, shoulder_roll, elbow_pitch and one compliant torque-feedback gripper. Its two fingers share one aperture coordinate. Test 100–250 g payloads, flush folding clear of the waist LiDAR plane and assisted self-righting after a fall. |
| Neck and head | 8 | Six servo horns on the open torso collar drive six visible rods with ball ends to the head plate. Verify all three translations plus roll, pitch and yaw, including bobbing, tilt and stair horizon leveling. Two independently driven expressive spring antennas complete the count. |

**Zero invisible floating joints.** Give every motor, horn, tie-rod, ball joint, linkage pin, kickstand and wheel a distinct visible 3D mesh. The Axial Mating & Continuity Check must follow each parent, drive, transmission and child, each coupled finger, the fixed mounts and all six endpoints on each platform. Check coaxial axes, signed engagement, contact faces and unintended separation. Require **0.1–0.5 mm** running clearance at moving fits. Reject any floating interface gap **> 1.0 mm**. The gap limit never relaxes a running fit. A missing mesh, missing mate, disconnected body or unconstrained joint fails G1. Check assembled geometry over the full accepted travel, including fold, carry, park and self-righting. Verify simultaneous rod closure and full-rank Stewart motion without counting the platform pose twice.

## A04 · Tier 2+ perception and expression

- Face Style 2 uses a curved dark visor, animated digital OLED eyes and hidden brow stereo 3D RGB cameras. Verify synchronized stereo calibration and field of view through the visor.
- Capacitive petting pads cover the head crown. A 360° four-microphone INMP441 I2S array commands a snap-to-voice reflex in **< 50 ms**. Measure acoustic onset to first directional motor command. Verify chest speaker feedback and diffused chest/tummy Heartbeat & Hunger LED gauge indications.
- A waist-mounted 360° LD19-class Mini-LiDAR uses pelvis IMU tilt compensation. Check the scan plane with both arms stowed. Use two six-axis IMUs, one on the pelvis for balance and one in the head for leveling.
- Front and rear multi-zone cliff/pit ToF sensors form a ring. Require **< 10 ms** from hazard presentation to local drive veto, including sensor acquisition, scheduling and output. Record worst-case traces in both directions. Prove the sensor budget on hardware. A 500 Hz control rate alone cannot establish this latency.

## A05 · Power, control and communications

| Board | Required functions |
|---|---|
| `ALICE_Pelvis_Power_Locomotion` | 4S1P LiFePO4 12.8 V nominal input (14.6 V max charge, 10.0 V cutoff), covered manual charge port, MOSFET/ideal-diode anti-brownout path, regenerative braking clamp, direct 12.8 V wheel hub and STS3215-12V leg/kickstand drives (no intermediate high-current servo buck), pelvis IMU, cliff ToFs and kickstand. ESP32-S3 #1 runs the 500 Hz physics, balance and cliff-veto loop with a 2 ms period. |
| `ALICE_Torso_Expression_Manip` | Direct fused 4S1P LiFePO4 12.8 V feed for the STS3215-12V smart serial servo bus (no intermediate high-current servo buck), isolated 5 V and 3.3 V logic, ESP32-S3 #2, four-mic I2S, speaker amplifier, SPI OLED, touch pads, tummy gauge and wireless PC/phone bridge. Require STS3215-12V position, current and torque feedback. Qualify the exact feedback implementation. |

Use a CAN or RS485 backbone between boards. Select the transport after latency, loss and fault tests. Give local balance and cliff veto precedence over wireless, owner-seek and learned actions. Define safe state transitions for sensor loss, link loss and stale commands before powered motion. Test offline follow-me and petting with the Cortex disconnected. The wireless PC Cortex handles conversation, vision, SLAM and high-level mode coordination.

**Power decision locked (v1.1 Pass 1A).** Standardize on a **4S1P LiFePO4** pack (`12.8 V` nominal, `14.6 V` max charge, `10.0 V` cutoff, `~142 x 74 x 38 mm` envelope, `560 g` mounted low in the pelvis) so `12 V` smart serial bus servos (`STS3215-12V`, `45.2 x 24.7 x 35.0 mm`, `55 g`, `30 kg·cm`) and `12.8 V` hub wheels run safely within voltage limits without an intermediate high-current servo buck. Qualify the LiFePO4 pack, charger, BMS, protection thresholds and regeneration clamp strictly for the `10.0–14.6 V` window (never substitute a Li-ion charge profile). See [Victron, Lithium iron phosphate batteries, §2](https://www.victronenergy.com/upload/documents/Manual-Lithium-iron-phosphate-%28LiFePO4%29-battery-EN-NL-FR-DE-ES-A5.pdf#page=5). Leave camera transport, final sensor counts, conductor sizing and motor SKUs open until validated.

## A06 · Signature modes

| Trigger | Required response | Acceptance evidence |
|---|---|---|
| Battery crosses to ≤ 12% and remains > 5% | Hungry Owner-Seek approaches an identified owner on a safe path, droops antennas, displays amber tummy gauge and hungry eyes and asks for the covered charger to be connected. Hold safely when no owner or route is available. | Replay 13%, 12% and 6% with and without owner tracking, including a cliff veto. |
| Battery reaches ≤ 5%, including a direct jump | End seeking, stop travel and auto-park on the belly stand. Parking takes priority over seeking. | Replay 5% and 4%, verify stable support and measure zero stand holding power. |
| Fold-to-Carry Battery Saver requested | Stabilize, stow the arms and antennas and lock the pod before indicating carry readiness. Suppress locomotion while carried. | Verify lock feedback, grip balance, ≤ 340 mm overall height and total pack draw **< 2 W** in the settled state. Report lock failure without declaring carry readiness. |

## Verification and traceability

These five contracts adapt Studio's verification methods to ALICE. Each report must record revision, input IDs, settings, test conditions, measurements, thresholds, uncertainty, evidence locations and unresolved checks. Save evidence under the corresponding subsystem on D. Missing evidence keeps the gate pending.

| Gate | Coverage | Required evidence for acceptance |
|---|---|---|
| G1 · Mechanics | A02, A03 | Perform axial and swept B-Rep checks. Require zero unintended common solid volume and record minimum pair distances by fit. Bounding boxes alone cannot pass. Run headless CalculiX on load-bearing members including neck and carry mounts with documented loads, constraints, mesh and material limits. Minimum safety factor 2.0. Slice PLA in OrcaSlicer CLI with 0.4 mm nozzle, 3 walls and 20% infill. Combine G-code grams with purchased-part masses. Transfer measured masses, centers and inertias to both engines. |
| G2 · Electronics | A04, A05 | Both boards must pass kicad-cli ERC and DRC with --schematic-parity and zero errors. Save ngspice.dll traces for startup, sag, brownout and regenerative braking with documented source and load corners. Check rail limits against chosen components and the approved pack. Retain per-board reports and bench correlation. |
| G3 · Firmware and actuation | A03–A06 | Build both ESP32-S3 targets and exercise Wokwi fixtures. Capture hardware timing for the 500 Hz loop, cliff veto, voice reflex, power and state tests. Measure per-axis latency, deadband and torque saturation and transfer those values to both simulations. Old head servo constants are excluded. |
| G4 · Simulation parity | A02–A06 | Pair open-loop commands and closed-loop ONNX rollouts in CPU MuJoCo and headless Webots R2027a (--batch --mode=fast --no-rendering). Match inertia, actuation, initial state, clocks, inputs, policy and settling criterion. Retain aligned traces for both modes. Require joint RMSE ≤ 2°, peak divergence ≤ 5° and absolute settling-time difference ≤ 100 ms. Unwrap wheel angles consistently. |
| G5 · Tool staging | A01 | Preview all stages, test config preservation, backups and rollback, and verify one managed server per destination. Run at most one heavy GUI. Measure actual tools exposed in the client including unrelated servers. The 47-tool reference ceiling applies to the managed profile. Confirm the selected Wokwi credential privately. |

Run `test_alice_spec.py` with the Studio interpreter and `-B -S` from ALICE. It validates the contracts, configuration and storage boundaries. CAD, power simulation, firmware timing, rollouts and live client inventory require their own evidence.

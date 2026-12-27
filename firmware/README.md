# ALICE Gate 3 · Virtual spine integration

See [the decision](exports/gate3_status.json), [evidence](exports/gate3_verification_report.json) and [Gymnasium contracts](../rl_training/envs/README.md). Both ESP32-S3 projects use PlatformIO espressif32 6.9.0 and the WROOM-1 N8 GPIO assignments from [Pelvis Rev C](../pcb/pelvis_power_board/PINOUT_BOARD1.md), [Torso Rev B](../pcb/torso_expression_board/PINOUT_BOARD2.md) and [Head](../pcb/head_satellite_board/PINOUT_BOARD3.md). The frozen [electrical release](../pcb/GATE2B.md) governs servo supplies where the earlier direct-pack assumption in SRS A05 differs.

**No physical deployment.** The two default builds keep wheel PWM off and withhold servo motion writes. They perform bus discovery and telemetry. The Wokwi variants enable virtual outputs and use injected test inputs. Never flash fixture images. Gate 2 electrical and thermal holds remain in force.

## Reproduce

Use the Studio Python interpreter from the project root with the existing D drive PlatformIO packages. The helper calls the installed pio.exe and places artifacts in the workspace cache. The native tests use Zig 0.13 from the existing Gate 2 cache. Wokwi requires the local CLI, its chip compiler and a private firmware/.env. Keep this file outside version control. These commands make no physical uploads.

```powershell
$py = 'C:\Users\NSPIRA\Documents\Robotics_Studio\.venv\Scripts\python.exe'
$env:TMP = $env:TEMP = (Resolve-Path .cache).Path
$env:PLATFORMIO_CORE_DIR = 'D:\.platformio'
& $py -B firmware/build.py
& $py -B firmware/tests/verify_native.py
& $py -B firmware/wokwi/verify.py all
& $py -B -m rl_training.envs.verify
& $py -B -m rl_training.envs.policy_test
& $py -B firmware/verify_gate3.py
```

## Verified run

| Trace | Result |
|---|---|
| [Pelvis](wokwi/pelvis/evidence.json) | 1,828 ticks at 499.992 Hz. Longest interval 2.079 ms. Slower brake edge 2.058 ms after the virtual cliff and 0.132 ms after the free-fall stimulus. |
| [Torso](wokwi/torso/evidence.json) | 488 ticks at 100.000 Hz. Longest interval 10.013 ms. First matching positive-yaw and antenna-perk packet 6.076 ms after the synthetic impulse. |
| [Dual-controller replay](exports/can_replay.csv) | 2,000 pelvis ticks and 400 torso ticks. 360 status messages accepted, 20 corrupted frames rejected and 28 stale control samples. |
| [Pin checks](tests/pin_contract.py) | Both U8 pad assignments, INA straps, eight-wire neck schedule, clock links, expander and crown mapping checked against the frozen BOMs. |

Both Wokwi boot probes detected a deliberate allocation before control began. Neither control task recorded a wrapped allocation in the sampled interval. The serial logs include reaction times measured after issuing commands. The trace measurements above use the first corresponding GPIO or packet edge. Peak intervals exceeded the nominal periods slightly.

The [carry calculation](exports/gate3_status.json) uses the actual CAD reference. The delta of −1.369710 rad from standing exceeds the magnitude of the −1.32 rad MJCF knee stop. With the same hip and upper-body angles, wheel contact would raise the pod by 5.716 mm to an estimated 344.544 mm. The firmware clamps the knee and withholds lock. No frozen file was edited.

## Contracts

The reviewed pinouts specify a 1 Mbps TWAI bus. No existing arbitration or STS IDs were found in the frozen documentation. Gate 3 assigns these IDs locally. All frames use standard 11-bit identifiers and eight bytes. Values are little-endian. Byte 6 is the sequence modulo 256. Byte 7 uses polynomial 0x1D, initial 0xFF, no reflection or final XOR, over ID high byte, ID low byte and payload bytes 0 through 6. Reject duplicate or old sequence numbers while a stream is fresh. Stale after 60 ms. This integrity check provides no sender authentication.

| ID | Publisher | Bytes 0 through 5 |
|---|---|---|
| 0x101 | Pelvis | Mode, flags, integer SoC percent, bus millivolts at bytes 3 and 4, reserved |
| 0x102 | Pelvis | Signed roll and pitch in milliradians, signed yaw rate in milliradians/s |
| 0x201 | Torso | Signed forward mm/s, signed yaw milliradians/s, owner bit 0 and fold bit 1, signed lean in 2 mrad units |

Mode codes 0 through 4 represent normal, hungry, auto-park, fold and fault. Status bits 0–6 are lift permission, brake, tuck, parked, locked, front and rear hazard. Invalid range or IMU, an overrun and link loss block movement. No owner or safe corridor means no Hungry Mode approach. The local follow controller consumes an identified target with a 250 ms timeout. It compares that target against the compensated front sector. The identity source is a test input. No camera host or physical owner enrollment is available.

The 1 Mbps STS bus uses GPIO17 TX, 18 RX and 16 TXEN. Pelvis IDs 1–5 map to left hip and knee, right hip and knee, then kickstand. Torso IDs 11–18 map to the left then right shoulder pitch, shoulder roll, elbow and gripper. IDs 19–24 map to the six cranks. IDs 25 and 26 drive the antennas. The virtual servo model uses 4096 counts per turn with 2048 center. Physical offsets, polarity, micro-servo protocol compatibility, torque conversion and travel are unqualified. The upper controller polls one feedback block per cycle. Full refresh takes 160 ms. The 60% indicated-load soft stop cannot replace a hardware current or torque limit.

The pelvis uses SPI2 GPIO12/11/13/10 and INT1 GPIO14, with polling of the six-axis burst. INA226 is 0x40 on both separate I²C buses. GPIO46 is the active-low alert. GPIO3 is reserved for the calibrated bus ADC. XSHUT GPIO21/47/48/45 assigns FL/FR/RL/RR to 0x30–0x33 from 0x29. The cliff threshold is 35 mm over the flat-floor reference. Hardware VL53L1X timing is 20 ms per measurement at a 22 ms period. [ST specifies a minimum 15 ms short-mode budget](https://www.st.com/resource/en/user_manual/um2510-a-guide-to-using-the-vl53l1x-ultra-lite-driver-stmicroelectronics.pdf). The [VL53L5CX](https://www.st.com/resource/en/datasheet/vl53l5cx.pdf) reaches 60 Hz. Neither sensor establishes sub-10 ms worst-case acquisition in this design.

The torso reads LD19 at 230400 baud on GPIO15 and reserves GPIO7 for motor PWM. The I²S0 master and I²S1 full-duplex slave use 32 kHz stereo pairs. I²S1 shares the clocks via the installed links and sends mono to both output slots. The cross-correlation test injects known sample lags. It does not measure acoustic propagation or the physical speaker. The head uses PCA9538 at 0x70, IMU at 0x68 or 0x69 and AT42QT1070 at 0x1B. The OLED driver assumes 128×64 SSD1306-compatible panels, SPI clock 36 and MOSI 35, with selects on expander P0 and P1, D/C on P2 and shared reset on P3.

## Acceptance and evidence

| Requirement | Implementation and verification | Boundary |
|---|---|---|
| G3-01 · Control | Two projects and [shared headers](shared_protocol/), four image builds, native assertions and on-target allocation counters | The linker probe counts six wrapped allocation entry points on the control task. It excludes other tasks, ROM, internal calls and interrupts. Rates are measured averages. |
| G3-02 · Veto and power | [Pelvis scenario](wokwi/pelvis/evidence.json), real GPIO edges in virtual time, front and rear ray tests, battery thresholds and direct jumps | Simulated ranges appear immediately. The fixture maps injected voltages to SoC and supplies a timed support signal. Coulomb counting needs a calibrated capacity. Torque-off is a command, not a power reading. |
| G3-03 · Expression and load | [Torso scenario](wokwi/torso/evidence.json), decoded STS targets, load readback, OLED page bytes, amplifier enable and WS2812 pulses | UART and fixture GPIO stimuli generate local CAN frames and microphone samples. Physical TWAI arbitration, clock alignment, amplitude, display variants and transducer response remain open. |
| G3-04 · IK and learning | [Native cross-check](exports/native.json), [SB3 verification](../rl_training/envs/verification.json), [compiled policy rollouts](../rl_training/envs/policy_results.json) | The arm payload lift uses an explicit test trajectory. The small neural baseline has a separate bounded-action test. Weights are initial priors for training. |
| G3-05 · Carry | Limited pelvis command, six-crank and two-antenna packets, analytic lower-limit check in [verification script](verify_gate3.py) | The CAD fold needs more knee travel than the frozen model permits. No carry-ready claim, measured zero-watt support or sub-2 W standby result. |

The official release manifests remain read-only. All new work is under firmware and rl_training/envs. To return to the Gate 2 baseline, use the original Gate 2 commit in a separate checkout and retain the private environment file outside it.

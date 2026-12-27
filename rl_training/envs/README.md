# ALICE virtual actuator environments

From the workspace root run the Studio Python interpreter with `-B -m rl_training.envs.verify`. Run `-B -m rl_training.envs.policy_test` for the host C++ policy checks. The second command uses the existing Windows Zig compiler under `.cache/board1/vendor/ziglang`. These commands emit [environment verification](verification.json) and [firmware-policy results](policy_results.json). The headless plant needs MuJoCo, NumPy and Gymnasium. The checker additionally uses Stable-Baselines3. Exact tested versions appear in the first report.

```python
from rl_training.envs import AliceLocomotionBalanceEnv
from rl_training.envs.baselines import balance

env = AliceLocomotionBalanceEnv(terrain="stair", randomize=False)
obs, info = env.reset(seed=8, options={"speed": 0.34})
for i in range(800):
    obs, reward, terminated, truncated, info = env.step(balance(obs, i))
    if terminated or truncated:
        break
env.close()
```

## Interfaces

All three environments consume float32 actions in [−1, 1]. Observations carry twelve float32 values in physical units except the normalized ranges and jaw loads. Body forward is +X, left is +Y and vertical is +Z. Angles use radians, speeds use metres per second and rates use radians per second.

| Class | Observation order | Action order |
|---|---|---|
| AliceLocomotionBalanceEnv | Pitch, roll, pitch rate, roll rate, forward speed, reference speed, yaw rate, reference yaw rate, FL/FR/RL/RR range residuals divided by 180 mm | Left hip, knee, wheel then right hip, knee, wheel. Joint commands scale to ±0.30 rad. Wheel commands fractionally drive the hub. |
| AliceWholeBodyArmGraspEnv | Pitch, roll, left then right measured arm coordinates, two absolute jaw effort fractions | Left then right shoulder pitch, shoulder roll, elbow pitch, jaw. Map −1 through +1 from minimum to maximum MJCF coordinate. Jaw travel is in metres. |
| AliceStewartGazeStabilizerEnv | Pelvis RPY, head RPY, head gyro XYZ, reference RPY including gesture | Surge, sway, heave in ±3/3/4 mm and roll, pitch, yaw in ±0.08/0.08/0.12 rad. |

The 500 Hz plant takes alternating two and three steps per 200 Hz policy action. The upper policies take ten steps per 50 Hz action. Servo commands use a ten-tick FIFO. A 5 ms zero-order-held wheel command straddles two 2 ms intervals. The first affected integration interval receives half of each adjacent command.

## Cliff acquisition and braking

Four 4×4 ray arrays use the Gate 1 audit origins and oblique axes. The simulated aperture spans 45°. Each zone reports its smallest gravity-projected drop across a complete 16.70 ms frame. Left and right starts differ by 8.35 ms. The 500 Hz consumer receives only completed frames and requests zero speed until all four have reported. A persistent drop above 35 mm in four zones of any sensor, an inertial trip or excess approach speed vetoes the policy. The inertial observer uses 20 ms pitch prediction and low-pass filtered specific force. The simulation uses ground-truth orientation for beam projection.

The speed reference is bounded by both the measured-speed braking formula and its steady-state positive root with μ = 0.30, 80 mm lookahead and 45 ms pipeline allowance. The full-field command cap is 0.35 m/s. A two-wheel inverted pendulum needs extra space for balance recovery. The test also simulates false-floor readings until the wheel centres are within 80 mm of the lip. This restricted-view case uses a 0.15 m/s cap. Select it with `env.reset(options={"limited_view": True})` on the pit track. The full-field speed requires the longer optical sightline. Actual speeds, peak excursion and both wheel margins are measured in simulation.

The first brake pulse bypasses the wheel FIFO and clears queued drive. The policy veto stays latched. A local zero-speed controller then uses simulator CoM and gyro feedback to keep the robot upright. This can move the axle farther forward before it retreats and settles. A hard wheel lock alone can topple the robot. This simulated controller requires separate hardware validation.

## Training and validation boundaries

- The plant reads the frozen XML into memory. It omits non-contact triangle meshes, retains all robot inertials, 23 drive limits, collision primitives and six head closures, and replaces the plane with task terrain. The robot mass rounds to 4.451820 kg. The flat, slope, curb, stair, bump and pit tracks are selectable by constructor. The pit test drives toward both edges of a platform over a 180 mm drop. Both wheel centres must stay inside the lip throughout. The final 500 ms must show less than 0.1 mm/s body, axle and wheel surface speed and less than 0.05 mm axle drift.
- A free 250 g object with two handles starts between the jaws in a forward reach. The arm test closes onto it, lifts against gravity and checks four physical pad contacts without a weld. The load and pad geometry are simplified fixtures. The automatic hip controller uses simulator CoM, including payload when contact is sensed. Its estimated CoM on the actual machine needs calibration.
- The gaze test retains the floating base and applies a sinusoidal pitching moment. The terrain also contains a raised ridge. A seventh-order command transition has zero endpoint velocity, acceleration and jerk. Measured head motion can still jerk under impact. The gravity diagnostic exposes the neutral Stewart pose's poor load tolerance. The reference baseline commands −4 mm heave to improve conditioning.
- The controller in `baselines.py` is a test driver. The host DLL check compiles the shared firmware runner headers independently. Its arm check tests the neural output contract and finiteness. The payload demonstration uses a scripted trajectory.
- The force, friction, deadband, current, speed, regeneration, gyro noise and timing models are simulation priors. The nominal 11.6 V leg stage, torso 9.87–11.40 V window and micro rail use separate shared current limits. No actuator timing, BMS behavior, branch heating or mechanical safety is certified. Sensor noise, per-axis authority and loaded battery voltage vary on randomized resets. A seed reproduces each draw. Baseline demos use nominal conditions.

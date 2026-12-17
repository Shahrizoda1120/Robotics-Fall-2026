# Week 13: Move to pose

**Goal:** analyse the stability of the move-to-pose controller, confirm the analysis with four gain sets in the simulator, and draw my ID digits **32** (student ID 240032) with pose waypoints, first in the simulator and then on the real robot.

## Files

| File | What it is |
|---|---|
| `move_to_pose_real.qrs` | Real robot program (JavaScript): the digits 32 with the final gains |
| `move_to_pose_sim.qrs` | Simulator program: the same blocks with the simulator's robot values |
| `move_to_pose_sim_gains.qrs` | Simulator program for the gain sets: one pose, without the `+20` |
| `mtp_sim_stable.txt`, `mtp_sim_kb0.txt`, `mtp_sim_ka_lt_kr.txt`, `mtp_sim_not_strong.txt` | Simulator logs of the four gain sets |
| `mtp_sim_32.txt` | Simulator log of the digits 32 |
| `mtp_real_bisector.txt` | Real robot log, bisector headings at the corners (earlier version of the program) |
| `mtp_real_turn_1.txt`, `mtp_real_turn_2.txt` | Real robot logs, turn in place at the corners (final program) |
| `lab13_task_move_to_pose_240032.ipynb` | Colab notebook: eigenvalues, the gain sets with their predictions, time constants, the 32 runs and gyro against encoders |

**Video of real run 2 with the final gains:** [YouTube](https://youtu.be/WHnoyDagb7w)

## 1. Method

**Program.** All three programs are built on the professor's `Moving_to_pose.qrs` and keep his odometry and Kalman blocks (Q = 0.0004, R = 0.000025) and his error coordinates (`distance`, `courseAngle`, `pose` = ρ, α, β). The changes are: all settings in the first block, a 2 s gyro calibration at rest whose mean is subtracted as the bias, the gyro divided by 1 + s_gyro (Lab 9), `K_beta = −25` instead of −30 (Section 2), both motor signals scaled by the same factor when one passes 50 % (course README §6), a turn in place at the corners, and a log line `t, i, theta_l, theta_r, gyro, x, y, course, distance, courseAngle, pose`. The control law keeps the professor's `+20` as `v0`:

```
v     = (K_rho * distance + v0) * cos(courseAngle)      -- K_rho = 40 %/m, v0 = 20 % (0 in the gain-set program)
steer = K_alpha * courseAngle + K_beta * pose           -- K_alpha = 50 %/rad, K_beta = -25 %/rad
u_L   = v - steer,   u_R = v + steer                    -- both divided by max(1, max(|u_L|, |u_R|) / 50)
```

**Robot values.** Real robot: r = 0.043 m, B = 0.196 m and the motor slope K_m = 0.108 rad/s per % from Assignment 1. Simulator: r = 0.028 m, B = 0.154 m (as in the professor's program) and K_m = 0.096 rad/s per % (5.5 °/s per % in the TRIK Studio source; the wheel angles of the stable gain-set log give 0.0960, notebook A2).

**Waypoints.** The 3 fills the cell from (0, 0) to (0.5, 1) m and the 2 the cell from (0.7, 0) to (1.2, 1) m. The robot starts at A = (0, 0) facing +x, and angles are counter-clockwise from that heading. Every corner of these digits is 90° or 180°, so I compared both options of course README §4. With a turn in place (option 1, final), the robot arrives with the heading of the incoming stroke, θ_in, and then turns in place to the outgoing one, θ_out, while a hold term keeps its centre on the corner. With the bisector (option 2), θ = θ_in + (θ_out − θ_in) / 2 at the 90° corners, and the robot turns in place only at the two 180° turns, where the bisector is undefined.

| i | (x, y), m | θ_in → θ_out, option 1 | θ, option 2 |
|---|---|---|---|
| 0 | (0.5, 0) | 0° → 90° | 45° |
| 1 | (0.5, 0.5) | 90° → 180° | 135° |
| 2 | (0, 0.5) | 180° → 0° | 180°, then turn to 0° |
| 3 | (0.5, 0.5) | 0° → 90° | 45° |
| 4 | (0.5, 1) | 90° → 180° | 135° |
| 5 | (0, 1) | 180° → 0° | 180°, then turn to 0° |
| 6 | (0.7, 1) | 0° → 0° | 0° |
| 7 | (1.2, 1) | 0° → −90° | −45° |
| 8 | (1.2, 0.5) | −90° → 180° | −135° |
| 9 | (0.7, 0.5) | 180° → −90° | −135° |
| 10 | (0.7, 0) | −90° → 0° | −45° |
| 11 | (1.2, 0) = B' | 0° → 0° | 0° |

A waypoint counts as reached when it is closer than 5 cm and less than 1 cm ahead; the turn ends when the course is within 0.05 rad of θ_out.

**Runs.** In the simulator, the gain-set program drives from (0, 0, 0) to the pose (1.0 m, 0.5 m, 90°) four times, changing only `K_alpha` and `K_beta`, and the route program draws the 32 once. On the real robot I drove the 32 once with bisector headings (an earlier version of the program, without the hold term) and twice with the final program; run 2 was filmed. The gyro bias at rest was 509, 506 and 585 mdeg/s, and the control loop took 52 to 53 ms on the robot and 10 ms in the simulator.

## 2. Stability analysis

**Polar kinematics.** With the goal fixed, the errors Δx = x* − x and Δy = y* − y change as dΔx/dt = −v cos θ and dΔy/dt = −v sin θ. With the bearing φ = atan2(Δy, Δx), α = φ − θ and β = θ* − θ − α = θ* − φ:

```
drho/dt   = (dx * ddx/dt + dy * ddy/dt) / rho = -v * cos(phi - theta)         = -v * cos(alpha)
dphi/dt   = (dx * ddy/dt - dy * ddx/dt) / rho^2 = v * sin(phi - theta) / rho = v * sin(alpha) / rho
dalpha/dt = dphi/dt - omega = v * sin(alpha) / rho - omega
dbeta/dt  = -dphi/dt        = -v * sin(alpha) / rho
```

**Closed loop and linearization.** With v = k_ρ ρ and ω = k_α α + k_β β, the division by ρ cancels:

```
drho/dt   = -k_rho * rho * cos(alpha)
dalpha/dt =  k_rho * sin(alpha) - k_alpha * alpha - k_beta * beta
dbeta/dt  = -k_rho * sin(alpha)
```

The program multiplies v by cos α, which only adds factors of cos α that equal 1 at α = 0, so the linearization is the same. Linearized at ρ = α = β = 0:

```
A = [ -k_rho        0                 0     ]
    [   0     -(k_alpha - k_rho)   -k_beta  ]
    [   0         -k_rho              0     ]

det(lambda*I - A) = (lambda + k_rho) * (lambda^2 + (k_alpha - k_rho)*lambda - k_rho*k_beta)
```

So λ₁ = −k_ρ, and the (α, β) roots are stable when k_α − k_ρ > 0 and k_β < 0. They are real when (k_α − k_ρ)² ≥ −4 k_ρ k_β, and the controller is strongly stable (α stays in (−π/2, π/2], no reversing) when k_α + 5/3 k_β − 2/π k_ρ > 0.

**Gains in robot units.** A wheel turns at K_m · u, so v = r K_m (u_R + u_L)/2 and ω = (2 r K_m / B)(u_R − u_L)/2, which gives k_ρ = r K_m K_rho, k_α = (2 r K_m / B) K_alpha and k_β = (2 r K_m / B) K_beta. In the three conditions r and K_m cancel and only B stays, so each gain set gets the same verdict on both robots.

| Case | k_ρ, k_α, k_β (1/s) | Eigenvalues (1/s) | Real roots | Strong margin |
|---|---|---|---|---|
| Real robot, final (40, 50, −25) | 0.186, 2.369, −1.185 | −0.186, −2.078, −0.106 | yes | +0.28 |
| Real robot, professor's (40, 50, −30) | 0.186, 2.369, −1.422 | −0.186, −2.055, −0.128 | yes | −0.12 |
| Simulator, stable (40, 50, −25) | 0.108, 1.745, −0.873 | −0.108, −1.578, −0.059 | yes | +0.22 |
| Simulator, k_β = 0 (40, 50, 0) | 0.108, 1.745, 0 | −0.108, −1.638, 0 | yes | +1.68 |
| Simulator, k_α < k_ρ (40, 2, −25) | 0.108, 0.070, −0.873 | −0.108, 0.019 ± 0.306j | no | −1.45 |
| Simulator, not strongly stable (40, 50, −40) | 0.108, 1.745, −1.396 | −0.108, −1.540, −0.097 | yes | −0.65 |

With the professor's `−30` the margin on my robot is −0.12, so I used `−25`. With the final gains the time constants are 1/0.186 = 5.4 s for ρ, 0.5 s for the fast (α, β) mode and 9.4 s for the slow mode, which mostly carries β.

## 3. Gain sets in the simulator

The prediction is the closed loop integrated from the robot values alone, with the program's 50 % limit and TRIK's whole-percent motor power. Rates are slopes of log ρ and log |β| from 4 s until the robot is within 5 cm.

| Gain set | Predicted | Simulated: 5 cm at, heading | ρ rate (λ₁) | β rate (λ₃) |
|---|---|---|---|---|
| Stable | converges, β slower than ρ | 32.4 s, 73° (prediction 32.4 s, 73°) | −0.099 (−0.108) | −0.056 (−0.059) |
| k_β = 0 | β not controlled | 29.2 s, 28° (29.2 s, 28°) | −0.107 (−0.108) | 0.000 (0) |
| k_α < k_ρ | unstable oscillation of the heading | 60.0 s, −141° after spinning | −0.053 (−0.108) | +0.002 (+0.019) |
| Not strongly stable | converges, may swing wide or reverse | 35.0 s, 83° (35.0 s, 83°) | −0.096 (−0.108) | −0.089 (−0.097) |

- **Stable:** ρ and β decay at 0.099 and 0.056 1/s, close to the predicted 0.108 and 0.059 1/s (τ = 9.3 s and 17 s). Because β is almost twice as slow as ρ, 11° of β is left at the 5 cm threshold: the robot arrives facing 73° instead of 90°.
- **k_β = 0:** this is go-to-goal. β stays at 62° all the way, and the robot drives in a straight line and arrives facing 28°.
- **k_α < k_ρ:** the k_α term cannot hold the heading, so the k_β term spins the robot clockwise for the whole run, 9.7 turns. ρ still falls, because `cos(alpha)` makes the robot drive forward when it faces the goal and backward when it faces away. The radial speed k_ρ ρ cos²α averages k_ρ ρ / 2, so ρ falls at half the rate. The course at the end of the log, 92.8°, comes from the program's turn in place after 60 s, not from the controller.
- **Not strongly stable:** β decays faster (0.089 1/s, predicted 0.097 1/s, τ = 10 s), so the robot arrives at 83°, but it first swings 6.9 cm below its start line. From this start α stays below 49°, so it does not reverse here, but the negative margin no longer rules that out.
- In the stable sets the prediction matches the simulator to 0.1 s and 0.1°. It also shows why the simulated robot stops 1.2 cm short of the goal: there `K_rho · rho` is below 0.5 % and the motor power rounds to 0.

## 4. The digits 32

The robot's own estimate of each run (notebook C1):

| Run | Time | Off the stroke line: mean, worst | At the corners: mean, worst |
|---|---|---|---|
| Simulator | 101.6 s | 0.6, 1.0 cm | 0.9, 1.0 cm |
| Real, bisector | 37.5 s | 6.2, 9.1 cm | 2.6, 4.7 cm |
| Real, turn in place, run 1 | 46.5 s | 2.0, 4.8 cm | 2.1, 3.9 cm |
| Real, turn in place, run 2 | 46.3 s | 2.5, 7.9 cm | 2.2, 3.4 cm |

**Corners.** The bisector keeps the robot moving, so the run is 9 s shorter, but every stroke bulges, 6.2 cm off its line on average. Turning in place keeps the strokes straight, which matters more for digits, so it is the final version.

**Time constants on the real robot.** In the bisector run every 90° corner starts a stroke with β ≈ ±45°, and β falls to 1/e of that in 1.8 to 2.0 s, five times faster than the 9.4 s of Section 2. The reason is the speed law. The `+20` adds a constant part, and the motors run faster at low power than their slope says: in Assignment 1 the speed jumps to about 4 rad/s within a few percent of 0 %. So the speed stays at 0.19 to 0.24 m/s at every distance from the waypoint, and v/ρ, which plays the role of k_ρ in A, grows from about 0.4 to 2.7 1/s as the robot nears it, against 0.186. Over the time β takes to fall to 1/e, v/ρ averages 0.59 to 0.75 1/s, and with that value the slow eigenvalue gives 1.2 to 1.7 s, close to the measurement. For the same reason ρ has no single time constant on the real robot.

**Two estimates of the same run.** The robot steers by its Kalman estimate, which follows the gyro. Computed from the same logs with the encoders alone, the path of the final runs ends 15.1 cm (run 1) and 18.1 cm (run 2) away from the Kalman estimate's end (6.0 cm in the bisector run), so the robot's pose is uncertain by about that much.

## 5. Assumptions of course README §3 on the real robot

| Assumption | On the real robot |
|---|---|
| 1. Motor dynamics neglected | Only roughly: T_m = 0.14 to 0.18 s (Assignment 1) puts the motor pole at 5.6 to 7.2 1/s, only about three times faster than the fastest closed-loop rate, 2.1 1/s. |
| 2. Linearization is local | The 50 % limit acts in 5 to 13 % of the driving cycles, mostly at the start of strokes (median ρ 0.5 m), and it scales both signals, so the curvature is kept. α stays within ±42°, so the robot never reverses. But v is not k_ρ ρ: v/ρ grows from about 0.4 to 2.7 1/s near a waypoint, and the measured β decay follows the larger value. |
| 3. Continuous time | Holds: the loop takes 52 to 53 ms, so 2.1 1/s × 53 ms = 0.11, far below 1. |
| 4. Perfect pose | Does not hold: in the two final runs the Kalman estimate puts the robot within 4 cm of every corner, but the encoder-only path ends 15 to 18 cm away from it, so the pose the controller uses is uncertain by about that much. |

**Gyro against encoders (notebook C3).** Over the in-place turns the raw gyro angle is 2.3 to 2.4 % smaller than the encoder angle (ratio 0.976 and 0.977), and the program divides the gyro by 1 + s_gyro = 0.953 (Lab 9), so its gyro course turns 2.4 to 2.5 % more than the encoder course. The Kalman course follows the gyro, because the filter uses Q = 0.0004 per cycle against R = 0.000025. In run 1 both 180° turns of the 3 went counter-clockwise and the turns added +11.4° to the difference between the Kalman and the encoder course; in run 2 they went clockwise and added only +2.7°. While driving, the difference changed by −6.6° and −8.2°, so it ended at +4.8° in run 1 and −5.5° in run 2. This is why the two runs disagree with the encoders in opposite directions. The logs alone cannot tell which sensor is closer to the truth.

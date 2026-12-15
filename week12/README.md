# Week 12: Kalman filter

**Goal:** drive my ID digits **32** with an extended Kalman filter that predicts the pose from the encoders and corrects the heading with the integrated gyro, drive the baseline twice, and test two interventions: **T4** (sudden manoeuvre) on the robot and **T1** (wrong initial guess) as a replay of baseline 1.

## Files

| File | What it is |
|---|---|
| `kalman_filter.qrs` | TRIK program (JavaScript). All filter settings are in the first block, so every run changed only those values |
| `kf_base_1.txt`, `kf_base_2.txt` | Baseline logs, Section 3 values |
| `kf_T4_k2_5e-7.txt`, `kf_T4_Q_4e-4.txt` | T4 logs: hand turn at E with `k2 = 5e-7`, and with `k2 = 0`, `Q = 4e-4` |
| `lab12_task_kalman_filter_240032.ipynb` | Colab notebook: replay of the program's EKF, plots for every run, T1 replay and the table of end estimates |

## 1. Method

**Program.** The program is built on the professor's `Trajectory_Kalman_filter.qrs`, and its Kalman block keeps his lines. The changes follow README Section 5: the 12 waypoints of my ID (the 3 in cell 1 and the 2 in cell 2), a 2 s gyro calibration at rest, all settings in the first block, the slip-based Q and the growing R of Section 3, the 10-column log line, a 5 s stop at `pause_node`, and stopping the motors at B'. The robot values are r = 0.043 m and B = 0.196 m from Lab 10, and the gyro scale factor s = −0.05 from Lab 9. The only change the README does not ask for is the controller: I kept my Lab 10 turn-then-drive controller, because in simulation at our 55 ms loop the professor's steering spun in place at a waypoint in 2 of 4 runs.

**Filter.** The state is [x, y, θ]. The encoders give the prediction and the gyro heading is the measurement, so H = [0 0 1] and only P02, P12 and P22 are needed:

```
σ_θ² = k²·(|d_r| + |d_l|) / B²,   σ_sθ = k²·(|d_r| − |d_l|) / (2·B)     wheel slip, plus a constant Q per cycle
R(t) = R0 + N²·t + σ_b²·t²                                             gyro noise and the bias left after calibration
k² = 5e-5 m,   N² = 3e-8 rad²/s,   σ_b² = 7.6e-7 rad²/s²,   P22_0 = 3e-4 rad²
```

**Runs.** The measured gyro bias was 1628, 1464, 1085 and 994 mdeg/s in the four runs, and the loop ran at 55 to 57 ms. In the T4 runs (`pause_node = 5`) the robot stopped for 5 s at E of cell 1, where I lifted it and turned it clockwise by hand. T1 replays baseline 1 with `theta0 = 10°`, constant R = 7e-4 and `P22_0 = 1e-6` or `3e-2`.

**Replay.** The notebook repeats the program's EKF on the raw columns `theta_l, theta_r, gyro, t`, marked with the six steps of `Kalman_filter_formula.ipynb`, and gives back the logged x, y and course of all four runs exactly.

## 2. Results

I did not measure the final pose with a ruler after the runs, so the final-pose error against marker B' is not available. Instead, the table gives where each estimate puts the end of the run, x and y in cm relative to B'. The robot stops when its EKF estimate is within 5 cm of B', so the other columns show how far the other estimates disagree with it. "EKF, Part B" replays the same log with the values of `Kalman_filter_formula.ipynb`, Part B (q = 4e-4, R = 2.5e-5, P22 = 1e-4).

| Run | Values | Inside ±2·sqrt(S) | EKF | EKF, Part B | Odometry only | Gyro only |
|---|---|---|---|---|---|---|
| Baseline 1 | Section 3 | 98.7 % | −3.1, 2.7 | −3.1, 2.4 | 7.7, 11.0 | −3.5, 3.7 |
| Baseline 2 | Section 3 | 99.0 % | −4.1, 2.6 | −4.0, 2.5 | 4.8, 5.6 | −4.0, 3.1 |
| T4, small Q | `k2 = 5e-7` | 58.0 % | −3.5, 2.2 | −12.7, −24.6 | 43.2, 128.1 | −12.1, −23.5 |
| T4, constant Q | `k2 = 0`, `Q = 4e-4` | 99.1 % | −4.2, 1.9 | −4.2, 1.9 | 33.5, 142.8 | −4.3, 3.1 |
| T1, small P0 | `P22_0 = 1e-6` | 98.3 % | replay of baseline 1 | | | |
| T1, large P0 | `P22_0 = 3e-2` | 100.0 % | replay of baseline 1 | | | |

- **Baseline:** slightly more than the expected 95 % of the innovations stay inside the bound, because R(t) grows with t² and widens the bound to about ±5° while the innovations stay within about ±2°.
- **T4, small Q:** with `k2 = 5e-7` the gain stayed below 0.03, so after the −51.7° hand turn (about 52°, not the README's 20°) the course needed 10.9 s after the stop to come within 2° of the gyro, and x and y were built with the wrong course, so the gyro-only path ends about 26 cm from B' while the EKF places the robot 4 cm from it.
- **T4, constant Q:** `Q = 4e-4` raises P22 even at rest, so the gain was about 0.6 during the stop and the course followed the −53.0° turn before the robot moved on.
- **T1, large P0:** the gain is 0.98 at the first step, so the 10° error is gone after one cycle.
- **T1, small P0:** the gain is 0.0014 at the first step, but the slip-based Q raises P22 as soon as the wheels turn, so the error falls below 2° after 0.92 s and 12 cm.

## 3. Analysis

**T2 and T2b: larger q removed the lag, so why is recalibrating the right wheel radius still the better fix?** I did not drive T2, so this answer comes from the model. A wrong right-wheel radius is a systematic error: on every straight step the encoders report a turn that did not happen, and every distance is slightly wrong. A larger q only lets the gyro overrule the encoder heading, so the heading becomes noisier and the wrong distances stay, because the gyro measures only θ. kalmanfilter.net comes to the same conclusion: raising q removes the lag but makes the estimate follow the noisy measurements, and the preferred fix is a model close to reality.

**T3: why can no value of R fix a biased gyro, and which extra state would?** A bias adds the same rate in every cycle, so the gyro heading drifts steadily, by 30° per minute for 0.5 °/s. R describes random noise with zero mean, and the filter assumes the gyro is right on average, so a larger R only slows down how fast the course follows the drift. Adding the bias b as a fourth state, with b⁺ = b and the gyro heading z = θ + b·t, so that H = [0 0 1 t], lets the filter estimate the bias from the steady difference between the gyro and the encoders.

**T4: slip-based Q is right for slip but fails for a manual rotation. How would you design Q for both?** Slip happens only while the wheels turn, so the slip-based Q is zero at rest and the filter rejects a turn made by hand during a stop, as the 10.9 s recovery with `k2 = 5e-7` shows. A constant part per cycle handles it, as the `Q = 4e-4` run shows. So I would keep the slip term for driving and add a small constant term, written as q·Δt so that it does not depend on the loop period, for disturbances the wheels do not see.

**T1: what does P0 express, and what happens when it is too small?** P0 is how uncertain the filter is about the start pose: `P22_0 = 3e-4` says the start heading is known within about 1°. When P0 is too small, the filter trusts a wrong start and the gain starts near zero, so with `theta0 = 10°` and `P22_0 = 1e-6` the error lasted 0.92 s and 12 cm instead of one cycle. It did not last longer only because the slip-based Q raised P22 as soon as the wheels turned.

**Which digits make odometry errors largest, and which make gyro errors largest?** The odometry heading error grows with wheel travel and mostly comes from turning in place, so digits with many corners, such as 8, make it largest. The gyro heading error grows with time through the bias left after calibration, so digits that take long to drive make it largest, even with few corners. For my 32 both stayed small: in the baselines the gyro and the encoders differed by only 3.1° and 0.7° over about 1500° of turning.

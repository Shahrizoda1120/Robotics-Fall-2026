# Week 14: Pure pursuit

**Goal:** draw my ID digits **32** (student ID 240032) as one continuous path with pure pursuit, first in the simulator and then on the real robot, study how the lookahead distance `L_d` trades tracking accuracy against smoothness, and compare pure pursuit with go-to-goal and move to pose on the same digits.

## Files

| File | What it is |
|---|---|
| `pure_pursuit_32_real.qrs` | Real robot program: the digits 32 with the final `L_d` = 0.15 m |
| `pure_pursuit_32_sim.qrs` | Simulator program: the same blocks with the simulator's robot values |
| `go_to_goal_32_sim.qrs` | Simulator program for the comparison: go-to-goal (Session 7) on the same waypoints |
| `lab14_32_sim_Ld10.txt` to `lab14_32_sim_Ld20.txt` | Simulator logs of the `L_d` sweep (0.10, 0.13, 0.15, 0.17, 0.20 m) |
| `lab14_32_real_Ld10.txt` to `lab14_32_real_Ld20.txt` | Real robot logs of the same sweep; `Ld15` is the final run in the video |
| `gtg_32.txt` | Simulator log of go-to-goal |
| `mtp_sim_32.txt` | Simulator log of move to pose on the 32, copied from Week13 |
| `comparison_32.png` | Pure pursuit, go-to-goal and move to pose on the 32 (notebook Part D) |
| `lab14_task_pure_pursuit_240032.ipynb` | Colab notebook: eigenvalues, the `L_d` sweep in the simulator, the real trajectories reconstructed from the logs, and the comparison |

**Video of the final real run (`L_d` = 0.15 m):** [YouTube](https://youtu.be/WNCywPtGEZM)

## 1. Method

**Program.** Both programs are built on the professor's `Square_pure_pursuit.qrs` and keep his lookahead point, his control law and his odometry and Kalman blocks (Q = 0.02, R = 0.073):

```
alpha = wrap(atan2(y_la - y, x_la - x) - course)     -- direction to the lookahead point
kappa = 2 * sin(alpha) / Ld
omega = v_pp * kappa
v_l = v_pp - omega * B / 2,   v_r = v_pp + omega * B / 2
control_l = K_pow * v_l,   control_r = K_pow * v_r   -- K_pow = 1 / (K_m * r)
```

The changes are the path of the 32 with a turn in place at the two reversals of the 3 (Section 2), a 2 s gyro calibration at rest whose mean is subtracted as the bias, the gyro divided by 1 + s_gyro (Lab 9), an end condition that also stops the robot once it passes the end of the last segment, and a log line `t, seg, theta_l, theta_r, gyro, x, y, course`. The real program also logs the motor powers `control_l, control_r`.

**Robot values.** Real robot: r = 0.043 m, B = 0.196 m and K_m = 0.108 rad/s per % (Assignment 1), so K_pow = 215 % per m/s, and s_gyro = −0.047. Simulator: r = 0.028 m, B = 0.154 m and K_m = 0.096 rad/s per % (Lab 13), so K_pow = 372 % per m/s. Both programs drive at `v_pp` = 0.18 m/s instead of the professor's 0.12 m/s, because at 0.12 m/s the real robot drives on about 26 % power, and when it steers back to the path the slower wheel falls below about 17 % and stops (one stall lasted 28 s).

**Speed boost (real robot only).** The lab floor sometimes held the robot back: in one run it crawled at 1.2 cm/s for 26 s with 38 to 48 % power. The real program therefore adds the same extra power to both wheels while the robot drives slower than `v_pp`, so the difference between the wheels, which steers, does not change:

```
boost = boost + k_boost * (v_pp * dt - ds)   -- k_boost = 100 % per m; only while both wheels drive forward and the robot is not turning in place
boost = min(max(boost, 0), 40)
```

In the final runs the boost stayed below 6 % at `L_d` = 0.10, 0.13 and 0.17 m; at 0.15 and 0.20 m it rose to 16 to 30 % for 1 to 4 s at a few slow spots in the 3.

**Runs.** In the simulator I ran `L_d` = 0.10, 0.13, 0.15, 0.17 and 0.20 m and the go-to-goal program once; move to pose is the Lab 13 simulator log of the same 32 from the same start. On the real robot I ran the same five `L_d`, and the 0.15 m run was filmed. The control loop took 54 to 55 ms on the robot and 10 ms in the simulator.

## 2. Path

**Waypoints.** As in Lab 13, the 3 fills the cell from (0, 0) to (0.5, 1) m and the 2 the cell from (0.7, 0) to (1.2, 1) m. The robot starts at A = (0, 0) facing +x and ends at B' = (1.2, 0):

```
X_ref = {0.0, 0.5, 0.5, 0.0, 0.5, 0.5, 0.0, 0.7, 1.2, 1.2, 0.7, 0.7, 1.2}
Y_ref = {0.0, 0.0, 0.5, 0.5, 0.5, 1.0, 1.0, 1.0, 1.0, 0.5, 0.5, 0.0, 0.0}
```

Points 1, 2, 4, 5, 8, 9, 10 and 11 are 90° corners, points 3 and 6 are the 180° reversals of the 3, and at point 7 the path runs straight on from the 3 into the 2.

**Resampling step: none.** The program does not search a list of path points. It intersects the circle of radius `L_d` around the robot with the current straight segment, which gives a quadratic in the position t along the segment, and takes the forward crossing t2 as the lookahead point. That point lies exactly on the segment, so resampling the path every 1 to 2 cm (course README §5) would give the same point; resampling is only needed for the point-list algorithm of §4. When the robot is farther than `L_d` from the segment, the discriminant is set to 0 and the point becomes the robot's projection on the segment.

**Nearest-point search: none.** The segment index `seg` only moves forward: the robot switches to the next segment when the forward crossing passes the end of the current one (t2 > 1), that is, when the corner comes within `L_d` of the robot. So the stall of §5, where the search stays on the incoming segment after the robot cuts inside a corner, cannot happen. Because the switch comes `L_d` before every corner, the robot starts turning early, which is the corner cut of Section 4. The professor's clamp of t2 is commented out, so on the last segment the lookahead point runs on past B' along the extended line, which is the "extend the path by `L_d`" fix of §5.

**Reversals.** At points 3 and 6 the next segment runs back over the same line, so the lookahead point would jump behind the robot, and pure pursuit can only turn around on a loop. These points are marked with `Cusp[seg] = 1`. There the segment does not switch at t2 > 1: the robot drives on until its projection reaches the end of the segment, turns in place with the Lab 13 law until its course is within `turn_tol` of the way back, and only then switches to the next segment:

```
turn = sgn(err) * min(u_turn + 15 * abs(err), u_turn_max)   -- real: 28 to 34 %, turn_tol = 0.08 rad; simulator: 17 to 22 %, 0.05 rad
```

## 3. Curvature and eigenvalues

**Curvature (question 1).** The arc is tangent to the robot's heading, so its centre C lies on the line of the axle, at distance R from the robot. The robot, C and the lookahead point form an isosceles triangle with sides R, R and the chord `L_d`. The angle between a tangent and a chord is half the central angle, so the angle at C is 2α, and half the chord gives:

```
L_d / 2 = R * sin(alpha)   =>   kappa = 1 / R = 2 * sin(alpha) / L_d
robot frame, lateral offset of the point y_l = L_d * sin(alpha)   =>   kappa = 2 * y_l / L_d^2
```

**Damping (question 2).** On a straight path along x, with lateral error e and heading error ψ, the lookahead point lies `L_d` ahead on the path, so for small errors α ≈ −e/L_d − ψ and κ ≈ 2α/L_d:

```
de/dt   = v * sin(psi)  ≈ v * psi
dpsi/dt = v * kappa     ≈ (2v / L_d) * (-e / L_d - psi)
d²e/dt² + (2v / L_d) * de/dt + (2v² / L_d²) * e = 0

omega_n = sqrt(2) * v / L_d,   zeta = (2v / L_d) / (2 * omega_n) = 1 / sqrt(2)
lambda  = -zeta * omega_n ± j * omega_n * sqrt(1 - zeta²) = (v / L_d) * (-1 ± j)
```

v and `L_d` cancel in ζ, so the damping is 1/√2 for any v and `L_d`. In the travelled distance s = v t the error envelope is exp(−s/L_d), so the robot returns to the path within about `L_d` of travel at any speed.

**Eigenvalues for my v and `L_d` (notebook Part A).** The simulator drives exactly at 0.18 m/s. The real robot drives at 0.23 m/s by its encoders, because at low power its motors are faster than the slope K_m behind K_pow (Assignment 1). The model has no delay, but the robot reacts only after T, the loop time plus the motor time constant: T = 0.055 + 0.16 = 0.215 s on the real robot (T_m from Assignment 1), so v T = 4.9 cm, and weaving starts once `L_d` comes close to v T (§3). In the simulator the wheels reach their speed at once, so T is the 10 ms loop, v T = 0.2 cm, and every `L_d` of the sweep is 56 to 111 times longer.

| `L_d`, m | λ, simulator (1/s) | λ, real robot (1/s) | `L_d` / (v T), real robot |
|---|---|---|---|
| 0.10 | −1.80 ± 1.80j | −2.29 ± 2.29j | 2.0 |
| 0.13 | −1.38 ± 1.38j | −1.76 ± 1.76j | 2.6 |
| 0.15 | −1.20 ± 1.20j | −1.53 ± 1.53j | 3.0 |
| 0.17 | −1.06 ± 1.06j | −1.35 ± 1.35j | 3.4 |
| 0.20 | −0.90 ± 0.90j | −1.15 ± 1.15j | 4.1 |

## 4. `L_d` sweep

The corner cut is the closest distance to the corner point, mean and worst over the eight 90° corners. The RMS cross-track error is the distance to the nearest stroke over the whole run, and the run time goes from the first to the last log line. Weaving is measured by the RMS heading error on the strokes, from 0.2 m after the start of a stroke to 0.1 m before its end, where the corners do not count. The real values are by the robot's own Kalman estimate, reconstructed from the raw encoder and gyro columns of the logs (notebook C1, within 0.02 mm of the logged estimate).

**Simulator (notebook Part B):**

| `L_d`, m | Corner cut: mean, worst | RMS cross-track error | Run time | Heading error on the strokes |
|---|---|---|---|---|
| 0.10 | 3.5, 3.5 cm | 0.7 cm | 42.1 s | 3° |
| 0.13 | 4.6, 4.6 cm | 0.9 cm | 40.9 s | 3° |
| 0.15 | 5.3, 5.5 cm | 1.1 cm | 40.4 s | 3° |
| 0.17 | 5.9, 6.7 cm | 1.3 cm | 39.9 s | 2° |
| 0.20 | 6.8, 8.7 cm | 1.7 cm | 39.5 s | 3° |

**Real robot (notebook Part C):**

| `L_d`, m | Corner cut: mean, worst | RMS cross-track error | Run time | Heading error on the strokes |
|---|---|---|---|---|
| 0.10 | 2.8, 4.5 cm | 3.7 cm | 33.0 s | 25° |
| 0.13 | 2.7, 4.3 cm | 3.5 cm | 30.3 s | 19° |
| 0.15 (final) | 2.9, 4.8 cm | 3.6 cm | 31.0 s | 17° |
| 0.17 | 3.8, 6.5 cm | 4.2 cm | 30.7 s | 17° |
| 0.20 | 3.6, 6.6 cm | 5.1 cm | 39.4 s (10.6 s of it in the two turns) | 12° |

- **Corner cutting.** In the simulator the cut is about 0.35 `L_d` at every value (§3 gives 0.4 to 0.5 `L_d` for a 112° corner; mine are 90°), and `L_d` = 0.20 m clearly cuts corners: 6.8 cm on average and 8.7 cm at (0.7, 0.5).
- **Weaving.** `L_d` = 0.10 m weaves on the real robot: its heading error on the strokes is 25°, against 12° at 0.20 m, and the waves show on every stroke. At only 2.0 v T, the steering reacts too late for the short distance in which the robot has to return. In the simulator no `L_d` weaves (2 to 3°), as v T = 0.2 cm predicts.
- **Real robot against the simulator.** The robot starts each turn late, so it passes closer to the corner point (cut 2.7 to 3.8 cm against 3.5 to 6.8 cm) and then swings out past the next stroke, which makes the RMS error three to five times larger. The swing decays over about `L_d`, so `L_d` = 0.20 m has the largest RMS error, 5.1 cm. Its run took 39.4 s because the two in-place turns took 10.6 s on a draining battery; its driving time, 28.8 s, is close to the other runs (26.7 to 28.0 s).
- **Final `L_d` = 0.15 m.** 0.13 and 0.15 m track equally well (RMS 3.5 and 3.6 cm, corner cut 2.7 and 2.9 cm), and 0.15 m weaves less (17° against 19°). This is 0.65 s of travel; the starting point of §3, 1 s of travel, would be 0.23 m on my robot, beyond the 0.20 m run that swung most.

## 5. Pure pursuit, go-to-goal and move to pose

All three in the simulator on the same 32 from the same start (notebook Part D): pure pursuit with the final `L_d` = 0.15 m, go-to-goal with the Session 7 cos controller `v = min(K_v * rho, 40 %) * cos(e_theta)` and the next waypoint taken within 5 cm, and the Lab 13 move to pose with a pose at every waypoint and a turn in place at the corners.

![Pure pursuit, go-to-goal and move to pose on the 32](comparison_32.png)

| Controller | Corner cut: mean, worst | RMS cross-track error | Run time | Mean speed |
|---|---|---|---|---|
| Pure pursuit, `L_d` = 0.15 m | 5.3, 5.5 cm | 1.1 cm | 40.4 s | 0.14 m/s |
| Go-to-goal | 3.2, 3.3 cm | 1.1 cm | 58.9 s | 0.10 m/s |
| Move to pose | 0.9, 1.0 cm | 0.3 cm | 101.6 s | 0.06 m/s |

- Move to pose follows the strokes most closely, but it slows down at every waypoint and turns in place at the corners, so it is the slowest.
- Go-to-goal cuts every corner by about 3 cm, since it takes the next waypoint at 5 cm. Its power is capped at 40 %, falls with the distance in the last 10 cm before each waypoint (K_v = 4 % per cm), and almost vanishes at each corner, where cos(e_theta) is near 0.
- Pure pursuit never stops at a corner and is 2.5 times faster than move to pose, with the same RMS error as go-to-goal, but it cuts the corners most, because it always aims `L_d` ahead along the path.

## 6. Questions 3 and 4

**Question 3.** The largest curvature is κ = 2/L_d = 40 1/m, at α = ±90°. Then v_L = v (1 − κB/2) = v (1 − 40 · 0.077) = −2.08 v, so the inner wheel turns backwards. This happens whenever κB/2 > 1, that is |sin α| > L_d/B = 0.32 (|α| > 19°). On my real robot (B = 0.196 m) the limit L_d/B is 0.51 at `L_d` = 0.10 m and above 1 at 0.20 m, and the logs agree: one motor power was negative in 42, 17, 10, 2.5 and 0 % of the driving cycles at `L_d` = 0.10, 0.13, 0.15, 0.17 and 0.20 m.

**Question 4.** Move to pose for the vertices and pure pursuit for the strokes. Move to pose reaches every corner within 1 cm and leaves it with the heading of the next stroke, but it stops at each one. Pure pursuit drives the strokes without stopping, but it cuts every corner by about 0.35 `L_d`. My programs already combine them at the reversals of the 3, where pure pursuit hands over to the Lab 13 turn in place; the same hand-over before each 90° corner would keep the corners sharp at the cost of a stop at each one.

# Week 11: Complementary filter

**Goal:** drive the digit **32** three times with the Lab 10 program and controller, now with the course from a complementary filter (`K = 0.98`, `0.5` and `0.02`), hold and turn the robot by hand on the top line in every run, and compare how it reacts.

## Files

| File | What it is |
|---|---|
| `complementary_filter_lab11.qrs` | TRIK program (JavaScript). `K` is set at the start, and `CHECK = 1` runs the calibration check |
| `cf_32_static.txt` | Calibration check: 60 s at rest, motors off, `K = 1` |
| `cf_32_98.txt`, `cf_32_50.txt`, `cf_32_02.txt` | Logs of the runs with `K = 0.98`, `0.5` and `0.02` |
| `lab11_task_complementary_filter_240032.ipynb` | Colab notebook with the plots, the summary table and the what-if |
| Videos | run 1: LINK, run 2: LINK, run 3: LINK |

## 1. Method

**Gyro calibration.** Before every run the robot stands still for 10 s, the `T_cal` from my Lab 9 `b0(T)` plot, and `b0` is the mean raw `gz`. If `gz` changes by more than 0.56 deg/s during these 10 s, the robot moved and the calibration repeats, as in Lab 9. The raw-to-deg/s factor F = 0.008774 and the scale factor s = −0.05 also come from Lab 9, and a CCW turn increases both `course_odom` and the gyro course.

**Filter.** The controller, gains and waypoints are the same as in Lab 10, and only the course line changed:

```
course_odom = (theta_r - theta_l) * r / B * pi / 180;
gyro_inc = (gz - b0) * F / (1 + s) * (gt - prev_gt) * 0.000256 * pi / 180;
course = (1 - K) * course_odom + K * (course + gyro_inc);
```

`gz` and `gt` are the raw rate and timestamp from `readRawData()`, which is why the program is generated as JavaScript. Every cycle logs `t, theta_l, theta_r, gz, bias, course, i, gt`: the line of the README plus the waypoint index and the gyro timestamp, which gives the exact `dt`.

**Loop period.** The loop runs at 51.6 ms, not 10 ms, because reading the raw gyro and both encoders, setting the motors and logging take that long. So τ = K·dt / (1 − K) is 2.5 s for `K = 0.98`, 52 ms for `0.5` and 1 ms for `0.02`: run 1 should follow the gyro for a few seconds after a knock, and runs 2 and 3 should follow only the encoders.

## 2. Results

**Calibration check:** the course drifted by −0.40° in 60 s, so −0.40 deg/min, below the 1 deg/min limit.

**Disturbance:** the robot was held for 2.6, 0.9 and 0.9 s and then turned by +26.6°, +30.8° and +39.4° on the gyro, less than the planned 3 s and 45°. The encoders saw 98 %, 95 % and 91 % of the turn.

| Run | `K` | `τ` (s) | max \|`distance`\| (cm) | RMS `distance` (cm) | mean \|`courseAngle`\| (°) | final error (cm) | behaviour after the disturbance |
|---|---|---|---|---|---|---|---|
| 1 | 0.98 | 2.53 | 4.2 | 2.1 | 10.7 | 0.9 | turned back at once, within 5° of the segment after 0.9 s |
| 2 | 0.5 | 0.052 | 4.9 | 1.9 | 11.9 | 0.8 | turned back at once, within 5° of the segment after 0.9 s |
| 3 | 0.02 | 0.001 | 5.4 | 2.2 | 12.0 | 1.1 | turned back at once, within 5° of the segment after 0.8 s |

All three runs reached the 12 waypoints.

## 3. Analysis

**How did the robot act after the disturbance with each `K`?** The same in all three runs: it noticed the turn, turned back at once and was within 5° of the segment again after 0.8 to 0.9 s. It noticed the turn even with `K = 0.02`, because the robot was turned so that its right wheel rolled along the floor and the encoders counted the turn too. So this disturbance did not test a turn that only the gyro sees.

**Why do runs 2 and 3 behave almost the same?** Their τ is 52 ms and 1 ms, one loop cycle or less, so both follow the encoders: their course never moved more than 0.95° and 0.04° away from `course_odom`.

**Which part of the estimate did the slip corrupt, and can the filter fix it?** Both parts. In run 1 the right wheel crept 39° while the robot was held, so `path` grew and `course_odom` gained +7.0°, while the gyro saw only +1.5°. The filter can fix only the course, and only for about τ: with `K = 0.98` the course stayed with the gyro for a few seconds and then went back to the wrong encoder course. The path comes only from the encoders, so the filter cannot fix it.

**Which `K` keeps the hand turn in the estimate for at least 5 s?** One with τ ≥ 5 s, which at our loop period is `K ≈ 0.99` (τ = 5.1 s). Recomputing run 1 shows that with `K = 0.9` and `0.98` the gyro's part of the course is gone within 5 s of the release, with `K = 0.99` a quarter of it is still there, and with `K = 0.999` almost all of it.

**Which `K` would I choose, and what does a fixed `K` miss?** `K ≈ 0.99`, because it keeps short knocks and slips in the estimate for about 5 s while the encoders still correct the slow gyro drift. A fixed `K` trusts the encoders just as much while a wheel slips as when it rolls, and the Kalman filter in Week 12 changes this weight in every cycle.

## 4. Notes for the course

1. When the robot is turned by hand around one wheel, the other wheel rolls, so the encoders see almost the whole turn and all three `K` act the same. Step 3 could ask to lift the robot slightly, turn it and put it down, so that only the gyro sees the turn.
2. Adding the gyro timestamp `gt` to the required log line would let everyone recompute `dt`, and so the course, exactly.
3. With raw gyro reading and logging in one loop, the TRIK robot runs at about 50 ms rather than 10 ms, so a τ example for 50 ms would match what students measure.

# Crazyflie delivery project: flight-data summary for Results & Discussion

All numbers come from the logs in this repo, computed by `project/results_analysis.py` (raw results in `project/results_figures/results.json`; full per-target and per-flight tables in `project/results_figures/tables.md`).

**Method.**
- **Drone logs:** resampled to 100 Hz.
- **Ground truth:** laptop mocap, synced in time by z cross-correlation and moved into the drone's start frame. This is the same method as `milestone2_analysis.ipynb`.
- **Exceptions to the ground truth:**
  - Milestone 3 release tests use the mocap pose the drone itself received (`ae483log.*_mocap`). In 4 of the 6 runs the laptop's mocap log stops 8–10 s before the drone log ends.
  - Milestone 1 `MOCAP_*` flights are compared in the mocap room frame, because their path was shifted (not rotated) into that frame.
- **Cleaning:** isolated mocap frames with |pitch| or |roll| > 90° (orientation flips) are dropped.
- **RMSE:** taken over the airborne window (setpoint z > 0). Desired attitude is 0.
- **Terminal error:** measured at the last sample of each drop-off hold (setpoint at the target, z = 0.2 m).

---

## 1. Inventory

Dates come from git commit times, file mtimes, gains timestamps, and (for Milestone 3) the epoch timestamps in `releases`. The logs themselves contain no absolute dates.

| file | date | milestone / task | controller / observer | gains file (written) | mocap logged | mocap → drone | box | target set & order | outcome |
|---|---|---|---|---|---|---|---|---|---|
| milestone1/flight1–5_task4_mile1 | 2026-10-27 | M1 T4/T5 | default PID / default EKF | – | yes | no (logged only) | none | M1 set (n=5, seed 11, ±1 m), optimized | all 5 completed; flight 2 dropped to 7.5 cm at t≈37 s and recovered |
| milestone1/flight_task4_mile1 | 2026-10-27 | M1 T4 | — | — | — | — | — | — | **byte-identical duplicate of flight1** (excluded) |
| milestone1/MOCAP_flight1_task4_mile1 | 2026-10-27 | M1 T5 retry | default PID / default EKF | – | yes | **yes** (send_pose) | none | M1 set, optimized | completed |
| milestone1/MOCAP_flight2_task4_mile1 | 2026-10-27 | M1 T5 retry | default PID / default EKF | – | yes | yes | none | M1 set, optimized | **log ends at 45.2 s, mid-flight after target 4** (target 5 not logged) |
| milestone1/MOCAP_flight3_task4_mile1 | 2026-10-27 | M1 T5 retry | default PID / default EKF | – | yes | yes | none | M1 set, optimized (t_hover 1.5 s) | completed; mocap glitch ~38–41 s |
| milestone2/m2t1_set1_optimal | ~2026-11-13 | M2 T1 | **custom LQR / default EKF** | gains.json (11-13 11:22) | **NO** | no | none | Set 1, optimized | completed; estimate shows a dip to 8 cm at target 3 |
| milestone2/m2t1_set1_naive | ~2026-11-13 | M2 T1 | custom LQR / default EKF | gains.json (11-13 11:22) | **NO** | no | none | Set 1, naive | completed; estimate shows a dip to 3 cm at target 2 |
| milestone2/m2t1_set2_optimal | ~2026-11-13 | M2 T1 | custom LQR / default EKF | gains.json | **NO** | no | none | Set 2, optimized | completed |
| milestone2/m2t1_set2_naive | ~2026-11-13 | M2 T1 | custom LQR / default EKF | gains.json | **NO** | no | none | Set 2, naive | completed |
| milestone2/testing | ~2026-11-13 | M2 T1 test | custom LQR / default EKF | gains.json (11-13 11:08) | NO | no | none | Set 2, optimized | aborted after 3.1 s (38° tilt) |
| milestone2/task5_path_empty_run1 | 2026-11-11 | M2 T5 path | custom LQR / custom mocap observer | gains_box_empty_test (11-11) | yes | yes | empty | M1 set, optimized + 15 s hold | **crashed in the hold** (dropped to 3 cm, motors pinned), path never flown |
| milestone2/task5_path_empty_run2 | 2026-11-11 | M2 T5 path | custom / custom | gains_box_empty_ffz | yes | yes | empty | same | **aborted in the hold**, battery 3.77 V (2.86 V min) |
| milestone2/task5_path_empty_run3 | 2026-11-12 | M2 T5 path | custom / custom | gains_box_empty_ffz (old firmware) | yes | yes | empty | same | completed; dropped to 3 cm at target 3 and recovered |
| milestone2/task5_path_empty_run4 | 2026-11-12 | M2 T5 path | custom / custom | gains_box_empty (new firmware) | yes | yes | empty | same | completed; dropped to 5 cm at target 3, motor 1 saturating |
| milestone2/task5_empty_run1–4 | 11-09, 11-11, 11-12, 11-12 | M2 T5 hover | custom / custom | empty_test, empty_test, empty, empty | yes | yes | empty | hover 0.3 m | runs 1 and 3 dropped to ~5–8 cm and recovered; runs 2 and 4 clean |
| milestone2/task5_partial_run2–6 | 11-12 … 11-13 | M2 T5 hover | custom / custom | gains_box_partial | yes | yes | partial (1 cube) | hover 0.3 m | runs 2 and 5 dropped to ~4–6 cm and recovered; 3, 4, 6 clean |
| milestone2/task5_full_run1 | 2026-11-13 | M2 T5 hover | custom / custom | gains_box_full | yes | yes | full (3 cubes) | hover 0.3 m | completed, clean |
| milestone3/release_test_full_run1–6 | 2026-11-20 | M3 in-flight release | custom / custom + release maneuver | gains_box_full | yes (laptop log incomplete in 2, 4, 5, 6) | yes | full | hover 0.5 m + 1 release | runs 1 and 3 recovered; **runs 2, 4, 5, 6 crashed** |
| labs/lab08/lab08_hover_default_default | 2026-11-06 | Lab 8 | default PID / default EKF | – | yes | no | none | hover 0.5 m | completed (yawed ≈ −165°, see §7) |
| labs/lab08/lab08_hover_custom_default | 2026-11-06 | Lab 8 | custom LQR / default EKF | gains.json (10-18) | yes (75% NaN) | no | none | hover | **never left the ground** |
| labs/lab08/lab08_hover_custom_default_02 | 2026-11-06 | Lab 8 | custom LQR / default EKF | gains.json (10-18) | yes | no | none | hover | completed |
| labs/lab08/lab08_hover_custom_custom | 2026-11-06 | Lab 8 | custom LQR / custom observer | gains.json (10-18) | yes | yes | none | hover | completed |

**Not flown or not logged:**
- No Milestone 3 hand or ground tilt tests (`task1_release_run*`).
- No Milestone 3 hover-with-box set (`task2_*`).
- No box path flights (`task3_*`).
- No release at targets (`task4_*`).
- No full missions (`task5_mission_*`).
- No naive-order flight with mocap. The optimized-vs-naive comparison (M2 T1) was flown without mocap.
- No `labs/lab06` folder exists in the repo.

---

## 2. Path optimization

Planned length is the horizontal tour length (start → targets → start). Planned time is the setpoint duration of `fly_path_milestone1`:
- 0.3 m/s horizontally and 0.1 m/s vertically
- t_hover 1.5 s and t_dropoff 2.0 s
- takeoff to 0.5 m, landing to 0.1 m

Actual time is the airborne window in the log.

| target set | n | optimized order (target #) | naive order (target #) | L optimized (m) | L naive (m) | reduction |
|---|---|---|---|---|---|---|
| Set 1 (seed 11, ±0.5 m) | 5 | 3 → 1 → 5 → 4 → 2 | 2 → 4 → 5 → 1 → 3 | 3.036 | 3.036 | **0.0 %** |
| Set 2 (seed 12, ±0.5 m) | 5 | 4 → 5 → 3 → 1 → 2 | 2 → 1 → 3 → 5 → 4 | 3.067 | 3.067 | **0.0 %** |
| M1 set (seed 11, ±1 m) — planned only | 5 | Held-Karp order | nearest-neighbor order | 6.071 | 6.071 | 0.0 % (naive never flown) |

**In all three sets the nearest-neighbor tour is the optimal tour flown in reverse**, so the two are the same length. This was checked numerically: `naive == optimal[::-1]`.

| target set | order | planned time (s) | actual airborne time (s) | actual − planned |
|---|---|---|---|---|
| Set 1 | optimized | 66.6 | 68.0 | +1.4 s (+2.0 %) |
| Set 1 | naive | 66.6 | 67.9 | +1.3 s (+1.9 %) |
| Set 2 | optimized | 66.7 | 67.9 | +1.2 s (+1.8 %) |
| Set 2 | naive | 66.7 | 68.4 | +1.6 s (+2.5 %) |

**Mean flight-time reduction, optimized vs naive:**
- Set 1: −0.05 % (optimized 0.03 s longer)
- Set 2: +0.63 % (optimized 0.43 s shorter)
- **Mean: +0.3 %**

The **10 % goal was not met on these sets**. The cause is the target sets, not the solver: for 5 targets in a ±0.5 m box, greedy already found the optimum. The Milestone 1 notebook's 10-target test shows the solver does help on harder sets: optimized 259.98 vs nearest-neighbor 342.62, which is 24.1 % shorter (planned only, in unitless test coordinates).

Actual time runs about 1.2–1.6 s over plan in every flight. The likely cause is `move_smooth`'s 0.1 s polling, which ends each of the 21 segments slightly late.

Caveat: the M2 T1 flights have no mocap, so their tracking numbers below rely on the onboard estimate.

---

## 3. Tracking accuracy

### 3a. Terminal error per flight

Measured at the end of each 1–2 s drop-off hold. Ground truth is mocap unless the row says otherwise.

| flight | ctrl / obs | truth | targets reached | mean 3D (cm) | min | max | ≤3 cm (3D) | ≤5 cm (3D) | mean horiz (cm) | ≤3 cm (horiz) | ≤5 cm (horiz) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| flight1_task4_mile1 | PID / EKF | mocap | 5/5 | 19.2 | 14.7 | 25.5 | 0 % | 0 % | 18.5 | 0 % | 0 % |
| flight2_task4_mile1 | PID / EKF | mocap | 5/5 | 13.5 | 9.7 | 17.8 | 0 % | 0 % | 11.3 | 20 % | 20 % |
| flight3_task4_mile1 | PID / EKF | mocap | 5/5 | 17.0 | 9.8 | 21.5 | 0 % | 0 % | 16.8 | 0 % | 0 % |
| flight4_task4_mile1 | PID / EKF | mocap | 5/5 | 17.2 | 14.6 | 20.6 | 0 % | 0 % | 17.0 | 0 % | 0 % |
| flight5_task4_mile1 | PID / EKF | mocap | 5/5 | 15.9 | 12.7 | 19.4 | 0 % | 0 % | 15.5 | 0 % | 0 % |
| MOCAP_flight1 | PID / EKF + mocap | mocap | 5/5 | 6.6 | 3.6 | 9.0 | 0 % | 40 % | 5.3 | 20 % | 40 % |
| MOCAP_flight2 | PID / EKF + mocap | mocap | 4/5 (log ends) | 8.6 | 6.1 | 12.1 | 0 % | 0 % | 7.2 | 0 % | 25 % |
| MOCAP_flight3 | PID / EKF + mocap | mocap | 5/5 | 12.0 | 5.9 | 28.0 | 0 % | 0 % | 9.1 | 0 % | 20 % |
| task5_path_empty_run3 | LQR / mocap obs, box | mocap | 5/5 | 18.8 | 12.4 | 29.7 | 0 % | 0 % | 13.4 | 0 % | 0 % |
| task5_path_empty_run4 | LQR / mocap obs, box | mocap | 5/5 | 15.9 | 2.4 | 33.0 | 20 % | 20 % | 8.4 | 40 % | 60 % |
| m2t1_set1_optimal | LQR / EKF | *onboard est.* | 5/5 | 5.7 | 2.7 | 12.5 | 20 % | 80 % | 3.9 | 60 % | 80 % |
| m2t1_set1_naive | LQR / EKF | *onboard est.* | 5/5 | 8.5 | 2.3 | 26.8 | 20 % | 60 % | 5.9 | 60 % | 80 % |
| m2t1_set2_optimal | LQR / EKF | *onboard est.* | 5/5 | 4.7 | 3.2 | 6.2 | 0 % | 60 % | 3.4 | 40 % | 100 % |
| m2t1_set2_naive | LQR / EKF | *onboard est.* | 5/5 | 3.8 | 1.4 | 5.6 | 40 % | 60 % | 2.4 | 80 % | 100 % |

**Pooled:**
- **All mocap path flights:** 49 visits; 3D mean 14.6 cm (min 2.4, max 33.0); 2 % ≤3 cm, 6 % ≤5 cm. Horizontal mean 12.3 cm; 8 % ≤3 cm, 16 % ≤5 cm.
- **M2 T1 (onboard estimate, not ground truth):** 20 visits; 3D mean 5.7 cm (min 1.4, max 26.8); 20 % ≤3 cm, 65 % ≤5 cm. Horizontal mean 3.9 cm; 60 % ≤3 cm, 90 % ≤5 cm.

Per-target values (coordinates, 3D, horizontal and z error, estimate−mocap gap) are in `tables.md`.

Systematic pattern in the M1 no-mocap flights: the error is almost entirely horizontal, and the drone stops short of every target. The onboard estimate puts it 0.5–11.7 cm from the target while mocap says 9.7–25.5 cm. In the box path runs 3 and 4 the large errors are mostly vertical: z errors of +19 to +28 cm at targets 2 and 5 come from the dips and rebounds at drop-off (§7).

### 3b. RMSE vs desired over the whole flight

Position in m, angles in degrees. Ground truth is mocap except the M2 T1 rows.

| flight | ctrl / obs | truth | airborne s | p_x | p_y | p_z | ψ | θ | φ |
|---|---|---|---|---|---|---|---|---|---|
| flight1_task4_mile1 | PID / EKF | mocap | 44.3 | 0.122 | 0.149 | 0.093 | 4.3 | 1.7 | 1.8 |
| flight2_task4_mile1 | PID / EKF | mocap | 44.2 | 0.121 | 0.110 | 0.133 | 4.8 | 1.9 | 2.8 |
| flight3_task4_mile1 | PID / EKF | mocap | 44.1 | 0.139 | 0.142 | 0.095 | 4.3 | 2.0 | 1.7 |
| flight4_task4_mile1 | PID / EKF | mocap | 44.1 | 0.114 | 0.152 | 0.096 | 3.4 | 2.1 | 1.8 |
| flight5_task4_mile1 | PID / EKF | mocap | 44.0 | 0.138 | 0.125 | 0.108 | 4.2 | 1.9 | 2.3 |
| MOCAP_flight1 | PID / EKF + mocap | mocap | 43.8 | 0.108 | 0.085 | 0.109 | 15.8 | 1.7 | 1.4 |
| MOCAP_flight2 | PID / EKF + mocap | mocap | 40.1 | 0.119 | 0.086 | 0.105 | 3.9 | 2.3 | 1.3 |
| MOCAP_flight3 | PID / EKF + mocap | mocap | 51.4 | 0.116 | 0.314 | 0.102 | 12.9 | 2.7 | 4.7 |
| m2t1_set1_optimal | LQR / EKF | onboard est. | 68.0 | 0.063 | 0.065 | 0.053 | 4.5 | 1.3 | 1.3 |
| m2t1_set1_naive | LQR / EKF | onboard est. | 67.9 | 0.074 | 0.064 | 0.060 | 4.7 | 1.9 | 1.4 |
| m2t1_set2_optimal | LQR / EKF | onboard est. | 67.9 | 0.079 | 0.073 | 0.074 | 4.7 | 1.7 | 1.5 |
| m2t1_set2_naive | LQR / EKF | onboard est. | 68.4 | 0.057 | 0.058 | 0.045 | 4.8 | 1.0 | 1.0 |
| task5_path_empty_run1 (crash) | LQR / mocap obs | mocap | 19.3 | 0.117 | 0.140 | 0.315 | 25.0 | 8.3 | 7.5 |
| task5_path_empty_run2 (aborted) | LQR / mocap obs | mocap | 14.4 | 0.043 | 0.075 | 0.154 | 6.5 | 2.1 | 1.3 |
| task5_path_empty_run3 | LQR / mocap obs | mocap | 66.2 | 0.137 | 0.116 | 0.101 | 6.7 | 2.5 | 2.0 |
| task5_path_empty_run4 | LQR / mocap obs | mocap | 66.2 | 0.055 | 0.066 | 0.120 | 8.6 | 3.0 | 2.8 |
| task5_empty_run1 | LQR / mocap obs | mocap | 22.6 | 0.035 | 0.061 | 0.099 | 7.4 | 1.5 | 1.6 |
| task5_empty_run2 | LQR / mocap obs | mocap | 22.6 | 0.015 | 0.016 | 0.035 | 2.4 | 1.0 | 0.5 |
| task5_empty_run3 | LQR / mocap obs | mocap | 17.5 | 0.021 | 0.054 | 0.226 | 6.1 | 4.7 | 3.2 |
| task5_empty_run4 | LQR / mocap obs | mocap | 22.5 | 0.011 | 0.030 | 0.009 | 1.7 | 0.5 | 0.6 |
| task5_partial_run2 | LQR / mocap obs | mocap | 23.9 | 0.059 | 0.057 | 0.108 | 8.9 | 4.0 | 2.8 |
| task5_partial_run3 | LQR / mocap obs | mocap | 23.9 | 0.037 | 0.019 | 0.018 | 2.9 | 0.5 | 1.5 |
| task5_partial_run4 | LQR / mocap obs | mocap | 24.0 | 0.039 | 0.024 | 0.054 | 6.4 | 2.1 | 1.0 |
| task5_partial_run5 | LQR / mocap obs | mocap | 23.9 | 0.049 | 0.042 | 0.152 | 10.5 | 4.1 | 3.0 |
| task5_partial_run6 | LQR / mocap obs | mocap | 23.9 | 0.034 | 0.014 | 0.018 | 2.7 | 1.5 | 0.8 |
| task5_full_run1 | LQR / mocap obs | mocap | 23.9 | 0.039 | 0.019 | 0.029 | 3.6 | 1.2 | 0.7 |
| release_test_full_run1–6 | LQR / mocap obs | drone-rx mocap | see §5 | — | — | — | — | — | — |
| lab08_hover_default_default | PID / EKF | mocap | 16.2 | 0.032 | 0.077 | 0.080 | 163.3* | 6.3 | 1.8 |
| lab08_hover_custom_default_02 | LQR / EKF | mocap | 16.2 | 0.047 | 0.037 | 0.054 | 2.5 | 1.0 | 0.8 |
| lab08_hover_custom_custom | LQR / custom obs | mocap | 16.3 | 0.031 | 0.068 | 0.059 | 2.7 | 1.4 | 1.7 |
| **average, mocap flights (31, incl. release tests)** | | mocap | | 0.071 | 0.085 | 0.100 | 11.5 | 2.8 | 3.0 |
| **average, M2 T1 (4)** | | onboard est. | | 0.068 | 0.065 | 0.058 | 4.7 | 1.5 | 1.3 |

\* That drone physically yawed by about −165° (§7). Excluding that flight, the mocap ψ average is ≈ 6.4°.

The release-test whole-flight RMSE (drone-received mocap) is in `tables.md`. Each of those flights includes the release transient and, for runs 2, 4, 5 and 6, a crash, so they are not a tracking result.

### 3c. Default vs custom controller

**Same target set and optimized order (M1 set, ±1 m, seed 11):**

| group | flights | p_x | p_y | p_z | ψ° | θ° | φ° | visits | mean 3D terminal (cm) | max | ≤5 cm 3D | mean horiz (cm) | ≤5 cm horiz |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| default PID + EKF, no mocap feedback | M1 flights 1–5 | 0.127 | 0.136 | 0.105 | 4.2 | 1.9 | 2.1 | 25 | 16.5 | 25.5 | 0 % | 15.8 | 4 % |
| default PID + EKF fed mocap | MOCAP 1–3 | 0.114 | 0.162 | 0.105 | 10.9 | 2.2 | 2.5 | 14 | 9.1 | 28.0 | 14 % | 7.2 | 29 % |
| custom LQR + mocap observer, **with empty box** | path runs 3–4 | 0.096 | 0.091 | 0.110 | 7.7 | 2.8 | 2.4 | 10 | 17.3 | 33.0 | 10 % | 10.9 | 30 % |

This is not a clean A/B comparison:
- The custom runs carried the box and flew a longer setpoint (15 s hold first).
- The custom runs had motor-1 saturation (run 4) or no velocity feed-forward (run 3).
- The default runs had no box.

**Hover, no box (Lab 8, 0.5 m):** see §4. Comparing the custom controller with the default one at the same observer (both default EKF), the custom has lower RMSE in p_y, p_z, ψ, θ and φ, and higher RMSE in p_x (0.050 vs 0.035 m).

### 3d. Onboard estimate vs mocap

| flight group | observer | RMS horizontal (cm) | RMS 3D (cm) | max 3D (cm) |
|---|---|---|---|---|
| M1 flights 1–5 (each) | default EKF, no mocap | 12.5 / 15.7 / 15.3 / 15.4 / 16.1 | 12.6–16.2 | 22.6–26.1 |
| MOCAP 1–3 | default EKF + mocap | 1.6 / 2.2 / 9.0 | 6.1 / 6.3 / 10.8 | 8.8 / 10.3 / 177.7 (mocap glitch) |
| Lab 8 default/default, custom/default_02 | default EKF | 9.3 / 6.0 | 9.3 / 6.0 | 19.4 / 7.9 |
| Lab 8 custom/custom | custom observer | 7.4 | 7.4 | 17.4 |
| M2 box hovers (except empty run 3) | custom mocap observer | 0.3–2.4 | 0.3–2.4 | 0.5–2.8 |
| M2 box path runs 1–4 | custom mocap observer | 1.1–2.7 | 1.2–3.9 | 2.0–7.5 |
| M3 release runs 1, 3 (vs drone-rx mocap) | custom mocap observer | 0.1 / 0.2 | 0.3 / 0.5 | 1.3 / 2.5 |

**Interpretation:**
- **Without mocap feedback, the default EKF drifts 12–16 cm RMS horizontally.** It over-reports distance flown by about 15–20 % (M1 notebook), which accounts for nearly all of the M1 terminal error. At target visits the estimate−mocap gap is 4–23 cm, against an estimate-to-target error of only 0.5–11.7 cm.
- **With mocap in the observer, the estimate stays within about 1–3 cm horizontally.** The remaining terminal error is then real tracking error, mostly vertical dips at drop-off and the lag behind the setpoint.
- In the MOCAP_ runs the remaining ~6 cm 3D gap is a constant z offset. Those runs are compared in the mocap room frame, where the takeoff surface reads z ≈ 0.085 m.

---

## 4. Hover tests

RMSE is taken over the first continuous hold at the hover setpoint. The best-10 s column is the Milestone 2 Task 5 criterion: the maximum 3D error in the best 10 s window, which must be < 5 cm.

| flight | box | ctrl / obs | hold s | p_x (m) | p_y | p_z | ψ° | θ° | φ° | max 3D (cm) | best-10 s max (cm) | motor sat | V before |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lab08_hover_default_default | none | PID / EKF | 12.1 | 0.035 | 0.080 | 0.046 | 167.6* | 6.3 | 1.9 | 20.2 | 13.4 | – | – |
| lab08_hover_custom_default_02 | none | LQR / EKF | 12.1 | 0.050 | 0.040 | 0.025 | 2.7 | 0.7 | 0.7 | 9.3 | 9.3 | 0 % | – |
| lab08_hover_custom_custom | none | LQR / custom obs | 12.1 | 0.028 | 0.053 | 0.032 | 2.3 | 0.7 | 1.0 | 11.3 | 11.0 | 0 % | – |
| task5_empty_run1 | empty | LQR / mocap obs | 20.2 | 0.037 | 0.065 | 0.103 | 7.8 | 1.5 | 1.6 | 32.0 | 7.0 FAIL | 16 % | – |
| task5_empty_run2 | empty | ″ | 20.2 | 0.014 | 0.017 | 0.030 | 2.5 | 0.9 | 0.5 | 12.9 | 3.2 PASS | 1 % | – |
| task5_empty_run3 | empty | ″ | 16.5 | 0.022 | 0.054 | 0.228 | 6.2 | 4.9 | 3.3 | 29.8 | 29.8 † | 20 % | – |
| **task5_empty_run4** | empty | ″ | 20.1 | 0.011 | 0.030 | 0.007 | 1.7 | 0.4 | 0.5 | 6.8 | **2.7 PASS** | 0 % | – |
| task5_partial_run2 | partial | ″ | 20.1 | 0.056 | 0.060 | 0.105 | 8.2 | 3.4 | 2.4 | 34.6 | 5.6 FAIL | 37 % | 3.96 |
| task5_partial_run3 | partial | ″ | 20.0 | 0.037 | 0.019 | 0.018 | 2.9 | 0.4 | 1.5 | 10.9 | 5.2 FAIL | 8 % | 4.02 |
| task5_partial_run4 | partial | ″ | 20.2 | 0.035 | 0.025 | 0.048 | 5.8 | 1.9 | 0.8 | 15.1 | 9.4 FAIL | 42 % | 4.06 |
| task5_partial_run5 | partial | ″ | 20.1 | 0.046 | 0.043 | 0.155 | 11.5 | 4.4 | 3.2 | 35.7 | 31.6 FAIL | 44 % | 4.09 |
| **task5_partial_run6** | partial | ″ | 20.1 | 0.032 | 0.014 | 0.016 | 2.2 | 1.4 | 0.5 | 10.6 | **4.8 PASS** | 22 % | 4.05 |
| **task5_full_run1** | full | ″ | 20.1 | 0.039 | 0.019 | 0.024 | 2.2 | 1.1 | 0.5 | 10.9 | **4.2 PASS** | 21 % | 4.05 |
| task5_path_empty_run3 (15 s hold @0.5 m) | empty | ″ | 15.2 | 0.018 | 0.021 | 0.038 | 3.2 | 1.6 | 0.8 | 17.2 | 3.5 PASS | 4 % | 4.08 |
| task5_path_empty_run4 (hold) | empty | ″ | 15.2 | 0.055 | 0.050 | 0.110 | 10.8 | 1.3 | 2.8 | 37.3 | 15.7 FAIL | 53 % | 4.06 |
| release_test_full_run1–6 (pre-release hold, 4–5 s, drone-rx mocap) | full | ″ | 4.0–5.0 | 0.013–0.035 | 0.008–0.044 | 0.012–0.111 | 0.7–13.7 | 0.3–2.6 | 0.2–1.5 | 4.2–45.2 | – (hold < 10 s) | 0–53 % | 4.00–4.11 |

\* Real yaw of about −165° (§7).
† Sync is unreliable for empty run 3 (late motor start). Its estimate-vs-mocap gap is 25.7 cm RMS, so treat its numbers with caution.

**Best hover per box configuration:**

| box | flight | p_x RMSE | p_y | p_z | best-10 s max |
|---|---|---|---|---|---|
| empty | empty_run4 | 1.1 cm | 3.0 cm | 0.7 cm | 2.7 cm |
| partial | partial_run6 | 3.2 cm | 1.4 cm | 1.6 cm | 4.8 cm |
| full | full_run1 | 3.9 cm | 1.9 cm | 2.4 cm | 4.2 cm |

The hover rows above are from the Milestone 2 hold, and they reproduce the Milestone 2 notebook's 2.7 / 4.7 / 4.2 cm to within a frame. The Milestone 2 notebook gives 4.7 cm for partial run 6; this script's coarser 50 ms window step gives 4.8.

**Lab 6 RMSE flights:** there is no lab06 folder in the repo. The lab05 `04-analysis-rmse.ipynb` contains a hand-typed RMSE table whose "Square" and "Smooth square" rows are placeholder numbers. The benchmark row it uses for the default controller is p_x 0.021, p_y 0.020, p_z 0.053, ψ 0.058, θ 0.031, φ 0.026 (m and rad, from the onboard estimate). I did not recompute that table.

---

## 5. Box and dispensing

**Mass and inertia** (pendulum method, `project-MOI/runs/box_v1`, box empty):

| quantity | measured (drone + box v1) | bare drone (Lab values used in lab05 design) | CAD |
|---|---|---|---|
| m | 39.0 ± 1.0 g (drone 32 g + box 7 g) | 32 g | **not in repo** |
| J_x | 1.85e-5 ± 0.45e-5 kg·m² (T = 0.4275 s, 33 peaks) | 1.63e-5 (+13 %) | not in repo |
| J_y | 1.90e-5 ± 0.64e-5 kg·m² (T = 0.4297 s, 32 peaks) | 1.61e-5 (+18 %) | not in repo |
| J_z | 3.14e-5 ± 0.63e-5 kg·m² (T = 0.526 s, 11 peaks) | 3.02e-5 (+4 %) | not in repo |
| box CG offset | −3.4 mm in z from the drone CG | – | – |

- **Payload:** one cube weighs about 0.29 g (12 weigh 3.5 g). That gives partial (1 cube) 39.3 g and full (3 cubes) 39.9 g.
- **Gains:** the gains for all three configurations use the box v1 J. Only eq_f_z changes between them.
- **Motor margin:** hover takes about 85–88 % of full motor command.
- **Not measured:** no partial or full box was swung for J. There are no CAD mass or inertia values in the repo to compare against.

**Hand or ground tilt tests:** **none logged** (no `task1_release_run*` files, and `CUBES_T1` in `milestone3_analysis.ipynb` is empty).

**In-flight release tests** (full box, hover at 0.5 m, 1 release per flight). Achieved roll is the peak roll in the commanded direction during the cut and tilt phases, measured from the drone-received mocap. The last six columns cover the window from release to the start of landing.

| run | cmd roll | t_tilt (s) | tilt phase (ms) | achieved roll (mocap) | achieved (onboard est) | \|error\| | max \|roll\| after | max \|pitch\| | max xy drift (cm) | min z (m) | outcome | V before |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | +30° | 0.15 | 230 | +22.0° | +22.2° | 8.0° | 23.0° | 26.0° | 38.8 | 0.26 | recovered, then landed normally | 4.00 |
| 2 | −30° | 0.30 | 330 | −128.5° | −126.3° | 98.5° | 129° | 44° | 41.2 | 0.04 | **crash** (rolled over) | 4.08 |
| 3 | −30° | 0.30 | 180 | −13.5° | −15.9° | 16.5° | 29.8° | 9.4° | 71.4 | 0.02 | fell to the floor 3.5 s after release, recovered, landed | 4.03 |
| 4 | −30° | 0.30 | 70 | −5.5° | −2.2° | 24.5° | 73.5° | 25.9° | 24.8 | 0.01 | **crash**, kill switch fired | 4.05 |
| 5 | −30° | 0.30 | 170 | −11.9° | −8.0° | 18.1° | 31.0° | 58.5° | 15.6 | 0.01 | **crash**, kill switch fired | 4.08 |
| 6 | −30° | 0.30 | 170 | −23.9° | −25.1° | 6.1° | 85.8° | 45.0° | 27.9 | 0.16 | **crash**: flipped to −125° roll, motors off 1.1 s after trigger | 4.11 |

- **Commanded vs achieved roll:**
  - Mean |error| over all 6 runs: 28.6°.
  - Excluding run 2: 14.6° (range 6.1–24.5°).
  - Only runs 1 and 6 came within the 10° Milestone 3 criterion.
- **Survival:** 2 of 6 flights survived the maneuver (runs 1 and 3).
- **Commanded pitch:** none. All tests commanded roll only (axis 0), so commanded pitch is 0. Pitch still reached 9–58°.
- **Cubes released and payloads delivered:** **not logged**. There are no video counts in the repo (`CUBES_T4` and `DELIVERED_T5` are empty), and no mission flights were flown.

---

## 6. Figures

All files are in `project/results_figures/`.

| file | flight | what it shows |
|---|---|---|
| `a_topdown_set1_optimal.png` | m2t1_set1_optimal | Top-down desired path vs **onboard estimate** for the Set 1 optimized order, targets numbered in visit order. No mocap was logged, so "actual" is labelled as the estimate. The horizontal stray line near y = 0.53 is a real 30 ms estimator jump (§7). |
| `a2_topdown_mocap_representative.png` | MOCAP_flight1_task4_mile1 | Top-down desired vs mocap for the most accurate optimized flight with ground truth (mean terminal error 6.6 cm). The drone follows the path shape closely and cuts corners slightly. |
| `b_topdown_set1_naive.png` | m2t1_set1_naive | Same as (a) for the naive order on the same Set 1 targets. It is the same loop flown in reverse; the estimate shows the large excursion at target 2. |
| `c_3d_representative.png` | MOCAP_flight1_task4_mile1 | 3D desired vs mocap. The drone flies 5–10 cm above the 0.5 m cruise setpoint and lags each descent, so it never quite reaches 0.2 m before climbing again. About 5 cm of that is the offset between the mocap and EKF height references in this room-frame flight. |
| `d_terminal_error_representative.png` | MOCAP_flight1_task4_mile1 | 3D and horizontal terminal error at each of the 5 targets against a 3 cm reference line. Errors are 3.6–9.0 cm in 3D; only target 4 is at 3 cm horizontally. |
| `e_optimized_vs_naive.png` | m2t1 set 1 & set 2 (all 4 flights) | Planned path length and planned vs flown time for both orders on both sets. The bars are equal because naive = optimized reversed (0 % reduction), and flown time is about 1.3 s over plan in every case. |
| `f_position_vs_time.png` | MOCAP_flight1_task4_mile1 | p_x, p_y, p_z vs time: desired, mocap, and onboard estimate. It shows a steady lag of about 0.5–1 s behind the moving setpoint and the z overshoot and undershoot at each drop-off. |
| `g_rmse_histograms.png` | all 32 flights with mocap | Distribution of whole-flight RMSE for each state. It includes crashed and aborted flights. The bimodal p_x histogram separates the M1 default-EKF flights (~12 cm) from the mocap-observer flights (< 7 cm), and the single ψ outlier near 165° is the Lab 8 default hover. |

---

## 7. Notable events to explain

- **Optimized and naive orders are the same tour.** On both M2 T1 sets (and the M1 set) nearest-neighbor returned the Held-Karp tour reversed, so there is 0 % path reduction and only a ±0.4 s time difference, which is noise. For the report, either fly a set where greedy is suboptimal (e.g. n ≥ 7), or present the 24 % improvement from the 10-target planning test.
- **M2 T1 has no mocap.** The four optimized-vs-naive flights ran with `use_mocap=False`. Their tracking numbers are onboard-estimate only, and the M1 data shows that estimate can be off by 12–16 cm.
- **Default EKF drift (M1).** Without mocap feedback the estimate over-reports distance flown, so the drone stops 10–25 cm short of every target while believing it is within 0.5–12 cm. Feeding mocap to the EKF (MOCAP_ runs) cut the mean terminal error from 16.5 to 9.1 cm.
- **Duplicate and truncated files:**
  - `flight_task4_mile1.json` is byte-identical to `flight1_task4_mile1.json`.
  - `MOCAP_flight2` ends mid-flight (target 5 missing).
  - `testing.json` is a 3 s aborted test.
- **Mocap dropouts.** Several logs have stretches with no valid mocap samples:
  - task5_empty_run1: 13 % of samples missing, longest gap 1.8 s.
  - task5_partial_run4: 14 % missing, gap 4.5 s.
  - task5_path_empty_run1 and run3: gaps of 1.4 s and 1.3 s.
  - lab08_hover_custom_default: 75 % missing. That flight never left the ground.
  - Release runs 2, 4, 5, 6: the laptop mocap log stops 8–10 s before the drone log ends, so for those flights only the mocap the drone received is usable.

  Isolated orientation flips (|angle| > 90°) appear in 9 files; up to 252 frames in partial run 4.
- **No first-frame jumps.** I checked every log, and none has a mocap frame jump at the start (the first 5 frames are within 1 mm of the median). There are mid-flight position jumps of 5–12 cm in MOCAP_flight3 (~38–41 s, which explains its 28 cm target-4 error and the 178 cm max estimate gap), task5_path_empty_run1 and run2.
- **Height dips at drop-off and in hover.** Several flights fell to 3–8 cm at a 0.2 m drop-off or 0.3 m hover setpoint, then rebounded up to 0.5–0.6 m:
  - M1 flight 2 at 37 s
  - m2t1_set1_optimal at target 3 and set1_naive at target 2 (estimate)
  - task5_path_empty run 3 at target 3, and run 4 at target 3
  - empty runs 1 and 3, partial runs 2 and 5

  These coincide with motor saturation, since hover is already at about 85 % of full command. They produce the +19 to +28 cm z errors.
- **Motor saturation and retuning between flights:**
  - Path run 4 had motor 1 saturated 53 % of its hold, and the yaw drifted.
  - Motor 1 was replaced before empty hover run 4 (saturation fell to 0 %).
  - Gains changed from empty_test to empty_ffz (eq_f_z × 0.859, old firmware) to empty (k_F and k_M × 1.164, velocity feed-forward, new firmware) between Nov 11 and 12.
  - The release firmware changed between every release run (`rel_*` parameters, the trim and kill logic added in runs 3 and 4, and t_settle cut from 5 to 3 s).
- **Battery sag.** In flight the voltage drops roughly from 4.0–4.1 V to 3.1–3.3 V (M2 T1, path runs). Path run 2 started at 3.77 V and reached a minimum of 2.86 V; that run was aborted. In the M2 T1 pair, naive flights started at lower voltage (Set 1: 3.92 vs 4.08 V; Set 2: 3.94 vs 4.04 V).
- **Late motor start in empty hover run 3.** The motors started about 5 s after the setpoint. Time sync for that flight is unreliable (estimate−mocap 25.7 cm RMS).
- **Lab 8 default hover yaw.** Mocap shows the drone rotating to about −165° during takeoff while the onboard yaw stayed near 0° (it jumped to 120° on the ground at t ≈ 2 s). This is the ψ RMSE outlier.
- **Onboard estimator glitch.** In m2t1_set1_optimal at t = 49.57 s the p_x estimate jumped 0.49 → 0.20 → −0.20 → 0.50 m within 30 ms. This is the stray line in figure (a).
- **Release maneuver.**
  - The tilt phase never reached the commanded −30° except in runs 2 and 6, and both of those then rolled past 75° and crashed.
  - After release the drone drifted 16–71 cm sideways and lost 0.2–0.5 m of height. Run 3 hit the floor 3.5 s later and recovered.
  - The release firmware comments state the causes: the tilt check requiring exactly −30°, then thrust halved by the torque allocation in run 2, and an LQR handoff saturation in run 1.

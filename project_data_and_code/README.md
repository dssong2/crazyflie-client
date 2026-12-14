# AE483 Final Project: Data and Code

Multi-objective drone delivery with a Crazyflie 2.x: an optimal delivery path to random targets, an LQR controller and mocap observer designed for a 3D-printed payload box, and a payload drop-off at each target.

Data and code were submitted as an attachment to the report and are available upon request. Repository: https://github.com/dssong2/crazyflie-client (branch `dev/path-optimization`). Flight videos were submitted separately.

## Folders

| Folder | Contents |
|---|---|
| `1_firmware/` | Firmware (C) |
| `2_ae483_modules/` | Our modules of the course `ae483` Python package |
| `3_mass_and_inertia/` | Mass and moment of inertia of the payload box |
| `4_milestone1_path_planning/` | Milestone 1: path planning |
| `5_milestone2_controller_and_observer/` | Milestone 2: controller, observer, flying with the box (v1) |
| `6_milestone3_payload_and_dropoff/` | Milestone 3: payload box v2 and payload drop-off |
| `7_results/` | Results and Discussion |

## Setup

Everything runs in the AE483 course environment (the `crazyflie-client` repository with `uv`), with two additions:

1. **pandas** (used by the analysis notebooks), which is not in the course environment. From the root of `crazyflie-client`:
   ```
   uv add pandas
   ```
   (or `uv pip install pandas`).
2. **Our `ae483` modules.** Copy `2_ae483_modules/mytools.py` and `2_ae483_modules/myclients.py` into `crazyflie-client/src/ae483/`, replacing the course templates.

Then open each notebook from its own folder (for example `uv run jupyter notebook`) and Run All, or run it from the command line:
```
cd 6_milestone3_payload_and_dropoff
uv run jupyter nbconvert --to notebook --execute --inplace dropoff_analysis.ipynb
```
Every notebook runs top to bottom without changes and was executed this way before submission (the outputs are saved in the notebooks). The controller and observer design notebooks rewrite their gains files when run; the values are the same, only the `created` time stamp changes.

To fly: flash the firmware (below), connect the Crazyradio and the mocap system, and run the flight scripts from their folder with `uv run python <script>.py`. Every script writes a new numbered log and never overwrites one. The drone settings in the scripts are radio `radio://0/59/2M/E7E7E7E7E7` and marker deck 50 for the Milestone 3 drop-off (other scripts: the radio and deck they flew with, set at the top of each script).

## Results in the report and where they come from

| Report result | Notebook |
|---|---|
| Box mass, CG, moments of inertia | `3_mass_and_inertia/moi_analysis.ipynb` |
| Optimal vs naive delivery order, Milestone 1 paths | `4_milestone1_path_planning/path_optimization.ipynb`, `7_results/results_analysis.ipynb` |
| Controller and observer design | `5_milestone2_controller_and_observer/controller_design.ipynb`, `observer_design.ipynb`; `6_milestone3_payload_and_dropoff/controller_design.ipynb` (box v2) |
| Hover and path tracking with the box, terminal error, RMSE, estimate vs mocap, release tests | `7_results/results_analysis.ipynb`, `5_milestone2_controller_and_observer/milestone2_analysis.ipynb`, `6_milestone3_payload_and_dropoff/milestone3_analysis.ipynb` |
| Payload dispensing: airborne tilt and yaw tests, ground-contact development, final drop-off runs | `6_milestone3_payload_and_dropoff/dropoff_analysis.ipynb` |

## Firmware

`1_firmware/controller_ae483.c` replaces `src/modules/src/controller/controller_ae483.c` in the course `crazyflie-firmware` repository; no other firmware file was changed. Build and flash (drone on, motors off):
```
cd crazyflie-firmware
make -j8
cd ../crazyflie-client
uv run ae483-flash radio://0/59/2M/E7E7E7E7E7 --firmware ../crazyflie-firmware
```
The scripts that use these maneuvers check that the drone has the parameters below and refuse to fly without them. With every trigger parameter at 0 it flies as the plain LQR controller and observer. Added parameter groups:

| Group | Used by | Purpose |
|---|---|---|
| `ae483rel` | tilt and release scripts | In-flight release tilt: angle, PD gains, thrust cut, backward wind-up, kill angle |
| `ae483yaw` | `flight_yaw_test_nikita.py` | Yaw shake: amplitude, swings, thrust traded, stop prediction |
| `ae483nik` | `flight_path_land_nikita.py` | Ground-contact tilt (`gt_*`: target angle, rear-motor ramp, PD hold, lowering, motor-cut angle `gt_max`) and the restart heading limit after a touchdown (`restart_psi`) |

## Final delivery flight

```
cd 6_milestone3_payload_and_dropoff
uv run python flight_path_land_nikita.py full --no-touchdown --lift-tilt 10 --lift-hold 0.3 --lift-lower 0.1 --lift-rest 0.5 --lift-hop 0.05
```
At each target: hover 1.5 s at 0.25 m (target error measured here), descend to the hop height (5 cm), then the firmware stops the front motors so the drone falls nose-first onto the front edge of the box and the payload rolls out. Past 20 deg (`gt_max`) the firmware stops all motors; the script waits 0.8 s, checks the drone is level, restarts it, rests 0.5 s and climbs to the next target. Add `--spot` to do every drop at the start spot.

| Flag | Default | Meaning |
|---|---|---|
| `empty\|partial\|full` | full | Box configuration (gains file) |
| `--no-touchdown` | off | Tilt from the hop hover instead of after a touchdown |
| `--lift-tilt` | 5 | Target nose-down angle (deg); the motor cut is max(20, tilt + 8) deg |
| `--lift-hop` | 0.05 | Hover height before the tilt (m) |
| `--lift-hold`, `--lift-lower` | 0.7, 0.5 | Hold and lowering time (s) |
| `--lift-rest` | 0 | Motors off on the floor before the takeoff (s) |
| `--drop-height`, `--ground`, `--bumps` | 0.01, 1.0, 1 | Touchdown flights: motor-cut height (m), time on the floor (s), drops per target |
| `--spot`, `--seed`, `--hold`, `--deck`, `--min-vbat`, `--force` | | Drops at the start spot; repeat a flight's targets; hold after takeoff; marker deck; battery check |

Safety: the script cuts the motors if mocap loses the drone for 0.3 s or freezes, the drone is 1 m above the start or 50 cm from the setpoint, no drone data arrives for 0.5 s (radio link lost), the motors do not restart, or the drone is not level after a tilt cut.

## Files

### `1_firmware/`: Firmware (C)

| File | Contents |
|---|---|
| `controller_ae483.c` | The only firmware file we modified: our controller and observer (`src/modules/src/controller/controller_ae483.c` in crazyflie-firmware). LQR controller with integral action and velocity feed-forward, mocap observer, corrected thrust/torque constants, the in-flight release (tilt) maneuver with backward wind-up and thrust cut (`ae483rel` parameters), the yaw shake (`ae483yaw`), and the ground-contact tilt used for the final payload drop-off (`ae483nik`). This is the final version that flew every Milestone 3 drop-off flight. |

### `2_ae483_modules/`: Our modules of the course `ae483` Python package

| File | Contents |
|---|---|
| `myclients.py` | Our drone client (`MyCrazyflieClient`, a subclass of the course `CrazyflieClient`): sends gains to the drone, smooth moves with velocity feed-forward, logging, battery checks. |
| `mytools.py` | Our functions in the course `ae483` package: random target sampling (`sample_locations`), the optimal delivery order by Held-Karp dynamic programming (`optimal_path`), naive and brute-force orders for comparison, mocap synchronization (`sync_data_mocap`), and the Milestone 1 path flight (`fly_path_milestone1`). |

### `3_mass_and_inertia/`: Mass and moment of inertia of the payload box

| File | Contents |
|---|---|
| `moi.py` | Moments of inertia of the drone with the payload box from pendulum swing recordings (same method as Lab 3): reads `runs/<box>/config.json` and the x/y/z swing data, writes `results.json` and a check plot per axis. |
| `moi_analysis.ipynb` | Computes J_x, J_y, J_z for payload box v1 and v2 from the swing recordings (used by both controller designs). |
| `record.py` | Records the drone gyro while it swings on the pendulum rig (motors off) into `runs/<box>/<axis>_data.json`. |
| `runs/box_v1/config.json` | Pendulum geometry and masses for that box. |
| `runs/box_v1/results.json` | Mass, CG and J computed for that box. |
| `runs/box_v2/config.json` | Pendulum geometry and masses for that box. |
| `runs/box_v2/results.json` | Mass, CG and J computed for that box. |
| `runs/box_v1/x_check.png`, `runs/box_v1/y_check.png`, `runs/box_v1/z_check.png` | Fit check plot for that swing recording. |
| `runs/box_v1/x_data.json`, `runs/box_v1/y_data.json`, `runs/box_v1/z_data.json` | Swing recording about one axis. |
| `runs/box_v2/x_check.png`, `runs/box_v2/y_check.png`, `runs/box_v2/z_check.png` | Fit check plot for that swing recording. |
| `runs/box_v2/x_data.json`, `runs/box_v2/y_data.json`, `runs/box_v2/z_data.json` | Swing recording about one axis. |

### `4_milestone1_path_planning/`: Milestone 1: path planning

| File | Contents |
|---|---|
| `flight.py` | Milestone 1 flight: random targets (seed 11), optimal order, path flown with the default controller. |
| `flight_task4_mile1.json` | Milestone 1 first path flight. |
| `path_optimization.ipynb` | Milestone 1: random and collinear target tests, the dynamic-programming optimal order checked against brute force, naive (nearest-neighbor) vs optimal comparison, and the flown paths. |
| `task5_log.csv` | Terminal error at each target (3D and horizontal) for each Milestone 1 path flight, written by `path_optimization.ipynb`. |
| `trajectory_log.csv` | Trajectory checks (duration, maximum speed, minimum height while moving) for each number of targets, written by `path_optimization.ipynb`. |
| `MOCAP_flight<N>_task4_mile1.json`, N = 1-3 (3 files) | Milestone 1 path flights with mocap fed to the estimator. |
| `flight<N>_task4_mile1.json`, N = 1-5 (5 files) | Milestone 1 path flights with the default controller (onboard estimate). |

### `5_milestone2_controller_and_observer/`: Milestone 2: controller, observer, flying with the box (v1)

| File | Contents |
|---|---|
| `controller_design.ipynb` | LQR controller design for payload box v1 (39 g). Set `configuration` and Run All to write `gains_box_<configuration>.json`. |
| `custom_controller.ipynb` | Equations of motion, linearized state-space model, LQR design and power distribution for the custom controller (no box), and analysis of the Milestone 2 Task 1 path flights (optimal vs naive order). |
| `flight_milestone2.py` | Milestone 2 Task 1 path flight with the custom controller. |
| `flight_task5_hover.py` | Milestone 2 Task 5 hover with the box (custom controller + mocap observer). |
| `flight_task5_path.py` | Milestone 2 Task 5 path with the box: takeoff, 15 s hold, delivery path. |
| `gains.json` | Gains for the Milestone 2 Task 1 flights (no box). |
| `gains_box_empty.json` | LQR gains, box v1 empty (also used by the Milestone 3 release tests). |
| `gains_box_empty_ffz.json` | Box v1 empty gains for the firmware before the thrust-constant correction (eq_f_z scaled by 0.859); flew `task5_path_empty_run2` and `run3`. |
| `gains_box_empty_test.json` | First box v1 empty gains; flew `task5_empty_run1`, `run2` and `task5_path_empty_run1`. |
| `gains_box_full.json` | LQR gains, box v1 with 3 cubes. |
| `gains_box_partial.json` | LQR gains, box v1 with 1 cube. |
| `lab08_data/lab08_squares_03.json` | Lab 8 flight (custom controller and observer, 5 squares, mocap) used to design the observer. |
| `lab08_data/model.json` | Lab 8 linearized model, used by `observer_design.ipynb`. |
| `m2t1_set1_naive.json` | Milestone 2 Task 1 flight log: target set 1, naive order. |
| `m2t1_set1_optimal.json` | Milestone 2 Task 1 flight log: target set 1, optimal order. |
| `m2t1_set2_naive.json` | Milestone 2 Task 1 flight log: target set 2, naive order. |
| `m2t1_set2_optimal.json` | Milestone 2 Task 1 flight log: target set 2, optimal order. |
| `milestone2_analysis.ipynb` | Milestone 2 Task 5 analysis: best 10 s / 5 cm hover window, tracking, motor saturation and battery for the empty, partial and full box. |
| `observer_design.ipynb` | Mocap observer design (Kalman gains from mocap noise and a Lab 8 flight). Writes `observer_gains.json`. |
| `observer_gains.json` | Observer gains written by `observer_design.ipynb`. |
| `task5_empty_review.ipynb` | Review of every empty-box Task 5 hover and path flight. |
| `testing.json` | Milestone 2 Task 1 test flight log. |
| `task5_empty_run<N>.json`, N = 1-4 (4 files) | Milestone 2 Task 5 hover, box v1 empty. |
| `task5_full_run1.json` | Milestone 2 Task 5 hover, box v1 with 3 cubes. |
| `task5_partial_run<N>.json`, N = 2-6 (5 files) | Milestone 2 Task 5 hover, box v1 with 1 cube. |
| `task5_path_empty_run<N>.json`, N = 1-4 (4 files) | Task 5 path flight with the empty box (box v1 in Milestone 2, box v2 in Milestone 3). |
| `lab08_data/lab08_hover_custom_custom.json`, `lab08_data/lab08_hover_custom_default.json`, `lab08_data/lab08_hover_custom_default_02.json`, `lab08_data/lab08_hover_default_default.json` | Lab 8 hovers (default/custom controller and observer): the no-box baseline. |

### `6_milestone3_payload_and_dropoff/`: Milestone 3: payload box v2 and payload drop-off

| File | Contents |
|---|---|
| `check_flight.py` | Quick report and plot of a flight log (hover error, target error, drops); also imported by `dropoff_analysis.ipynb` for the target error. |
| `controller_design.ipynb` | LQR controller design for payload box v2 (33 g). Set `configuration` and Run All to write `gains_box_<configuration>_gus.json`. |
| `dropoff_analysis.ipynb` | **Payload dispensing results**: airborne tilt release, yaw shake, every ground-contact flight, and the final configuration (runs 68-70: peak pitch, motor-cut timing, hop height, target error, drop sequence figure). |
| `find_my_deck.py` | Lists the QTM rigid bodies and reports which one moves when the drone is lifted. |
| `flight_path_land_nikita.py` | **Final delivery flight.** Optimal path to 4 random targets with a ground-contact drop at each: hover at `--lift-hop`, firmware ground tilt (front motors off, nose-first fall onto the box front edge), reset, rest, climb. Flags are listed below. |
| `flight_path_tilt.py` | Delivery path with the original forward tilt at every target. |
| `flight_path_tilt_nikita.py` | Delivery path with the wind-up tilt at every target. |
| `flight_release_test.py` | Release maneuver test (thrust cut + roll tilt), box v1. |
| `flight_safe_test.py` | 15 cm hover with automatic motor cutoffs; flown after any hardware change. |
| `flight_task2_hover.py` | 30 cm hover with box v2, 20 s hold (10 s / 5 cm check). |
| `flight_task3_path.py` | Delivery path with box v2, no dispensing. |
| `flight_task5_hover.py` | Task 5 hover with box v2. |
| `flight_task5_path.py` | Task 5 path with box v2. |
| `flight_tilt_test.py` | Airborne forward tilt test (original release maneuver). |
| `flight_tilt_test_nikita.py` | Airborne tilt release test with backward wind-up and thrust cut. |
| `flight_yaw_test_nikita.py` | Airborne yaw shake test. |
| `gains_box_empty_gus.json` | LQR gains, box v2 empty. |
| `gains_box_full_gus.json` | LQR gains, box v2 full (used for every drop-off flight). |
| `gains_box_partial_gus.json` | LQR gains, box v2 with 1 cube. |
| `milestone3_analysis.ipynb` | Hover and path tracking with payload box v2, with and without the in-flight tilt, against the no-box baseline. |
| `motor_test_nikita.py` | Per-motor strength (motor power sweep) and vibration test, drone on the bench. |
| `plot_tracking.py` | 3D tracking plots of a flight log. |
| `preflight.py` | `check_start`, run before every takeoff: refuses to fly if mocap is jumping or the estimate is not at the origin. |
| `tilt_settings.py` | Original tilt maneuver settings, shared by `flight_tilt_test.py` and `flight_path_tilt.py`. |
| `tilt_settings_nikita.py` | Wind-up tilt settings, shared by `flight_tilt_test_nikita.py` and `flight_path_tilt_nikita.py`. |
| `yaw_settings_nikita.py` | Yaw shake settings. |
| `path_land_nikita_full_run<N>.json`, N = 1-70 (70 files) | Ground-contact drop-off flights, in order (settings, every drop, drone and mocap logs). Runs 68-70 are the final configuration. |
| `path_tilt_full_run<N>.json`, N = 1-4 (4 files) | Delivery path with the original forward tilt at every target, box v2. |
| `release_test_full_run<N>.json`, N = 1-6 (6 files) | Release maneuver tests, box v1 (Nov 20). |
| `safe_test_run<N>.json`, N = 1-4 (4 files) | Safe-test hovers. |
| `task2_hover_empty_run<N>.json`, N = 1-8 (8 files) | Hover with box v2 empty. |
| `task2_hover_partial_run<N>.json`, N = 1-3 (3 files) | Hover with box v2, 1 cube. |
| `task3_path_empty_run<N>.json`, N = 1-5 (5 files) | Delivery path with box v2, no dispensing. |
| `task5_path_empty_run1.json` | Task 5 path flight with the empty box (box v1 in Milestone 2, box v2 in Milestone 3). |
| `tilt_test_nikita_run<N>.json`, N = 1-28 (28 files) | Airborne tilt tests with backward wind-up and thrust cut. |
| `tilt_test_run<N>.json`, N = 1-17 (17 files) | Airborne tilt tests (original maneuver). |
| `yaw_test_nikita_run<N>.json`, N = 1-5 (5 files) | Airborne yaw shake tests. |

### `7_results/`: Results and Discussion

| File | Contents |
|---|---|
| `figures/a2_topdown_mocap_representative.png` | Top-down path of the representative mocap path flight (lowest mean terminal error). |
| `figures/a_topdown_set1_optimal.png` | Top-down path, target set 1, optimal order (onboard estimate, no mocap logged). |
| `figures/b_topdown_set1_naive.png` | Top-down path, target set 1, naive order (onboard estimate). |
| `figures/c_3d_representative.png` | 3D path of the representative flight. |
| `figures/d_terminal_error_representative.png` | Terminal error at each target, representative flight. |
| `figures/e_optimized_vs_naive.png` | Optimal vs naive order: path length and flight time. |
| `figures/f_position_vs_time.png` | Position vs setpoint over time, representative flight. |
| `figures/g_rmse_histograms.png` | RMSE histograms over all mocap flights. |
| `figures/results.json` | Every number computed by `results_analysis.ipynb`. |
| `figures/tables.md` | The report tables, in markdown. |
| `results_analysis.ipynb` | **Every number and figure in the Results and Discussion section** (except payload dispensing): terminal error per target, RMSE, estimate vs mocap, hover error, release tests, optimal vs naive. Writes `figures/` and the report tables. |

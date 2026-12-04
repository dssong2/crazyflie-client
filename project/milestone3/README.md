# Milestone 3: payload box, release maneuver

Run everything from this folder (`cd project/milestone3`). Every flight script refuses to overwrite a log:
`run = None` picks one past the highest existing run, so failed flights are kept (the milestone asks for all of them).

## Files

| file | what it does |
|---|---|
| `flight_safe_test.py` | **Start here after any change.** A 15 cm hover for 5 s with automatic motor cutoffs (mocap lost or frozen, ceiling, position error, thrust, tilt). |
| `flight_task2_hover.py <empty\|partial\|full>` | Task 2: 30 cm hover, 20 s hold (the 10 s / 5 cm check). |
| `flight_task3_path.py` | Task 3: delivery path with the box. |
| `flight_tilt_test.py [config] [--tilts N]` | Forward tilt test: 15° pitch with no thrust cut, using the firmware release maneuver. Has the same checks as the safe test. |
| `flight_release_test.py` | Release maneuver test (thrust cut + roll tilt). Settings are in the `release` dict. |
| `flight_task5_*.py` | Milestone 2 scripts, kept for reference. |
| `preflight.py` | `check_start`: runs automatically before every takeoff, in every flight script. It refuses to fly if mocap is jumping or the drone's estimate isn't at the origin. No hand-lifting. |
| `find_my_deck.py` | **The mocap test.** Lists every QTM rigid body and reports which one moves when you lift the drone. Run it at the start of a lab session, or whenever `check_start` refuses to fly. |
| `check_flight.py <log.json ...>` | Quick report and plot (`checks/<name>.png`) right after landing. Covers hovers, paths, and tilt/release maneuvers. `--status` shows Task 2/3 progress. |
| `controller_design.ipynb` | LQR design. Writes `gains_box_<config>.json`. See "Controller tuning" below. |
| `milestone3_analysis.ipynb` | The tables the milestone asks for. Its numbers are the ones that count, not `check_flight.py`'s. |
| `controller_c_code/controller_ae483.c` | A copy of the firmware controller, including the release maneuver (`ae483rel` parameter group). `oldone/` holds the version from before the release maneuver was added. |

## Before every flight

1. **Battery:** `uv run ae483-battery` should read 4.0 V or more. Put the battery in the same place every time. Moving it
   on Dec 4 brought motor 3 from 1.12× its share of the load to 0.94× and stopped it maxing out.
2. **Box:** attach it firmly. It fell off in tilt run 1.
3. **Takeoff spot:** use an area the cameras cover well: x ≈ −1.4 to −1.6, y ≈ −1.1 to 0 (in QTM coordinates). At
   y = +1.1, mocap lost the drone 37% of the time (tilt run 2).
4. **Stray objects:** nothing else should register as `marker_deck_10`. On Dec 4 an object at x ≈ −3.7 did, and it caused
   two crashes. `check_start` catches this before takeoff. Run `find_my_deck.py` once per session, and again if it refuses to fly.
5. After a crash or any hardware change, fly `flight_safe_test.py` before the task scripts.

## Box and gains

| configuration | mass | eq_f_z | gains |
|---|---|---|---|
| empty | 33.0 g (drone + box v2, z-ranger removed) | 0.3545 N | `gains_box_empty.json` |
| partial (1 cube) | 33.1 g | 0.3557 N | `gains_box_partial.json` |
| full (3 cubes) | 33.3 g | 0.3581 N | `gains_box_full.json` |

J comes from `project-MOI/runs/box_v2`: J_x = 1.60e-5, J_y = 1.72e-5, J_z = 2.65e-5 kg m². A cube is about 0.1 g (9 of
them weigh under 1 g), so all three configurations share the empty-box feedback gains and only `eq_f_z` changes.

## Controller tuning (Dec 4)

These changes are from the box v1 design, and each is backed by flight data:

- **`m_bryson = m_empty` (33 g).** R sizes the motor headroom about hover, so the lighter box raised the attitude gains
  (k_phi went from 0.052 to 0.088). These are the gains that flew safe test 1 and task 2 hover runs 6–8.
- **`thrust_correction = 1.095`.** The drone needed 1.086–1.106 × m g to hover, and the z integrator was making up the gap
  during takeoff. Run 8 then hovered at 0.98 of the new feed-forward, and the takeoff height error dropped from 5.5 to 4.1 cm.
  Re-measure it (the mean `f_z / (m g)` over a steady hover) if the box, the battery placement or the motors change.
- **x/y integral weights `e_x`, `e_y`: 16 → 32.** The box's CG offset makes the drone drift steadily, and the integrators
  have to cancel it. In the linear model, this removes about 3× more of the leftover drift and settles 0.3 s faster, for
  0.3 cm more lag on path moves. One flight (run 8) can't separate its effect from run-to-run noise. If x/y hover gets
  worse, set them back to 16.
- In the model, raising the position, velocity or height weights by up to 4× barely changed path error (about 5 cm in
  every case), so the rest of the error is mostly hardware: balance, battery sag, the radio link.

Tilt maneuver gains (`k_ang`, `k_w` in the tilt and release scripts) are J × 15² and 2 × 15 × J, for ωn = 15 rad/s and
ζ = 1. They use J_y for pitch tilts and J_x for roll tilts.

## Firmware notes

- The gains need the reflashed firmware: corrected k_F, velocity feed-forward, and the release maneuver. The scripts
  check for it before flying.
- `J_x`, `J_y` in the firmware are still the box v1 values. They only feed the torque estimate (about a 15% mismatch).
  There's a TODO next to them to update at the next reflash.

## Flight log

Outcomes are from `check_flight.py`. Box v1 (39 g) until Dec 2, box v2 (33 g) from Dec 4.

| date | flights | outcome | lesson |
|---|---|---|---|
| Nov 20 | release_test_full runs 1–6 | Only run 3 recovered. Run 2 rolled to −130°, runs 4–6 hit the firmware kill. | Heavy box v1 left little motor headroom. Run 2 led to the thrust floor and the tilt-reached tolerance. |
| Dec 2 | task2 hover empty 1–3, partial 1–3; task3 path empty 1–5 | Hover empty run 1 and path run 3 pass the 10 s check. The rest saturated or dropped out. | Motor 3 was overloaded in every flight: the CG sat off-center. |
| Dec 4 | task2 hover empty run 4 | Climbed into the ceiling. | QTM's `marker_deck_10` was a stationary object at x = −3.65, so the drone thought it never left the ground. Led to `find_my_deck.py`. |
| Dec 4 | task2 hover empty run 5 | Flipped at takeoff. | Mocap jumped between that object and the drone, so the start frame was 2.3 m off. Led to `check_start`. |
| Dec 4 | safe_test run 1 | Clean, 15 cm hover. | Confirmed the tracking fix. |
| Dec 4 | task2 hover empty run 6 | Fail (14.3 cm). Motor 3 was pinned at full power for the first 10 s. | Battery off-center. Moving it fixed this. |
| Dec 4 | task2 hover empty run 7 | Pass on mocap (4.0 cm). | The drone log stalled 11 s in. Led to trimming the logged variables and the mocap-only fallback in the checker. |
| Dec 4 | task2 hover empty run 8 | **Pass (4.5 cm)** with the retuned gains, full log. | |
| Dec 4 | tilt_test run 1 | 15.9° peak, 18 cm drift, 3 cm dip, back within 5 cm in 2.7 s. | The box fell off during the climb, so the tilt was flown without it. |
| Dec 4 | tilt_test run 2 | Aborted at 50 cm. | Poor camera coverage at y = +1.1. The abort now allows dropouts shorter than 0.3 s. |

## Known issues

- `check_flight.py` syncs the laptop mocap to the drone by fitting z. On short or patchy flights the fit can lock onto
  the wrong stretch of data, so it cross-checks against the mocap the drone received and uses that copy when they
  disagree by more than 5 cm (it prints a warning when it does). `milestone3_analysis.ipynb` uses the laptop sync only.
- The task scripts have no in-flight cutoffs, only `check_start` before takeoff. The safe and tilt tests have both.
- When you run `controller_design.ipynb` with nbconvert from another folder, the gains files are written to that folder.

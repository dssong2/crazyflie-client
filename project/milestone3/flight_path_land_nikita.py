"""Nikita's touchdown drop: at every target, set the drone down on the floor,
cut the motors for a moment, then take off again to the next target. The BBs
fell out on a normal landing (Dec 5), the jolt the tilt and yaw maneuvers
could not give. Copied from flight_path_tilt_nikita.py (same targets).

    uv run python flight_path_land_nikita.py [empty|partial|full] [--drop-height 0.01] [--ground 1.0] [--bumps 1] [--lift-tilt 5] [--lift-hold 0.7] [--lift-lower 0.5] [--lift-hop 0.05] [--no-touchdown] [--lift-rest 0] [--spot] [--hold 3] [--seed N] [--min-vbat 3.8] [--force]

Sequence: take off to z_safe (0.5 m) -> hold t_hold above the start -> for
each target: fly over it, hover t_hover, descend to z_dropoff (0.2 m) and
settle (the Task 5 target error is measured here), descend slowly to
--drop-height, CUT THE MOTORS (the drone drops onto the floor, like the end
of a landing), wait --ground s, restart and climb -> return to the start ->
land.

Lift tilt (--lift-tilt DEG, default 5, 0 = off; needs the _nikita firmware's
ae483nik.gt_* params): when the motors restart after each touchdown, the
firmware runs ONLY the two rear motors (front pair off), ramping them up until
the rear lifts and the drone rests nose-down on the box's front edge at about
DEG, holds that for 0.7 s, lowers the rear back onto the floor (flat, so
the takeoff starts level), then the normal takeoff follows. Resting on the
floor, the BBs feel real gravity along the tilted box floor and can roll out
the front; a tilt in the air cannot do that, since the thrust tilts with the
box. The rear pair gives at most ~0.69 of the weight, so it cannot take off.
(Path_land run with the first version, all four motors at 0.9 hover plus pitch
torque: the drone flew off forward instead.) Simulated with the front edge
2-6 cm ahead of the center of mass: the rear lifts within 1.1 s, peaks at
<= 6.4 deg for 5. If it ever passes the cut-off angle (sent as ae483nik.gt_max:
20 deg, or --lift-tilt + 8 for tilts above 12, at most 35) the firmware stops the motors and
the flight ends there on the floor.

--bumps N repeats the drop N times at each target (up to --drop-height,
cut, restart). --spot does every touchdown at the start spot instead of
flying the path: a test of the drop on its own.

Restarting mid-flight (checked in the firmware):
  - While the motors are off, the script keeps sending stop commands 10x a
    second: with no commands at all for 2 s the firmware locks the drone.
  - --ground stays under 2 s, so the firmware never decides it has landed.
  - The controller refuses to start with the heading off by more than 5 deg
    on the first takeoff, and (with the _nikita firmware) 15 deg on a restart
    after a touchdown (run 1 settled at +6.2 deg and could not restart under
    the old 5 deg rule). This script sets that restart limit to 180 deg
    (ae483nik.restart_psi, no reflash), so a restart is never refused for
    heading; it only prints a note past 15 deg. The LQR then turns the drone
    back to heading 0 as it climbs (expect more drift on that leg if far off).
  - If the motors do not start within 1 s, it also ends the flight there.
The position integrators restart from zero after each touchdown, so expect a
few cm more drift on the next leg while they build up.

In flight it cuts the motors if mocap stops or freezes, the drone is more than
1 m above the start or 50 cm from the setpoint.
"""

import argparse
import json
import os
import re
import time

import numpy as np

from ae483.clients import QualisysClient
from ae483.myclients import MyCrazyflieClient
from ae483.mytools import optimal_path, sample_locations
from preflight import check_start

ap = argparse.ArgumentParser()
ap.add_argument('configuration', nargs='?', default='full', choices=['empty', 'partial', 'full'])
ap.add_argument('--drop-height', type=float, default=0.01,
                help='m above the floor where the motors are cut (0.01-0.10; a normal landing cuts at 0.03)')
ap.add_argument('--ground', type=float, default=1.0, help='s with the motors off on the floor (0.3-1.5)')
ap.add_argument('--bumps', type=int, default=1, help='drops at each target (1-3)')
ap.add_argument('--lift-tilt', type=float, default=5.0,
                help='deg nose-down on the floor before each takeoff from a touchdown (0 = off, up to 30)')
ap.add_argument('--lift-hold', type=float, default=0.7,
                help='s held at the lift tilt angle before lowering (0-1.5; shorter lets fewer BBs out)')
ap.add_argument('--lift-lower', type=float, default=0.5,
                help='s to lower the rear back to flat (0.1-1.0; shorter drops it back sooner)')
ap.add_argument('--lift-hop', type=float, default=0.05,
                help='m to rise before the lift tilt, so it falls nose-first onto the front edge (0 = tilt from the floor, up to 0.10)')
ap.add_argument('--no-touchdown', action='store_true',
                help='skip the motor cut and fall: descend to --lift-hop and tilt from that hover '
                     '(BBs came out on the touchdown instead of the tilt)')
ap.add_argument('--lift-rest', type=float, default=0.0,
                help='s resting flat on the floor, motors off, after the lift tilt and before the takeoff (0-1.5)')
ap.add_argument('--spot', action='store_true', help='do all the touchdowns at the start spot (no path)')
ap.add_argument('--hold', type=float, default=3.0,
                help='s to hold above the start after takeoff (3 to settle; 13 if the flight must '
                     'pass the 10 s / 5 cm hover check)')
ap.add_argument('--seed', type=int, default=None,
                help='target seed: repeat a flight\'s targets (printed before takeoff, saved in the log); default new targets')
ap.add_argument('--deck', type=int, default=50)
ap.add_argument('--min-vbat', type=float, default=3.8,
                help='least battery voltage at rest to take off (V, default 3.8; the original scripts use 4.0)')
ap.add_argument('--force', action='store_true', help='fly even with a low battery')
args = ap.parse_args()

uri = 'radio://0/59/2M/E7E7E7E7E7'
marker_deck_name = f'marker_deck_{args.deck}'
marker_deck_ids = [args.deck + k for k in range(1, 5)]
gains_filename = f'gains_box_{args.configuration}_gus.json'
MIN_VBAT = args.min_vbat   # 4.0 in the original scripts; a flight here drains ~0.12 V

# Path: same as flight_task5_path.py
# New random targets every flight unless --seed is given. The seed is printed before takeoff
# and saved in the log: --seed N flies that flight's targets again (11 is the course flown through Dec 4).
n_targets = 4         # the box holds 4 cubes
seed = args.seed if args.seed is not None else int(np.random.default_rng().integers(1_000_000))
x_range, y_range = (-0.8, 0.8), (-0.8, 0.8)   # m; keep it in camera coverage
min_distance = 0.2
start_location = [0., 0.]
z_safe = 0.5
z_dropoff = 0.25
t_hold = args.hold    # s above the start after takeoff. The 10 s / 5 cm check needs 10 s plus settling:
                      # the first passing window started 0.0 and 2.2 s in (task5 path run 1, path_tilt run 1)
t_hover = 0.8         # s above each target before descending
v_lateral = 0.35      # m/s between targets (0.4 in path_tilt run 1: 15 deg tilts, a motor maxed 16% of
                      # the legs, and the battery was at 3.44 V by the last tilt)
v_vertical = 0.2      # m/s takeoff, descents, climbs
A_MAX = 1.0           # m/s^2, how fast every move speeds up and slows down (about a 6 deg lean). The
                      # instant 0 -> 0.35 m/s jump tilted the drone 15 deg and overshot each stop: legs and
                      # the 1.5 s after them were 34% of path_tilt run 2's squared error. None = old jumps.
# At each target (replaces flight_task5_path.py's 2 s t_dropoff)
t_pre_drop = 1.5      # s at z_dropoff before going down to touch: settle (the Task 5 target error is
                      # measured at the end of this hold)
z_land_slow, z_land_end, v_land = 0.10, 0.03, 0.05

if not 0.01 <= args.drop_height <= 0.10:
    raise SystemExit('--drop-height must be between 0.01 and 0.10 m')
if not 0.3 <= args.ground <= 1.5:
    raise SystemExit('--ground must be between 0.3 and 1.5 s (2 s without thrust and the firmware calls it landed)')
if not 1 <= args.bumps <= 3:
    raise SystemExit('--bumps must be between 1 and 3')
if not 0.0 <= args.lift_tilt <= 30.0:
    raise SystemExit('--lift-tilt must be between 0 and 30 deg')
if not 0.0 <= args.lift_hold <= 1.5:
    raise SystemExit('--lift-hold must be between 0 and 1.5 s')
if not 0.1 <= args.lift_lower <= 1.0:
    raise SystemExit('--lift-lower must be between 0.1 and 1.0 s')
if not 0.0 <= args.lift_hop <= 0.10:
    raise SystemExit('--lift-hop must be between 0 and 0.10 m')
if args.no_touchdown and (args.lift_tilt <= 0 or args.lift_hop <= 0):
    raise SystemExit('--no-touchdown needs --lift-tilt > 0 and --lift-hop > 0 (it tilts from the hop hover)')
Z_LOW = args.lift_hop if args.no_touchdown else args.drop_height   # m, lowest hover at each target
if not 0.0 <= args.lift_rest <= 1.5:
    raise SystemExit('--lift-rest must be between 0 and 1.5 s (2 s without thrust and the firmware calls it landed)')
GT_MAX = min(35.0, max(20.0, args.lift_tilt + 8.0))   # deg, firmware motor cut during the lift tilt
v_touch = 0.1         # m/s from z_dropoff down to --drop-height
t_touch_settle = 0.5  # s at --drop-height before the cut
PSI_RESTART = 180.0   # deg; sent to the firmware as ae483nik.restart_psi: no heading limit on restarts
gt_trigger = 0        # ae483nik.gt_trigger, read after connecting
HOP_TMAX = 0.8        # s, longest wait to reach --lift-hop before tilting anyway
TILT_RECOVER_OFF = 0.8  # s motors off after a tilt passes the limit, before restarting
Z_PRESS = -0.10       # m, height target right after the lift tilt (keeps it on the floor)
GT_TMAX = 2.0         # s, ae483nik.gt_tmax, read after connecting
touch = {'drop_height': args.drop_height, 'ground': args.ground, 'bumps': args.bumps, 'spot': args.spot,
         'v_touch': v_touch, 't_touch_settle': t_touch_settle,
         'lift_tilt': args.lift_tilt, 'lift_rest': args.lift_rest, 'no_touchdown': args.no_touchdown, 'lift_hop': args.lift_hop, 'lift_mode': 'rear motors only'}

# Abort limits (checked by this script), as in flight_tilt_test.py (except while on the floor)
Z_CEILING = 1.0       # m above start
MAX_POS_ERR = 0.5     # m from the setpoint
DRONE_STALE = 0.5     # s with no new log data from the drone (radio link lost)
MOCAP_STALE = 0.3     # s with no tracked (non-NaN) frame

existing = [int(m.group(1)) for f in os.listdir('.')
            if (m := re.fullmatch(rf'path_land_nikita_{args.configuration}_run(\d+)\.json', f))]
run = max(existing, default=0) + 1
data_filename = f'path_land_nikita_{args.configuration}_run{run}.json'

locations = sample_locations(n_targets, x_range, y_range, min_distance, start_location, seed)
path, _ = optimal_path(start_location, locations)
if args.spot:
    path = np.array([start_location] * (n_targets + 2), float)
print(f'Path with touchdowns: {args.configuration} box, run {run}, motors cut at {100 * args.drop_height:.0f} cm '
      f'for {args.ground:.1f} s, {args.bumps} drop(s) at each of {n_targets} '
      + ('touchdowns at the start spot' if args.spot else 'targets'))
print(f'Seed {seed}, path: {path.round(3).tolist()}')

variables = [
    'ae483log.p_x', 'ae483log.p_y', 'ae483log.p_z',
    'ae483log.psi', 'ae483log.theta', 'ae483log.phi',
    'ae483log.p_x_des', 'ae483log.p_y_des', 'ae483log.p_z_des',
    'ae483log.f_z', 'ae483log.e_z', 'pm.vbat',
    'ae483log.m_1', 'ae483log.m_2', 'ae483log.m_3', 'ae483log.m_4',
    'ae483log.mocap_age', 'ae483log.p_x_mocap', 'ae483log.p_y_mocap', 'ae483log.p_z_mocap',
    'ae483log.v_x', 'ae483log.v_y',
    'ae483log.gt_phase', 'ae483log.gt_killed',
]


def last(key):
    v = drone_client.data.get(key, {}).get('data', [])
    return v[-1] if v else np.nan


_log_n, _log_t = 0, time.time()


def link_lost():
    """True if the radio link is gone: the client says so, or no new drone log
    data for DRONE_STALE s (run 49: the link died 39 s in and the script kept
    going on frozen values for 40 s)."""
    global _log_n, _log_t
    n = len(drone_client.data.get('ae483log.p_z', {}).get('data', []))
    if n != _log_n:
        _log_n, _log_t = n, time.time()
    return (not drone_client.is_fully_connected) or time.time() - _log_t > DRONE_STALE


def check(z_des):
    global n_prev, t_frame
    now = time.time()
    if link_lost():
        return f'radio link lost (no data from the drone for over {DRONE_STALE} s)'
    if len(md['z']) != n_prev and np.isfinite(md['z'][-1]):
        n_prev, t_frame = len(md['z']), now
    zs = np.array(md['z'][-50:], float)
    zs = zs[np.isfinite(zs)]
    z_m = (zs[-1] if len(zs) else np.nan) - z_start
    recent = np.array(md['z'][-100:], float)
    recent = recent[np.isfinite(recent)]
    p_err = max(abs(last(f'ae483log.p_{c}') - last(f'ae483log.p_{c}_des')) for c in 'xyz')
    if now - t_frame > MOCAP_STALE:
        return f'mocap lost the drone for over {MOCAP_STALE} s'
    if z_m > Z_CEILING:
        return f'{z_m:.2f} m above start (ceiling {Z_CEILING} m)'
    if z_des > 0.1 and len(recent) > 50 and np.ptp(recent) < 3e-4:
        return 'mocap frozen while flying'
    if np.isfinite(p_err) and p_err > MAX_POS_ERR:
        return f'{100 * p_err:.0f} cm from the setpoint'
    return None


def ramp(d, v, a):
    """Trapezoidal speed profile over distance d: speed up at a to v, cruise,
    slow down at a (a triangle if d is too short to reach v). Returns the
    duration and a function t -> (distance covered, speed)."""
    if a is None or a <= 0:                  # constant speed, as move_smooth does
        T = d / v
        return T, lambda t: (min(v * t, d), v if t < T else 0.)
    if d < v * v / a:                        # never reaches v
        v = np.sqrt(a * d)
    t_a = v / a
    T = d / v + t_a

    def at(t):
        if t <= 0:
            return 0., 0.
        if t < t_a:
            return 0.5 * a * t * t, a * t
        if t < T - t_a:
            return 0.5 * a * t_a ** 2 + v * (t - t_a), v
        if t < T:
            r = T - t
            return d - 0.5 * a * r * r, a * r
        return d, 0.
    return T, at


def fly_to(p_from, p_to, v, hold=0.0):
    """Move at up to speed v (0 = jump), speeding up and slowing down at A_MAX,
    then hold. Sends setpoints at 10 Hz with velocity feed-forward and checks
    the abort limits. Returns an abort reason or None."""
    p_from, p_to = np.array(p_from, float), np.array(p_to, float)
    d = np.linalg.norm(p_to - p_from)
    u = (p_to - p_from) / d if d > 0 else np.zeros(3)
    T, at = ramp(d, v, A_MAX) if v > 0 and d > 0 else (0.0, lambda t: (d, 0.))
    t0 = time.time()
    while True:
        t = time.time() - t0
        if t > T + hold:
            return None
        dist, speed = at(t)
        p = p_from + dist * u
        drone_client._send_setpoint(p, speed * u, 0.)
        reason = check(z_des=p[2])
        if reason:
            return reason
        time.sleep(0.1)


def motors_off(duration):
    """Motors off on the floor for duration s. Sends stop commands, not
    silence: no commands for 2 s and the firmware locks."""
    global n_prev, t_frame
    t0 = time.time()
    while time.time() - t0 < duration:
        drone_client.cf.commander.send_stop_setpoint()
        if len(md['z']) != n_prev and np.isfinite(md['z'][-1]):
            n_prev, t_frame = len(md['z']), time.time()
        time.sleep(0.1)


def restart(x, y):
    """Restart the motors from the floor, as at takeoff. True if they started within 1 s."""
    t0 = time.time()
    while time.time() - t0 < 1.0:
        drone_client._send_setpoint([x, y, 0.], np.zeros(3), 0.)
        if link_lost():
            return False
        if last('ae483log.m_1') > 0 and last('ae483log.m_3') > 0:
            return True
        time.sleep(0.1)
    return False


def touchdown(k, x, y):
    """Drop onto the floor at (x, y) --bumps times, starting from --drop-height.
    Returns an abort reason or None; on return the drone is flying at
    --drop-height again."""
    global n_prev, t_frame
    low = [x, y, Z_LOW]
    for b in range(args.bumps):
        reason = fly_to(low, low, 0., hold=t_touch_settle)
        if reason:
            return reason
        if args.no_touchdown:
            # Straight from the hover at --lift-hop into the tilt: no motor cut, no fall
            touches.append({'time': time.time(), 'target': k + 1, 'bump': b + 1, 'no_touchdown': True,
                            'hop_z': float(last('ae483log.p_z'))})
            print(f'Target {k + 1}: tilt from a hover at {100 * args.lift_hop:.0f} cm (no touchdown)')
            reason = lift_tilt(k, b, x, y)
            if reason:
                return reason
            if args.lift_rest > 0:
                print(f'Target {k + 1}: resting {args.lift_rest:.1f} s after the tilt')
                motors_off(args.lift_rest)
            if not restart(x, y):
                return f'motors did not restart after the lift tilt at target {k + 1}'
            reason = fly_to([x, y, 0.], low, v_vertical)
            if reason:
                return reason
            continue
        print(f'Target {k + 1}: touchdown {b + 1} - motors off for {args.ground:.1f} s')
        t_cut = time.time()
        motors_off(args.ground)
        if link_lost():
            return f'radio link lost during touchdown {b + 1} at target {k + 1}'
        psi = np.degrees(last('ae483log.psi'))
        touches.append({'time': t_cut, 'target': k + 1, 'bump': b + 1, 'psi_before_restart': psi})
        if np.isfinite(psi) and abs(psi) > 15:
            print(f'Target {k + 1}: heading {psi:+.1f} deg on the floor - restarting anyway (no heading limit)')
        if not restart(x, y):
            return f'motors did not restart after touchdown {b + 1} at target {k + 1}'
        if args.lift_tilt > 0:
            if args.lift_hop > 0:
                reason = hop(k, x, y)
                if reason:
                    return reason
            reason = lift_tilt(k, b, x, y)
            if reason:
                return reason
            if args.lift_rest > 0:
                # Settle flat on the floor with the motors off, then restart for the takeoff
                print(f'Target {k + 1}: resting {args.lift_rest:.1f} s after the tilt')
                motors_off(args.lift_rest)
                if not restart(x, y):
                    return f'motors did not restart after the lift tilt at target {k + 1}'
        reason = fly_to([x, y, 0.], low, v_vertical)
        if reason:
            return reason
    return None


def hop(k, x, y):
    """Rise to --lift-hop above the floor (normal control) right before the tilt.
    The tilt then starts in the air: the front motors stop, so the drone falls
    nose-first onto the box's front edge. Run 47 did this by accident (the tilt
    started ~5 cm up) and peaked at 24-26 deg vs 11 deg from the floor (run 61).
    Returns an abort reason or None."""
    global n_prev, t_frame
    t0 = time.time()
    while time.time() - t0 < HOP_TMAX:
        drone_client._send_setpoint([x, y, args.lift_hop], np.zeros(3), 0.)
        if len(md['z']) != n_prev and np.isfinite(md['z'][-1]):
            n_prev, t_frame = len(md['z']), time.time()
        if link_lost():
            return f'radio link lost during the hop at target {k + 1}'
        if last('ae483log.p_z') >= 0.8 * args.lift_hop:
            break
        time.sleep(0.02)
    touches[-1]['hop_z'] = float(last('ae483log.p_z'))
    return None


def lift_tilt(k, b, x, y):
    """Tip nose-down on the floor before taking off (firmware ae483nik.gt_*).
    Returns an abort reason or None."""
    global n_prev, t_frame, gt_trigger
    gt_trigger = (gt_trigger + 1) % 65536
    drone_client.cf.param.set_value('ae483nik.gt_trigger', gt_trigger)
    t0 = time.time()
    seen = False
    theta_max = -np.inf
    while time.time() - t0 < GT_TMAX + 1.0:
        # Height target below the floor: during the tilt the firmware ignores it, and once
        # the tilt ends it keeps the drone pressed down instead of hopping ~5 cm (run 47)
        # while this script is still waiting to see gt_phase return to 0
        drone_client._send_setpoint([x, y, Z_PRESS], np.zeros(3), 0.)
        if len(md['z']) != n_prev and np.isfinite(md['z'][-1]):
            n_prev, t_frame = len(md['z']), time.time()
        if link_lost():
            return f'radio link lost during the lift tilt at target {k + 1}'
        if last('ae483log.gt_killed') > 0:
            touches[-1]['lift_tilt_max'] = float(np.degrees(theta_max))
            return recover_tilt(k, x, y, theta_max)
        phase = last('ae483log.gt_phase')
        if phase > 0:
            seen = True
            theta_max = max(theta_max, last('ae483log.theta'))
        elif seen or time.time() - t0 > 0.5:
            break
        time.sleep(0.02)
    tmax = float(np.degrees(theta_max)) if seen else None
    touches[-1]['lift_tilt_max'] = tmax
    print(f'Target {k + 1}: lift tilt ' + (f'peaked at {tmax:.1f} deg' if seen else 'did not start (no gt_phase seen)'))
    return None


def recover_tilt(k, x, y, theta_max):
    """The tilt passed ae483nik.gt_max and the firmware stopped the motors (the
    drone falls back flat). Instead of ending the flight: stop commands for
    TILT_RECOVER_OFF s (that clears the firmware's kill), check the drone is
    lying flat, restart the motors, and carry on with the takeoff and the rest
    of the targets. Returns an abort reason or None."""
    print(f'Target {k + 1}: lift tilt passed the limit ({np.degrees(theta_max):.0f} deg logged) - '
          f'motors stopped; resetting and carrying on')
    touches[-1]['tilt_recovered'] = True
    motors_off(TILT_RECOVER_OFF)
    th, ph = np.degrees(last('ae483log.theta')), np.degrees(last('ae483log.phi'))
    if not (np.isfinite(th) and np.isfinite(ph)) or abs(th) > 15 or abs(ph) > 15:
        return (f'lift tilt at target {k + 1} passed the firmware limit and the drone is not lying flat '
                f'(pitch {th:+.0f}, roll {ph:+.0f} deg): not restarting')
    if not restart(x, y):
        return f'motors did not restart after the lift tilt reset at target {k + 1}'
    if last('ae483log.gt_killed') > 0:
        # the kill flag may still read 1 from before the reset (log delay): give it a moment
        time.sleep(0.2)
        if last('ae483log.gt_killed') > 0:
            return f'the firmware kept the motors stopped after the lift tilt reset at target {k + 1}'
    return None


def fly_path():
    """The whole flight after takeoff checks. Returns an abort reason or None."""
    x0, y0 = start_location
    p = [x0, y0, z_safe]
    reason = fly_to([x0, y0, 0.], p, v_vertical, hold=t_hold)
    for k, (x, y) in enumerate(path[1:-1]):
        above, mid, low = [x, y, z_safe], [x, y, z_dropoff], [x, y, Z_LOW]
        reason = (reason or fly_to(p, above, v_lateral, hold=t_hover)
                  or fly_to(above, mid, v_vertical, hold=t_pre_drop)     # Task 5 target error measured here
                  or fly_to(mid, low, v_touch)
                  or touchdown(k, x, y)
                  or fly_to(low, above, v_vertical, hold=0.5))
        if reason:
            return reason
        p = above
    return (fly_to(p, [x0, y0, z_safe], v_lateral)
            or fly_to([x0, y0, z_safe], [x0, y0, z_land_slow], v_vertical)
            or fly_to([x0, y0, z_land_slow], [x0, y0, z_land_end], v_land))


with open(gains_filename) as f:
    gains_file = json.load(f)
print(f"Gains {gains_filename}, written {gains_file['created']}, eq_f_z = {gains_file['gains']['eq_f_z']:.4f} N")

drone_client = MyCrazyflieClient(uri, use_controller=True, use_observer=True,
                                 marker_deck_ids=marker_deck_ids, variables=variables)
mocap_client = None
took_off = False
abort_reason = None
touches = []
vbat = None

try:
    drone_client.wait_until_ready()
    vbat = drone_client.battery_voltage()
    print(f'Battery {vbat:.2f} V')
    if vbat is not None and vbat < MIN_VBAT and not args.force:
        raise SystemExit(f'Battery below {MIN_VBAT} V - charge it (or --force)')
    drone_client.velocity_feedforward = True
    drone_client.set_gains(gains_file['gains'])
    if 'ae483nik' in drone_client.cf.param.toc.toc:
        drone_client.cf.param.set_value('ae483nik.restart_psi', PSI_RESTART)
        t_end = time.time() + 5.0
        while float(drone_client.cf.param.get_value('ae483nik.restart_psi')) < PSI_RESTART - 1e-3:
            if time.time() > t_end:
                raise SystemExit('ae483nik.restart_psi did not take the value 180')
            time.sleep(0.05)
        print('Heading limit for restarts after a touchdown: off')
    else:
        print('Old firmware: a restart needs the heading within 5 deg (flash the _nikita firmware to allow 15)')
    touch['psi_restart'] = PSI_RESTART
    if args.lift_tilt > 0:
        if 'gt_r0' not in drone_client.cf.param.toc.toc.get('ae483nik', {}):
            raise SystemExit('The drone does not have the rear-motor lift tilt firmware (no ae483nik.gt_r0). '
                             'Flash controller_c_code/controller_ae483_nikita.c, or use --lift-tilt 0.')
        for name, value in (('gt_angle', args.lift_tilt), ('gt_max', GT_MAX),
                            ('gt_hold', args.lift_hold), ('gt_lower', args.lift_lower)):
            drone_client.cf.param.set_value(f'ae483nik.{name}', value)
            t_end = time.time() + 5.0
            while abs(float(drone_client.cf.param.get_value(f'ae483nik.{name}')) - value) > 1e-4:
                if time.time() > t_end:
                    raise SystemExit(f'ae483nik.{name} did not take the value {value}')
                time.sleep(0.05)
        gt_trigger = int(drone_client.cf.param.get_value('ae483nik.gt_trigger'))
        GT_TMAX = float(drone_client.cf.param.get_value('ae483nik.gt_tmax'))
        for name in ('gt_r0', 'gt_ramp', 'gt_lift', 'gt_kp', 'gt_kd', 'gt_hold', 'gt_lower', 'gt_flat', 'gt_tmax', 'gt_max'):
            touch[name] = float(drone_client.cf.param.get_value(f'ae483nik.{name}'))
        print(f'Lift tilt confirmed: {args.lift_tilt:.0f} deg nose-down on the floor, rear motors only, '
              f'before each takeoff from a touchdown')

    mocap_client = QualisysClient([{'name': marker_deck_name, 'callback': drone_client.send_pose}])
    md = mocap_client.data[marker_deck_name]
    took_off = True
    drone_client.stop(2.0)

    check_start(drone_client, md)
    z_start = np.nanmedian(md['z'][-50:])
    n_prev, t_frame = len(md['z']), time.time()
    _log_t = time.time()

    abort_reason = fly_path()
    if abort_reason:
        print(f'\n*** ABORT: {abort_reason} - cutting motors ***')
        drone_client.emergency_stop()
    else:
        drone_client.stop(2.0)
        print('Path with touchdowns completed.')

except KeyboardInterrupt:
    abort_reason = 'Ctrl-C'
    print('\nCtrl-C - cutting motors.')
    try:
        drone_client.emergency_stop()
    except Exception:
        pass

finally:
    vbat_end = drone_client.battery_voltage()
    try:
        drone_client.close()
    except Exception as e:
        print(f'Error closing drone: {e}')
    if mocap_client is not None:
        mocap_client.close()
    if took_off:
        data = {
            'gains': drone_client.gains, 'gains_created': gains_file['created'],
            'gains_filename': gains_filename, 'use_controller': True, 'use_observer': True,
            'task': {'configuration': args.configuration, 'run': run, 'flight': 'path_land_nikita',
                     'z_hover': z_safe, 't_hold': t_hold, 'hold_point': [*start_location, z_safe],
                     'n_touchdowns': n_targets * args.bumps, 'abort_reason': abort_reason},
            'path': {'order': 'optimal', 'n': n_targets, 'seed': seed, 'start_location': list(start_location),
                     'locations': locations.tolist(), 'path': path.tolist(), 't_hover': t_hover,
                     't_dropoff': t_pre_drop, 't_pre_drop': t_pre_drop,
                     'v_lateral': v_lateral, 'v_vertical': v_vertical},
            'touchdown': touch, 'touchdowns': touches,
            'battery': {'vbat_before_takeoff': vbat, 'vbat_end': vbat_end},
            'drone': drone_client.data,
            'mocap': mocap_client.data.get(marker_deck_name, {}) if mocap_client else {},
            'bodies': mocap_client.data if mocap_client else {},
        }
        with open(data_filename + '.partial', 'w') as f:
            json.dump(data, f)
        os.replace(data_filename + '.partial', data_filename)
        print(f'Wrote {data_filename}')

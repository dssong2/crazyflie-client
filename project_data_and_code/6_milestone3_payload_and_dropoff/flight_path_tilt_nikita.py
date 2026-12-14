"""Nikita's version: each tilt leans back --windup deg (default 10) first. See
tilt_settings_nikita.py. Copied from flight_path_tilt.py:

Milestone 3: the Task 5 delivery path with a forward tilt at every target, to
tip a cube out of the box's front chute.

    uv run python flight_path_tilt_nikita.py [empty|partial|full] [--angle 20] [--windup 10] [--cut 1.0] [--no-tilt] [--hold 3] [--seed N] [--min-vbat 3.8] [--force]

Same targets and order as flight_task5_path.py (sideways a bit slower, 0.35 m/s). Sequence:
  take off to z_safe (0.5 m) -> hold t_hold above the start (the 10 s / 5 cm
  check) -> for each target: fly over it, hover t_hover, descend to z_dropoff,
  settle t_pre_tilt, TILT, hold t_post_tilt while the drone recovers, climb ->
  return to the start -> land.

The tilt is the firmware release maneuver (thrust cut only with --cut), with the settings
in tilt_settings.py (the same ones flight_tilt_test.py flies). It pitches the
nose toward +x, so with yaw 0 the drone always drifts about 10 cm toward +x
and comes back within 5 cm in about 1.3 s (tilt runs 13-14). The cubes leave
at the start of the tilt, so they land below the target.

Before each tilt the script checks motor headroom and battery sag, like the
tilt test. If either is short it keeps hovering up to 1.5 s for it to recover,
then skips that tilt and keeps flying the path.
In flight it cuts the motors if mocap stops or freezes, the drone is more than
1 m above the start or 50 cm from the setpoint, or the firmware kill fires.
--no-tilt flies the same sequence without tilting (a dry run of the timing).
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
from tilt_settings_nikita import fire, reset, tilt_settings, upload

ap = argparse.ArgumentParser()
ap.add_argument('configuration', nargs='?', default='full', choices=['empty', 'partial', 'full'])
ap.add_argument('--angle', type=float, default=20.0, help='tilt target in deg (5-30)')
ap.add_argument('--windup', type=float, default=10.0, help='lean back this many deg before each tilt (0-20, 0 = off)')
ap.add_argument('--cut', type=float, default=1.0,
                help='thrust for the first 0.075 s of the forward tilt, fraction of hover (0.3-1.0, 1.0 = no cut)')
ap.add_argument('--no-tilt', action='store_true', help='fly the sequence without tilting')
ap.add_argument('--hold', type=float, default=3.0,
                help='s to hold above the start after takeoff (3 to settle; 13 if the flight must '
                     'pass the 10 s / 5 cm hover check)')
ap.add_argument('--seed', type=int, default=None,
                help='target seed: repeat a flight\'s targets (printed before takeoff, saved in the log); default new targets')
ap.add_argument('--deck', type=int, default=10)
ap.add_argument('--min-vbat', type=float, default=3.8,
                help='least battery voltage at rest to take off (V, default 3.8; the original scripts use 4.0)')
ap.add_argument('--force', action='store_true', help='fly even with a low battery')
args = ap.parse_args()

uri = 'radio://0/15/2M/E7E7E7E7E7'
marker_deck_name = f'marker_deck_{args.deck}'
marker_deck_ids = [args.deck + k for k in range(1, 5)]
gains_filename = f'gains_box_{args.configuration}_gus.json'
MIN_VBAT = args.min_vbat   # 4.0 in the original scripts; a flight here drains ~0.12 V

# Path: same as flight_task5_path.py
# New random targets every flight unless --seed is given. The seed is printed before takeoff
# and saved in the log: --seed N flies that flight's targets again (11 is the course flown through Dec 4).
n_targets = 4         # the box holds 4 cubes
seed = args.seed if args.seed is not None else int(np.random.default_rng().integers(1_000_000))
x_range, y_range = (-0.8, 0.8), (-0.8, 0.8)   # m; a tilt drifts ~15 cm toward +x, keep it in camera coverage
min_distance = 0.2
start_location = [0., 0.]
z_safe = 0.5
z_dropoff = 0.2
t_hold = args.hold    # s above the start after takeoff. The 10 s / 5 cm check needs 10 s plus settling:
                      # the first passing window started 0.0 and 2.2 s in (task5 path run 1, path_tilt run 1)
t_hover = 1.0         # s above each target before descending
v_lateral = 0.35      # m/s between targets (0.4 in path_tilt run 1: 15 deg tilts, a motor maxed 16% of
                      # the legs, and the battery was at 3.44 V by the last tilt)
v_vertical = 0.2      # m/s takeoff, descents, climbs
A_MAX = 1.0           # m/s^2, how fast every move speeds up and slows down (about a 6 deg lean). The
                      # instant 0 -> 0.35 m/s jump tilted the drone 15 deg and overshot each stop: legs and
                      # the 1.5 s after them were 34% of path_tilt run 2's squared error. None = old jumps.
# At each target (replaces flight_task5_path.py's 2 s t_dropoff)
t_pre_tilt = 1.5      # s at delivery height before the tilt: settle, and the firmware's torque
                      # trim and the headroom check both average the last 0.5 s
t_post_tilt = 3.5     # s after the tilt before climbing. At 2.5 s (path_tilt runs 1-2) the error was still
                      # shrinking on 3 of 5 tilts when the target error is measured (5.1 cm on run 2 target 3)
z_land_slow, z_land_end, v_land = 0.10, 0.03, 0.05

tilt = tilt_settings(args.angle, args.windup, args.cut)

# Abort limits (checked by this script), as in flight_tilt_test.py
Z_CEILING = 1.0       # m above start
MAX_POS_ERR = 0.5     # m from the setpoint
MOCAP_STALE = 0.3     # s with no tracked (non-NaN) frame
MOTOR_MEAN_MAX = 60000    # most loaded motor's mean over the last 0.5 s, before a tilt
HEADROOM_WAIT = 1.5       # s to keep hovering for headroom before skipping a tilt. path_tilt run 1
                          # skipped target 2 at 60166 during a short yaw wobble, not a payload shift
MIN_VBAT_HOVER = 3.35     # V under load, before a tilt. This battery reads ~3.5 V in hover from a 4.1 V
                          # start; path_tilt run 2 tilted fine at 3.41-3.43 V (tilt 5 recovered in 1.0 s).
                          # Motor headroom (MOTOR_MEAN_MAX) is the direct check.

existing = [int(m.group(1)) for f in os.listdir('.')
            if (m := re.fullmatch(rf'path_tilt_nikita_{args.configuration}_run(\d+)\.json', f))]
run = max(existing, default=0) + 1
data_filename = f'path_tilt_nikita_{args.configuration}_run{run}.json'

locations = sample_locations(n_targets, x_range, y_range, min_distance, start_location, seed)
path, _ = optimal_path(start_location, locations)
print(f'Path with tilts: {args.configuration} box, run {run}, '
      f'{"NO TILTS" if args.no_tilt else f"{args.angle:.0f} deg tilt after a {args.windup:.0f} deg wind-up" + (f", thrust cut to {args.cut:.0%}" if args.cut < 1 else "")} at each of {n_targets} targets')
print(f'Seed {seed}, path: {path.round(3).tolist()}')

variables = [
    'ae483log.p_x', 'ae483log.p_y', 'ae483log.p_z',
    'ae483log.psi', 'ae483log.theta', 'ae483log.phi',
    'ae483log.p_x_des', 'ae483log.p_y_des', 'ae483log.p_z_des',
    'ae483log.f_z', 'ae483log.e_z', 'pm.vbat',
    'ae483log.m_1', 'ae483log.m_2', 'ae483log.m_3', 'ae483log.m_4',
    'ae483log.mocap_age', 'ae483log.p_x_mocap', 'ae483log.p_y_mocap', 'ae483log.p_z_mocap',
    'ae483log.rel_phase', 'ae483log.rel_count', 'ae483log.rel_target', 'ae483log.rel_killed',
    'ae483log.rel_trim_x', 'ae483log.rel_trim_y', 'ae483log.v_x', 'ae483log.v_y',
]


def last(key):
    v = drone_client.data.get(key, {}).get('data', [])
    return v[-1] if v else np.nan


def check(z_des):
    global n_prev, t_frame
    now = time.time()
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
    if last('ae483log.rel_killed') == 1:
        return 'firmware kill (tilt past kill_angle)'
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


def headroom_problem():
    M = np.array([drone_client.data[f'ae483log.m_{i}']['data'][-50:] for i in range(1, 5)], float)
    means = M.mean(axis=1)
    if means.max() > MOTOR_MEAN_MAX:
        return f'motor {int(np.argmax(means)) + 1} averaging {means.max():.0f} of 65535 over the last 0.5 s'
    vb = drone_client.battery_voltage()
    if vb is not None and vb < MIN_VBAT_HOVER:
        return f'battery {vb:.2f} V under load (< {MIN_VBAT_HOVER} V)'
    return None


def fly_path():
    """The whole flight after takeoff checks. Returns an abort reason or None."""
    global trigger
    x0, y0 = start_location
    p = [x0, y0, z_safe]
    reason = fly_to([x0, y0, 0.], p, v_vertical, hold=t_hold)
    for k, (x, y) in enumerate(path[1:-1]):
        above, low = [x, y, z_safe], [x, y, z_dropoff]
        reason = (reason or fly_to(p, above, v_lateral, hold=t_hover)
                  or fly_to(above, low, v_vertical, hold=t_pre_tilt))
        if reason:
            return reason
        if not args.no_tilt:
            skip = headroom_problem()
            t_wait = time.time() + HEADROOM_WAIT
            while skip and time.time() < t_wait:      # a transient (yaw wobble) passes in about a second
                reason = fly_to(low, low, 0., hold=0.2)
                if reason:
                    return reason
                skip = headroom_problem()
            if skip:
                print(f'Target {k + 1}: skipping the tilt ({skip})')
                tilts.append({'time': time.time(), 'target': k + 1, 'skipped': skip})
            else:
                trigger = fire(drone_client, trigger)
                tilts.append({'time': time.time(), 'target': k + 1, 'trigger': trigger})
                print(f'Target {k + 1}: tilt triggered')
        reason = fly_to(low, low, 0., hold=t_post_tilt) or fly_to(low, above, v_vertical)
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
tilts = []
vbat = None

try:
    drone_client.wait_until_ready()
    vbat = drone_client.battery_voltage()
    print(f'Battery {vbat:.2f} V')
    if vbat is not None and vbat < MIN_VBAT and not args.force:
        raise SystemExit(f'Battery below {MIN_VBAT} V - charge it (or --force)')
    drone_client.velocity_feedforward = True
    drone_client.set_gains(gains_file['gains'])
    trigger = upload(drone_client, tilt)

    mocap_client = QualisysClient([{'name': marker_deck_name, 'callback': drone_client.send_pose}])
    md = mocap_client.data[marker_deck_name]
    took_off = True
    drone_client.stop(2.0)

    check_start(drone_client, md)
    z_start = np.nanmedian(md['z'][-50:])
    n_prev, t_frame = len(md['z']), time.time()

    abort_reason = fly_path()
    if abort_reason:
        print(f'\n*** ABORT: {abort_reason} - cutting motors ***')
        drone_client.emergency_stop()
    else:
        drone_client.stop(2.0)
        print('Path with tilts completed.')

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
        reset(drone_client)   # windup back to 0 for the original scripts
    except Exception as e:
        print(f'Could not reset the wind-up: {e}')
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
            'task': {'configuration': args.configuration, 'run': run, 'flight': 'path_tilt_nikita',
                     'z_hover': z_safe, 't_hold': t_hold, 'hold_point': [*start_location, z_safe],
                     'n_releases': 0 if args.no_tilt else n_targets, 'abort_reason': abort_reason},
            'path': {'order': 'optimal', 'n': n_targets, 'seed': seed, 'start_location': list(start_location),
                     'locations': locations.tolist(), 'path': path.tolist(), 't_hover': t_hover,
                     't_dropoff': t_pre_tilt + t_post_tilt, 't_pre_tilt': t_pre_tilt,
                     't_post_tilt': t_post_tilt, 'v_lateral': v_lateral, 'v_vertical': v_vertical},
            'release': tilt, 'releases': tilts,
            'battery': {'vbat_before_takeoff': vbat, 'vbat_end': vbat_end},
            'drone': drone_client.data,
            'mocap': mocap_client.data.get(marker_deck_name, {}) if mocap_client else {},
            'bodies': mocap_client.data if mocap_client else {},
        }
        with open(data_filename + '.partial', 'w') as f:
            json.dump(data, f)
        os.replace(data_filename + '.partial', data_filename)
        print(f'Wrote {data_filename}')

"""Milestone 3: forward tilt test, Nikita's version: leans back --windup deg
(default 10) first, then tilts forward. See tilt_settings_nikita.py.

Copied from flight_tilt_test.py (pitch, nose toward +x, default 20 deg).

Dispensing: in powered flight the tilt ANGLE does not push the cubes along the
box floor (thrust tilts with the box). Only the angular acceleration at the
start of the tilt does: about 0.10 g at 15 deg, 0.15 g at 20, 0.19 g at 25,
0.23 g at 30 (box floor ~19 mm below the CG). A bigger --angle gives a harder
push. See README.md, "Dispensing".

    uv run python flight_tilt_test_nikita.py [empty|partial|full] [--tilts 1] [--angle 20] [--windup 10] [--cut 1.0] [--min-vbat 3.8] [--force]

Uses the firmware release maneuver (ae483rel group, see
controller_c_code/controller_ae483.c) (thrust cut only with --cut): tilt forward to
--angle, brake, level, and hand back to the LQR. Settings: tilt_settings.py. Same checks as
flight_safe_test.py (run find_my_deck.py separately to confirm the QTM body):
  - before takeoff: mocap must be steady and the drone's estimate at the origin
  - in flight, 10x a second: motors cut if mocap stops/freezes, the drone is
    more than 1 m above the start, or more than 50 cm from the setpoint
The firmware itself levels past max_angle and cuts the motors past kill_angle.
"""

import argparse
import json
import os
import re
import time

import numpy as np

from ae483.clients import QualisysClient
from ae483.myclients import MyCrazyflieClient
from preflight import check_start
from tilt_settings_nikita import fire, reset, tilt_settings, upload

ap = argparse.ArgumentParser()
ap.add_argument('configuration', nargs='?', default='empty', choices=['empty', 'partial', 'full'])
ap.add_argument('--tilts', type=int, default=1, help='number of tilts in this flight')
ap.add_argument('--angle', type=float, default=20.0, help='tilt target in deg (5-30)')
ap.add_argument('--windup', type=float, default=10.0, help='lean back this many deg before each tilt (0-20, 0 = off)')
ap.add_argument('--cut', type=float, default=1.0,
                help='thrust for the first 0.075 s of the forward tilt, fraction of hover (0.3-1.0, 1.0 = no cut)')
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

z_tilt = 0.5        # m, tilt height (room to sag)
v_z = 0.2           # m/s takeoff
t_settle = 4.0      # s hold before the first tilt
t_between = 5.0     # s hold after each tilt
z_land_slow, z_land_end, v_land = 0.10, 0.03, 0.05

tilt = tilt_settings(args.angle, args.windup, args.cut)   # tilt_settings_nikita.py, shared with flight_path_tilt_nikita.py

# Abort limits (checked by this script)
Z_CEILING = 1.0       # m above start
MAX_POS_ERR = 0.5     # m from the setpoint (a tilt drifts ~10-30 cm)
MOCAP_STALE = 0.3     # s with no tracked (non-NaN) frame
MOCAP_FROZEN = 1.0    # s with mocap z changing < 0.3 mm while flying

# Headroom needed before each tilt (last 0.5 s of hover). Run 3: after tilt 1
# the payload shifted, motor 1 sat at 65535 78% of the time, and tilt 2 failed.
# Uses the most loaded motor's MEAN: hover jitter crosses 63000 often even with
# headroom (runs 4 and 6 were skipped by a time-above-63000 rule). Replayed:
# run 3 tilt 1 57.3k go, tilt 2 65.1k skip; runs 4/6 57.2k/53.0k go.
MOTOR_MEAN_MAX = 60000
MIN_VBAT_HOVER = 3.40     # V under load

existing = [int(m.group(1)) for f in os.listdir('.') if (m := re.fullmatch(r'tilt_test_nikita_run(\d+)\.json', f))]
run = max(existing, default=0) + 1
data_filename = f'tilt_test_nikita_run{run}.json'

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


def fly_to(p_from, p_to, v, hold=0.0):
    """Move at speed v (0 = jump) then hold, sending setpoints at 10 Hz and
    checking the abort limits. Returns an abort reason or None."""
    p_from, p_to = np.array(p_from, float), np.array(p_to, float)
    d = np.linalg.norm(p_to - p_from)
    T = d / v if v > 0 and d > 0 else 0.0
    vel = (p_to - p_from) / T if T > 0 else np.zeros(3)
    t0 = time.time()
    while True:
        t = time.time() - t0
        if t > T + hold:
            return None
        s = min(t / T, 1.0) if T > 0 else 1.0
        drone_client._send_setpoint((1 - s) * p_from + s * p_to, vel if s < 1 else np.zeros(3), 0.)
        reason = check(z_des=((1 - s) * p_from + s * p_to)[2])
        if reason:
            return reason
        time.sleep(0.1)


def headroom_problem():
    """Reason not to start a tilt now, or None: a motor near max or the battery
    sagging over the last 0.5 s of hover."""
    M = np.array([drone_client.data[f'ae483log.m_{i}']['data'][-50:] for i in range(1, 5)], float)
    means = M.mean(axis=1)
    if means.max() > MOTOR_MEAN_MAX:
        return (f'motor {int(np.argmax(means)) + 1} averaging {means.max():.0f} of 65535 over the last 0.5 s '
                '(payload shifted or battery low)')
    vb = drone_client.battery_voltage()
    if vb is not None and vb < MIN_VBAT_HOVER:
        return f'battery {vb:.2f} V under load (< {MIN_VBAT_HOVER} V)'
    return None


def check(z_des):
    global n_prev, t_frame
    now = time.time()
    # Only a tracked (non-NaN) frame counts as fresh: short dropouts (tens of
    # ms) are normal and the drone rides them out; tilt run 2 was cut on one.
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

    top = [0., 0., z_tilt]
    abort_reason = fly_to([0., 0., 0.], top, v_z, hold=t_settle)
    for k in range(args.tilts):
        if abort_reason:
            break
        skip = headroom_problem()
        if skip:
            print(f'Skipping tilt {k + 1} and the rest: {skip}. Landing.')
            tilts.append({'time': time.time(), 'skipped': skip})
            break
        trigger = fire(drone_client, trigger)
        tilts.append({'time': time.time(), 'trigger': trigger})
        print(f'Tilt {k + 1} triggered')
        abort_reason = fly_to(top, top, 0., hold=t_between)
    if not abort_reason:
        abort_reason = (fly_to(top, [0., 0., z_land_slow], v_z)
                        or fly_to([0., 0., z_land_slow], [0., 0., z_land_end], v_land))
    if abort_reason:
        print(f'\n*** ABORT: {abort_reason} - cutting motors ***')
        drone_client.emergency_stop()
    else:
        drone_client.stop(2.0)
        print('Tilt test completed.')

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
            'task': {'configuration': args.configuration, 'run': run, 'flight': 'tilt_test_nikita',
                     'z_hover': z_tilt, 'hold_point': [0., 0., z_tilt], 't_settle': t_settle,
                     't_between': t_between, 'n_releases': args.tilts, 'abort_reason': abort_reason},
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

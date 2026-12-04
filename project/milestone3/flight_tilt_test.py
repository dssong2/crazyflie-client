"""Milestone 3: forward tilt test (15 deg pitch, nose toward +x).

    uv run python flight_tilt_test.py [empty|partial|full] [--tilts 1] [--force]

Uses the firmware release maneuver (ae483rel group, see
controller_c_code/controller_ae483.c) with no thrust cut: tilt forward to
15 deg, brake, level, and hand back to the LQR. Same checks as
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

ap = argparse.ArgumentParser()
ap.add_argument('configuration', nargs='?', default='empty', choices=['empty', 'partial', 'full'])
ap.add_argument('--tilts', type=int, default=1, help='number of tilts in this flight')
ap.add_argument('--deck', type=int, default=10)
ap.add_argument('--force', action='store_true', help='fly even with a low battery')
args = ap.parse_args()

uri = 'radio://0/15/2M/E7E7E7E7E7'
marker_deck_name = f'marker_deck_{args.deck}'
marker_deck_ids = [args.deck + k for k in range(1, 5)]
gains_filename = f'gains_box_{args.configuration}.json'
MIN_VBAT = 4.0

z_tilt = 0.5        # m, tilt height (room to sag)
v_z = 0.2           # m/s takeoff
t_settle = 4.0      # s hold before the first tilt
t_between = 5.0     # s hold after each tilt
z_land_slow, z_land_end, v_land = 0.10, 0.03, 0.05

# Pitch PD gains for wn = 15 rad/s, zeta = 1 about the tilt axis, J_y = 1.724e-5
# (box v2): k_ang = J * 15^2, k_w = 2 * 15 * J
J_y = 1.724e-5
tilt = {
    'axis': 1,            # 1 = pitch; positive theta tips the nose toward +x (forward)
    'angle': 15.0,        # deg
    't_cut': 0.075,
    'cut_frac': 1.0,      # no thrust cut: this is a tilt test
    'ang_tol': 2.0,       # deg
    't_tilt': 0.3,        # s, longest time tilting
    'k_brake': 0.34,
    'brake_max': 10.0,    # deg
    'v_done': 0.15,
    't_level': 0.1,
    't_level_max': 2.0,
    't_recover': 1.0,
    'p_err_max': 0.1,
    'fz_min_frac': 0.8,   # thrust floor (no cut, so keep it high)
    'kill_angle': 60.0,   # deg, motors off past this
    'k_ang': J_y * 15.0 ** 2,
    'k_w': 2 * 1.0 * 15.0 * J_y,
    'max_angle': 30.0,    # deg, abort to levelling past this (2x the target)
}

# Abort limits (checked by this script)
Z_CEILING = 1.0       # m above start
MAX_POS_ERR = 0.5     # m from the setpoint (a tilt drifts ~10-30 cm)
MOCAP_STALE = 0.3     # s with no tracked (non-NaN) frame
MOCAP_FROZEN = 1.0    # s with mocap z changing < 0.3 mm while flying

existing = [int(m.group(1)) for f in os.listdir('.') if (m := re.fullmatch(r'tilt_test_run(\d+)\.json', f))]
run = max(existing, default=0) + 1
data_filename = f'tilt_test_run{run}.json'

variables = [
    'ae483log.p_x', 'ae483log.p_y', 'ae483log.p_z',
    'ae483log.psi', 'ae483log.theta', 'ae483log.phi',
    'ae483log.p_x_des', 'ae483log.p_y_des', 'ae483log.p_z_des',
    'ae483log.f_z', 'ae483log.e_z', 'pm.vbat',
    'ae483log.m_1', 'ae483log.m_2', 'ae483log.m_3', 'ae483log.m_4',
    'ae483log.mocap_age', 'ae483log.p_x_mocap', 'ae483log.p_y_mocap', 'ae483log.p_z_mocap',
    'ae483log.rel_phase', 'ae483log.rel_count', 'ae483log.rel_target', 'ae483log.rel_killed',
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
    if drone_client.cf.log.toc.get_element_by_complete_name('ae483log.rel_phase') is None \
            or 'ae483rel' not in drone_client.cf.param.toc.toc:
        raise SystemExit('The drone does not have the milestone3 release firmware')
    drone_client.velocity_feedforward = True
    drone_client.set_gains(gains_file['gains'])

    for name, value in tilt.items():
        drone_client.cf.param.set_value(f'ae483rel.{name}', value)
    for name, value in tilt.items():
        t_end = time.time() + 5.0
        while abs(float(drone_client.cf.param.get_value(f'ae483rel.{name}')) - value) > 1e-4 * max(1.0, abs(value)):
            if time.time() > t_end:
                raise SystemExit(f'ae483rel.{name} did not take the value {value}')
            time.sleep(0.05)
    print(f'Tilt settings confirmed: axis {tilt["axis"]} (pitch), {tilt["angle"]:+.0f} deg, '
          f'k_ang {tilt["k_ang"]:.5f}, k_w {tilt["k_w"]:.6f}')
    trigger = int(drone_client.cf.param.get_value('ae483rel.trigger'))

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
        trigger = (trigger + 1) % 65536
        drone_client.cf.param.set_value('ae483rel.trigger', trigger)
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
        drone_client.close()
    except Exception as e:
        print(f'Error closing drone: {e}')
    if mocap_client is not None:
        mocap_client.close()
    if took_off:
        data = {
            'gains': drone_client.gains, 'gains_created': gains_file['created'],
            'gains_filename': gains_filename, 'use_controller': True, 'use_observer': True,
            'task': {'configuration': args.configuration, 'run': run, 'flight': 'tilt_test',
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

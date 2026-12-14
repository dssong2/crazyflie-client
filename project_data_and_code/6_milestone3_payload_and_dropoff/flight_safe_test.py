"""Safe test flight after the run 4 crash (mocap body frozen -> climbed into the ceiling).

    uv run python flight_safe_test.py [--deck 10] [--force]

Before takeoff it refuses to fly if mocap is jumping or the drone's estimate is
not at the origin (preflight.check_start). To confirm which QTM body is your
drone, run find_my_deck.py separately.

LOW HOVER: slow climb to 15 cm, hold 5 s, land. Checked 10x a second, and
   the motors are cut if any of these happen:
     - mocap stops updating, or loses the body (NaN)
     - mocap has not seen the drone rise 4 cm by the time it should be at 10 cm
     - mocap height goes above 35 cm (hard ceiling)
     - thrust f_z stays above 1.6x hover thrust for 0.5 s (the crash run passed
       2x, then went to full throttle; a good hover peaks near 1.5x)
     - the drone is more than 10 cm from where it should be, or tilted > 25 deg
   Ctrl-C also cuts the motors.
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
ap.add_argument('--deck', type=int, default=10, help='marker deck number X (body marker_deck_X, IDs X+1..X+4)')
ap.add_argument('--force', action='store_true', help='fly even with a low battery')
args = ap.parse_args()

uri = 'radio://0/15/2M/E7E7E7E7E7'
marker_deck_name = f'marker_deck_{args.deck}'
marker_deck_ids = [args.deck + k for k in range(1, 5)]
gains_filename = 'gains_box_empty_gus.json'
MIN_VBAT = 4.0

# Flight profile
z_hover = 0.15      # m
v_up = 0.1          # m/s
t_hold = 5.0        # s
v_down = 0.05       # m/s

# Abort limits
Z_CEILING = 0.35          # m above the start height (mocap)
RISE_CHECK_Z = 0.10       # once the setpoint passes this...
RISE_MIN = 0.04           # ...mocap must show at least this much climb
FZ_FACTOR = 1.6           # f_z / eq_f_z
FZ_TIME = 0.5             # s above FZ_FACTOR before abort
MAX_POS_ERR = 0.10        # m, |p_est - p_des|
MAX_TILT = np.radians(25)
MOCAP_STALE = 0.3         # s with no new mocap frame
MOCAP_FROZEN = 0.5        # s with mocap z changing < 0.3 mm while flying


def last(client, key):
    v = client.data.get(key, {}).get('data', [])
    return v[-1] if v else np.nan



with open(gains_filename) as f:
    gains_file = json.load(f)
gains = gains_file['gains']
eq_f_z = gains['eq_f_z']
print(f'Gains from {gains_filename}, written {gains_file["created"]}, eq_f_z = {eq_f_z:.4f} N')

existing = [int(m.group(1)) for f in os.listdir('.') if (m := re.fullmatch(r'safe_test_run(\d+)\.json', f))]
data_filename = f'safe_test_run{max(existing, default=0) + 1}.json'

variables = [
    'ae483log.p_x', 'ae483log.p_y', 'ae483log.p_z',
    'ae483log.psi', 'ae483log.theta', 'ae483log.phi',
    'ae483log.v_z', 'ae483log.e_x', 'ae483log.e_y', 'ae483log.tau_x_cmd', 'ae483log.tau_y_cmd',
    'ae483log.p_x_mocap', 'ae483log.p_y_mocap',
    'ae483log.p_x_des', 'ae483log.p_y_des', 'ae483log.p_z_des',
    'ae483log.f_z', 'ae483log.e_z',
    'ae483log.m_1', 'ae483log.m_2', 'ae483log.m_3', 'ae483log.m_4',
    'ae483log.num_mocap', 'ae483log.p_z_mocap',
    'pm.vbat',
]

drone_client = MyCrazyflieClient(uri, use_controller=True, use_observer=True,
                                 marker_deck_ids=marker_deck_ids, variables=variables)
mocap_client = None
took_off = False
abort_reason = None

try:
    drone_client.wait_until_ready()
    vbat = drone_client.battery_voltage()
    print(f'Battery {vbat:.2f} V')
    if vbat is not None and vbat < MIN_VBAT and not args.force:
        raise SystemExit(f'Battery below {MIN_VBAT} V - charge it (or --force)')
    if drone_client.cf.log.toc.get_element_by_complete_name('ae483log.v_x_des') is None:
        raise SystemExit('Old firmware - reflash first')
    drone_client.velocity_feedforward = True
    drone_client.set_gains(gains)

    mocap_client = QualisysClient([{'name': marker_deck_name, 'callback': drone_client.send_pose}])
    md = mocap_client.data[marker_deck_name]
    took_off = True
    drone_client.stop(2.0)
    if len(md['z']) < 50 or not np.isfinite(md['z'][-1]):
        raise SystemExit('No mocap before takeoff - not flying')
    z_start = np.nanmedian(md['z'][-50:])

    check_start(drone_client, md)

    # Setpoint profile: climb, hold, descend to 3 cm
    t_climb = z_hover / v_up
    t_desc = (z_hover - 0.03) / v_down
    t_total = t_climb + t_hold + t_desc

    def z_des_at(t):
        if t < t_climb:
            return v_up * t, v_up
        if t < t_climb + t_hold:
            return z_hover, 0.
        return max(0.03, z_hover - v_down * (t - t_climb - t_hold)), -v_down

    t0 = time.time()
    fz_high_since = None
    rise_checked = False
    n_frames_prev, t_last_frame = len(md['z']), t0
    while True:
        t = time.time() - t0
        if t > t_total:
            break
        z_des, vz_des = z_des_at(t)
        drone_client._send_setpoint(np.array([0., 0., z_des]), np.array([0., 0., vz_des]), 0.)

        # --- safety checks ---
        now = time.time()
        if len(md['z']) != n_frames_prev and np.isfinite(md['z'][-1]):
            n_frames_prev, t_last_frame = len(md['z']), now
        zs = np.array(md['z'][-50:], float)
        zs = zs[np.isfinite(zs)]
        z_m = (zs[-1] if len(zs) else np.nan) - z_start
        recent = np.array(md['z'][-50:])
        fz = last(drone_client, 'ae483log.f_z')
        p_err = max(abs(last(drone_client, f'ae483log.p_{c}') - last(drone_client, f'ae483log.p_{c}_des')) for c in 'xyz')
        tilt = max(abs(last(drone_client, 'ae483log.phi')), abs(last(drone_client, 'ae483log.theta')))

        if now - t_last_frame > MOCAP_STALE:
            abort_reason = f'mocap lost the drone for over {MOCAP_STALE} s'
        elif z_m > Z_CEILING:
            abort_reason = f'mocap height {z_m:.2f} m above ceiling {Z_CEILING} m'
        elif t > 1.0 and np.ptp(recent[np.isfinite(recent)]) < 3e-4 and z_des > 0.05:
            abort_reason = 'mocap frozen while flying'
        elif not rise_checked and z_des >= RISE_CHECK_Z and t < t_climb:
            rise_checked = True
            if z_m < RISE_MIN:
                abort_reason = f'mocap shows only {100*z_m:.1f} cm climb at setpoint {100*z_des:.0f} cm'
        if abort_reason is None and np.isfinite(fz) and fz > FZ_FACTOR * eq_f_z:
            fz_high_since = fz_high_since or now
            if now - fz_high_since > FZ_TIME:
                abort_reason = f'thrust {fz:.3f} N > {FZ_FACTOR}x hover for {FZ_TIME} s'
        else:
            fz_high_since = None
        if abort_reason is None and t > 1.0 and p_err > MAX_POS_ERR:
            abort_reason = f'position error {100*p_err:.0f} cm'
        if abort_reason is None and tilt > MAX_TILT:
            abort_reason = f'tilt {np.degrees(tilt):.0f} deg'

        print(f'\r t={t:4.1f}s z_des={100*z_des:5.1f}cm mocap={100*z_m:5.1f}cm f_z={fz:.3f}N', end='', flush=True)
        if abort_reason:
            print(f'\n\n*** ABORT: {abort_reason} - cutting motors ***')
            drone_client.emergency_stop()
            break
        time.sleep(0.1)
    print()
    if abort_reason is None:
        drone_client.stop(2.0)
        print('Test flight completed cleanly.')

except KeyboardInterrupt:
    print('\nCtrl-C - cutting motors.')
    abort_reason = 'Ctrl-C'
    try:
        drone_client.emergency_stop()
    except Exception:
        pass

finally:
    try:
        drone_client.close()
    except Exception as e:
        print(f'Error closing drone: {e}')
    if mocap_client is not None:
        mocap_client.close()
    if took_off:
        data = {
            'gains': drone_client.gains, 'gains_created': gains_file['created'],
            'use_controller': True, 'use_observer': True,
            'safe_test': {'deck': args.deck, 'z_hover': z_hover, 'abort_reason': abort_reason},
            'drone': drone_client.data,
            'mocap': mocap_client.data.get(marker_deck_name, {}) if mocap_client else {},
            'bodies': mocap_client.data if mocap_client else {},
        }
        with open(data_filename + '.partial', 'w') as f:
            json.dump(data, f)
        os.replace(data_filename + '.partial', data_filename)
        print(f'Wrote {data_filename}')

"""Milestone 3: in-flight payload release test.

Take off above the start, hold, then trigger the firmware release maneuver
(thrust cut + tilt + level, see controller_c_code/controller_ae483.c in this
folder) n_releases times, holding between each, then land softly.

Needs the milestone3 firmware (ae483rel parameter group) - the script checks
for it before flying."""

###################################
# IMPORTS

import json
import os
import re
import time
from ae483.clients import QualisysClient
from ae483.myclients import MyCrazyflieClient
from preflight import check_start


###################################
# PARAMETERS

# -- PROBABLY THE SAME FOR EVERY FLIGHT --

uri = 'radio://0/15/2M/E7E7E7E7E7'
marker_deck_name = 'marker_deck_10'
marker_deck_ids = [11, 12, 13, 14]

# The downward sensors are removed, so this flight needs the custom controller,
# the custom (mocap) observer, and mocap forwarded to the drone
use_mocap = True
use_controller = True
use_observer = True

# -- MAY CHANGE FROM FLIGHT TO FLIGHT --

# Box configuration: 'empty', 'partial', or 'full'
configuration = 'full'

gains_files = {
    'empty': 'gains_box_empty_gus.json',
    'partial': 'gains_box_partial_gus.json',
    'full': 'gains_box_full_gus.json',
}

# Run number, or None for the next unused one (never overwrites a flight)
run = None

# Release height (m). Simulation: up to about 15 cm drop with a 0.075 s cut to
# 50% thrust, about 1.5 cm with no cut. Start high and come down once the
# measured drop is known.
z_release = 0.5

# Hold before the first release (settle after takeoff), and between releases (s)
t_settle = 3.0
t_between = 4.0

# How many releases to trigger in this flight
n_releases = 1

# Release maneuver settings, sent to the firmware (ae483rel group) before
# takeoff. See the comments in controller_c_code/controller_ae483.c.
release = {
    'axis': 0,          # 0 = roll (positive tips toward -y), 1 = pitch (positive tips toward +x)
    'angle': -30.0,     # tilt target (deg, signed); -30 roll tips toward the box opening (drone's left, +y)
    't_cut': 0.075,     # thrust cut duration (s)
    'cut_frac': 1.0,    # thrust during the cut as a fraction of hover (1.0 = no cut)
    'ang_tol': 3.0,     # tilt counts as reached within this (deg); run 2 peaked at -28.7 and never "reached" -30
    't_tilt': 0.3,      # longest time to keep tilting after the cut (s)
    'k_brake': 0.34,    # braking tilt per sideways speed (rad per m/s)
    'brake_max': 15.0,  # largest braking tilt (deg)
    'v_done': 0.15,     # braking ends below this sideways speed (m/s)
    't_level': 0.1,     # least time braking (s)
    't_level_max': 2.0, # most time braking (s)
    't_recover': 1.0,   # LQR with limited position error before normal control (s)
    'p_err_max': 0.1,   # position error the LQR sees while recovering (m)
    'fz_min_frac': 0.7, # thrust never below this fraction of hover (run 2 dropped to 50% and crashed)
    'kill_angle': 75.0, # motors off past this tilt during a release (deg)
    'k_ang': 0.00361,   # attitude PD gains (wn = 15 rad/s, zeta = 1) for box v2 J_x = 1.603e-5:
    'k_w': 0.000481,    #   k_ang = J * 15^2, k_w = 2 * 1 * 15 * J (box v1 values were 0.00415, 0.000554)
    'max_angle': 50.0,  # abort to levelling beyond this (deg)
}

# Takeoff speed and soft landing (same as flight_task5_hover.py)
v_z = 0.2
z_land_slow = 0.10
z_land_end = 0.03
v_land = 0.05

if run is None:
    existing = [int(m.group(1)) for f in os.listdir('.')
                if (m := re.fullmatch(rf'release_test_{configuration}_run(\d+)\.json', f))]
    run = max(existing, default=0) + 1
data_filename = f'release_test_{configuration}_run{run}.json'
gains_filename = gains_files[configuration]

# Trimmed to what check_flight.py and results_analysis.py read: logging
# all 36 at 100 Hz stalled the radio log mid-flight (task2 hover run 7).
variables = [
    # State estimates (custom observer)
    'ae483log.p_x',
    'ae483log.p_y',
    'ae483log.p_z',
    'ae483log.psi',
    'ae483log.theta',
    'ae483log.phi',
    # Desired position
    'ae483log.p_x_des',
    'ae483log.p_y_des',
    'ae483log.p_z_des',
    # Thrust, torque commands, and integral states
    'ae483log.f_z',
    'ae483log.e_z',
    # Battery voltage
    'pm.vbat',
    # Motor power commands (saturate at 65535)
    'ae483log.m_1',
    'ae483log.m_2',
    'ae483log.m_3',
    'ae483log.m_4',
    # Mocap as received by the drone
    'ae483log.mocap_age',
    'ae483log.p_x_mocap',
    'ae483log.p_y_mocap',
    'ae483log.p_z_mocap',
    'ae483log.psi_mocap',
    'ae483log.theta_mocap',
    'ae483log.phi_mocap',
    # Release maneuver: phase (0 off, 1 cut, 2 tilt, 3 level), count, attitude target
    'ae483log.rel_phase',
    'ae483log.rel_count',
    'ae483log.rel_target',
    'ae483log.rel_killed',
    'ae483log.rel_trim_x',
    'ae483log.rel_trim_y',
]


###################################
# CHECKS

if configuration not in gains_files:
    raise ValueError(f"configuration must be one of {list(gains_files)}, not {configuration!r}")
if os.path.exists(data_filename):
    raise FileExistsError(f'{data_filename} already exists - increase run so you do not overwrite a recorded flight')
if not 0.0 <= release['cut_frac'] <= 1.0:
    raise ValueError('cut_frac must be between 0 and 1')
if not 0.0 <= release['t_cut'] <= 0.2:
    raise ValueError('t_cut above 0.2 s is not allowed (simulated drop over 40 cm at 0.15 s)')
if abs(release['angle']) > 45.0:
    raise ValueError('angle above 45 deg is not allowed')

print(f'Release test: {configuration} box, run {run}, {n_releases} release(s) at {z_release} m')
print(f'Release settings: {release}')


###################################
# FLIGHT CODE

with open(gains_filename, 'r') as f:
    gains_file = json.load(f)
gains = gains_file['gains']
gains_created = gains_file['created']
print(f'Using {len(gains)} gains from {gains_filename}, written {gains_created}')

drone_client = MyCrazyflieClient(
    uri,
    use_controller=use_controller,
    use_observer=use_observer,
    marker_deck_ids=marker_deck_ids if use_mocap else None,
    variables=variables,
)

mocap_client = None
vbat_takeoff = None
releases = []   # one entry per trigger: wall-clock time, trigger value, settings


def trigger_release(trigger_value):
    """Start one release maneuver (the firmware starts one each time the
    trigger value changes) and record it."""
    drone_client.cf.param.set_value('ae483rel.trigger', trigger_value)
    releases.append({'time': time.time(), 'trigger': trigger_value, **release})
    print(f'Release {trigger_value} triggered')


try:
    drone_client.wait_until_ready()
    vbat_takeoff = drone_client.battery_voltage()
    if vbat_takeoff is not None:
        print(f'Battery before takeoff: {vbat_takeoff:.2f} V (full charge is about 4.2 V)')

    # Needs the milestone3 firmware: the release parameters and logs
    if drone_client.cf.log.toc.get_element_by_complete_name('ae483log.rel_phase') is None \
            or 'ae483rel' not in drone_client.cf.param.toc.toc:
        raise SystemExit('The drone does not have the milestone3 release firmware - flash it before flying this script')

    drone_client.velocity_feedforward = True
    drone_client.set_gains(gains)

    # Send the release settings and confirm them. get_value returns the
    # client's copy, which updates when the drone acknowledges the write, so
    # wait up to 5 s for each one.
    for name, value in release.items():
        drone_client.cf.param.set_value(f'ae483rel.{name}', value)
    for name, value in release.items():
        t_end = time.time() + 5.0
        while True:
            actual = float(drone_client.cf.param.get_value(f'ae483rel.{name}'))
            if abs(actual - value) <= 1e-4 * max(1.0, abs(value)):
                break
            if time.time() > t_end:
                raise SystemExit(f'ae483rel.{name} is {actual} on the drone, not {value}')
            time.sleep(0.05)
    trigger = int(drone_client.cf.param.get_value('ae483rel.trigger'))

    mocap_client = QualisysClient([{
        'name': marker_deck_name,
        'callback': drone_client.send_pose,
    }])

    drone_client.stop(1.0)

    # Refuse to take off if mocap is jumping or the start frame is wrong (preflight.py)

    check_start(drone_client, mocap_client.data[marker_deck_name])

    # Take off and settle
    drone_client.move_smooth([0., 0., 0.], [0., 0., z_release], 0., v_z)
    drone_client.move(0., 0., z_release, 0., t_settle)

    # Releases, holding the same setpoint between them
    for _ in range(n_releases):
        trigger = (trigger + 1) % 65536
        trigger_release(trigger)
        drone_client.move(0., 0., z_release, 0., t_between)

    # Land softly
    drone_client.move_smooth([0., 0., z_release], [0., 0., z_land_slow], 0., v_z)
    drone_client.move_smooth([0., 0., z_land_slow], [0., 0., z_land_end], 0., v_land)
    drone_client.stop(2.0)

except KeyboardInterrupt:
    print('\nInterrupted - stopping the motors and saving whatever data were collected.')

finally:
    vbat_end = drone_client.battery_voltage()
    if vbat_end is not None:
        print(f'Battery at the end: {vbat_end:.2f} V')

    try:
        drone_client.close()
    except Exception as e:
        print(f'Error while closing the connection to the drone: {e}')

    if mocap_client is not None:
        try:
            mocap_client.close()
        except Exception as e:
            print(f'Error while closing the connection to the motion capture system: {e}')

    data = {}
    data['gains'] = drone_client.gains
    data['gains_created'] = gains_created if drone_client.gains is not None else None
    data['gains_filename'] = gains_filename
    data['use_controller'] = use_controller
    data['use_observer'] = use_observer
    data['task'] = {
        'configuration': configuration,
        'run': run,
        'flight': 'release_test',
        'z_hover': z_release,
        'hold_point': [0., 0., z_release],
        't_settle': t_settle,
        't_between': t_between,
        'n_releases': n_releases,
    }
    data['release'] = release
    data['releases'] = releases
    data['battery'] = {'vbat_before_takeoff': vbat_takeoff, 'vbat_end': vbat_end}
    data['drone'] = drone_client.data
    data['mocap'] = mocap_client.data.get(marker_deck_name, {}) if mocap_client is not None else {}
    data['bodies'] = mocap_client.data if mocap_client is not None else {}

    temporary_filename = data_filename + '.partial'
    with open(temporary_filename, 'w') as outfile:
        json.dump(data, outfile, sort_keys=False)
    os.replace(temporary_filename, data_filename)
    print(f'Wrote flight data to {data_filename}')

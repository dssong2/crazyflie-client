"""Forward tilt settings for the firmware release maneuver (ae483rel parameter
group, see controller_c_code/controller_ae483.c), shared by flight_tilt_test.py
and flight_path_tilt.py.

    tilt = tilt_settings(angle)        settings dict, saved with each flight log
    trigger = upload(drone_client, tilt)   send and confirm them; returns the
                                           current trigger count
    trigger = fire(drone_client, trigger)  start one tilt; returns the new count
"""

import time

# Pitch PD gains for wn = 15 rad/s, zeta = 1 about the tilt axis, J_y = 1.724e-5
# (box v2, project-MOI/runs/box_v2): k_ang = J * 15^2, k_w = 2 * 15 * J
J_y = 1.724e-5


def tilt_settings(angle=20.0):
    if not 5.0 <= angle <= 30.0:
        raise SystemExit('the tilt angle must be between 5 and 30 deg (kill_angle is 60)')
    return {
        'axis': 1,            # 1 = pitch; positive theta tips the nose toward +x (forward)
        'angle': angle,       # deg
        't_cut': 0.075,
        'cut_frac': 1.0,      # no thrust cut: the cubes are tipped out, not dropped
        'ang_tol': 6.0,       # deg: start braking this far short of the angle. The PD lags about 0.05 s, so
                              # the drone still overshoots to near the angle. At 2 deg (tilt run 11) it sat at
                              # 20 deg for 0.1 s after the switch and drifted 14 cm. The push comes at the
                              # start of the tilt, so braking early doesn't reduce it.
        't_tilt': 0.3,        # s, longest time tilting
        'k_brake': 0.5,       # rad per m/s: 0.5 m/s asks for a 14 deg lean back (0.34 gave only -14 deg
                              # actual in tilt run 12 once braking started early, so it coasted)
        'brake_max': 18.0,    # deg (was 10; tilt run 11 swung back to -22 deg actual without trouble)
        'v_done': 0.15,
        't_level': 0.1,
        't_level_max': 0.8,   # s, most time braking; tilt run 3 tilt 2 braked the full 2 s and slid 70 cm
        't_recover': 1.0,
        'p_err_max': 0.2,     # m, recovery position error clamp (0.1 crept back at 0.1 m/s, 1.5-2.5 s)
        'fz_min_frac': 0.8,   # thrust floor (no cut, so keep it high)
        'kill_angle': 60.0,   # deg, motors off past this
        'k_ang': J_y * 15.0 ** 2,
        'k_w': 2 * 1.0 * 15.0 * J_y,
        'max_angle': angle + 15.0,  # deg, abort to levelling past this
    }


def upload(drone_client, tilt):
    """Check for the release firmware, send every setting, and wait until the
    drone reports each one back. Returns the current trigger count."""
    cf = drone_client.cf
    if cf.log.toc.get_element_by_complete_name('ae483log.rel_phase') is None or 'ae483rel' not in cf.param.toc.toc:
        raise SystemExit('The drone does not have the milestone3 release firmware')
    for name, value in tilt.items():
        cf.param.set_value(f'ae483rel.{name}', value)
    for name, value in tilt.items():
        t_end = time.time() + 5.0
        while abs(float(cf.param.get_value(f'ae483rel.{name}')) - value) > 1e-4 * max(1.0, abs(value)):
            if time.time() > t_end:
                raise SystemExit(f'ae483rel.{name} did not take the value {value}')
            time.sleep(0.05)
    print(f'Tilt settings confirmed: axis {tilt["axis"]} (pitch), {tilt["angle"]:+.0f} deg, '
          f'k_ang {tilt["k_ang"]:.5f}, k_w {tilt["k_w"]:.6f}')
    return int(cf.param.get_value('ae483rel.trigger'))


def fire(drone_client, trigger):
    """Start one tilt (the firmware ignores a trigger that arrives mid-maneuver)."""
    trigger = (trigger + 1) % 65536
    drone_client.cf.param.set_value('ae483rel.trigger', trigger)
    return trigger

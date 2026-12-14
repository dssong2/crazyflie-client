"""Nikita's yaw shake: swing the heading clockwise, then counterclockwise, to
roll the BBs out of the box. Firmware: the ae483yaw group in
controller_c_code/controller_ae483_nikita.c (flash it first).

How it works: each swing uses as much yaw torque as the motors have left after
thrust, roll and pitch (yaw_frac of that room; with drop > 0 it may also trade some thrust). A
swing ends early enough that the next swing's torque stops the drone at
+/- amp. After the last swing the firmware steers back to heading 0 and hands
back to the LQR.

Run 1 (Dec 5) reached only -13/+6 deg at 90 deg/s: the stop prediction
ignored the steady yaw torque the drone needs just to hold heading (-1.5e-4 N m,
half the shake torque), so every swing ended far too early. The firmware now
learns that torque before the shake and includes it.

Expected forces (1-axis simulation, motor room from tilt_test_nikita run 21,
which had the BBs): a +/-30 deg shake with 2 swings takes about 1.9 s, peaks
near 150 deg/s, and pushes a BB 2.5 cm from the yaw axis with about 0.045 g
sideways (at each reversal) and 0.02 g outward (spin). BBs roll, so even this
should move them, but it is far weaker than the tilt's push. Yaw does not tilt
the thrust, so the drone should hardly drift.

Keep amp at 45 deg or less: the LQR and observer assume the drone faces +x,
so position control gets worse the further it turns. The firmware forces the
return past max_psi (70 deg).

    yaw = yaw_settings(amp, swings, frac)   settings dict, saved with each flight log
    trigger = upload(drone_client, yaw)     send and confirm them
    trigger = fire(drone_client, trigger)   start one shake
"""

import time


def yaw_settings(amp=30.0, swings=2, frac=1.0, drop=0.0, stop_gain=1.0):
    if not 5.0 <= amp <= 45.0:
        raise SystemExit('the yaw amplitude must be between 5 and 45 deg')
    if not 1 <= swings <= 10:
        raise SystemExit('swings must be between 1 and 10')
    if not 0.2 <= frac <= 1.0:
        raise SystemExit('frac must be between 0.2 and 1.0')
    if not 0.0 <= drop <= 0.3:
        raise SystemExit('drop must be between 0 and 0.3 (fraction of thrust traded for yaw)')
    if not 0.5 <= stop_gain <= 1.5:
        raise SystemExit('stop_gain must be between 0.5 and 1.5')
    return {
        'amp': float(amp),      # deg, each swing goes to -amp (clockwise) or +amp (counterclockwise)
        'n': int(swings),       # 1 = clockwise only, 2 = clockwise then counterclockwise, ...
        'frac': float(frac),    # fraction of the free motor room used for yaw torque
        'J_z': 2.65e-5,         # kg m^2, box v2 (project-MOI/runs/box_v2)
        'lag': 0.056,           # s, motor lag, used to predict where a swing stops
        't_swing': 0.6,         # s, longest swing
        'wn': 6.0,              # rad/s, return to heading 0 (zeta = 1)
        't_return': 1.5,        # s, longest return before the LQR takes over
        'max_psi': 70.0,        # deg, return at once past this
        'drop': float(drop),    # thrust that may be traded for yaw torque during swings (0 = none).
                                # The raised motors are already near max in hover, so more yaw torque
                                # can only come from slowing the other pair: the drone SINKS a little
        'stop_gain': float(stop_gain),  # scales the predicted stopping angle: < 1 swings further, > 1 stops sooner
    }


def upload(drone_client, yaw):
    """Check for the yaw firmware, send every setting, and wait until the drone
    reports each one back. Returns the current trigger count."""
    cf = drone_client.cf
    if 'ae483yaw' not in cf.param.toc.toc:
        raise SystemExit('The drone does not have the _nikita yaw firmware (no ae483yaw group). '
                         'Flash controller_c_code/controller_ae483_nikita.c first.')
    for name, value in yaw.items():
        cf.param.set_value(f'ae483yaw.{name}', value)
    for name, value in yaw.items():
        t_end = time.time() + 5.0
        while abs(float(cf.param.get_value(f'ae483yaw.{name}')) - value) > 1e-4 * max(1.0, abs(value)):
            if time.time() > t_end:
                raise SystemExit(f'ae483yaw.{name} did not take the value {value}')
            time.sleep(0.05)
    print(f'Yaw shake confirmed: {yaw["n"]} swings to +/-{yaw["amp"]:.0f} deg (clockwise first), '
          f'{yaw["frac"]:.0%} of the free motor room, up to {yaw["drop"]:.0%} thrust traded, '
          f'stop gain {yaw["stop_gain"]:.2f}')
    return int(cf.param.get_value('ae483yaw.trigger'))


def fire(drone_client, trigger):
    """Start one shake (the firmware ignores a trigger that arrives mid-shake)."""
    trigger = (trigger + 1) % 65536
    drone_client.cf.param.set_value('ae483yaw.trigger', trigger)
    return trigger

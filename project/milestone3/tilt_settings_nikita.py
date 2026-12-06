"""Nikita's drop maneuver: lean BACK first, then snap into the forward tilt.

The normal tilt (tilt_settings.py) starts from level, and the PD eases into it,
so the box gets only a gentle push (it "catches" the cubes). Here the firmware
first tilts the drone backward by `windup` deg (phase 5 in
controller_c_code/controller_ae483_nikita.c), then switches straight to the
forward tilt while the drone is still swinging back. The forward tilt has to
reverse that swing and cover the extra angle, so the push that slides the cubes
toward the front opening is larger.

A 1-axis simulation (motor lag 56 ms, same PD) for a 20 deg tilt gave:

    windup   forward push   backward push   lowest pitch
     0 deg      0.07 g         0.04 g          0 deg   (the original maneuver)
     5 deg      0.10 g         0.05 g         -4 deg
    10 deg      0.13 g         0.08 g         -9 deg
    15 deg      0.16 g         0.10 g        -14 deg

The simulation reads low against flight data (the README measured 0.10 g at
15 deg), so trust the ratios, not the numbers: 10 deg roughly doubles the push.
The wind-up also starts the drone moving backward, so it drifts less forward.

Needs the _nikita firmware: copy controller_c_code/controller_ae483_nikita.c over
crazyflie-firmware/src/modules/src/controller/controller_ae483.c, build, and
flash. With windup = 0 it flies exactly like tilt_settings.py.

    tilt = tilt_settings(angle, windup)    settings dict, saved with each flight log
    trigger = upload(drone_client, tilt)   send and confirm them
    trigger = fire(drone_client, trigger)  start one tilt
    reset(drone_client)                    windup back to 0 (call before closing)
"""

from tilt_settings import fire  # noqa: F401  (same trigger as the original)
from tilt_settings import tilt_settings as _base_settings
from tilt_settings import upload as _base_upload

WINDUP_DEFAULT = 10.0   # deg backward before the forward tilt


def tilt_settings(angle=20.0, windup=WINDUP_DEFAULT, cut=1.0):
    """cut: thrust during the first t_cut (0.075 s) of the forward tilt, as a
    fraction of hover thrust (1.0 = no cut). This is the firmware's phase 1,
    which runs right after the wind-up, when the push on the cubes happens.

    Why it helps (tilt_test_nikita run 1: wind-up worked, cubes stayed in, push
    0.12 g, no more than without it): while the thrust is cut the box drops a
    little faster than the cubes, so they press on the floor with only about
    `cut` of their weight. Friction drops by the same factor, so the same push
    can slide them. A lower thrust also leaves the motors more room for torque
    (room = min(thrust, max - thrust) per motor), so the snap gets harder.
    Cost: about 0.5 g (1 - cut) t_cut^2 of height, ~1.7 cm at cut = 0.4."""
    if not 0.0 <= windup <= 20.0:
        raise SystemExit('the wind-up angle must be between 0 and 20 deg')
    if not 0.3 <= cut <= 1.0:
        raise SystemExit('the thrust cut must be between 0.3 and 1.0 of hover (1.0 = no cut)')
    tilt = _base_settings(angle)
    tilt.update({
        'cut_frac': cut,         # thrust during t_cut, fraction of hover (1.0 = no cut)
        'windup_angle': windup,  # deg backward (opposite the tilt), 0 = off
        'windup_tol': 2.0,       # deg: switch to the forward tilt this far short of it, still swinging back
        't_windup': 0.25,        # s, longest wind-up (the simulation reaches 10 deg in about 0.15 s)
    })
    return tilt


def has_windup_firmware(drone_client):
    group = drone_client.cf.param.toc.toc.get('ae483rel', {})
    return 'windup_angle' in group


def upload(drone_client, tilt):
    if not has_windup_firmware(drone_client):
        raise SystemExit('The drone does not have the _nikita firmware (no ae483rel.windup_angle). '
                         'Flash controller_c_code/controller_ae483_nikita.c first, or use flight_tilt_test.py.')
    trigger = _base_upload(drone_client, tilt)
    cut = (f'thrust cut to {tilt["cut_frac"]:.0%} of hover for {tilt["t_cut"]:.3f} s'
           if tilt['cut_frac'] < 1.0 else 'no thrust cut')
    print(f'Wind-up confirmed: {tilt["windup_angle"]:.0f} deg back before each tilt, {cut}')
    return trigger


def reset(drone_client):
    """Put the wind-up back to 0, so the original scripts fly the original
    maneuver if they run next without a power cycle."""
    if has_windup_firmware(drone_client):
        drone_client.cf.param.set_value('ae483rel.windup_angle', 0.0)

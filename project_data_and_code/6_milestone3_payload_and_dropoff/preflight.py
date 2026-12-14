"""Mocap safety check shared by the flight scripts.

    check_start(drone_client, md)   after mocap is streaming, before takeoff:
                                    mocap steady and the drone's estimate at the origin

It catches task2 hover run 5 (Dec 4): marker_deck_10 jumped between a stray
object and the drone while the start frame was set, so the drone thought it was
2.3 m from the origin and flipped at takeoff.

It can NOT catch run 4, where marker_deck_10 was a different object that sat
perfectly still: mocap looks steady and the estimate is at the origin. For that,
run find_my_deck.py at the start of each session. The safe and tilt tests also
cut the motors in flight if mocap freezes; the task scripts do not.
"""

import time

import numpy as np


def check_start(drone_client, md, max_jump=0.05, max_offset=0.05, wait=3.0):
    """Call after the mocap client is streaming poses to the drone and before
    takeoff. md is mocap_client.data[marker_deck_name]. Raises SystemExit if
    mocap is missing or jumping, or the drone's position estimate is not at the
    origin (the start frame was set from the wrong object)."""
    t_end = time.time() + wait
    while len(md['x']) < 100 and time.time() < t_end:
        time.sleep(0.1)
    xs = np.array(md['x'][-150:], float)
    xs = xs[np.isfinite(xs)]
    if len(xs) < 50:
        raise SystemExit('Mocap is not tracking the drone before takeoff. Not flying.')
    if np.ptp(xs) > max_jump:
        raise SystemExit(f'Mocap x jumped {np.ptp(xs):.2f} m while the drone sat still - QTM is switching '
                         'between objects (run find_my_deck.py). Not flying.')
    est = []
    for c in 'xyz':
        v = drone_client.data.get(f'ae483log.p_{c}', {}).get('data', [])
        est.append(v[-1] if v else np.nan)
    if not all(np.isfinite(est)) or max(abs(e) for e in est) > max_offset:
        raise SystemExit(f'Drone thinks it is at {np.round(est, 3)} m, not at the origin - the mocap start '
                         'frame is wrong. Not flying.')
    print('Pre-takeoff check: mocap steady, drone at the origin. OK.')

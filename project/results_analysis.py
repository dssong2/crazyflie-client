"""Compute every number for the Results and Discussion section from the flight logs.

Run from the repo root:  uv run python project/results_analysis.py
Writes project/results_figures/*.png and project/results_figures/results.json.
Ground truth is laptop mocap, synced in time and moved into the drone's start
frame (same method as milestone2_analysis.ipynb). Files without mocap fall back
to the onboard estimate and are labelled that way.
"""
import json
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from ae483.tools import load_hardware_data, resample_data_drone
from ae483.mytools import sync_data_mocap, sample_locations, optimal_path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'results_figures'
OUT.mkdir(exist_ok=True)

C_BLUE, C_ORANGE, C_AQUA, C_YELLOW = '#2a78d6', '#eb6834', '#1baf7a', '#eda100'
C_INK, C_MUTED, C_GRID = '#3d3d3a', '#8a8983', '#e4e3df'
plt.rcParams.update({
    'axes.grid': True, 'grid.color': C_GRID, 'grid.linewidth': 0.8,
    'axes.edgecolor': C_MUTED, 'axes.labelcolor': C_INK, 'xtick.color': C_INK, 'ytick.color': C_INK,
    'axes.spines.top': False, 'axes.spines.right': False,
    'lines.linewidth': 1.8, 'legend.frameon': False, 'font.size': 11, 'savefig.dpi': 160,
})

Z_SAFE, Z_DROP, V_LAT, V_VERT = 0.5, 0.2, 0.3, 0.1

# Milestone 1 target set (flight.py: n=5, +-1 m, min 0.2 m, seed 11)
M1_PATH, _ = optimal_path(np.zeros(2), sample_locations(5, (-1., 1.), (-1., 1.), 0.2, np.zeros(2), 11))

FLIGHTS = [
    # file, milestone/task, kind
    ('milestone1/flight1_task4_mile1.json', 'M1 T4/T5', 'path'),
    ('milestone1/flight2_task4_mile1.json', 'M1 T4/T5', 'path'),
    ('milestone1/flight3_task4_mile1.json', 'M1 T4/T5', 'path'),
    ('milestone1/flight4_task4_mile1.json', 'M1 T4/T5', 'path'),
    ('milestone1/flight5_task4_mile1.json', 'M1 T4/T5', 'path'),
    ('milestone1/MOCAP_flight1_task4_mile1.json', 'M1 T5 (mocap->EKF)', 'path'),
    ('milestone1/MOCAP_flight2_task4_mile1.json', 'M1 T5 (mocap->EKF)', 'path'),
    ('milestone1/MOCAP_flight3_task4_mile1.json', 'M1 T5 (mocap->EKF)', 'path'),
    ('milestone2/m2t1_set1_optimal.json', 'M2 T1', 'path'),
    ('milestone2/m2t1_set1_naive.json', 'M2 T1', 'path'),
    ('milestone2/m2t1_set2_optimal.json', 'M2 T1', 'path'),
    ('milestone2/m2t1_set2_naive.json', 'M2 T1', 'path'),
    ('milestone2/testing.json', 'M2 T1 (test)', 'path'),
    ('milestone2/task5_path_empty_run1.json', 'M2 T5', 'path'),
    ('milestone2/task5_path_empty_run2.json', 'M2 T5', 'path'),
    ('milestone2/task5_path_empty_run3.json', 'M2 T5', 'path'),
    ('milestone2/task5_path_empty_run4.json', 'M2 T5', 'path'),
    ('milestone2/task5_empty_run1.json', 'M2 T5', 'hover'),
    ('milestone2/task5_empty_run2.json', 'M2 T5', 'hover'),
    ('milestone2/task5_empty_run3.json', 'M2 T5', 'hover'),
    ('milestone2/task5_empty_run4.json', 'M2 T5', 'hover'),
    ('milestone2/task5_partial_run2.json', 'M2 T5', 'hover'),
    ('milestone2/task5_partial_run3.json', 'M2 T5', 'hover'),
    ('milestone2/task5_partial_run4.json', 'M2 T5', 'hover'),
    ('milestone2/task5_partial_run5.json', 'M2 T5', 'hover'),
    ('milestone2/task5_partial_run6.json', 'M2 T5', 'hover'),
    ('milestone2/task5_full_run1.json', 'M2 T5', 'hover'),
    ('milestone3/release_test_full_run1.json', 'M3 release', 'release'),
    ('milestone3/release_test_full_run2.json', 'M3 release', 'release'),
    ('milestone3/release_test_full_run3.json', 'M3 release', 'release'),
    ('milestone3/release_test_full_run4.json', 'M3 release', 'release'),
    ('milestone3/release_test_full_run5.json', 'M3 release', 'release'),
    ('milestone3/release_test_full_run6.json', 'M3 release', 'release'),
    ('../labs/lab08/lab08_hover_default_default.json', 'Lab 8', 'hover'),
    ('../labs/lab08/lab08_hover_custom_default.json', 'Lab 8', 'hover'),
    ('../labs/lab08/lab08_hover_custom_default_02.json', 'Lab 8', 'hover'),
    ('../labs/lab08/lab08_hover_custom_custom.json', 'Lab 8', 'hover'),
]


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def planned_time(path, t_hover, t_dropoff, t_hold=0.):
    """Setpoint duration of fly_path_milestone1, takeoff to end of landing move (excl. stop(1.0))."""
    T = Z_SAFE / V_VERT + t_hold
    p = path[0]
    for q in path[1:-1]:
        T += np.linalg.norm(q - p) / V_LAT + t_hover + 2 * (Z_SAFE - Z_DROP) / V_VERT + t_dropoff
        p = q
    T += np.linalg.norm(path[-1] - p) / V_LAT + (Z_SAFE - 0.1) / V_VERT
    return T


def path_length(path):
    return float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1)))


def load(rel, task, kind):
    fn = ROOT / rel
    meta = json.load(open(fn))
    raw_d, raw_m, _ = load_hardware_data(fn)
    empty = [k for k, v in raw_d.items() if len(v['time']) == 0]
    if empty:
        print('  empty channels in', rel, empty)
    raw_d = {k: v for k, v in raw_d.items() if len(v['time']) > 0}
    d = resample_data_drone(raw_d, t_min_offset=0., t_max_offset=0.)
    t = d['time']
    uc = bool(meta.get('use_controller'))
    uo = bool(meta.get('use_observer', False))
    F = dict(file=rel.replace('../', ''), task=task, kind=kind, meta=meta, t=t, uc=uc, uo=uo)
    if uc:
        F['p_des'] = np.column_stack([d[f'ae483log.p_{c}_des'] for c in 'xyz'])
    else:
        F['p_des'] = np.column_stack([d[f'ctrltarget.{c}'] for c in 'xyz'])
    # Onboard estimate that the controller acted on
    if uc:
        F['p_est'] = np.column_stack([d[f'ae483log.p_{c}'] for c in 'xyz'])
        F['a_est'] = np.column_stack([d['ae483log.psi'], d['ae483log.theta'], d['ae483log.phi']])
    else:
        F['p_est'] = np.column_stack([d[f'stateEstimate.{c}'] for c in 'xyz'])
        F['a_est'] = np.column_stack([np.radians(d['stateEstimate.yaw']), -np.radians(d['stateEstimate.pitch']),
                                      np.radians(d['stateEstimate.roll'])])
    # MOCAP_flight*: mocap fed to the default EKF, so setpoints and estimate are in the mocap room
    # frame, shifted by the start position (flight.py at 989a11b). Move them back to the start frame.
    if Path(rel).name.startswith('MOCAP_'):
        up = np.flatnonzero(F['p_des'][:, 2] > 0.01)
        p0 = F['p_des'][up[0], :2].copy()
        F['p_des'][:, :2] -= p0
        F['p_est'][:, :2] -= p0
        F['frame_shift'] = p0.tolist()
    F['motors'] = np.column_stack([d[f'ae483log.m_{k}'] for k in range(1, 5)])
    F['vbat'] = d.get('pm.vbat')
    F['d'] = d
    F['has_mocap'] = bool(raw_m) and len(raw_m.get('time', [])) > 0
    if F['has_mocap']:
        mt = np.array(raw_m['z'], float)
        F['mocap_nan_frac'] = float(np.mean(np.isnan(mt)))
        # longest NaN run (s), sampled ~100 Hz
        isn = np.isnan(mt)
        runs, c = [], 0
        for v in isn:
            c = c + 1 if v else 0
            runs.append(c)
        F['mocap_max_gap_s'] = (max(runs) if runs else 0) * float(np.median(np.diff(raw_m['time'])))
        # MOCAP_flight*: EKF was fed the raw marker pose in room axes, so compare in room axes (no
        # rotation into the start frame), shifted by the same start position as the setpoints
        room = 'frame_shift' in F
        m = sync_data_mocap(raw_m, t, F['p_est'][:, 2] if not room else F['p_est'][:, 2], do_transform=not room,
                            t_min_offset=0., t_shift_rng=1., t_shift_res=0.05)
        if room:
            m['x'] = m['x'] - F['frame_shift'][0]
            m['y'] = m['y'] - F['frame_shift'][1]
        F['p'] = np.column_stack([m['x'], m['y'], m['z']])
        F['a'] = np.column_stack([m['yaw'], m['pitch'], m['roll']])
        # Release tests: the laptop mocap log stops 8-10 s before the drone log ends (NaN after that),
        # so use the mocap pose the drone received instead (already in the drone frame, ~98 Hz)
        if kind == 'release':
            F['p'] = np.column_stack([d[f'ae483log.p_{c}_mocap'] for c in 'xyz'])
            F['a'] = np.column_stack([d['ae483log.psi_mocap'], d['ae483log.theta_mocap'], d['ae483log.phi_mocap']])
            F['truth_note'] = 'drone-received mocap'
        # Isolated flipped orientation frames (|pitch| or |roll| > 90 deg) are mocap artifacts: drop them
        flip = (np.abs(F['a'][:, 1]) > np.pi / 2) | (np.abs(F['a'][:, 2]) > np.pi / 2)
        F['n_flip'] = int(flip.sum())
        F['a'][flip] = np.nan
    # Window: motors running (default controller does not fill ae483log.m_*: use the setpoint window)
    on = np.flatnonzero(F['motors'].sum(axis=1) > 0)
    if on.size == 0 or t[on[-1]] - t[on[0]] < 1.:
        on = np.flatnonzero(F['p_des'][:, 2] > 0.)
    F['on'] = np.zeros(len(t), bool)
    if on.size:
        F['on'][on[0]:on[-1] + 1] = True
    # Airborne window for RMSE: setpoint above ground
    up = np.flatnonzero(F['p_des'][:, 2] > 0.)
    F['air'] = np.zeros(len(t), bool)
    if up.size:
        F['air'][up[0]:up[-1] + 1] = True
    F['air'] &= F['on']
    if not F['air'].any():
        print('  no airborne setpoint window in', rel, '- using motors-on window')
        F['air'] = F['on'].copy()
    F['t_motors'] = float(t[on[-1]] - t[on[0]]) if on.size else 0.
    a = np.flatnonzero(F['air'])
    F['t_air'] = float(t[a[-1]] - t[a[0]]) if a.size else 0.
    return F


def truth(F):
    return (F['p'], F['a'], 'mocap') if F['has_mocap'] else (F['p_est'], F['a_est'], 'onboard estimate')


def crash_check(F):
    """Max tilt (flip frames removed), and a crash flag: the drone sits below 8 cm for > 0.3 s
    while the setpoint is above 15 cm (before the landing move)."""
    p, a, src = truth(F)
    w = F['on']
    tilt = np.degrees(np.nanmax(np.abs(a[w][:, 1:]), axis=1)) if w.any() else np.array([np.nan])
    max_tilt = float(np.nanmax(tilt)) if np.isfinite(tilt).any() else np.nan
    up = np.flatnonzero(F['p_des'][:, 2] > 0.15)
    down = np.zeros(len(F['t']), bool)
    if up.size:
        down[up[0]:up[-1]] = True
        low = down & (p[:, 2] < 0.08) & (F['t'] > F['t'][up[0]] + 3.)   # allow 3 s to climb
        # longest run
        best = c = 0
        for v in low:
            c = c + 1 if v else 0
            best = max(best, c)
        crashed = best * 0.01 > 0.3
        t_crash = float(F['t'][np.flatnonzero(low)[0]]) if crashed else None
    else:
        crashed, t_crash = None, None
    return max_tilt, crashed, t_crash


def path_of(F):
    if 'path' in F['meta']:
        P = np.array(F['meta']['path']['path'])
        return P, F['meta']['path']['t_hover'], F['meta']['path']['t_dropoff']
    if F['task'].startswith('M1'):
        # e7b5421: flights 1-5 t_hover=1.0, t_dropoff=1.0; MOCAP_1-2: 1.0/2.0; MOCAP_3: 1.5/2.0
        name = Path(F['file']).name
        if name.startswith('MOCAP_flight3'):
            return M1_PATH, 1.5, 2.0
        if name.startswith('MOCAP'):
            return M1_PATH, 1.0, 2.0
        return M1_PATH, 1.0, 1.0
    return None, None, None


def target_errors(F):
    P, th, td = path_of(F)
    if P is None:
        return None
    p, _, src = truth(F)
    rows = []
    for i, q in enumerate(P[1:-1]):
        tgt = np.array([q[0], q[1], Z_DROP])
        at = np.flatnonzero(np.all(np.abs(F["p_des"] - tgt) < 1e-2, axis=1) & F['on'])
        if at.size == 0:
            rows.append(dict(target=i + 1, reached=False))
            continue
        k = at[-1]   # end of the drop-off hold
        e = p[k] - tgt
        ee = F['p_est'][k] - tgt
        rows.append(dict(target=i + 1, reached=True, x=float(q[0]), y=float(q[1]), t=float(F['t'][k]),
                         e3=float(np.linalg.norm(e)), exy=float(np.linalg.norm(e[:2])), ez=float(e[2]),
                         est_e3=float(np.linalg.norm(ee)),
                         drift=float(np.linalg.norm(F['p_est'][k] - p[k])) if F['has_mocap'] else None))
    return rows


def rmse(F, mask=None):
    p, a, src = truth(F)
    w = F['air'] if mask is None else mask
    ep = p[w] - F['p_des'][w]
    ea = wrap(a[w])          # desired attitude is 0 (yaw setpoint 0)
    out = {k: float(np.sqrt(np.nanmean(v ** 2))) for k, v in
           zip(['p_x', 'p_y', 'p_z', 'psi', 'theta', 'phi'], [*ep.T, *ea.T])}
    out['src'] = src
    return out


def drift_stats(F):
    if not F['has_mocap']:
        return None
    w = F['air']
    e = np.linalg.norm(F['p_est'][w] - F['p'][w], axis=1)
    exy = np.linalg.norm(F['p_est'][w, :2] - F['p'][w, :2], axis=1)
    return dict(rms3=float(np.sqrt(np.nanmean(e ** 2))), max3=float(np.nanmax(e)),
                rmsxy=float(np.sqrt(np.nanmean(exy ** 2))), end3=float(e[np.isfinite(e)][-1]))


def hold_mask(F):
    """First continuous stretch where the setpoint is constant at the hover/hold point."""
    meta = F['meta']
    task = meta.get('task5') or meta.get('task')
    if task and 'hold_point' in task:
        h = np.all(np.abs(F['p_des'] - np.array(task['hold_point'])) < 1e-3, axis=1)
    elif task:
        h = np.abs(F['p_des'][:, 2] - task['z_hover']) < 1e-3
    else:   # lab 8 hover: setpoint at its max height
        zmax = np.nanmax(F['p_des'][:, 2])
        h = np.abs(F['p_des'][:, 2] - zmax) < 1e-3
    h &= F['on']
    if not h.any():
        return h
    a = np.flatnonzero(h)[0]
    b = a + (np.argmin(h[a:]) if not h[a:].all() else len(h) - a)
    m = np.zeros_like(h)
    m[a:b] = True
    if F['kind'] == 'release':   # only before the first release
        tr = release_index(F)
        if tr is not None:
            m[tr:] = False
    return m


def release_index(F):
    d = F['d']
    if 'ae483log.rel_phase' not in d:
        return None
    k = np.flatnonzero(d['ae483log.rel_phase'] > 0)
    return int(k[0]) if k.size else None


def best_window(F, h, W=10.):
    p = F['p'] if F['has_mocap'] else F['p_est']
    err = np.linalg.norm(p - F['p_des'], axis=1)
    th = F['t'][h]
    best = (np.inf, None)
    if th.size == 0 or th[-1] - th[0] < W:
        return np.nan, None
    for ts in th[th <= th[-1] - W][::5]:
        w = h & (F['t'] >= ts) & (F['t'] < ts + W)
        e = np.nanmax(err[w])
        if e < best[0]:
            best = (e, ts)
    return float(best[0]), best[1]


def release_stats(F):
    d = F['d']
    k0 = release_index(F)
    r = F['meta']['release']
    out = dict(cmd_deg=r['angle'], t_tilt=r['t_tilt'])
    if k0 is None:
        out['fired'] = False
        return out
    # Ground truth here is the mocap pose the drone received (ae483log.*_mocap, ~98 Hz, already in the
    # drone's frame). The laptop mocap log of these files ends 8-10 s before the drone log does.
    ph = d['ae483log.rel_phase']
    t = F['t']
    end = k0 + (np.argmin(ph[k0:] > 0) if not (ph[k0:] > 0).all() else len(ph) - k0)
    roll_rx = np.degrees(d['ae483log.phi_mocap'])
    pitch_rx = np.degrees(d['ae483log.theta_mocap'])
    roll_e = np.degrees(F['a_est'][:, 2])
    p_rx = np.column_stack([d[f'ae483log.p_{c}_mocap'] for c in 'xyz'])
    w12 = np.zeros(len(t), bool)
    w12[k0:end] = (ph[k0:end] >= 1) & (ph[k0:end] <= 2)
    sgn = np.sign(r['angle'])
    pk = float(np.max(sgn * roll_rx[w12]) * sgn) if w12.any() else np.nan
    pk_e = float(np.max(sgn * roll_e[w12]) * sgn) if w12.any() else np.nan
    # From the trigger to the start of the scripted landing (setpoint leaves the hold point), motors on
    hp = np.array(F['meta']['task']['hold_point'])
    at_hold = np.all(np.abs(F['p_des'] - hp) < 1e-3, axis=1)
    after_hold = np.flatnonzero(~at_hold[k0:])
    k_land = k0 + after_hold[0] if after_hold.size else len(t)
    win = np.zeros(len(t), bool)
    win[k0:k_land] = True
    win &= F['on']
    killed = bool(d['ae483log.rel_killed'][F['on']].max() > 0) if 'ae483log.rel_killed' in d else None
    on_idx = np.flatnonzero(F['on'])
    t_on_end = t[on_idx[-1]]
    land = np.flatnonzero(F['p_des'][:, 2] > 0)
    t_sp_end = t[land[-1]] if land.size else t_on_end
    z_min = float(np.min(p_rx[win, 2]))
    early = float(max(0., t_sp_end - t_on_end))
    # Outcome: crash if killed, or |roll| > 75, or it fell below 10 cm before the landing move
    crashed = bool(killed) or np.max(np.abs(roll_rx[win])) > 75 or z_min < 0.10
    out.update(fired=True, t_release=float(t[k0]), maneuver_s=float(t[end - 1] - t[k0]),
               tilt_phase_ms=float(w12.sum() * 10),
               peak_roll_deg=pk, peak_roll_est_deg=pk_e, tilt_err_deg=float(abs(pk - r['angle'])),
               max_abs_roll_deg=float(np.max(np.abs(roll_rx[win]))),
               max_abs_pitch_deg=float(np.max(np.abs(pitch_rx[win]))),
               drift_xy_cm=float(100 * np.max(np.linalg.norm(p_rx[win, :2] - hp[:2], axis=1))),
               z_min_m=z_min, killed=killed, motors_stopped_early_s=early,
               max_phase=int(ph.max()), crashed=crashed,
               max_mocap_age_ms=float(np.max(d['ae483log.mocap_age'][win]) * 2.))
    return out


# ---------------------------------------------------------------- run
flights = []
for rel, task, kind in FLIGHTS:
    print('loading', rel)
    flights.append(load(rel, task, kind))
byname = {Path(F['file']).name: F for F in flights}

res = {'flights': []}
for F in flights:
    meta = F['meta']
    task = meta.get('task5') or meta.get('task') or {}
    row = dict(file=F['file'], task=F['task'], kind=F['kind'],
               controller='custom LQR' if F['uc'] else 'default PID',
               observer='custom (mocap)' if F['uo'] else ('default EKF'),
               gains=meta.get('gains_filename') or ('gains.json' if F['uc'] else None),
               gains_created=meta.get('gains_created'),
               mocap_logged=F['has_mocap'],
               box=task.get('configuration') if task else None,
               t_motors=F['t_motors'], t_air=F['t_air'],
               max_tilt_deg=crash_check(F)[0], dip_below_8cm=crash_check(F)[1], t_dip=crash_check(F)[2],
               n_flip_frames=F.get('n_flip'), frame_shift=F.get('frame_shift'),
               vbat=meta.get('battery'))
    if F['vbat'] is not None and not row['vbat']:
        v = F['vbat']
        row['vbat'] = dict(vbat_before_takeoff=float(np.mean(v[~F['on']][:100])) if (~F['on']).any() else None,
                           vbat_min_flight=float(np.min(v[F['on']])) if F['on'].any() else None)
    if F['has_mocap']:
        row['mocap_nan_frac'] = F['mocap_nan_frac']
        row['mocap_max_gap_s'] = F['mocap_max_gap_s']
    P, th, td = path_of(F)
    if P is not None and F['kind'] == 'path':
        row['order'] = meta.get('path', {}).get('order', 'optimal')
        row['path'] = P.tolist()
        row['path_len'] = path_length(P)
        row['t_planned'] = planned_time(P, th, td, task.get('t_hold', 0.) if task else 0.)
        row['t_hover'], row['t_dropoff'] = th, td
        row['targets'] = target_errors(F)
    row['rmse'] = rmse(F)
    row['drift'] = drift_stats(F)
    if F['kind'] in ('hover', 'release') or (F['kind'] == 'path' and task):
        h = hold_mask(F)
        if h.any():
            row['hold_s'] = float(h.sum() * 0.01)
            row['hold_rmse'] = rmse(F, h)
            row['hold_best10_max_cm'] = 100 * best_window(F, h)[0]
            p, _, _ = truth(F)
            row['hold_max_cm'] = float(100 * np.nanmax(np.linalg.norm(p[h] - F['p_des'][h], axis=1)))
            row['sat_frac'] = float(((F['motors'][h] >= 65535).any(axis=1)).mean())
    if F['kind'] == 'release':
        row['release'] = release_stats(F)
    res['flights'].append(row)

# Planned path comparisons for each target set
sets = {}
for key, files in {'Set 1 (n=5, seed 11, +-0.5 m)': ('m2t1_set1_optimal.json', 'm2t1_set1_naive.json'),
                   'Set 2 (n=5, seed 12, +-0.5 m)': ('m2t1_set2_optimal.json', 'm2t1_set2_naive.json')}.items():
    o, n = byname[files[0]], byname[files[1]]
    po, pn = np.array(o['meta']['path']['path']), np.array(n['meta']['path']['path'])
    locs = np.array(o['meta']['path']['locations'])
    idx = lambda P: [int(np.argmin(np.linalg.norm(locs - q, axis=1))) + 1 for q in P[1:-1]]
    sets[key] = dict(
        opt_order=idx(po), naive_order=idx(pn),
        L_opt=path_length(po), L_naive=path_length(pn),
        T_plan_opt=planned_time(po, 1.5, 2.0), T_plan_naive=planned_time(pn, 1.5, 2.0),
        T_act_opt=o['t_air'], T_act_naive=n['t_air'],
        Tm_act_opt=o['t_motors'], Tm_act_naive=n['t_motors'])
res['sets'] = sets
# Milestone 1 set: naive (greedy) vs optimal, planned only (naive never flown)
from ae483.mytools import naive_path
locs1 = sample_locations(5, (-1., 1.), (-1., 1.), 0.2, np.zeros(2), 11)
pn1, _ = naive_path(np.zeros(2), locs1)
res['m1_set'] = dict(L_opt=path_length(M1_PATH), L_naive=path_length(pn1),
                     T_plan_opt=planned_time(M1_PATH, 1.5, 2.0), T_plan_naive=planned_time(pn1, 1.5, 2.0),
                     opt=M1_PATH.tolist(), naive=pn1.tolist())

json.dump(res, open(OUT / 'results.json', 'w'), indent=1, default=float)
print('wrote', OUT / 'results.json')


# ---------------------------------------------------------------- figures
def topdown(F, fname, title):
    p, _, src = truth(F)
    P, _, _ = path_of(F)
    w = F['air'] & (F['p_des'][:, 2] > 0.05)
    fig, ax = plt.subplots(figsize=(6.8, 6.4))
    ax.plot(F['p_des'][w, 0], F['p_des'][w, 1], '--', color=C_INK, lw=1.4, label='desired')
    ax.plot(p[w, 0], p[w, 1], color=C_BLUE, lw=1.6, label=f'actual ({src})')
    ax.plot(0, 0, 's', color=C_INK, ms=9, label='start / end')
    tg = P[1:-1]
    ax.plot(tg[:, 0], tg[:, 1], 'o', ms=11, mfc='white', mec=C_ORANGE, mew=2, label='targets')
    for i, q in enumerate(tg):
        ax.annotate(str(i + 1), q, xytext=(9, 7), textcoords='offset points', fontsize=12,
                    fontweight='bold', color=C_INK)
    ax.set_aspect('equal')
    ax.set_xlabel('p_x (m)')
    ax.set_ylabel('p_y (m)')
    ax.set_title(title, loc='left', fontsize=11)
    ax.legend(loc='upper left', bbox_to_anchor=(1.01, 1))
    fig.tight_layout()
    fig.savefig(OUT / fname, bbox_inches='tight')
    plt.close(fig)


res_by = {Path(r['file']).name: r for r in res['flights']}
# Representative mocap path flight: the best (lowest mean terminal error) path flight with mocap
mocap_paths = [r for r in res['flights'] if r['kind'] == 'path' and r['mocap_logged'] and r.get('targets')
               and all(t['reached'] for t in r['targets'])]
rep = min(mocap_paths, key=lambda r: np.mean([t['e3'] for t in r['targets']]))
REP = byname[Path(rep['file']).name]
res['representative'] = rep['file']

topdown(byname['m2t1_set1_optimal.json'], 'a_topdown_set1_optimal.png',
        'Set 1, optimized order (m2t1_set1_optimal.json)\nno mocap logged: "actual" is the onboard estimate')
topdown(byname['m2t1_set1_naive.json'], 'b_topdown_set1_naive.png',
        'Set 1, naive order (m2t1_set1_naive.json)\nno mocap logged: "actual" is the onboard estimate')
topdown(REP, 'a2_topdown_mocap_representative.png',
        f'Optimized order, mocap ground truth ({Path(REP["file"]).name})')

# c. 3D
p, _, src = truth(REP)
w = REP['air'] & (REP['p_des'][:, 2] > 0.05)
fig = plt.figure(figsize=(8, 6.5))
ax = fig.add_subplot(projection='3d')
ax.plot(*REP['p_des'][w].T, '--', color=C_INK, lw=1.3, label='desired')
ax.plot(*p[w].T, color=C_BLUE, lw=1.5, label=f'actual ({src})')
P, _, _ = path_of(REP)
ax.scatter(P[1:-1, 0], P[1:-1, 1], np.full(len(P) - 2, Z_DROP), s=60, facecolors='white', edgecolors=C_ORANGE,
           linewidths=2, label='targets (drop-off height)')
for i, q in enumerate(P[1:-1]):
    ax.text(q[0], q[1], Z_DROP - 0.06, str(i + 1), fontsize=11, fontweight='bold', color=C_INK)
ax.set_xlabel('p_x (m)')
ax.set_ylabel('p_y (m)')
ax.set_zlabel('p_z (m)')
ax.set_title(f'Desired vs actual, {Path(REP["file"]).name}', fontsize=11)
ax.legend(loc='upper left')
fig.tight_layout()
fig.savefig(OUT / 'c_3d_representative.png', bbox_inches='tight')
plt.close(fig)

# d. terminal error bars
tg = rep['targets']
fig, ax = plt.subplots(figsize=(7.5, 4.2))
x = np.arange(1, len(tg) + 1)
ax.bar(x - 0.19, [100 * t['e3'] for t in tg], width=0.36, color=C_BLUE, label='3D error')
ax.bar(x + 0.19, [100 * t['exy'] for t in tg], width=0.36, color=C_AQUA, hatch='//', edgecolor='white',
       label='horizontal error')
ax.axhline(3, color=C_INK, ls='--', lw=1.3, label='3 cm reference')
ax.set_xticks(x)
ax.set_xlabel('target (visit order)')
ax.set_ylabel('terminal error, mocap (cm)')
ax.set_title(f'Error at the end of each drop-off hold, {Path(REP["file"]).name}', loc='left', fontsize=11)
ax.legend(loc='upper left', bbox_to_anchor=(1.01, 1))
fig.tight_layout()
fig.savefig(OUT / 'd_terminal_error_representative.png', bbox_inches='tight')
plt.close(fig)

# e. optimized vs naive: path length and flight time (two panels, no dual axis)
labels = ['Set 1', 'Set 2']
S = list(sets.values())
fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 4.3))
x = np.arange(2)
a1.bar(x - 0.19, [s['L_opt'] for s in S], 0.36, color=C_BLUE, label='optimized (Held-Karp)')
a1.bar(x + 0.19, [s['L_naive'] for s in S], 0.36, color=C_ORANGE, hatch='//', edgecolor='white',
       label='naive (nearest neighbor)')
a1.set_xticks(x, labels)
a1.set_ylabel('planned horizontal path length (m)')
a1.set_title('Path length (naive = optimized reversed: 0% shorter)', loc='left')
for k, s in enumerate(S):
    a2.bar(k - 0.3, s['T_plan_opt'], 0.18, color=C_BLUE, alpha=0.45)
    a2.bar(k - 0.1, s['T_act_opt'], 0.18, color=C_BLUE)
    a2.bar(k + 0.1, s['T_plan_naive'], 0.18, color=C_ORANGE, alpha=0.45, hatch='//', edgecolor='white')
    a2.bar(k + 0.3, s['T_act_naive'], 0.18, color=C_ORANGE, hatch='//', edgecolor='white')
a2.set_xticks(x, labels)
a2.set_ylabel('flight time, takeoff to landing (s)')
a2.set_title('Flight time (light = planned, solid = flown)', loc='left')
a1.legend(loc='upper left', bbox_to_anchor=(0, -0.12), ncol=2)
fig.tight_layout()
fig.savefig(OUT / 'e_optimized_vs_naive.png', bbox_inches='tight')
plt.close(fig)

# f. position vs time
p, _, src = truth(REP)
t = REP['t']
w = REP['air'] & (REP['p_des'][:, 2] > 0.12)
fig, axs = plt.subplots(3, 1, figsize=(11, 7.5), sharex=True)
for k, (ax, c) in enumerate(zip(axs, 'xyz')):
    ax.plot(t[w], REP['p_des'][w, k], '--', color=C_INK, lw=1.3, label='desired')
    ax.plot(t[w], p[w, k], color=C_BLUE, lw=1.5, label=f'actual ({src})')
    ax.plot(t[w], REP['p_est'][w, k], ':', color=C_ORANGE, lw=1.4, label='onboard estimate')
    ax.set_ylabel(f'p_{c} (m)')
axs[0].legend(loc='upper left', bbox_to_anchor=(1.01, 1))
axs[-1].set_xlabel('time (s)')
axs[0].set_title(f'Position vs time, {Path(REP["file"]).name}', loc='left', fontsize=11)
fig.tight_layout()
fig.savefig(OUT / 'f_position_vs_time.png', bbox_inches='tight')
plt.close(fig)

# g. RMSE histograms over all mocap flights (whole airborne window)
mrows = [r for r in res['flights'] if r['mocap_logged']]
fig, axs = plt.subplots(2, 3, figsize=(12, 6.5))
for ax, k in zip(axs.flat, ['p_x', 'p_y', 'p_z', 'psi', 'theta', 'phi']):
    v = np.array([r['rmse'][k] for r in mrows])
    scale, unit = (100, 'cm') if k in ('p_x', 'p_y', 'p_z') else (180 / np.pi, 'deg')
    ax.hist(v * scale, bins=12, color=C_BLUE, edgecolor='white')
    ax.set_xlabel(f'RMSE {k} ({unit})')
    ax.set_ylabel('flights')
fig.suptitle(f'RMSE vs desired over the whole flight, {len(mrows)} flights with mocap', x=0.01, ha='left')
fig.tight_layout()
fig.savefig(OUT / 'g_rmse_histograms.png', bbox_inches='tight')
plt.close(fig)

json.dump(res, open(OUT / 'results.json', 'w'), indent=1, default=float)
print('representative:', rep['file'])

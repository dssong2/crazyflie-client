"""Quick check of a Milestone 3 Task 2 (hover) or Task 3 (path) flight, right after landing.

Usage (from project/milestone3):
    uv run python check_flight.py task2_hover_full_run1.json      # one flight
    uv run python check_flight.py task3_path_empty_run*.json      # several
    uv run python check_flight.py --status                        # progress on Tasks 2 and 3

For each flight it prints a short report and saves a quick-look plot to checks/<name>.png.
Ground truth is the laptop mocap log, synced and moved into the drone frame (same method
as milestone3_analysis.ipynb).
"""
import argparse
import json
import re
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from ae483.tools import load_hardware_data, resample_data_drone
from ae483.mytools import sync_data_mocap

HERE = Path(__file__).resolve().parent
TOL = 0.05            # hover: within 5 cm ...
WINDOW = 10.0         # ... for 10 s
TOL_T3 = 0.20         # task 3: fraction of targets within 20 cm
Z_DROP = 0.2
M_MAX = 65535
NEED_T2 = 2           # hovers per configuration
NEED_T3 = 5           # path flights
CONFIGS = ['empty', 'partial', 'full']

C_BLUE, C_ORANGE, C_INK, C_GRID, C_OK = '#2a78d6', '#eb6834', '#3d3d3a', '#e4e3df', '#d6f0e5'
plt.rcParams.update({'axes.grid': True, 'grid.color': C_GRID, 'axes.spines.top': False,
                     'axes.spines.right': False, 'legend.frameon': False, 'font.size': 10})


def load(fn):
    meta = json.load(open(fn))
    raw_d, raw_m, _ = load_hardware_data(fn)
    raw_d = {k: v for k, v in raw_d.items() if len(v['time']) > 0}
    d = resample_data_drone(raw_d, t_min_offset=0., t_max_offset=0.)
    t = d['time']
    F = dict(meta=meta, t=t, d=d)
    F['p_des'] = np.column_stack([d[f'ae483log.p_{c}_des'] for c in 'xyz'])
    F['p_est'] = np.column_stack([d[f'ae483log.p_{c}'] for c in 'xyz'])
    F['motors'] = np.column_stack([d[f'ae483log.m_{k}'] for k in range(1, 5)])
    if raw_m and len(raw_m.get('time', [])):
        m = sync_data_mocap(raw_m, t, F['p_est'][:, 2], do_transform=True,
                            t_min_offset=0., t_shift_rng=1., t_shift_res=0.05)
        F['p'] = np.column_stack([m['x'], m['y'], m['z']])
        F['truth'] = 'mocap'
        F['mocap_nan'] = float(np.mean(np.isnan(np.asarray(raw_m['z'], float))))
    else:
        F['p'], F['truth'], F['mocap_nan'] = F['p_est'], 'onboard estimate (NO MOCAP)', 1.
    on = np.flatnonzero(F['motors'].sum(axis=1) > 0)
    F['on'] = np.zeros(len(t), bool)
    if on.size:
        F['on'][on[0]:on[-1] + 1] = True
    return F


def hold_mask(F):
    task = F['meta'].get('task') or F['meta'].get('task5') or {}
    if 'hold_point' in task:
        h = np.all(np.abs(F['p_des'] - np.array(task['hold_point'])) < 1e-3, axis=1)
    else:
        h = np.abs(F['p_des'][:, 2] - task['z_hover']) < 1e-3
    h &= F['on']
    out = np.zeros_like(h)
    if h.any():
        a = np.flatnonzero(h)[0]
        b = a + (np.argmin(h[a:]) if not h[a:].all() else len(h) - a)
        out[a:b] = True
    return out


def best_window(F, h, err):
    t = F['t']
    th = t[h]
    if th.size == 0 or th[-1] - th[0] < WINDOW:
        return np.nan, None
    best = (np.inf, None)
    for ts in th[th <= th[-1] - WINDOW]:
        w = h & (t >= ts) & (t < ts + WINDOW)
        e = np.nanmax(err[w])
        if e < best[0]:
            best = (e, ts)
    return best


def target_errors(F):
    """Error at the end of the drop-off hold (setpoint at the target, z = 0.2 m), in visit order."""
    rows = []
    for q in np.asarray(F['meta']['path']['path'], float)[1:-1]:
        tgt = np.array([q[0], q[1], Z_DROP])
        at = np.flatnonzero(np.all(np.abs(F['p_des'] - tgt) < 1e-2, axis=1) & F['on'])
        if at.size == 0:
            rows.append(None)
            continue
        e = F['p'][at[-1]] - tgt
        rows.append((np.linalg.norm(e), np.linalg.norm(e[:2]), e[2]))
    return rows


def check(fn):
    F = load(fn)
    meta, t = F['meta'], F['t']
    task = meta.get('task') or meta.get('task5') or {}
    is_path = 'path' in meta
    err = np.linalg.norm(F['p'] - F['p_des'], axis=1)
    h = hold_mask(F)
    best_e, best_t = best_window(F, h, err)
    sat = (F['motors'][F['on']] >= M_MAX).any(axis=1).mean() if F['on'].any() else np.nan
    bat = meta.get('battery') or {}
    vb = bat.get('vbat_before_takeoff')
    ve = bat.get('vbat_end')
    flight_s = t[F['on']][-1] - t[F['on']][0] if F['on'].any() else 0.

    name = Path(fn).name
    print(f'\n=== {name}  ({task.get("configuration", "?")} box, {"path" if is_path else "hover"}) ===')
    print(f'  truth: {F["truth"]}' + (f', mocap missing {100 * F["mocap_nan"]:.1f}% of frames' if F['truth'] == 'mocap' else ''))
    print(f'  battery: {vb:.2f} V before, {ve:.2f} V after' if vb and ve else '  battery: not logged')
    print(f'  motors on {flight_s:.1f} s, any motor at 65535 {100 * sat:.0f}% of the time')
    warn = []
    if h.any():
        e = err[h]
        rms = np.sqrt(np.nanmean((F['p'][h] - F['p_des'][h]) ** 2, axis=0))
        print(f'  hold {h.sum() * 0.01:.1f} s: RMS 3D {100 * np.sqrt(np.nanmean(e ** 2)):.1f} cm '
              f'(x {100 * rms[0]:.1f}, y {100 * rms[1]:.1f}, z {100 * rms[2]:.1f}), max {100 * np.nanmax(e):.1f} cm')
        verdict = 'PASS' if best_e < TOL else 'FAIL'
        print(f'  best {WINDOW:.0f} s window: max error {100 * best_e:.1f} cm -> {verdict} (need < {100 * TOL:.0f} cm)')
    else:
        warn.append('no hold found in the setpoint - did the flight end early?')
    tg = None
    if is_path:
        tg = target_errors(F)
        hit = [r for r in tg if r is not None]
        print('  target  3D cm  horiz cm  z cm')
        for i, r in enumerate(tg):
            print(f'  {i + 1:>6}  ' + ('   not reached' if r is None else f'{100 * r[0]:5.1f}  {100 * r[1]:8.1f}  {100 * r[2]:+5.1f}'))
        if hit:
            e3 = np.array([r[0] for r in hit])
            print(f'  targets reached {len(hit)}/{len(tg)}, mean {100 * e3.mean():.1f} cm, max {100 * e3.max():.1f} cm, '
                  f'within 20 cm {np.mean(e3 <= TOL_T3):.0%}, within 5 cm {np.mean(e3 <= 0.05):.0%}')
        if len(hit) < len(tg):
            warn.append('not every target was reached')
    if F['truth'] != 'mocap':
        warn.append('no mocap logged - this flight cannot count')
    elif F['mocap_nan'] > 0.05:
        warn.append(f'mocap missing {100 * F["mocap_nan"]:.0f}% of frames')
    if vb and vb < 4.0:
        warn.append(f'started at {vb:.2f} V (below 4.0 V)')
    if sat > 0.3:
        warn.append('motors saturated a lot - check battery, props, and how the box sits')
    low = F['on'] & (F['p_des'][:, 2] > 0.15) & (F['p'][:, 2] < 0.08) & (t > t[F['on']][0] + 3.)
    if low.sum() > 30:
        warn.append(f'dropped below 8 cm for {low.sum() * 0.01:.1f} s while it should have been flying')
    for w in warn:
        print(f'  ! {w}')
    plot(F, name, h, best_t, err, tg)
    return dict(name=name, ok=(not warn or all('battery' in w or 'V' in w for w in warn)), best=best_e)


def plot(F, name, h, best_t, err, tg):
    t, w = F['t'], F['on']
    out = HERE / 'checks'
    out.mkdir(exist_ok=True)
    if 'path' in F['meta']:
        fig, (a1, a2) = plt.subplots(1, 2, figsize=(13, 5.5), gridspec_kw={'width_ratios': [1, 1.4]})
        a1.plot(F['p_des'][w, 0], F['p_des'][w, 1], '--', color=C_INK, lw=1.3, label='planned')
        a1.plot(F['p'][w, 0], F['p'][w, 1], color=C_BLUE, label=f'actual ({F["truth"]})')
        locs = np.asarray(F['meta']['path']['path'], float)[1:-1]
        a1.plot(locs[:, 0], locs[:, 1], 'o', ms=10, mfc='white', mec=C_ORANGE, mew=2, label='targets')
        for i, q in enumerate(locs):
            a1.annotate(str(i + 1), q, xytext=(7, 6), textcoords='offset points', fontweight='bold')
        a1.set_aspect('equal')
        a1.set_xlabel('x (m)')
        a1.set_ylabel('y (m)')
        a1.legend(loc='best', fontsize=9)
        ax = a2
    else:
        fig, ax = plt.subplots(figsize=(10, 4.5))
    if best_t is not None:
        ax.axvspan(best_t, best_t + WINDOW, color=C_OK, lw=0, label=f'best {WINDOW:.0f} s window')
    ax.plot(t[w], 100 * err[w], color=C_BLUE, label='3D error')
    ax.axhline(100 * TOL, color=C_INK, ls='--', lw=1.2, label='5 cm')
    ax.set_ylim(0, min(60, max(15, 100 * np.nanmax(err[w]) * 1.1)))
    ax.set_xlabel('time (s)')
    ax.set_ylabel('distance from setpoint (cm)')
    ax.legend(loc='upper right', fontsize=9)
    fig.suptitle(name, x=0.01, ha='left')
    fig.tight_layout()
    fig.savefig(out / name.replace('.json', '.png'), dpi=120)
    plt.close(fig)
    print(f'  plot: checks/{name.replace(".json", ".png")}')


def status():
    print('\n=== Milestone 3 progress ===')
    print(f'Task 2 (hover with box): need {NEED_T2} flights per configuration, each with a log')
    for c in CONFIGS:
        fs = sorted(HERE.glob(f'task2_hover_{c}_run*.json'))
        print(f'  {c:<8} {len(fs)}/{NEED_T2}  ' + ', '.join(f.name for f in fs))
    fs = sorted(HERE.glob('task3_path_*_run*.json'))
    print(f'Task 3 (path with box): {len(fs)}/{NEED_T3} flights  ' + ', '.join(f.name for f in fs))
    print('Then open milestone3_analysis.ipynb and Run All for the tables the milestone asks for.')


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('files', nargs='*')
    ap.add_argument('--status', action='store_true')
    a = ap.parse_args()
    for fn in a.files:
        check(fn)
    if a.status or not a.files:
        status()

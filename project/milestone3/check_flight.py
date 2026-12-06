"""Quick check of a Milestone 3 flight right after landing: Task 2 hover, Task 3 path,
safe test, or a tilt / release test (one report per maneuver).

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
    check_sync(F)
    return F


def check_sync(F):
    """Cross-check the laptop mocap (synced by fitting z) against the mocap the
    drone itself received (ae483log.p_*_mocap, already in the drone frame, no
    sync needed). The z fit can lock onto the wrong stretch of a short, low
    flight (safe_test_run1: 23 cm off). If they disagree, use the drone's copy."""
    F['sync_warning'] = None
    if F['truth'] != 'mocap':
        return
    d = F['d']
    cols = [f'ae483log.p_{c}_mocap' for c in 'xyz']
    have = [c in d for c in cols]
    w = F['on'] & (np.asarray(d.get(cols[2], np.zeros(len(F['t']))), float) != 0)
    if not w.any():
        return
    k = [i for i in range(3) if have[i]]
    onboard = np.column_stack([np.asarray(d[cols[i]], float) for i in k])
    off = np.nanmedian(np.linalg.norm(F['p'][w][:, k] - onboard[w], axis=1))
    if off <= 0.05:
        return
    if all(have):
        F['p'] = np.column_stack([np.asarray(d[c], float) for c in cols])
        F['truth'] = 'mocap as received by the drone'
        F['sync_warning'] = f'laptop mocap sync was {100 * off:.0f} cm off - using the mocap the drone received'
    else:
        F['sync_warning'] = f'laptop mocap sync looks {100 * off:.0f} cm off - treat the errors below with care'


def task_meta(meta):
    """Flight settings, whichever script wrote the file (safe_test_run1 used 'safe_test')."""
    return meta.get('task') or meta.get('task5') or meta.get('safe_test') or {}


def hold_mask(F):
    task = task_meta(F['meta'])
    if 'hold_point' in task:
        h = np.all(np.abs(F['p_des'] - np.array(task['hold_point'])) < 1e-3, axis=1)
    elif 'z_hover' in task:
        h = np.abs(F['p_des'][:, 2] - task['z_hover']) < 1e-3
    else:
        h = np.zeros(len(F['t']), bool)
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
        # End of the first stretch at the drop-off point (the hold). A later
        # pass through the same point (the climb after a _nikita touchdown)
        # must not count; for the other flights this is the same sample.
        brk = np.flatnonzero(np.diff(at) > 1)
        e = F['p'][at[brk[0]] if brk.size else at[-1]] - tgt
        rows.append((np.linalg.norm(e), np.linalg.norm(e[:2]), e[2]))
    return rows


def mocap_only_hover(meta, task, t_hold):
    """Score a hover from the mocap recording alone, for when the drone log
    stopped early. The setpoint is z_hover straight above the takeoff spot, so
    the error is the distance from that point (rotation of the frame does not
    matter). The hold starts when mocap first sees 85% of z_hover."""
    m = meta.get('mocap') or {}
    if not m.get('time'):
        print('  mocap-only check: no mocap recorded')
        return
    t = np.asarray(m['time'], float)
    P = np.column_stack([np.asarray(m[k], float) for k in 'xyz'])
    R = P - np.nanmedian(P[:100], axis=0)
    z_hover = task['z_hover']
    up = np.flatnonzero(R[:, 2] > 0.85 * z_hover)
    if up.size == 0:
        print('  mocap-only check: never reached the hover height')
        return
    ta = t[up[0]]
    err = np.linalg.norm(R - [0., 0., z_hover], axis=1)
    h = (t >= ta) & (t <= ta + t_hold)
    starts = t[h & (t <= ta + t_hold - WINDOW)]
    if starts.size == 0:
        print('  mocap-only check: hold shorter than the window')
        return
    best_e, best_s = min((np.nanmax(err[(t >= s) & (t < s + WINDOW)]), s) for s in starts)
    verdict = 'PASS' if best_e < TOL else 'FAIL'
    print(f'  mocap-only, full {t_hold:.0f} s hold: RMS {100 * np.sqrt(np.nanmean(err[h] ** 2)):.1f} cm, '
          f'max {100 * np.nanmax(err[h]):.1f} cm')
    print(f'  mocap-only best {WINDOW:.0f} s window (from {best_s - ta:.1f} s into hold): '
          f'max error {100 * best_e:.1f} cm -> {verdict} (need < {100 * TOL:.0f} cm)')


def maneuver_report(F):
    """One line per tilt / release (firmware rel_phase > 0): peak angle about the
    maneuver axis, horizontal drift and height dip (mocap), and how long until
    the drone was back within 5 cm of the setpoint horizontally."""
    d, t = F['d'], F['t']
    ph = np.asarray(d.get('ae483log.rel_phase', np.zeros(len(t))), float)
    rel = F['meta'].get('release') or {}
    axis = int(rel.get('axis', 0))
    ang = np.degrees(np.asarray(d['ae483log.phi' if axis == 0 else 'ae483log.theta'], float))
    target = float(rel.get('angle', np.nan))
    edges = np.flatnonzero(np.diff(np.r_[0, (ph > 0).astype(int), 0]))
    killed = np.asarray(d.get('ae483log.rel_killed', np.zeros(len(t))), float)
    if edges.size == 0:
        print('  no maneuver ran (rel_phase never left 0)')
        return
    windup = float(rel.get('windup_angle', 0.0))   # _nikita maneuver: leans back first
    wcol = f'  wind-up (target {-np.sign(target) * windup:+.0f})' if windup > 0 else ''
    print(f'  maneuver  peak {"roll" if axis == 0 else "pitch"} (target {target:+.0f})  drift  z dip  back <5 cm{wcol}')
    for k, (a, b) in enumerate(zip(edges[::2], edges[1::2])):
        w = (t >= t[a]) & (t <= t[b - 1] + 3.0)
        sgn = np.sign(target) if np.isfinite(target) and target != 0 else 1.
        peak = ang[w][np.argmax(sgn * ang[w])]
        e_xy = np.linalg.norm(F['p'][:, :2] - F['p_des'][:, :2], axis=1)
        dz = F['p'][w, 2] - F['p_des'][w, 2]
        after = np.flatnonzero(w & (t > t[np.nanargmax(np.where(w, e_xy, -1))]) & (e_xy < 0.05))
        back = f'{t[after[0]] - t[a]:.1f} s' if after.size else 'never'
        kill = '  KILLED' if np.nanmax(killed[w]) > 0 else ''
        wval = f'  {ang[w][np.argmin(sgn * ang[w])]:+21.1f} deg' if windup > 0 else ''
        print(f'  {k + 1:>8}  {peak:+18.1f} deg  {100 * np.nanmax(e_xy[w]):4.0f} cm  '
              f'{100 * np.nanmin(dz):+4.0f} cm  {back:>9}{wval}{kill}')


def yaw_report(F):
    """_nikita yaw shake: one line per shake (firmware yaw_phase > 0): heading
    range and peak yaw rate (drone log), horizontal drift and height dip
    (mocap), and how long until heading was back within 5 deg."""
    d, t = F['d'], F['t']
    ph = np.asarray(d.get('ae483log.yaw_phase', np.zeros(len(t))), float)
    psi = np.degrees(np.asarray(d['ae483log.psi'], float))
    wz = np.degrees(np.asarray(d.get('ae483log.w_z', np.full(len(t), np.nan)), float))
    amp = float((F['meta'].get('yaw') or {}).get('amp', np.nan))
    edges = np.flatnonzero(np.diff(np.r_[0, (ph > 0).astype(int), 0]))
    if edges.size == 0:
        print('  no yaw shake ran (yaw_phase never left 0)')
        return
    print(f'  shake  heading min..max (target +/-{amp:.0f})  peak rate  drift  z dip  heading back <5 deg')
    e_xy = np.linalg.norm(F['p'][:, :2] - F['p_des'][:, :2], axis=1)
    for k, (a, b) in enumerate(zip(edges[::2], edges[1::2])):
        w = (t >= t[a]) & (t <= t[b - 1] + 3.0)
        dz = F['p'][w, 2] - F['p_des'][w, 2]
        after = np.flatnonzero((t > t[b - 1]) & (np.abs(psi) < 5.0))
        back = f'{t[after[0]] - t[a]:.1f} s' if after.size else 'never'
        print(f'  {k + 1:>5}  {np.nanmin(psi[w]):+6.1f} .. {np.nanmax(psi[w]):+5.1f} deg {"":13s}'
              f'{np.nanmax(np.abs(wz[w])):5.0f} deg/s  {100 * np.nanmax(e_xy[w]):3.0f} cm  '
              f'{100 * np.nanmin(dz):+4.0f} cm  {back:>9}')


def check(fn):
    F = load(fn)
    meta, t = F['meta'], F['t']
    task = task_meta(meta)
    is_path = 'path' in meta
    is_maneuver = bool(meta.get('releases')) or bool(meta.get('shakes'))   # shakes: _nikita yaw test
    err = np.linalg.norm(F['p'] - F['p_des'], axis=1)
    h = hold_mask(F)
    best_e, best_t = best_window(F, h, err)
    sat = (F['motors'][F['on']] >= M_MAX).any(axis=1).mean() if F['on'].any() else np.nan
    bat = meta.get('battery') or {}
    vb = bat.get('vbat_before_takeoff')
    ve = bat.get('vbat_end')
    flight_s = t[F['on']][-1] - t[F['on']][0] if F['on'].any() else 0.

    name = Path(fn).name
    kind = 'path' if is_path else task.get('flight', 'hover').replace('_', ' ') if is_maneuver else 'hover'
    print(f'\n=== {name}  ({task.get("configuration", "?")} box, {kind}) ===')
    print(f'  truth: {F["truth"]}' + (f', mocap missing {100 * F["mocap_nan"]:.1f}% of frames' if F['truth'] == 'mocap' else ''))
    print(f'  battery: {vb:.2f} V before, {ve:.2f} V after' if vb and ve else '  battery: not logged')
    print(f'  motors on {flight_s:.1f} s, any motor at 65535 {100 * sat:.0f}% of the time' if F['on'].any()
          else '  motors never started')
    warn = [F['sync_warning']] if F['sync_warning'] else []
    if h.any():
        e = err[h]
        rms = np.sqrt(np.nanmean((F['p'][h] - F['p_des'][h]) ** 2, axis=0))
        print(f'  hold {h.sum() * 0.01:.1f} s: RMS 3D {100 * np.sqrt(np.nanmean(e ** 2)):.1f} cm '
              f'(x {100 * rms[0]:.1f}, y {100 * rms[1]:.1f}, z {100 * rms[2]:.1f}), max {100 * np.nanmax(e):.1f} cm')
        if is_maneuver and not is_path:   # path + tilts: the tilts happen at the targets, not in the hold
            print(f'  (maneuver flight: the {WINDOW:.0f} s hover check does not apply)')
        elif np.isnan(best_e):
            print(f'  best {WINDOW:.0f} s window: hold shorter than {WINDOW:.0f} s -> no verdict')
        else:
            verdict = 'PASS' if best_e < TOL else 'FAIL'
            print(f'  best {WINDOW:.0f} s window: max error {100 * best_e:.1f} cm -> {verdict} (need < {100 * TOL:.0f} cm)')
        t_hold = task.get('t_hold')
        if not is_path and t_hold and h.sum() * 0.01 < t_hold - 0.5:
            warn.append(f'drone log stopped {h.sum() * 0.01:.1f} s into the {t_hold:.0f} s hold (radio log stalled)')
            mocap_only_hover(meta, task, t_hold)
    else:
        warn.append('no hold found in the setpoint - did the flight end early?')
    if meta.get('touchdowns'):
        td = meta['touchdowns']
        def td_desc(x):
            d = f"target {x['target']}"
            if 'psi_before_restart' in x:
                d += f" heading {x['psi_before_restart']:+.1f} deg"
            if x.get('lift_tilt_max') is not None:
                d += f" tilt {x['lift_tilt_max']:.0f} deg"
            if x.get('tilt_recovered'):
                d += ' (cut+reset)'
            return d
        print(f'  drops: {len(td)} (' + ', '.join(td_desc(x) for x in td) + ')')
    if meta.get('shakes'):
        yaw_report(F)
    elif is_maneuver:
        maneuver_report(F)
    if task.get('abort_reason'):
        warn.append(f'script aborted: {task["abort_reason"]}')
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
    if not F['truth'].startswith('mocap'):
        warn.append('no mocap logged - this flight cannot count')
    elif F['mocap_nan'] > 0.05:
        warn.append(f'mocap missing {100 * F["mocap_nan"]:.0f}% of frames')
    if vb and vb < 4.0:
        warn.append(f'started at {vb:.2f} V (below 4.0 V)')
    if sat > 0.3:
        warn.append('motors saturated a lot - check battery, props, and how the box sits')
    t_on = t[F['on']][0] if F['on'].any() else np.inf
    low = F['on'] & (F['p_des'][:, 2] > 0.15) & (F['p'][:, 2] < 0.08) & (t > t_on + 3.)
    if low.sum() > 30:
        warn.append(f'dropped below 8 cm for {low.sum() * 0.01:.1f} s while it should have been flying')
    for w in warn:
        print(f'  ! {w}')
    if F['on'].any():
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

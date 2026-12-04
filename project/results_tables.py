"""Print the markdown tables for the report from results_figures/results.json.
Run after results_analysis.py:  uv run python project/results_tables.py > project/results_figures/tables.md
"""
import json
from pathlib import Path
import numpy as np

R = json.load(open(Path(__file__).resolve().parent / 'results_figures' / 'results.json'))
F = R['flights']
name = lambda r: Path(r['file']).name.replace('.json', '')
D = np.degrees


def table(head, rows):
    print('| ' + ' | '.join(head) + ' |')
    print('|' + '|'.join(['---'] * len(head)) + '|')
    for r in rows:
        print('| ' + ' | '.join(str(x) for x in r) + ' |')
    print()


def rmse_row(q, deg=True):
    return [f"{q['p_x']:.3f}", f"{q['p_y']:.3f}", f"{q['p_z']:.3f}",
            *(f"{D(q[k]):.1f}" for k in ['psi', 'theta', 'phi'])]


print('### Terminal error per target (mocap unless noted)\n')
rows, summ = [], []
for r in F:
    if not r.get('targets'):
        continue
    src = r['rmse']['src']
    reached = [t for t in r['targets'] if t['reached']]
    for t in r['targets']:
        if t['reached']:
            rows.append([name(r), t['target'], f"({t['x']:+.2f}, {t['y']:+.2f})", f"{100*t['e3']:.1f}",
                         f"{100*t['exy']:.1f}", f"{100*t['ez']:+.1f}",
                         f"{100*t['drift']:.1f}" if t['drift'] is not None else '–', src])
        else:
            rows.append([name(r), t['target'], '–', 'not reached', '', '', '', src])
    if reached:
        e = np.array([t['e3'] for t in reached]) * 100
        exy = np.array([t['exy'] for t in reached]) * 100
        summ.append([name(r), src, f"{len(reached)}/{len(r['targets'])}", f"{e.mean():.1f}", f"{e.min():.1f}",
                     f"{e.max():.1f}", f"{np.mean(e <= 3):.0%}", f"{np.mean(e <= 5):.0%}",
                     f"{exy.mean():.1f}", f"{np.mean(exy <= 3):.0%}", f"{np.mean(exy <= 5):.0%}"])
table(['flight', 'target #', 'target (x, y) m', '3D err cm', 'horiz err cm', 'z err cm', 'est–mocap cm', 'truth'], rows)
print('### Terminal error summary per flight\n')
table(['flight', 'truth', 'reached', 'mean 3D', 'min 3D', 'max 3D', '≤3 cm (3D)', '≤5 cm (3D)', 'mean horiz',
       '≤3 cm (horiz)', '≤5 cm (horiz)'], summ)
# overall pooled
for label, cond in [('all mocap path flights', lambda r: r['mocap_logged']),
                    ('default PID, mocap', lambda r: r['mocap_logged'] and r['controller'] == 'default PID'),
                    ('custom LQR, mocap', lambda r: r['mocap_logged'] and r['controller'] == 'custom LQR'),
                    ('M2 T1 (onboard estimate only)', lambda r: not r['mocap_logged'])]:
    e = np.array([t['e3'] for r in F if r.get('targets') and cond(r) for t in r['targets'] if t['reached']]) * 100
    h = np.array([t['exy'] for r in F if r.get('targets') and cond(r) for t in r['targets'] if t['reached']]) * 100
    if e.size:
        print(f"- **{label}**: {e.size} target visits, 3D mean {e.mean():.1f} cm, min {e.min():.1f}, max {e.max():.1f}, "
              f"≤3 cm {np.mean(e<=3):.0%}, ≤5 cm {np.mean(e<=5):.0%}; horizontal mean {h.mean():.1f} cm, "
              f"≤3 cm {np.mean(h<=3):.0%}, ≤5 cm {np.mean(h<=5):.0%}")
print()

print('### RMSE vs desired, whole flight (m for position, deg for angles; desired attitude = 0)\n')
rows, acc = [], {'mocap': [], 'onboard estimate': []}
for r in F:
    if r['file'].endswith('flight_task4_mile1.json') or r['t_air'] < 5:
        continue
    q = r['rmse']
    rows.append([name(r), r['controller'] + ' / ' + r['observer'], q['src'], f"{r['t_air']:.1f}", *rmse_row(q)])
    acc[q['src']].append([q[k] for k in ['p_x', 'p_y', 'p_z', 'psi', 'theta', 'phi']])
for src, a in acc.items():
    a = np.array(a)
    m = a.mean(axis=0)
    rows.append([f'**average ({len(a)} flights)**', '', src, '', f"{m[0]:.3f}", f"{m[1]:.3f}", f"{m[2]:.3f}",
                 *(f"{D(x):.1f}" for x in m[3:])])
table(['flight', 'controller / observer', 'truth', 'airborne s', 'p_x', 'p_y', 'p_z', 'ψ°', 'θ°', 'φ°'], rows)

print('### Onboard estimate vs mocap (airborne)\n')
rows = []
for r in F:
    if r['drift'] and not r['file'].endswith('flight_task4_mile1.json'):
        d = r['drift']
        rows.append([name(r), r['observer'], f"{100*d['rmsxy']:.1f}", f"{100*d['rms3']:.1f}", f"{100*d['max3']:.1f}",
                     f"{100*d['end3']:.1f}"])
table(['flight', 'observer', 'RMS horiz cm', 'RMS 3D cm', 'max 3D cm', 'at landing cm'], rows)

print('### Hover / hold RMSE (truth = mocap; hold = first stretch at the hover setpoint; release tests: before trigger)\n')
rows = []
for r in F:
    if 'hold_rmse' not in r:
        continue
    q = r['hold_rmse']
    b = r['hold_best10_max_cm']
    rows.append([name(r), r['box'] or 'no box', r['controller'] + ' / ' + r['observer'], f"{r['hold_s']:.1f}",
                 *rmse_row(q), f"{r['hold_max_cm']:.1f}", '–' if not np.isfinite(b) else f"{b:.1f}",
                 f"{100*r['sat_frac']:.0f}%", (f"{r['vbat']['vbat_before_takeoff']:.2f}" if r.get('vbat') and r['vbat'].get('vbat_before_takeoff') else '–')])
table(['flight', 'box', 'controller / observer', 'hold s', 'p_x', 'p_y', 'p_z', 'ψ°', 'θ°', 'φ°', 'max 3D err cm',
       'best-10 s max cm', 'motor sat', 'V before'], rows)

print('### Release tests (truth = mocap pose received by the drone)\n')
rows = []
for r in F:
    if 'release' not in r:
        continue
    x = r['release']
    rows.append([name(r), f"{x['cmd_deg']:+.0f}", f"{x['t_tilt']}", f"{x['tilt_phase_ms']:.0f}", f"{x['peak_roll_deg']:+.1f}",
                 f"{x['peak_roll_est_deg']:+.1f}", f"{x['tilt_err_deg']:.1f}", f"{x['max_abs_roll_deg']:.1f}",
                 f"{x['max_abs_pitch_deg']:.1f}", f"{x['drift_xy_cm']:.1f}", f"{x['z_min_m']:.2f}",
                 x['max_phase'], {None: 'not logged', True: 'yes', False: 'no'}[x['killed']],
                 'yes' if x['crashed'] else 'no', f"{r['vbat']['vbat_before_takeoff']:.2f}"])
table(['run', 'cmd roll°', 't_tilt s', 'tilt phase ms', 'achieved roll° (mocap)', 'achieved (est)', '|err|°',
       'max |roll|° after', 'max |pitch|°', 'max xy drift cm', 'min z m', 'last phase', 'kill switch', 'crash/ground', 'V before'], rows)

print('### Inventory raw\n')
rows = []
for r in F:
    rows.append([name(r), r['task'], r['controller'], r['observer'], r['gains'] or '–', (r['gains_created'] or '–')[:16],
                 'yes' if r['mocap_logged'] else 'NO', r['box'] or 'none', r.get('order', '–'), f"{r['t_air']:.1f}",
                 f"{r['max_tilt_deg']:.0f}", 'yes @%.1fs' % r['t_dip'] if r['dip_below_8cm'] else 'no',
                 r.get('n_flip_frames'), f"{100*r.get('mocap_nan_frac', 0):.1f}%" if r['mocap_logged'] else '–',
                 f"{r.get('mocap_max_gap_s', 0):.2f}" if r['mocap_logged'] else '–'])
table(['flight', 'task', 'ctrl', 'obs', 'gains', 'gains written', 'mocap', 'box', 'order', 'airborne s', 'max tilt°',
       'dropped <8 cm', 'flip frames', 'mocap NaN', 'longest gap s'], rows)

print('### Path sets\n')
for k, s in R['sets'].items():
    print(k, json.dumps({a: (round(b, 3) if isinstance(b, float) else b) for a, b in s.items()}))
print('M1 set', {a: round(b, 3) for a, b in R['m1_set'].items() if not isinstance(b, list)})

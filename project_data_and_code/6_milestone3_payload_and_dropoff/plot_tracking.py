"""3D tracking plots for any flight log: where the drone actually went (mocap,
synced the same way as check_flight.py) against where it was told to go.

    uv run python plot_tracking.py task5_path_empty_run1.json [more.json ...]

Saves checks/<name>_tracking.png with:
  - the flight in 3D (setpoint dashed, mocap solid, targets as squares)
  - the same from above (x-y)
  - x, y and z over time, setpoint against mocap
  - 3D tracking error over time with the 5 cm line, tilts shaded
and prints the error statistics behind it: for the whole flight, and (when the
flight has tilts) without the tilts and their recovery. A tilt window runs from
the start of the tilt until the setpoint next moves or 4 s have passed,
whichever is first (the slowest recovery so far took 2.7 s).
"""
import argparse
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from check_flight import C_BLUE, C_GRID, C_INK, C_ORANGE, HERE, Z_DROP, load

C_DES = '#8a8984'     # setpoint: recessive gray, so the flown path reads first
C_TILT = '#fbe3d8'    # light orange band behind tilts
RECOVERY_MAX = 4.0    # s, longest tilt + recovery window


def tilt_mask(F):
    """True from the start of each tilt (firmware rel_phase > 0) until the
    setpoint next moves or RECOVERY_MAX has passed."""
    t, pd = F['t'], F['p_des']
    ph = np.asarray(F['d'].get('ae483log.rel_phase', np.zeros(len(t))), float)
    starts = np.flatnonzero(np.diff(np.r_[0, (ph > 0).astype(int)]) == 1)
    mask = np.zeros(len(t), bool)
    for a in starts:
        moved = np.flatnonzero(np.any(np.abs(pd[a:] - pd[a]) > 1e-3, axis=1))
        b = a + moved[0] if moved.size else len(t)
        b = min(b, np.searchsorted(t, t[a] + RECOVERY_MAX))
        mask[a:b] = True
    return mask


def spans(t, mask):
    e = np.flatnonzero(np.diff(np.r_[0, mask.astype(int), 0]))
    return [(t[a], t[b - 1]) for a, b in zip(e[::2], e[1::2])]


def stats(p, pd, err):
    ok = np.isfinite(err)
    return dict(rms=np.sqrt(np.nanmean(err ** 2)), med=np.nanmedian(err), under5=np.mean(err[ok] < 0.05),
                p95=np.nanpercentile(err, 95), max=np.nanmax(err),
                axis=np.sqrt(np.nanmean((p - pd) ** 2, axis=0)))


def plot(fn):
    F = load(fn)
    on = F['on']
    t = F['t'][on] - F['t'][on][0]
    p, pd = F['p'][on], F['p_des'][on]
    err = np.linalg.norm(p - pd, axis=1)
    ok = np.isfinite(err)
    t0 = F['t'][on][0]
    tm = tilt_mask(F)[on]
    tilts = spans(t, tm)
    S_all = stats(p, pd, err)
    S_ex = stats(p[~tm], pd[~tm], err[~tm]) if tm.any() else None
    targets = (np.asarray(F['meta']['path']['path'], float)[1:-1] if 'path' in F['meta'] else None)
    name = Path(fn).stem

    fig = plt.figure(figsize=(15, 10), constrained_layout=True)
    gs = fig.add_gridspec(4, 2, width_ratios=[1.15, 1], wspace=0.08)

    # 3D view
    ax3 = fig.add_subplot(gs[0:3, 0], projection='3d')
    ax3.plot(*pd.T, '--', color=C_DES, lw=1.5, label='setpoint')
    ax3.plot(*p.T, color=C_BLUE, lw=2, label='drone (mocap)')
    if targets is not None:
        ax3.scatter(targets[:, 0], targets[:, 1], np.full(len(targets), Z_DROP), marker='s', s=60,
                    color=C_ORANGE, edgecolor='white', linewidth=1.5, depthshade=False, label='targets', zorder=5)
        for i, (x, y) in enumerate(targets):
            ax3.text(x, y, Z_DROP + 0.05, str(i + 1), color=C_INK, fontsize=10, ha='center')
    ax3.set_xlabel('x (m)'), ax3.set_ylabel('y (m)')
    ax3.set_zlabel('z (m)', labelpad=2)
    ax3.set_box_aspect(None, zoom=0.9)
    rng = np.nanmax(np.ptp(np.vstack([p[ok], pd]), axis=0))
    mid = (np.nanmax(pd, 0) + np.nanmin(pd, 0)) / 2
    for setlim, m in zip([ax3.set_xlim, ax3.set_ylim], mid[:2]):
        setlim(m - rng / 2 - 0.1, m + rng / 2 + 0.1)
    ax3.set_zlim(0, max(0.7, np.nanmax(p[:, 2]) + 0.05))
    ax3.view_init(elev=24, azim=-58)
    ax3.legend(loc='upper left')
    ax3.set_title('Flight in 3D', loc='left', color=C_INK)

    # Top view
    axt = fig.add_subplot(gs[3, 0])
    axt.plot(pd[:, 0], pd[:, 1], '--', color=C_DES, lw=1.5)
    axt.plot(p[:, 0], p[:, 1], color=C_BLUE, lw=2)
    if targets is not None:
        axt.scatter(*targets.T, marker='s', s=50, color=C_ORANGE, edgecolor='white', linewidth=1.5, zorder=5)
    axt.set_aspect('equal', adjustable='box')
    axt.set_xlabel('x (m)'), axt.set_ylabel('y (m)')
    axt.set_title('From above', loc='left', color=C_INK)

    # x, y, z over time, then the 3D error
    axes = [fig.add_subplot(gs[i, 1]) for i in range(4)]
    for i, (ax, c) in enumerate(zip(axes[:3], 'xyz')):
        for a, b in tilts:
            ax.axvspan(a, b, color=C_TILT, lw=0)
        ax.plot(t, pd[:, i], '--', color=C_DES, lw=1.5, label='setpoint')
        ax.plot(t, p[:, i], color=C_BLUE, lw=2, label='drone (mocap)')
        ax.set_ylabel(f'{c} (m)')
        ax.tick_params(labelbottom=False)
    axes[0].legend(loc='upper right', ncol=2)
    axes[0].set_title('Position over time' + ('  (orange bands: tilt + recovery)' if tilts else ''),
                      loc='left', color=C_INK)
    ax = axes[3]
    for a, b in tilts:
        ax.axvspan(a, b, color=C_TILT, lw=0)
    ax.plot(t, 100 * err, color=C_BLUE, lw=2)
    ax.axhline(5, color=C_INK, lw=1, ls=':')
    ax.text(t[0], 5.3, ' 5 cm', color=C_INK, ha='left', va='bottom', fontsize=9)
    ax.set_ylim(0, max(10, np.nanpercentile(100 * err, 99.5) * 1.1))
    ax.set_ylabel('3D error (cm)')
    ax.set_xlabel('time since motors on (s)')
    title = (f'3D error, whole flight: RMS {100 * S_all["rms"]:.1f} cm, under 5 cm {S_all["under5"]:.0%} of the time')
    if S_ex:
        title += (f'\nwithout tilts + recovery: RMS {100 * S_ex["rms"]:.1f} cm, '
                  f'under 5 cm {S_ex["under5"]:.0%} of the time')
    ax.set_title(title, loc='left', color=C_INK)
    for a in axes[1:]:
        a.sharex(axes[0])

    fig.suptitle(f'{name}: 3D tracking', x=0.01, ha='left', fontsize=13, color=C_INK)
    out = HERE / 'checks' / f'{name}_tracking.png'
    out.parent.mkdir(exist_ok=True)
    fig.savefig(out, dpi=130)
    plt.close(fig)

    print(f'{name} -> {out.relative_to(HERE)}')
    rows = [('whole flight', S_all, t[-1] - t[0])]
    if S_ex:
        rows.append(('without tilts + recovery', S_ex, (~tm).sum() * 0.01))
    print(f'  {"":26s} {"time":>6s} {"RMS 3D":>7s} {"x":>5s} {"y":>5s} {"z":>5s} {"median":>7s} {"95th":>6s} {"max":>6s} {"<5 cm":>6s}')
    for label, S, T in rows:
        ax_ = 100 * S['axis']
        print(f'  {label:26s} {T:5.0f}s {100 * S["rms"]:6.1f}  {ax_[0]:5.1f} {ax_[1]:5.1f} {ax_[2]:5.1f} '
              f'{100 * S["med"]:6.1f}  {100 * S["p95"]:5.1f}  {100 * S["max"]:5.1f}  {S["under5"]:5.0%}')


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('logs', nargs='+')
    for fn in ap.parse_args().logs:
        plot(fn)

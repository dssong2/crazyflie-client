"""Motor strength test (Nikita). The motors spin, but the drone does NOT fly:
nothing here sends setpoints, the motors are driven directly through the
firmware's motorPowerSet parameters, one at a time, at a fixed power.

    uv run python motor_test_nikita.py scale [--power 30 50] [--max-spin 10]
    uv run python motor_test_nikita.py vibration
    uv run python motor_test_nikita.py logs

scale      Thrust of each motor at the same power, read off a kitchen scale.
           The flight logs cannot do this: motor 3 works hardest and motor 1
           least in nearly every flight, but that is either a weaker motor 3
           or the box's weight sitting toward motor 3. Equal power on the
           ground separates the two. Setup:
             1. Stand the drone UPRIGHT on something tall and narrow (a cup or
                a roll of tape, 5+ cm) on the scale, so the props are clear and
                the downwash is not blowing straight onto the scale pan.
             2. Zero (tare) the scale with the drone on it, battery in.
             3. Each motor spins in turn; while it spins, type what the scale
                reads (it drops, so e.g. -3.4) and press Enter. It stops at
                once, or after --max-spin seconds if you don't type.
           Every motor is spun twice, in the order 1 2 3 4 4 3 2 1, so the
           battery draining during the test does not favour any motor.
           Downwash on the pan makes all readings a bit low, the same way for
           every motor, so compare motors with each other, not with a spec.

vibration  The firmware's built-in propeller test (the same one cfclient
           runs): spins each motor briefly and measures how much the drone
           shakes. A chipped or bent prop, or a worn bearing, shows up as one
           motor shaking much more than the others. Drone flat on a table.

logs       No radio: the average command of each motor in every hover in the
           flight logs in this folder (what the table above came from).

Battery sag while each motor spins is also recorded: at the same power, a
motor that draws much more or much less current than the others is suspect.

SAFETY: props spin. Keep fingers and loose things clear and do not hold the
drone. Ctrl-C stops all motors. If the radio link drops while a motor spins,
the motor keeps spinning: pull the battery.
"""

import argparse
import json
import os
import re
import threading
import time

import numpy as np

URI = 'radio://0/15/2M/E7E7E7E7E7'
ORDER = [1, 2, 3, 4, 4, 3, 2, 1]   # ABBA: cancels the battery draining during the test
MAX_POWER = 60                      # %, one motor never lifts the drone at this

ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
ap.add_argument('mode', choices=['scale', 'vibration', 'logs'])
ap.add_argument('--power', type=float, nargs='+', default=[30.0, 50.0],
                help=f'motor power(s) to test, percent of full (max {MAX_POWER})')
ap.add_argument('--max-spin', type=float, default=10.0, help='s, longest a motor spins if you do not type')
ap.add_argument('--uri', default=URI)
args = ap.parse_args()


def next_filename():
    existing = [int(m.group(1)) for f in os.listdir('.')
                if (m := re.fullmatch(r'motor_test_nikita_run(\d+)\.json', f))]
    return f'motor_test_nikita_run{max(existing, default=0) + 1}.json'


# ---------------------------------------------------------------- logs mode
def logs_mode():
    print('Average motor command in hover (motors on, above 12 cm, no maneuver running):\n')
    print(f'{"file":34s}   m1     m2     m3     m4   highest  lowest')
    count = np.zeros(4)
    for f in sorted(os.listdir('.')):
        if not f.endswith('.json') or f.startswith(('gains', 'motor_test')):
            continue
        try:
            d = json.load(open(f)).get('drone', {})
        except Exception:
            continue
        keys = [f'ae483log.m_{i}' for i in range(1, 5)]
        if not all(k in d for k in keys):
            continue
        cols = {k: np.asarray(d[k]['data'], float) for k in keys}
        for k in ('ae483log.p_z', 'ae483log.rel_phase', 'ae483log.yaw_phase'):
            if k in d:
                cols[k] = np.asarray(d[k]['data'], float)
        n = min(len(v) for v in cols.values())
        M = np.array([cols[k][:n] for k in keys])
        z = cols.get('ae483log.p_z', np.ones(n))[:n]
        ph = cols.get('ae483log.rel_phase', np.zeros(n))[:n] + cols.get('ae483log.yaw_phase', np.zeros(n))[:n]
        ok = (M.min(axis=0) > 15000) & (ph == 0) & (z > 0.12)
        if ok.sum() < 200:
            continue
        mm = M[:, ok].mean(axis=1)
        count[np.argmax(mm)] += 1
        print(f'{f:34s} ' + ' '.join(f'{v / 1e3:5.1f}k' for v in mm) +
              f'   m{np.argmax(mm) + 1}       m{np.argmin(mm) + 1}')
    print('\nTimes each motor worked hardest: ' + ', '.join(f'm{i + 1} {int(c)}' for i, c in enumerate(count)))
    print('A motor that always works hardest is either weaker, or has the payload over it. '
          'The scale test tells which.')


if args.mode == 'logs':
    logs_mode()
    raise SystemExit

# ---------------------------------------------------------------- radio modes
import cflib.crtp  # noqa: E402
from cflib.crazyflie import Crazyflie  # noqa: E402
from cflib.crazyflie.log import LogConfig  # noqa: E402
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie  # noqa: E402

for p in args.power:
    if not 5 <= p <= MAX_POWER:
        raise SystemExit(f'--power must be between 5 and {MAX_POWER} percent')

log = {'time': [], 'vbat': [], 'm1': [], 'm2': [], 'm3': [], 'm4': []}


def on_log(timestamp, data, logconf):
    log['time'].append(time.time())
    log['vbat'].append(data.get('pm.vbat', np.nan))
    for i in range(1, 5):
        log[f'm{i}'].append(data.get(f'motor.m{i}', np.nan))


def set_param(cf, name, value):
    cf.param.set_value(name, str(value))


def all_off(cf):
    for i in range(1, 5):
        set_param(cf, f'motorPowerSet.m{i}', 0)
    set_param(cf, 'motorPowerSet.enable', 0)


def vbat_between(t0, t1):
    t = np.asarray(log['time'])
    v = np.asarray(log['vbat'], float)
    w = (t >= t0) & (t <= t1)
    return float(np.nanmedian(v[w])) if w.any() else float('nan')


def read_number(prompt, stop_event):
    """Ask for a number while a motor spins; returns None on a blank line."""
    while True:
        s = input(prompt).strip()
        if stop_event.is_set():
            print('  (the motor had already stopped after --max-spin; using what you typed)')
        if not s:
            return None
        try:
            return float(s)
        except ValueError:
            print('  type a number in grams, e.g. -3.4 (or just Enter to skip)')


def scale_mode(cf):
    print('\nScale test. Drone UPRIGHT on a tall narrow stand on the scale, props clear, not held.')
    input('Zero (tare) the scale with the drone on it, then press Enter... ')
    if input("Props clear and hands away? Type 'go' to start: ").strip().lower() != 'go':
        raise SystemExit('Not started.')
    results = []
    set_param(cf, 'motorPowerSet.enable', 0)
    for i in range(1, 5):
        set_param(cf, f'motorPowerSet.m{i}', 0)
    set_param(cf, 'motorPowerSet.enable', 1)
    for power in args.power:
        ratio = int(round(power / 100 * 65535))
        print(f'\n--- {power:.0f}% power ---')
        for motor in ORDER:
            t_idle = time.time()
            time.sleep(1.0)       # idle voltage before this spin
            stop = threading.Event()

            def watchdog(m=motor, ev=stop):
                if not ev.wait(args.max_spin):
                    set_param(cf, f'motorPowerSet.m{m}', 0)
                    ev.set()
                    print(f'\n  motor {m} stopped after {args.max_spin:.0f} s - type the reading you saw')

            t_on = time.time()
            set_param(cf, f'motorPowerSet.m{motor}', ratio)
            threading.Thread(target=watchdog, daemon=True).start()
            grams = read_number(f'  motor {motor} spinning - scale reading (g): ', stop)
            stop.set()
            set_param(cf, f'motorPowerSet.m{motor}', 0)
            t_off = time.time()
            v_idle = vbat_between(t_idle, t_on)
            v_load = vbat_between(t_on + 0.7, t_off)   # skip the spin-up
            results.append({'power': power, 'motor': motor, 'grams': grams,
                            'thrust_g': None if grams is None else abs(grams),
                            'vbat_idle': v_idle, 'vbat_load': v_load, 'sag': v_idle - v_load,
                            't_on': t_on, 't_off': t_off})
            time.sleep(0.5)
    all_off(cf)

    print('\n=== Results (thrust = scale drop, average of the two spins) ===')
    for power in args.power:
        rows = []
        for motor in range(1, 5):
            r = [x for x in results if x['power'] == power and x['motor'] == motor]
            th = [x['thrust_g'] for x in r if x['thrust_g'] is not None]
            rows.append((motor, np.mean(th) if th else np.nan, np.nanmean([x['sag'] for x in r])))
        mean_th = np.nanmean([r[1] for r in rows])
        print(f'\n{power:.0f}% power:   motor   thrust     vs average   battery sag')
        for motor, th, sag in rows:
            rel = 100 * (th / mean_th - 1) if np.isfinite(th) and mean_th > 0 else np.nan
            print(f'               m{motor}    {th:5.2f} g     {rel:+5.0f}%        {1000 * sag:4.0f} mV')
        good = [r for r in rows if np.isfinite(r[1])]
        if len(good) == 4:
            weak = min(good, key=lambda r: r[1])
            print(f'  weakest: m{weak[0]}. More than about 10% below the average is worth a new motor or prop.')
    return {'results': results}


def vibration_mode(cf):
    print('\nVibration (propeller) test: drone FLAT on a table, props clear, not held.')
    if input("Type 'go' to start: ").strip().lower() != 'go':
        raise SystemExit('Not started.')
    got = {}
    # One log packet holds at most 26 bytes: X variances + the pass flag, then Y
    confs = []
    for name, names in (('propX', [f'health.motorVarXM{m}' for m in range(1, 5)] + ['health.motorPass']),
                        ('propY', [f'health.motorVarYM{m}' for m in range(1, 5)])):
        c = LogConfig(name=name, period_in_ms=100)
        for n in names:
            c.add_variable(n)
        c.data_received_cb.add_callback(lambda ts, data, lc: got.update(data))
        cf.log.add_config(c)
        c.start()
        confs.append(c)
    time.sleep(0.5)
    set_param(cf, 'health.startPropTest', 1)
    t_end = time.time() + 30
    while time.time() < t_end:
        time.sleep(0.2)
        if int(got.get('health.motorPass', 0)) & (1 << 7):    # finished bit
            break
    else:
        for c in confs:
            c.stop()
        raise SystemExit('The propeller test did not finish in 30 s.')
    time.sleep(0.5)    # let both packets arrive with the final values
    for c in confs:
        c.stop()
    var = [got[f'health.motorVarXM{m}'] + got[f'health.motorVarYM{m}'] for m in range(1, 5)]
    med = float(np.median(var))
    print('\nmotor   vibration (x+y accel variance)   vs median')
    for m, v in enumerate(var, start=1):
        flag = '   <-- check this prop and motor' if v > 2 * med else ''
        print(f'  m{m}        {v:.5f}                    {v / med:4.1f}x{flag}')
    print('Vibration far above the others means a damaged prop, a bent shaft or a worn bearing. '
          'Swap that prop first, then test again.')
    return {'vibration': {f'm{m}': v for m, v in enumerate(var, start=1)}}


cflib.crtp.init_drivers()
out = {'mode': args.mode, 'uri': args.uri, 'power': args.power, 'started': time.time()}
with SyncCrazyflie(args.uri, cf=Crazyflie()) as scf:
    cf = scf.cf
    if 'motorPowerSet' not in cf.param.toc.toc:
        raise SystemExit('This firmware has no motorPowerSet parameters.')
    conf = LogConfig(name='motortest', period_in_ms=50)
    conf.add_variable('pm.vbat', 'float')
    for i in range(1, 5):
        if cf.log.toc.get_element_by_complete_name(f'motor.m{i}') is not None:
            conf.add_variable(f'motor.m{i}', 'uint16_t')
    conf.data_received_cb.add_callback(on_log)
    cf.log.add_config(conf)
    conf.start()
    time.sleep(1.0)
    print(f'Connected. Battery {log["vbat"][-1]:.2f} V' if log['vbat'] else 'Connected.')
    try:
        all_off(cf)
        out.update(scale_mode(cf) if args.mode == 'scale' else vibration_mode(cf))
    except KeyboardInterrupt:
        print('\nCtrl-C - stopping all motors.')
        out['aborted'] = 'Ctrl-C'
    finally:
        try:
            all_off(cf)
        except Exception as e:
            print(f'COULD NOT STOP THE MOTORS ({e}) - pull the battery')
        time.sleep(0.3)
        conf.stop()
    out['log'] = log
fn = next_filename()
with open(fn, 'w') as f:
    json.dump(out, f)
print(f'\nWrote {fn}')

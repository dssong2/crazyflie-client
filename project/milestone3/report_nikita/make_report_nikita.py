"""Build report_nikita/drop_off_report_nikita.pdf with matplotlib only (run from project/milestone3)."""
import textwrap

import matplotlib
matplotlib.use('Agg')
import matplotlib.image as mpimg
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages

OUT = 'report_nikita/drop_off_report_nikita.pdf'
W, H = 8.5, 11.0
ML, MR, MT, MB = 0.8, 0.8, 0.75, 0.75
TW = W - ML - MR
NAVY, GREY, LINE, HEAD_BG, CODE_BG = '#1f3b63', '#555555', '#c9ced6', '#e6ebf2', '#f3f4f6'
CW = 0.0072   # inches per point of font size for one average Helvetica character


def chars(width_in, size):
    return max(8, int(width_in / (CW * size)))


class Doc:
    def __init__(self):
        self.pdf = PdfPages(OUT)
        self.page = 0
        self.new_page()

    def new_page(self):
        if self.page:
            self._finish()
        self.page += 1
        self.fig = plt.figure(figsize=(W, H))
        self.y = H - MT

    def _finish(self):
        self.fig.text(ML / W, 0.45 / H, 'AE483 final project - payload drop-off', fontsize=7.5, color='grey')
        self.fig.text((W - MR) / W, 0.45 / H, f'page {self.page}', fontsize=7.5, color='grey', ha='right')
        self.pdf.savefig(self.fig)
        plt.close(self.fig)

    def need(self, h):
        if self.y - h < MB:
            self.new_page()

    def text(self, x, y, s, **kw):
        self.fig.text(x / W, y / H, s, va='top', **kw)

    def para(self, s, size=9.5, color='black', indent=0.0, bullet=False, after=0.07, family='sans-serif',
             weight='normal'):
        lead = size * 1.38 / 72
        width = TW - indent - (0.18 if bullet else 0)
        lines = textwrap.wrap(s, int(chars(width, size) * 0.93)) or ['']
        for i, ln in enumerate(lines):
            self.need(lead)
            if bullet and i == 0:
                self.text(ML + indent, self.y, '•', fontsize=size)
            self.text(ML + indent + (0.18 if bullet else 0), self.y, ln, fontsize=size, color=color,
                      family=family, weight=weight)
            self.y -= lead
        self.y -= after

    def h1(self, s):
        self.need(0.5)
        self.text(ML, self.y, s, fontsize=18, weight='bold')
        self.y -= 0.38

    def h2(self, s):
        self.need(0.75)
        self.y -= 0.1
        self.text(ML, self.y, s, fontsize=12.5, weight='bold', color=NAVY)
        self.y -= 0.27

    def code(self, lines, size=8.2):
        lead = size * 1.4 / 72
        h = lead * len(lines) + 0.12
        self.need(h)
        ax = self.fig.add_axes([ML / W, (self.y - h) / H, TW / W, h / H])
        ax.set_axis_off()
        ax.add_patch(plt.Rectangle((0, 0), 1, 1, color=CODE_BG, transform=ax.transAxes))
        y = self.y - 0.06
        for ln in lines:
            self.text(ML + 0.08, y, ln, fontsize=size, family='monospace')
            y -= lead
        self.y -= h + 0.1

    def table(self, rows, widths, size=8.2, head=True):
        lead = size * 1.3 / 72
        pad = 0.035
        scale = TW / sum(widths)
        widths = [w * scale for w in widths]
        for r, row in enumerate(rows):
            wrapped = [textwrap.wrap(str(c), chars(w - 2 * pad, size)) or [''] for c, w in zip(row, widths)]
            h = max(len(c) for c in wrapped) * lead + 2 * pad
            if self.y - h < MB:
                self.new_page()
                if head and r > 0:
                    self._row(rows[0], widths, size, lead, pad, True)
            self._row(row, widths, size, lead, pad, head and r == 0, wrapped, h)
        self.y -= 0.12

    def _row(self, row, widths, size, lead, pad, is_head, wrapped=None, h=None):
        if wrapped is None:
            wrapped = [textwrap.wrap(str(c), chars(w - 2 * pad, size)) or [''] for c, w in zip(row, widths)]
            h = max(len(c) for c in wrapped) * lead + 2 * pad
        ax = self.fig.add_axes([ML / W, (self.y - h) / H, TW / W, h / H])
        ax.set_xlim(0, TW)
        ax.set_ylim(0, h)
        ax.set_axis_off()
        if is_head:
            ax.add_patch(plt.Rectangle((0, 0), TW, h, color=HEAD_BG))
        x = 0
        for w in widths:
            ax.plot([x, x], [0, h], color=LINE, lw=0.5)
            x += w
        ax.plot([x, x], [0, h], color=LINE, lw=0.5)
        ax.plot([0, TW], [0, 0], color=LINE, lw=0.5)
        ax.plot([0, TW], [h, h], color=LINE, lw=0.5)
        x = ML
        for c, w in zip(wrapped, widths):
            y = self.y - pad
            for ln in c:
                self.text(x + pad, y, ln, fontsize=size, weight='bold' if is_head else 'normal')
                y -= lead
            x += w
        self.y -= h

    def image(self, path, width, caption):
        img = mpimg.imread(path)
        h = width * img.shape[0] / img.shape[1]
        cap_lines = len(textwrap.wrap(caption, chars(TW, 8))) * 8 * 1.38 / 72
        self.need(h + cap_lines + 0.1)
        ax = self.fig.add_axes([(ML + (TW - width) / 2) / W, (self.y - h) / H, width / W, h / H])
        ax.imshow(img)
        ax.set_axis_off()
        self.y -= h + 0.06
        self.para(caption, size=8, color=GREY, after=0.12)

    def close(self):
        self._finish()
        self.pdf.infodict().update({'Title': 'AE483 Payload Drop-Off (Nikita)', 'Author': 'Nikita'})
        self.pdf.close()


d = Doc()
d.h1('AE483 Final Project: Payload Drop-Off')
d.para("Nikita's touchdown / nose-first tilt release (milestone 3). Crazyflie 2.x with the AE483 LQR controller "
       'and mocap observer, 3D-printed box, metal BB payload. Work done Dec 5-6, 2026.', color=GREY, after=0.1)

d.h2('1. Summary')
d.para('Tilting the drone in the air never released the payload: the box tilts together with the thrust, so the '
       'BBs feel almost no push toward the opening. The payload did fall out when the drone landed, so the final '
       'method drops at each target by bringing the drone down and tipping it nose-first onto the front edge of '
       'the box. At each target the drone hovers about 5 cm up, the firmware stops the front motors, the drone '
       'falls nose-first and pitches to about 28 deg, the BBs come out the front, and the drone resets flat and '
       'climbs to the next target.')
d.para('In the final runs (68-70) every target was reached (mean target error 2.6 and 3.2 cm for the two '
       'full-path runs, all within 5 cm), every drop pitched past 20 deg (21-39 deg, mean 28 deg), and no flight '
       'aborted.')

d.h2('2. Final command')
d.code(['uv run python flight_path_land_nikita.py full --spot --no-touchdown \\',
        '    --lift-tilt 10 --lift-hold 0.3 --lift-lower 0.1 --lift-rest 0.5 --lift-hop 0.05'])
d.para('Run from project/milestone3 with the _nikita firmware flashed (section 6). --spot does all four drops at '
       'the start spot (a test of the drop on its own); leave it off to fly the Task 5 path to four random '
       'targets. Other defaults: radio://0/59/2M/E7E7E7E7E7, marker deck 50, gains gains_box_full_gus.json, '
       '4 targets, battery check 3.8 V.')
d.table([
    ['Flag', 'Value', 'What it does'],
    ['full', '', 'box configuration: picks gains_box_full_gus.json'],
    ['--spot', '', 'all drops at the start spot instead of the path (testing)'],
    ['--no-touchdown', '', 'no motor cut and fall before the tilt: descend to the hop height and tilt from that '
                           'hover, so the BBs come out on the tilt, not on a touchdown'],
    ['--lift-tilt', '10 deg', 'target nose-down angle; also sets the firmware motor-cut angle '
                              'gt_max = max(20, tilt + 8) = 20 deg'],
    ['--lift-hold', '0.3 s', 'time to hold the angle (runs 68-70 were logged with 0.2 s)'],
    ['--lift-lower', '0.1 s', 'time to lower the rear back to flat'],
    ['--lift-rest', '0.5 s', 'motors off, lying flat, before the takeoff to the next target'],
    ['--lift-hop', '0.05 m', 'hover height the tilt starts from; the drone falls nose-first from here'],
], [1.2, 0.7, 4.8])
d.para('Note on the angle flags. With the 5 cm hop the fall is so quick that the pitch passes the 20 deg motor cut '
       '0.12-0.17 s after the tilt starts, before the hold begins. The firmware then stops all motors, the drone '
       'falls back flat, and the script resets it and carries on. So in practice --lift-hold and --lift-lower do '
       'not run, and --lift-tilt 10 matters mainly because it keeps the cut at 20 deg. This is the behaviour that '
       'proved consistent, and the sequence below describes it as it happens.')

d.h2('3. What happens at each target')
for b in [
    'Fly over the target at 0.5 m, hover 1 s, descend to 0.25 m and settle 1.5 s (the Task 5 target error is '
    'measured here).',
    'Descend at 0.1 m/s to the hop height (5 cm) and hover 0.5 s.',
    'Tilt: the script bumps ae483nik.gt_trigger. The firmware stops the front motors (m1, m4) and drives only the '
    'rear pair (m2, m3), so the nose drops and the drone falls nose-first onto the front edge of the box. The pitch '
    'peaks at 21-39 deg and the BBs come out of the front opening.',
    'Cut and reset: past 20 deg the firmware stops all motors and the drone falls back flat. The script sends stop '
    'commands for 0.8 s (this clears the firmware cut), checks the drone is lying flat (pitch and roll within '
    '15 deg), and restarts the motors.',
    'Rest: motors off 0.5 s (--lift-rest), restart.',
    'Climb back to 0.5 m and fly to the next target. After the last target: return to the start and land.',
]:
    d.para(b, bullet=True, after=0.03)
d.y -= 0.08
d.image('report_nikita/drop_sequence_run70.png', 5.9,
        'Figure 1. One drop (run 70, target 2), time from the tilt trigger. Top: height, hovering at ~6.6 cm, then '
        'falling to the floor. Middle: pitch peaks at 31 deg and passes the 20 deg cut. Bottom: front (m1) and rear '
        '(m2) motors, the tilt phase (black) and the firmware cut flag (red). The short motor burst at 1.0 s is the '
        'restart after the reset, followed by the 0.5 s rest and the climb at 1.55 s.')

d.h2('4. Results of the final runs')
d.table([
    ['Run', 'Path', 'Drops', 'Peak pitch per drop (deg)', 'Hop (cm)', 'Target error', 'Battery', 'Result'],
    ['68', '--spot', '4', '21.6, 28.7, 32.0, 39.0', '5.7-6.2', '(spot test)', '3.94 -> 3.78 V', 'completed'],
    ['69', 'full path', '4', '23.9, 25.1, 25.8, 29.3', '5.7-6.8', 'mean 2.6 cm, max 3.7 cm', '3.85 -> 3.71 V',
     'completed'],
    ['70', 'full path', '4', '34.5, 30.8, 21.1, 28.5', '6.2-6.7', 'mean 3.2 cm, max 4.9 cm', '3.96 -> 3.77 V',
     'completed'],
], [0.4, 0.7, 0.45, 1.55, 0.65, 1.15, 1.05, 0.75])
d.para('All 12 drops tripped the 20 deg cut and reset cleanly, between 0.12 and 0.17 s after the trigger. Peak '
       'pitch is from the 100 Hz drone log; the lift_tilt_max value the script saves (14-19 deg) is lower because '
       'the script only samples the pitch every ~20 ms over the radio. Target error comes from check_flight.py '
       '(distance from the target at the end of the 0.25 m hold). All three runs started below 4.0 V and ran with '
       'the 3.8 V limit.')
d.image('checks/path_land_nikita_full_run70.png', TW,
        'Figure 2. Run 70 (check_flight.py). Left: planned path (optimal order) and the mocap track. Right: distance '
        'from the setpoint; the spikes are the drops, where the drone is on the floor while the setpoint is not.')

d.h2('5. How we got there')
d.table([
    ['Step', 'What we tried', 'What happened'],
    ['1', "Gus's tilt release (PD tilt to 20 deg in the air)", 'The box "catches" the cubes; nothing falls out.'],
    ['2', '_nikita wind-up: tilt back 10 deg, then snap forward; larger angle; thrust cut during the snap; jerkier '
          'tilt', 'Push roughly doubled in simulation, but still ~0.12 g. In powered flight the thrust tilts with the '
                  'box, so only angular acceleration pushes the payload, and motor lag and headroom cap that near '
                  '0.15-0.19 g. Two crashes traced to motor saturation, not the kill angle.'],
    ['3', 'Metal BBs; yaw shake (full-torque clockwise then counterclockwise)', 'Yaw torque is limited by motor '
          'headroom (hover is ~50k of 65535); ~0.05 g sideways. No release.'],
    ['4', 'motor_test_nikita.py (per-motor strength, vibration test)', 'Motor 3 works hardest in 35 of 56 hovers; '
          'the test tells a weak motor from a CG offset.'],
    ['5', 'Observation: the BBs fell out on a normal landing', 'Switched to touchdown drops: '
          'flight_path_land_nikita.py lands at each target, cuts the motors, restarts, climbs.'],
    ['6', 'Restart refused (heading 6.2 deg vs the 5 deg start rule)', 'Firmware restart heading limit '
          '(ae483nik.restart_psi); later turned off from the script (180 deg).'],
    ['7', 'Ground tilt: PI-D pitch with all four motors at 0.9 hover', 'Simulation showed overshoot; in flight it '
          'lifted off and flew forward.'],
    ['8', 'Rear motors only (front off), ramp until the rear lifts, PD hold', 'Cannot fly (rear pair <= 0.69 of the '
          'weight). Held only ~2-3 deg for a 5 deg target and chattered between 0 and full power (rate noise, '
          'delay).'],
    ['9', 'Lower back to flat; --lift-hold / --lift-lower / --lift-rest; tilt limit raised to 30', 'Flat takeoff; a '
          'shorter hold lets fewer BBs out at once.'],
    ['10', 'Hop before the tilt (--lift-hop)', 'Falling nose-first from ~5 cm: 24-26 deg instead of 11 deg from the '
           'floor.'],
    ['11', 'Reset instead of abort when the tilt passes the cut; abort on radio link loss', 'Flights continue '
           'through every drop; run 49 had flown 40 s blind on a dead link before this check.'],
    ['12', '--no-touchdown: tilt straight from the hop hover', 'BBs come out on the tilt instead of on the '
           'touchdown. Final configuration.'],
], [0.4, 2.6, 3.7])

d.h2('6. Firmware (controller_ae483_nikita.c)')
d.para('Copy controller_c_code/controller_ae483_nikita.c over '
       'crazyflie-firmware/src/modules/src/controller/controller_ae483.c, build (make -j8), and flash with '
       'uv run ae483-flash radio://0/59/2M/E7E7E7E7E7 --firmware <firmware dir> (drone on, motors off). The '
       'scripts check for the parameters below and refuse to fly without them. With every trigger at 0 it flies '
       'like the original controller.')
d.table([
    ['Group / parameter', 'Default', 'Purpose'],
    ['ae483nik.gt_trigger', '0', 'bump to start one ground tilt'],
    ['ae483nik.gt_angle', '5 deg', 'target nose-down angle (set by --lift-tilt)'],
    ['ae483nik.gt_r0, gt_ramp', '0.35, 0.3 /s', 'rear thrust at the start and its ramp, fraction of hover weight'],
    ['ae483nik.gt_lift, gt_lag', '0.3 deg, 0.056 s', 'rear-lifted detection; motor-lag back-off'],
    ['ae483nik.gt_kp, gt_kd', '1.6, 0.7', 'PD on pitch during the hold and lowering'],
    ['ae483nik.gt_hold, gt_lower, gt_flat', '0.7 s, 0.5 s, 1 deg', 'hold time, lowering time, "flat" threshold '
                                                                  '(set by --lift-hold, --lift-lower)'],
    ['ae483nik.gt_tmax, gt_max', '4 s, 20 deg', 'longest tilt; motor-cut angle (set by the script)'],
    ['ae483nik.restart_psi', '15 deg', 'heading limit for a restart after a touchdown (the script sets 180 = off)'],
    ['ae483log.gt_phase, gt_killed', '', 'logged: 0 off, 1 ramp, 2 hold, 3 lower; cut flag'],
    ['ae483rel.windup_*, ae483yaw.*', '', 'step 2 wind-up release and step 3 yaw shake (not used in the final '
                                          'method)'],
], [2.1, 1.2, 3.4])
d.para('During a tilt the front motors are set to 0 and each rear motor to 2 x 143795.3 x R x eq_f_z, where R is '
       'the rear thrust as a fraction of hover weight. Past gt_max every motor stops until the client sends a stop '
       'command.')

d.h2('7. flight_path_land_nikita.py reference')
d.table([
    ['Flag', 'Default', 'Range / notes'],
    ['configuration', 'full', 'empty | partial | full (gains file)'],
    ['--no-touchdown', 'off', 'tilt from the hop hover (needs --lift-tilt and --lift-hop > 0)'],
    ['--lift-tilt', '5 deg', '0-30; 0 = no tilt'],
    ['--lift-hop', '0.05 m', '0-0.10'],
    ['--lift-hold', '0.7 s', '0-1.5'],
    ['--lift-lower', '0.5 s', '0.1-1.0'],
    ['--lift-rest', '0 s', '0-1.5 (2 s without thrust and the firmware calls it landed)'],
    ['--drop-height', '0.01 m', '0.01-0.10, motor-cut height for touchdowns (ignored with --no-touchdown)'],
    ['--ground', '1.0 s', '0.3-1.5, motors off after a touchdown'],
    ['--bumps', '1', '1-3 drops per target'],
    ['--spot', 'off', 'all drops at the start spot'],
    ['--hold', '3 s', 'hover above the start after takeoff (13 for the 10 s hover check)'],
    ['--seed', 'random', "repeat a flight's targets (printed and logged)"],
    ['--deck', '50', 'marker deck: rigid body marker_deck_50, IDs 51-54'],
    ['--min-vbat / --force', '3.8 V', 'battery check at rest / skip it'],
], [1.6, 0.8, 4.3])
d.para('Built-in safety: aborts (motors cut) if mocap loses the drone for 0.3 s, mocap freezes, the drone is 1 m '
       'above the start or 50 cm from the setpoint, no drone data arrives for 0.5 s (radio link lost), the motors '
       'fail to restart, or after a tilt cut the drone is not lying flat. Every flight writes '
       'path_land_nikita_full_runN.json with the settings, the path and seed, each drop, and the drone and mocap '
       'logs; uv run python check_flight.py <log> prints the summary and saves the plot in checks/.')

d.h2('8. Known limitations')
for b in [
    'The tilt always overshoots to the 20 deg cut, so the hold and lowering steps (and their PD) do not run. With '
    'the drone on the floor that PD chattered between 0 and full power; a smoother controller (filtered rate, '
    'integral, rate limit) was started in simulation but not finished or flown.',
    'Radio channel 59 (2.459 GHz) overlaps Wi-Fi channels 9-13 and dropped the link several times (runs 41, 49, '
    '67). A channel above ~85 avoids Wi-Fi.',
    'All final runs started below 4.0 V. A low battery also weakens the radio and the rear motors.',
    'Tested with --spot and on two full paths (runs 69, 70) with the full box; not with the empty or partial '
    'gains.',
]:
    d.para(b, bullet=True, after=0.03)

d.h2('9. Files (project/milestone3/)')
d.table([
    ['File', 'Contents'],
    ['flight_path_land_nikita.py', 'final flight script'],
    ['controller_c_code/controller_ae483_nikita.c', 'firmware controller (flash it)'],
    ['check_flight.py', 'flight summary and plots (now also reports drops)'],
    ['flight_tilt_test_nikita.py, flight_path_tilt_nikita.py, tilt_settings_nikita.py', 'step 2 wind-up tilt'],
    ['flight_yaw_test_nikita.py, yaw_settings_nikita.py', 'step 3 yaw shake'],
    ['motor_test_nikita.py', 'motor strength and vibration test'],
    ['path_land_nikita_full_run68-70.json, checks/*.png', 'final flight logs and plots'],
    ['report_nikita/', 'this report and its figure'],
], [3.7, 3.0])
d.close()
print('wrote', OUT, d.page, 'pages')

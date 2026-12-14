"""Find which QTM rigid body is your drone. Motors never spin.

    uv run python find_my_deck.py

Lists every rigid body QTM knows, then watches them all for 15 s while you
lift your drone ~10 cm a couple of times. Reports which one moved.
"""

import asyncio
import xml.etree.ElementTree as ET

import numpy as np
import qtm_rt as qtm

IP = '128.174.245.64'


async def main():
    conn = await qtm.connect(IP, version='1.24')
    if conn is None:
        raise SystemExit('Could not connect to QTM')
    xml = ET.fromstring(await conn.get_parameters(parameters=['6d']))
    names = [n.text.strip() for n in xml.findall('*/Body/Name')]
    print(f'{len(names)} rigid bodies in QTM: {names}\n')

    zs = {n: [] for n in names}
    first = {}

    def on_packet(packet):
        _, bodies = packet.get_6d()
        if bodies is None:
            return
        for n, (pos, _) in zip(names, bodies):
            p = np.array([pos.x, pos.y, pos.z]) / 1e3
            if np.all(np.isfinite(p)):
                zs[n].append(p[2])
                first.setdefault(n, p)

    await conn.stream_frames(components=['6d'], on_packet=on_packet)
    print('LIFT your drone ~10 cm and put it down, a couple of times (15 s)...')
    await asyncio.sleep(15)
    await conn.stream_frames_stop()
    conn.disconnect()

    print(f'\n{"body":<20}{"start x, y, z (m)":<28}{"z moved (cm)":>12}  tracked')
    moved = []
    for n in names:
        z = np.array(zs[n])
        if len(z) == 0:
            print(f'{n:<20}{"-":<28}{"-":>12}  NOT SEEN')
            continue
        p = first[n]
        dz = 100 * np.ptp(z)
        print(f'{n:<20}{f"{p[0]:+.2f}, {p[1]:+.2f}, {p[2]:+.2f}":<28}{dz:>12.1f}  {len(z)} frames')
        if dz > 5:
            moved.append(n)
    print()
    if len(moved) == 1:
        n = moved[0]
        x = int(n.rsplit('_', 1)[-1]) if n.rsplit('_', 1)[-1].isdigit() else None
        print(f'Your drone is {n}.')
        if x is not None:
            print(f'Fly with:  uv run python flight_safe_test.py --deck {x}')
    elif not moved:
        print('Nothing moved. QTM is not tracking your drone at all: the marker deck may be off,')
        print('blocked by the box, or not defined as a rigid body in QTM.')
    else:
        print(f'Several bodies moved: {moved} - lift only your drone and rerun.')


asyncio.run(main())

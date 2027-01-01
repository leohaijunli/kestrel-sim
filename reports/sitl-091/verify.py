"""Check the portable Saanich evidence with Python 3.11+ and no third-party packages.

The ULog time boundaries come from results.json. Recompute the flight geometry,
contact and actuator events from the attached CSVs. Use recompute.py with the
original archives to independently establish PX4, QGC and HIL timing.
"""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parent
HOME = dict(lat_deg=48.55614, lon_deg=-123.38194, alt_msl=19.11)


def require(ok, message):
    if not ok:
        raise ValueError(message)


def compare(reference, **observed):
    for key, value in observed.items():
        require(math.isclose(reference[key], value, rel_tol=0, abs_tol=1e-7),
                f'{key}: expected {reference[key]}, got {value}')


def read(path):
    return path.read_text(encoding='utf-8')


def files(index, media):
    expected = {'results.json'} | {p.relative_to(ROOT).as_posix() for p in (ROOT / 'traces').glob('*/*')}
    require(len(expected) == 20, 'Expected 19 original trace files')
    if media:
        expected.update(p.name for p in ROOT.iterdir() if p.suffix in ('.jpg', '.mp4'))
        require(len(expected) == 61, 'Expected 37 images and 4 movies')
    listed = {k for k, v in index['files'].items() if media or v['kind'] in ('results', 'trace')}
    require(listed == expected, f'File list mismatch: {listed ^ expected}')
    for name in sorted(expected):
        path = ROOT / name
        entry = index['files'][name]
        with path.open('rb') as stream:
            checksum = hashlib.file_digest(stream, 'sha256').hexdigest()
        require(entry['sha256'] == checksum and entry['bytes'] == path.stat().st_size, f'Changed: {name}')
    print(f'SHA-256 and size verified: {len(expected)} files')


def mission(index, result, quad):
    tag = result['run']
    base = ROOT / 'traces' / tag
    plan, config, track = (('X500-Box60.plan', 'x500.json', 'x500_gps.csv') if quad else
                           ('Kestrel-E.plan', 'powered.json', 'flight.csv'))
    for name, key in [(plan, 'plan'), (config, 'config'), (track, 'trajectory')]:
        entry = index['files'][f'traces/{tag}/{name}']
        require(entry['sha256'] == result[key + '_sha256'], f'{tag}: {name} from another run')
    cfg = json.loads(read(base / config))
    require(cfg['home'] == HOME and cfg['dt'] == .004 and cfg['vehicles'][0]['fdm']['type'] == 'jsbsim',
            f'{tag}: unexpected site, step or dynamics')
    plan = json.loads(read(base / plan))['mission']
    home = plan['plannedHomePosition']
    require(home == result['site']['planned_home'] and home[:2] == [HOME['lat_deg'], HOME['lon_deg']]
            and abs(home[2] - (19.35 if quad else 20.16)) < 1e-6, f'{tag}: plan Home')
    items = plan['items']
    commands = [22, 178] + [16] * 28 + [20] if quad else [22, 16, 19, 16, 16, 16, 16, 21]
    require([item['command'] for item in items] == commands == result['qgc']['commands'], f'{tag}: route')
    if not quad:
        require(items[2]['params'][:4] == [32, 1, 90, 1], 'Timed loiter parameters')
        for item, returned in zip(items, result['px4']['readback'], strict=True):
            lat, lon, alt = item['params'][4:]
            require(returned['command'] == item['command'] and abs(returned['height_m'] - alt) < .05
                    and returned['lat_lon_e7'] == [round(lat * 1e7), round(lon * 1e7)], 'PX4 readback')
    site = read(base / 'site.txt')
    for topic in ('home_position', 'vehicle_global_position'):
        blocks = re.findall(rf'TOPIC: {topic}\n(.*?)\n\n', site, re.S)
        require(blocks, f'{tag}: missing {topic}')
        for block in blocks:
            lat, lon, alt = map(float, re.findall(r'^ +(?:lat|lon|alt): (\S+)', block, re.M))
            require(abs(lat - home[0]) < 1e-5 and abs(lon - home[1]) < 1e-5 and abs(alt - home[2]) < 1,
                    f'{tag}: unexpected {topic}')
    params = dict(re.findall(r'\b(\w+) \[\d+,\d+\] : (\S+)', read(base / 'params.txt')))
    require(int(params['SYS_AUTOSTART']) == result['airframe'] == (4001 if quad else 1032)
            and [int(params[f'PWM_MAIN_FUNC{i}']) for i in range(1, 10)] == result['pwm_main_functions'],
            f'{tag}: airframe or actuator mapping')
    for name, done in [('preflight.txt', False), ('finish.txt', True)]:
        text = read(base / name)
        fields = dict(re.findall(r'^ +(\w+): (\S+)', text, re.M))
        require(int(fields['mission_id']) == result['mission_id'] == index['sources'][tag]['mission_id']
                and int(fields['seq_total']) == len(items) and fields['valid'] == 'True'
                and fields['failure'] == 'False' and fields['finished'] == str(done)
                and int(fields['seq_current']) == (len(items) - 1 if done else 0), f'{tag}: {name}')
        if not done:
            require('Preflight check: OK' in text and 'heartbeat_type_gcs: True' in text, f'{tag}: preflight')
    final = read(base / 'final-status.txt')
    require('[commander] Disarmed' in final and 'in failsafe: no' in final
            and result['px4']['disarm_reason'] == 6, f'{tag}: final status')
    return base / track


def wing(path, result):
    release = json.loads(read(path.parent / 'release.json'))
    require(release == result['flight']['release'] and release['home'] == HOME, 'Rail release summary')
    metrics = result['flight']['metrics']
    zero = result['hil']['control_start_us']
    steps = {}
    contact = disarm = first_turn = None
    turn = peak = deviation = distance = 0.0
    losses = 0
    with path.open(newline='') as track, (path.parent / 'controls.csv').open(newline='') as controls:
        pairs = zip(csv.DictReader(track), csv.DictReader(controls), strict=True)
        for i, (row, command) in enumerate(pairs):
            t = float(row['time_s'])
            require(abs(t - i / 250) < 1e-8 and t == float(command['time_s']) and
                    int(command['sensor_us']) == int(command['reply_us']) == zero + i * 4000,
                    f'Control mismatch at row {i + 1}')
            seq = int(command['seq'])
            require(seq in (len(steps) - 1, len(steps)), f'Unexpected mission sequence at {t}')
            steps.setdefault(seq, t)
            n, e, down, vn, ve, vd, yaw = (float(row[k]) for k in
                ('pos_n_m', 'pos_e_m', 'pos_d_m', 'vn_mps', 've_mps', 'vd_mps', 'yaw_deg'))
            peak = max(peak, -down)
            if seq == 2:
                delta = math.remainder(yaw - last_yaw, 360)
                turn += delta
                if first_turn is None and turn >= 360:
                    first_turn = t - .004 * (turn - 360) / delta
            ground = int(row['on_ground'])
            speed = math.hypot(vn, ve, vd)
            if ground and contact is None:
                require(seq == 7 and ve < 0 and speed <= 22 and last_vd <= 2
                        and abs(float(row['roll_deg'])) <= 8 and abs(float(row['pitch_deg'])) <= 18,
                        f'Invalid touchdown at {t}')
                contact, touchdown, sink, groundspeed = t, [n, e], last_vd, math.hypot(vn, ve)
            elif contact is not None:
                distance += math.hypot(n - last_n, e - last_e)
                losses += last_ground > ground
            if contact is not None:
                deviation = max(deviation, abs(n + 80))
                require(deviation <= 30 and 0 <= e <= 250, f'Left the strip at {t}')
            # Only the start of the final uninterrupted rest interval counts.
            if not ground or speed >= .1:
                stop = None
            elif stop is None:
                stop, rollout = t, distance
            if row['armed'] == '0' and disarm is None:
                disarm = t
            require(int(row['armed']) == (disarm is None), f'Unexpected arming change at {t}')
            last_n, last_e, last_ground, last_vd, last_yaw = n, e, ground, vd, yaw
    require(list(steps) == list(range(8)) and first_turn is not None and contact is not None and
            stop is not None and disarm is not None and contact <= stop <= disarm - .5 and
            t - disarm >= 4 - 1e-8, 'Incomplete flight, stop or disarm tail')
    compare(release, peak_m=peak, turn_deg=turn, orbit_s=steps[2], end_s=t)
    compare(metrics, first_turn_s=first_turn, samples=i + 1)
    a = metrics['landing']
    compare(a, orbit_exit_s=steps[3], approach_s=steps[7], touchdown_s=contact, stopped_s=stop,
            disarm_s=disarm, rollout_m=rollout, touchdown_ground_speed_mps=groundspeed,
            sink_before_contact_mps=sink, max_centerline_error_m=deviation,
            beyond_aim_m=185 - touchdown[1], bounces=losses)
    require(a['touchdown_ne_m'] == touchdown and a['final_ne_m'] == [n, e] and
            0 <= zero + round(disarm * 1e6) - result['px4']['disarm_us'] <= 8000,
            'Kestrel-E landing position or clock')
    print(f'Kestrel-E: {i+1} matched controls, {turn:.6f} deg, touchdown {contact:.3f} s, '
          f'stop {stop:.3f} s, slide {rollout:.6f} m, {losses} contact losses, CSV disarm {disarm:.3f} s')


def x500(path, result):
    flight = result['flight']
    start, circle, box, rtl, end = flight['phase_us']
    require(start == result['arm_us'] < circle < box < rtl < end == result['px4']['disarm_us'], 'X500 phases')
    with (path.parent / 'orbit.csv').open(newline='') as f:
        orbit = list(csv.DictReader(f))
    stamps = [int(r['boot_ms']) for r in orbit]
    require(circle <= 1000 * stamps[0] < 1000 * stamps[-1] <= box and
            all(a < b for a, b in zip(stamps, stamps[1:])), 'Orbit timing')
    theta = [math.atan2(float(r['east_m']) - 30, float(r['north_m'])) for r in orbit]
    turn = math.degrees(math.fsum(math.remainder(b - a, math.tau) for a, b in zip(theta, theta[1:])))
    require(360 <= turn < 365 and abs(turn - float(orbit[-1]['progress_deg'])) < 1e-6, 'Orbit incomplete')
    with path.open(newline='') as f:
        rows = list(csv.DictReader(f))
    t = [float(r['time_s']) for r in rows]
    require(all(abs(v - .052 * i) < 1e-8 for i, v in enumerate(t, 1)), 'X500 CSV sampling grid')
    armed = [int(r['armed']) for r in rows]
    ground = [int(r['on_ground']) for r in rows]
    off = armed.index(0, armed.index(1))
    contact = next(i for i, v in enumerate(t) if v > rtl / 1e6 and ground[i])
    stable = 1 + max(i for i, g in enumerate(ground) if g == 0)
    stopped = next(i for i, r in enumerate(rows) if t[i] > rtl / 1e6 and float(r['rpm_mean']) < 1)
    losses = sum(a > b for a, b in zip(ground[contact:], ground[contact + 1:]))
    require(t[contact] <= t[stable] <= flight['landing']['px4_landed_us'] / 1e6 < end / 1e6
            and all(a == (start <= round(v * 1e6) < end) for a, v in zip(armed, t)) and off <= stopped
            and all(float(r['throttle']) == 0 for r in rows[off:])
            and all(float(r['rpm_mean']) < 1 for r in rows[stopped:]), 'X500 landing sequence')
    compare(flight['landing'], first_logged_contact_s=t[contact], sustained_contact_s=t[stable],
            first_disarmed_csv_s=t[off], mean_rpm_below_one_s=t[stopped], contact_losses=losses)

    # Recreate the 50 Hz interpolation grid, excluding the disarm instant.
    def position(us):
        j, rem = divmod(us, 52_000)
        require(1 <= j < len(rows), 'X500 interpolation outside the log')
        return [float(rows[j - 1][k]) * (1 - rem / 52_000) + float(rows[j][k]) * (rem / 52_000)
                for k in ('pos_n_m', 'pos_e_m', 'alt_rel_m')]

    origin = position(start)
    radial, lateral, height = [], [], []
    peak = 0.0
    for us in range(start, end, 20_000):
        n, e, h = (a - b for a, b in zip(position(us), origin))
        peak = max(peak, h)
        if circle <= us < rtl:
            height.append(h - 60)
            if us < box:
                radial.append(math.hypot(n, e - 30) - 30)
            else:
                # Distance to the nearest of the four finite box edges.
                dn = max(-n, n - 120, 0)
                de = max(-80 - e, e, 0)
                lateral.append(min(math.hypot(dn, min(abs(e), abs(e + 80))),
                                   math.hypot(de, min(abs(n), abs(n - 120)))))

    def rms(values):
        return math.sqrt(math.fsum(v * v for v in values) / len(values))

    landing = math.hypot(n, e)
    compare(flight, orbit_deg=turn, peak_m=peak, radius_rmse_m=rms(radial), box_rmse_m=rms(lateral),
            altitude_rmse_m=rms(height), landing_m=landing)
    print(f'X500: {len(rows)} samples, {turn:.6f} deg, first contact {t[contact]:.3f} s, '
          f'{losses} contact losses, stable {t[stable]:.3f} s, offset {landing:.6f} m, CSV disarm {t[off]:.3f} s')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--media', action='store_true', help='Also check every JPEG and MP4 against media.json')
    index = json.loads(read(ROOT / 'media.json'))
    files(index, parser.parse_args().media)
    results = json.loads(read(ROOT / 'results.json'))
    require(results['home'] == HOME, 'Unexpected site')
    for key, check in [('kestrel_e_landing', wing), ('x500', x500)]:
        record = results[key]
        check(mission(index, record, key == 'x500'), record)

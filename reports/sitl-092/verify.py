"""Check the portable v0.9.2 Studio diagnostics & Saanich evidence with Python 3.11+ stdlib.

Verifies SHA-256 and file sizes against media.json, recomputes both Studio-launched
Saanich flights (x6 and fw6) from the attached CSVs against results.json, and checks
the structured fault-regression, mode-isolation, and failure-archive traces.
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


def load(path):
    return json.loads(read(path))


def load_jsonl(path):
    return [json.loads(line) for line in read(path).splitlines() if line.strip()]


def files(index, images):
    expected = {'results.json'} | {
        p.relative_to(ROOT).as_posix() for p in (ROOT / 'traces').rglob('*') if p.is_file()
    }
    if images:
        expected.update(p.name for p in ROOT.iterdir() if p.suffix == '.jpg')
    listed = {k for k, v in index['files'].items() if images or v['kind'] in ('results', 'trace')}
    require(listed == expected, f'File list mismatch: {listed ^ expected}')
    for name in sorted(expected):
        path = ROOT / name
        entry = index['files'][name]
        with path.open('rb') as stream:
            checksum = hashlib.file_digest(stream, 'sha256').hexdigest()
        require(entry['sha256'] == checksum and entry['bytes'] == path.stat().st_size, f'Changed: {name}')
    print(f'SHA-256 and size verified: {len(expected)} files')


def check_flight_common(index, tag, result, quad):
    base = ROOT / 'traces' / tag
    plan_name = 'X500-Box60.plan' if quad else 'Kestrel-E.plan'
    for name, key in [(plan_name, plan_name), ('config.json', 'config.json')]:
        entry = index['files'][f'traces/{tag}/{name}']
        require(entry['sha256'] == result['inputs_sha256'][key], f'{tag}: {name} mismatch')
    require(index['files'][f'traces/{tag}/flight.csv']['sha256'] == result['trajectory_sha256'],
            f'{tag}: flight.csv mismatch')

    cfg = load(base / 'config.json')
    require(cfg['home'] == HOME and cfg['dt'] == 0.004 and cfg['vehicles'][0]['fdm']['type'] == 'jsbsim',
            f'{tag}: unexpected site, dt or FDM')

    mission = load(base / plan_name)['mission']
    home = mission['plannedHomePosition']
    require(home == result['site']['planned_home'] and home[:2] == [HOME['lat_deg'], HOME['lon_deg']]
            and abs(home[2] - (19.35 if quad else 20.16)) < 1e-6, f'{tag}: plan Home')

    items = mission['items']
    expected_cmds = [22, 178] + [16] * 28 + [20] if quad else [22, 16, 19, 16, 16, 16, 16, 21]
    require([item['command'] for item in items] == expected_cmds
            and [cmd for _, _, cmd in result['qgc']['items_ms_seq_command']] == expected_cmds,
            f'{tag}: route commands mismatch')

    launch = load(base / 'launch.json')
    session = load(base / 'session.json')
    exit_info = load(base / 'exit.json')
    require(launch['diagnostics'] and launch['studio_pipe'] and launch['debug_control']
            and launch['profile'] == 'release' and session['qgc'] == 'managed'
            and session['stamp'] == 'source_requested'
            and session['stage'] == ('stopped' if quad else 'finished')
            and exit_info['session'] == session and exit_info['processes_gone']
            and exit_info['hashes_unchanged'], f'{tag}: Studio session or cleanup mismatch')

    final = read(base / 'final-checks.txt')
    require('Disarmed' in final and 'in failsafe: no' in final and 'finished: True' in final
            and 'failure: False' in final and f"mission_id: {result['mission_id']}" in final
            and result['px4']['disarm_reason'] == 6, f'{tag}: final checks')

    preview = load(base / 'preview.json')
    actions = load_jsonl(base / 'replay-actions.jsonl')
    require(preview['variables']['KESTREL_SIM_CONFIG'].endswith(f"/{result['run']}/config.json")
            and preview['variables']['KESTREL_REPLAY_CSV'].endswith(f"/{result['run']}/flight.csv")
            and preview['variables']['KESTREL_CLEAN'] == '0'
            and (preview['variables'].get('KESTREL_RAIL') == '1') == (not quad)
            and any(a['action'] == 'launch' for a in actions)
            and any(a['action'] == 'exit' for a in actions), f'{tag}: Bevy preview trace')

    if not quad:
        require(items[2]['params'][:4] == [32, 1, 90, 1], 'Timed loiter parameters')
        for item, returned in zip(items, result['px4']['readback'], strict=True):
            lat, lon, alt = item['params'][4:]
            require(returned['command'] == item['command'] and abs(returned['height_m'] - alt) < 0.05
                    and returned['lat_lon_e7'] == [round(lat * 1e7), round(lon * 1e7)], 'PX4 readback')
    else:
        denied = load(base / 'denied.json')
        require(denied['issue'] == 'Denied' and denied['arm']['result'] == 1
                and denied['rejection'] == 'Arm auth: No response'
                and 'Arming denied: Resolve system health failures first' in (denied['status_text'] or ''),
                'x6: expected deliberate auth refusal snapshot')
    return base / 'flight.csv'


def check_wing(path, result):
    release = load(path.parent / 'release.json')
    require(release == result['flight']['release'] and release['home'] == HOME, 'Rail release summary')
    metrics = result['flight']['metrics']
    require(metrics == load(path.parent / 'metrics.json'), 'Attached metrics.json mismatch')
    zero = result['hil']['control_start_us']
    steps = {}
    contact = disarm = first_turn = stop = None
    turn = peak = deviation = distance = 0.0
    losses = 0
    with path.open(newline='') as track, (path.parent / 'controls.csv').open(newline='') as controls:
        pairs = zip(csv.DictReader(track), csv.DictReader(controls), strict=True)
        for i, (row, command) in enumerate(pairs):
            t = float(row['time_s'])
            require(abs(t - i / 250) < 1e-8 and t == float(command['time_s'])
                    and int(command['sensor_us']) == int(command['reply_us']) == zero + i * 4000,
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
                    first_turn = t - 0.004 * (turn - 360) / delta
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
            if not ground or speed >= 0.1:
                stop = None
            elif stop is None:
                stop, rollout = t, distance
            if row['armed'] == '0' and disarm is None:
                disarm = t
            require(int(row['armed']) == (disarm is None), f'Unexpected arming change at {t}')
            last_n, last_e, last_ground, last_vd, last_yaw = n, e, ground, vd, yaw
    require(list(steps) == list(range(8)) and first_turn is not None and contact is not None
            and stop is not None and disarm is not None and contact <= stop <= disarm - 0.5
            and t - disarm >= 4 - 1e-8, 'Incomplete flight, stop or 4s disarm tail')
    compare(release, peak_m=peak, turn_deg=turn, orbit_s=steps[2], end_s=t)
    compare(metrics, first_turn_s=first_turn, samples=i + 1)
    a = metrics['landing']
    compare(a, orbit_exit_s=steps[3], approach_s=steps[7], touchdown_s=contact, stopped_s=stop,
            disarm_s=disarm, rollout_m=rollout, touchdown_ground_speed_mps=groundspeed,
            sink_before_contact_mps=sink, max_centerline_error_m=deviation,
            beyond_aim_m=185 - touchdown[1], bounces=losses)
    require(a['touchdown_ne_m'] == touchdown and a['final_ne_m'] == [n, e]
            and 0 <= zero + round(disarm * 1e6) - result['px4']['disarm_us'] <= 8000,
            'Kestrel-E landing position or clock')
    print(f'Kestrel-E fw6: {i + 1} matched controls, {turn:.6f} deg, touchdown {contact:.3f} s, '
          f'stop {stop:.3f} s, slide {rollout:.6f} m, {losses} bounces, CSV disarm {disarm:.3f} s')


def check_x500(path, result):
    flight = result['flight']
    start, circle, box, rtl, end = flight['phase_us']
    require(start == result['arm_us'] < circle < box < rtl < end == result['px4']['disarm_us'], 'X500 phases')
    with (path.parent / 'orbit.csv').open(newline='') as f:
        orbit = list(csv.DictReader(f))
    stamps = [int(r['boot_ms']) for r in orbit]
    require(circle <= 1000 * stamps[0] < 1000 * stamps[-1] <= box
            and all(a < b for a, b in zip(stamps, stamps[1:])), 'Orbit timing')
    theta = [math.atan2(float(r['east_m']) - 30, float(r['north_m'])) for r in orbit]
    turn = math.degrees(math.fsum(math.remainder(b - a, math.tau) for a, b in zip(theta, theta[1:])))
    require(360 <= turn < 365 and abs(turn - float(orbit[-1]['progress_deg'])) < 1e-6, 'Orbit incomplete')
    with path.open(newline='') as f:
        rows = list(csv.DictReader(f))
    t = [float(r['time_s']) for r in rows]
    require(all(abs(v - 0.052 * i) < 1e-8 for i, v in enumerate(t, 1)), 'X500 CSV sampling grid')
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
                dn = max(-n, n - 120, 0)
                de = max(-80 - e, e, 0)
                lateral.append(min(math.hypot(dn, min(abs(e), abs(e + 80))),
                                   math.hypot(de, min(abs(n), abs(n - 120)))))

    def rms(values):
        return math.sqrt(math.fsum(v * v for v in values) / len(values))

    landing = math.hypot(n, e)
    compare(flight, orbit_deg=turn, peak_m=peak, radius_rmse_m=rms(radial), box_rmse_m=rms(lateral),
            altitude_rmse_m=rms(height), landing_m=landing)
    print(f'X500 x6: {len(rows)} samples, {turn:.6f} deg, first contact {t[contact]:.3f} s, '
          f'{losses} contact losses, stable {t[stable]:.3f} s, offset {landing:.6f} m, CSV disarm {t[off]:.3f} s')


def check_regressions():
    missing = load(ROOT / 'traces/missing-lib/session.json')
    require(missing['stage'] == 'libraries' and 'libkestrel_wing_hil.so' in missing['error'],
            'missing-lib regression')

    port = load(ROOT / 'traces/port-conflict/session.json')
    require(port['stage'] == 'ports' and '14559' in port['error']
            and 'Address already in use' in port['error'], 'port-conflict regression')

    ekf_dir = ROOT / 'traces/x5-ekf'
    blocked = load(ekf_dir / 'ekf-blocked.json')
    recovered = load(ekf_dir / 'ekf-recovered.json')
    require(blocked['issue'] == 'Ekf' and blocked['flags'] == 0x4a5 and blocked['satellites'] == 10
            and recovered['issue'] is None and recovered['flags'] == 0x3bf, 'EKF regression')

    fw5_dir = ROOT / 'traces/fw5-failed'
    fw5_session = load(fw5_dir / 'session.json')
    fw5_diag = load(fw5_dir / 'diagnostics.json')
    fw5_log = read(fw5_dir / 'sim.log')
    require('Simulator exit 1' in fw5_session['error']
            and 'PX4 actuator publication timestamp mismatch' in fw5_log
            and fw5_diag['hil']['sensor_us'] == 302060000 and not fw5_diag['hil']['armed'],
            'fw5 failure archive')

    mirror = {r['label']: r for r in load_jsonl(ROOT / 'traces/mirror/actions.jsonl')}
    require(mirror['waiting']['snapshot']['monitor_only']
            and mirror['waiting']['snapshot']['issue'] == 'Heartbeat'
            and mirror['connected']['snapshot']['issue'] is None
            and mirror['locked-loss']['snapshot']['issue'] == 'HeartbeatLost'
            and mirror['locked-loss']['no_reply']
            and mirror['locked-loss']['other_port'] != mirror['locked-loss']['port']
            and mirror['recovered']['snapshot']['issue'] is None
            and mirror['stopped']['still_running'] and mirror['stopped']['port_free']
            and 'Disarmed' in read(ROOT / 'traces/mirror/post-stop.txt'), 'mirror regression')

    existing = {r['label']: r for r in load_jsonl(ROOT / 'traces/existing-qgc/actions.jsonl')}
    existing_session = load(ROOT / 'traces/existing-qgc/session.json')
    require(existing_session['qgc'] == 'external' and existing_session['qgc_pid'] is None
            and 14550 not in existing_session['ports']
            and existing['stopped']['still_running'] and existing['stopped']['owned_gone'],
            'existing-qgc regression')

    managed = {r['label']: r for r in load_jsonl(ROOT / 'traces/managed-debug/actions.jsonl')}
    t_pause = managed['paused']['snapshot']['paused_tick']
    t_step = managed['step']['snapshot']['paused_tick']
    require(t_pause is not None and t_step == t_pause + 1
            and managed['step']['snapshot']['hil']['sensor_us']
            == managed['paused']['snapshot']['hil']['sensor_us'] + 4000
            and managed['resumed']['snapshot']['paused_tick'] is None
            and managed['lost']['snapshot']['issue'] == 'HeartbeatLost'
            and not managed['lost']['snapshot']['qgc_restart_allowed']
            and managed['restarted']['old_pid'] != managed['restarted']['new_pid']
            and managed['paused again']['snapshot']['paused_tick'] is not None
            and managed['stopped']['owned_gone'], 'managed-debug regression')
    print('Fault, mode-isolation, debug, and fw5 failure archives verified: 7 suites')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--no-images', action='store_true', help='Skip checking JPEG screenshots')
    args = parser.parse_args()
    index = load(ROOT / 'media.json')
    files(index, not args.no_images)
    results = load(ROOT / 'results.json')
    require(results['home'] == HOME, 'Unexpected site')
    check_x500(check_flight_common(index, 'x6', results['x500'], True), results['x500'])
    check_wing(check_flight_common(index, 'fw6', results['kestrel_e'], False), results['kestrel_e'])
    check_regressions()

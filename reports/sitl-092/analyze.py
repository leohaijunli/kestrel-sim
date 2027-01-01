"""Recompute the two Studio flights from their original run directories (offline)."""

import argparse
import csv
import json
from pathlib import Path
import shutil
import sys
import tempfile

import numpy as np
from pymavlink import mavutil
from pyulog import ULog

# Keep the original Saanich timing, geometry and mission readback checks identical.
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'sitl-091'))
from recompute import (HOME, REV, box, check_origin, commands, consecutive, digest,
                       esc_info, esc_status, esc_summary, hil, load, measure, px4_site,
                       readback, require)

QGC = (255, 190)
PX4 = (1, 1)


def check_item(msg, spec):
    a, b, c, d, lat, lon, alt = spec['params']
    require(msg.command == spec['command'] and msg.autocontinue == spec['autoContinue'],
            f'Unexpected command at {msg.seq}')
    if msg.command in (16, 19, 21, 22):
        require(msg.frame in (3, 6) and abs(msg.x - round(lat * 1e7)) <= 2
                and abs(msg.y - round(lon * 1e7)) <= 2 and abs(msg.z - alt) < .05,
                f'Wrong location or altitude at {msg.seq}')
    if msg.command == 19:
        require([msg.param1, msg.param2, msg.param3, msg.param4] == [a, b, c, d] == [32, 1, 90, 1],
                'Changed timed loiter')
    if msg.command in (178, 21):
        require([msg.param1, msg.param2] == [a, b], 'Changed speed or landing parameters')


def telemetry(folder, mission, quad):
    """Use QGC's recorded packets, including the deliberate refusal and second press."""
    path = folder / 'qgc.mavlink'
    log = mavutil.mavlogfile(str(path))
    items = mission['items']
    groups = {}
    uploads, acks, counts, modes, arm, replies, beats = [], [], [], [], [], [], []
    homes, positions = [], []
    try:
        while (m := log.recv_msg()) is not None:
            kind = m.get_type()
            t = round(m._timestamp * 1000)
            src = m.get_srcSystem(), m.get_srcComponent()
            require(kind != 'BAD_DATA', 'Invalid telemetry packet')
            if kind in ('UNKNOWN_290', 'ESC_INFO'):
                esc_info(m, groups)
            if src == QGC and getattr(m, 'target_system', None) == 1:
                if kind == 'MISSION_COUNT' and m.mission_type == 0:
                    counts.append([t, m.count])
                if kind == 'MISSION_ITEM_INT' and m.mission_type == 0:
                    check_item(m, items[m.seq])
                    uploads.append([t, m.seq, m.command])
                if kind == 'SET_MODE':
                    modes.append([t, m.custom_mode])
                if kind == 'COMMAND_LONG' and m.command == 400:
                    require(m.target_component == 1 and m.param1 == 1 and m.param2 == 0,
                            'Unexpected disarm or force request')
                    arm.append([t, m.confirmation, m.param2])
            if src != PX4:
                continue
            if kind == 'MISSION_ACK' and m.mission_type == 0:
                acks.append([t, m.type, m.target_system, m.target_component])
            if kind == 'COMMAND_ACK' and m.command == 400:
                replies.append([t, m.result, m.target_system, m.target_component])
            if kind == 'HEARTBEAT':
                state = [m.custom_mode, bool(m.base_mode & 128)]
                if not beats or beats[-1][1:] != state:
                    beats.append([t, *state])
            if kind == 'HOME_POSITION':
                homes.append((t, m.latitude, m.longitude, m.altitude))
            if kind == 'GLOBAL_POSITION_INT':
                positions.append((t, m.lat, m.lon, m.alt))
    finally:
        log.close()

    (count, n), = counts
    ack, = acks
    require(n == len(items) and [s for _, s, _ in uploads] == list(range(n))
            and count <= uploads[0][0] <= uploads[-1][0] <= ack[0] and ack[1:] == [0, *QGC],
            'Missing mission upload or PX4 acceptance')
    require(any(ack[0] <= t <= arm[0][0] and m == 0x04040000 for t, m in modes), 'Missing AUTO.MISSION')
    ui = [json.loads(line) for line in (folder / 'ui.jsonl').read_text().splitlines()]
    press = [e for e in ui if e['event'] == 'long press Start Mission']
    release = [e for e in ui if e['event'] == 'release']
    expected = [1, 0] if quad else [0]
    attempts = []
    last = ack[0]
    for begin, finish, req, reply, result in zip(press, release, arm, replies, expected, strict=True):
        down, up = (e['when_ns'] // 1_000_000 for e in [begin, finish])
        require(last <= down < up and down <= req[0] <= up + 500 and req[1] == 255
                and reply[0] >= req[0] and reply[1:] == [result, *QGC], 'Inconsistent Start Mission or ARM')
        attempts.append(dict(press_ms=down, release_ms=up, arm_ms_confirmation_param2=req,
                             ack_ms_result_target=reply))
        last = reply[0]
    first = next(i for i, b in enumerate(beats) if b[2])
    require(beats[first][0] >= arm[-1][0] and beats[first][1] == 0x04040000
            and all(b[2] for b in beats[first:-1]) and not beats[-1][2], 'Invalid armed heartbeat interval')

    def fix(records):
        t, lat, lon, alt = next(r for r in reversed(records) if r[0] <= arm[-1][0])
        return dict(unix_ms=t, **check_origin(lat / 1e7, lon / 1e7, alt / 1000,
                                             mission['plannedHomePosition'][2]))

    return dict(sha256=digest(path), source=QGC, target=PX4, invalid_packets=0,
                mission_count_ms=count, mission_ack_ms_result_target=ack, items_ms_seq_command=uploads,
                mode_ms_custom=modes, attempts=attempts, heartbeat_changes_ms_custom_armed=beats,
                home_before_arm=fix(homes), position_before_arm=fix(positions),
                esc_info=esc_summary(groups, 4 if quad else 9))


def check_px4(u, quad, n, terminal, mission):
    params = u.initial_parameters
    require(u.msg_info_dict['ver_hw'] == 'PX4_SITL' and u.msg_info_dict['ver_sw'] == REV
            and not u.dropouts and params['SYS_AUTOSTART'] == (4001 if quad else 1032)
            and params['MAV_SYS_ID'] == 1 and params['SENS_IMU_MODE'] == 1
            and params['EKF2_MULTI_IMU'] == 0, 'PX4 build, logging or airframe')
    status = u.get_dataset('vehicle_status').data
    armed = np.flatnonzero(status['arming_state'] == 2)
    require(len(armed) and np.all(np.diff(armed) == 1) and not status['failsafe'][armed].any()
            and not status['gcs_connection_lost'][armed].any(), 'Arming, failsafe or GCS loss')
    start = int(status['armed_time'][armed[0]])
    end = int(status['timestamp'][armed[-1] + 1])
    nav = consecutive(status['nav_state'][armed])
    px = commands(u)
    px['esc_status'] = esc_status(u, 4 if quad else 9)
    px['disarm_us'] = end
    px['disarm_reason'] = int(status['latest_disarming_reason'][armed[-1] + 1])
    require(px['disarm_reason'] == 6 and any('Disarmed by landing' in text for _, text in px['commander']),
            'No automatic disarm')
    requests = px['command_us_id_source_confirmation']
    replies = px['ack_us_id_result_target']
    results = [1, 0] if quad else [0]
    require([r[2:] for r in requests if r[1] == 400] == [[*QGC, 255]] * len(results)
            and [r[2:] for r in replies if r[1] == 400] == [[a, *QGC] for a in results],
            'Wrong ARM sender or ACK results in ULog')
    m = u.get_dataset('mission_result').data
    active = (m['timestamp'] >= start) & (m['timestamp'] < end)
    done = active & (m['finished'] == 1) & (m['seq_reached'] == n - 1) & (m['seq_current'] == n - 1)
    require(done.any() and m['valid'][active].all() and not m['failure'][active].any()
            and np.all(m['seq_total'][active] == n) and len(np.unique(m['mission_id'][active])) == 1,
            'Incomplete or replaced mission')
    seq = consecutive(m['seq_current'][active])
    px['mission_finished_us'] = int(m['timestamp'][done][0])
    if quad:
        require([i for i in seq if i >= 2] == [2, 26, 27, 28, 29, 30] and 21 in nav and 5 in nav
                and [r[2:4] for r in requests if r[1] == 34] == [[253, 191]]
                and [r[2:] for r in replies if r[1] == 34] == [[0, 253, 191]], 'Orbit or resume')
        px['auth_changes'] = [list(c) for c in u.changed_parameters if c[1] == 'COM_ARM_AUTH_REQ']
        (changed, _, value), = px['auth_changes']
        require(params['COM_ARM_AUTH_REQ'] == 1 and value == 0 and changed < start
                and any(r[1:3] == [400, 1] and r[0] < changed for r in replies), 'Auth recovery')
    else:
        require(seq == list(range(8)) and 'armed=True mode=AUTO.MISSION seq=0 items=8' in terminal,
                'Incomplete fixed-wing verification')
        px['readback'] = readback(terminal, mission['items'])
    return dict(arm_us=start, px4=px, mission_sequence=seq, nav_states=nav,
                mission_id=int(m['mission_id'][active][0]), site=px4_site(u, start, mission['plannedHomePosition']),
                airframe=params['SYS_AUTOSTART'], ulog_dropouts=len(u.dropouts),
                failsafe_samples=0, gcs_lost_samples=0)


def flight(folder, quad):
    run = load(folder / 'inputs.json')
    launch = load(folder / 'launch.json')
    exit_info = load(folder / 'exit.json')
    session = load(folder / 'session.json')
    require(run['network'] == [[1, 'lo']] and launch['diagnostics'] and launch['studio_pipe']
            and launch['debug_control'] and launch['profile'] == 'release' and launch['qgc']
            and not launch['external_qgc'] and session['qgc'] == 'managed'
            and session['stamp'] == 'source_requested' and session['commit'] == REV
            and session['stage'] == ('stopped' if quad else 'finished')
            and session == exit_info['session'] == dict(run['session'], stage=session['stage'])
            and exit_info['processes_gone'] and exit_info['hashes_unchanged'], 'Studio session or cleanup')
    plan = folder / ('X500-Box60.plan' if quad else 'Kestrel-E.plan')
    config = folder / 'config.json'
    mission = load(plan)['mission']
    n = 31 if quad else 8
    require(load(config)['home'] == HOME and len(mission['items']) == n and
            mission['plannedHomePosition'][:2] == [HOME['lat_deg'], HOME['lon_deg']]
            and abs(mission['plannedHomePosition'][2] - (19.35 if quad else 20.16)) < 1e-6
            and all(digest(p) == run['sha256'][p.name] for p in (plan, config)), 'Plan or home')
    qgc = telemetry(folder, mission, quad)
    terminal = (folder / 'sim.log').read_text(errors='replace')
    log, = folder.glob('log/*/*.ulg')
    u = ULog(str(log), ['vehicle_command', 'vehicle_command_ack', 'vehicle_status', 'mission_result',
                        'home_position', 'vehicle_global_position', 'vehicle_land_detected',
                        'esc_status', 'failure_detector_status'])
    data = check_px4(u, quad, n, terminal, mission)
    finish = (folder / 'final-checks.txt').read_text()
    require(all(v in finish for v in ['Disarmed', 'in failsafe: no', 'finished: True', 'failure: False',
                                      f'mission_id: {data["mission_id"]}']), 'Missing PX4 final checks')
    trace, _, _ = hil(folder, quad, terminal, not quad)
    end = data['px4']['disarm_us']
    trace['arm_to_first_us'] = trace['first_us'] - data['arm_us']
    trace['last_to_disarm_us'] = end - trace['last_us']
    if quad:
        # Adapt the Studio CSV layout to the existing Box60 analysis in a
        # temporary directory. Never create a file inside the original archive.
        with tempfile.TemporaryDirectory() as td:
            work = Path(td)
            (work / 'logs').mkdir()
            for path in ['orbit.csv', 'orbit.log']:
                shutil.copyfile(folder / path, work / path)
            shutil.copyfile(folder / 'flight.csv', work / 'logs/x500_gps.csv')
            result = box(work, data['arm_us'], end, u.get_dataset('mission_result').data, u)
    else:
        with (folder / 'controls.csv').open() as f:
            zero = trace['control_start_us'] = int(next(csv.DictReader(f))['sensor_us'])
        result = dict(release=load(folder / 'release.json'), metrics=measure(folder))
        require(result['metrics'] == load(folder / 'metrics.json') and
                zero + round(result['metrics']['landing']['px4_disarm_s'] * 1e6) == end,
                'Landing report disagrees with PX4 or trajectory')
    return dict(run=Path(launch['out']).name, inputs_sha256=run['sha256'],
                ulog_sha256=digest(log), trajectory_sha256=digest(folder / 'flight.csv'),
                qgc=qgc, **data, flight=result, hil=trace)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('x500', type=Path)
    parser.add_argument('wing', type=Path)
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    a, b = flight(args.x500, True), flight(args.wing, False)
    # Only Kestrel-E loads the HIL shared object. It was rebuilt after the
    # failed post-disarm recording, between the two accepted flights.
    def shared(run):
        return {k: v for k, v in run['inputs_sha256'].items()
                if k != 'libkestrel_wing_hil.so' and not k.endswith(('.plan', '.json'))}

    require(shared(a) == shared(b), 'Different common Release inputs')
    text = json.dumps(dict(home=HOME, px4_revision=REV, x500=a, kestrel_e=b),
                      indent=2, ensure_ascii=False, allow_nan=False) + '\n'
    if args.out:
        args.out.write_text(text, encoding='utf-8', newline='\n')
    else:
        print(text, end='')


if __name__ == '__main__':
    main()

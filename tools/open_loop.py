"""Offline PX4 ULog → KestrelSim quad model. No PX4 process, ports or controller."""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np

from flight_report import save_json
from replay_inputs import MOTORS, PWM, align, describe, numbers, read_log
from ulog_align import ROOT, require
from quad_replay import ReplayQuad


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('ulog', type=Path, help='PX4 .ulg file')
    p.add_argument('--inspect', action='store_true', help='list available airborne windows, clocks and rates only')
    p.add_argument('--native', action='store_true', help='only write Studio data files')
    p.add_argument('--out', type=Path, help='new directory for report.html, summary.json and replay.csv')
    p.add_argument('--mode', choices=['environment', 'continuous', 'segmented'], default='environment',
                   help='drive from logged state every tick (default), once, or at fixed intervals')
    p.add_argument('--start', type=float, help='seconds from the ULog header timestamp, inclusive')
    p.add_argument('--end', type=float, help='seconds from the ULog header timestamp, exclusive')
    p.add_argument('--segment', type=float, default=1., help='seconds between state resets in segmented mode')
    p.add_argument('--origin', help='EKF local origin lat_deg,lon_deg,alt_msl_m (default: vehicle_local_position)')
    m = p.add_mutually_exclusive_group()
    m.add_argument('--config', type=Path, help='KestrelSim project to resolve with kestrel_headless (default: X500)')
    m.add_argument('--model-json', type=Path, help='assembled model.json snapshot from Studio or a previous run')
    p.add_argument('--vehicle', type=int, default=1, help='one-based vehicle number for --config')
    p.add_argument('--source', choices=[MOTORS, PWM], default=MOTORS, help='PX4 instance 0, normalized thrust or PWM µs')
    p.add_argument('--order', default='1,2,3,4', help='one-based PX4 channels in model order: FR,RL,FL,RR')
    p.add_argument('--pwm', default='1000,2000', help='min,max pulse widths in µs for actuator_outputs')
    p.add_argument('--idle', type=float, help='zero-command fraction of rated speed (default: 0; SITL motors: project)')
    p.add_argument('--thrust-factor', type=float, help='override logged THR_MDL_FAC (actuator_motors only)')
    p.add_argument('--wind', default='auto', help='auto: logged EKF wind or project; log, project, or N,E,D m/s')
    p.add_argument('--temperature', type=float, help='sea-level temperature °C')
    p.add_argument('--pressure', type=float, help='sea-level pressure hPa')
    p.add_argument('--humidity', type=float, help='relative humidity at initial altitude, %%')
    p.add_argument('--density', choices=['model', 'log'], default='model', help='density for loads: JSBSim or vehicle_air_data.rho')
    p.add_argument('--scale-rotors', action='store_true', help='scale thrust, hub drag and aerodynamic moments by rho/1.225')
    p.add_argument('--cda', default='0,0,0', help='airframe CdA in FRD, m² (zero disables that axis)')
    p.add_argument('--arm', default='0,0,0', help='centre of pressure relative to CG, FRD metres')
    return p


def project_model(path, vehicle):
    """Use the Rust assembler. An old binary must never enter normal flight."""
    require(path.is_file() and vehicle > 0, '请检查配置路径及从 1 开始的飞行器编号')
    target = Path(os.getenv('CARGO_TARGET_DIR', ROOT/'target'))
    name = 'kestrel_headless.exe' if os.name == 'nt' else 'kestrel_headless'
    targets = [target]
    if os.getenv('CARGO_BUILD_TARGET'):
        targets.insert(0, target/os.environ['CARGO_BUILD_TARGET'])
    elif os.name == 'nt':
        targets.append(target/'x86_64-pc-windows-msvc')
    dirs = ([Path(os.environ['KESTREL_BIN_DIR'])] if os.getenv('KESTREL_BIN_DIR') else
            [ROOT/'bin', *(t/p for t in targets for p in ('release', 'debug'))])
    for folder in dirs:
        binary = (folder/name).resolve()
        if not binary.is_file():
            continue
        if b'--replay-model' not in subprocess.run([binary, '--help'], capture_output=True, timeout=10).stdout:
            continue
        result = subprocess.run([binary, '--replay-model', str(vehicle), path.resolve()],
                                capture_output=True, timeout=10, encoding='utf-8', errors='replace')
        require(result.returncode == 0, result.stderr.strip())
        return json.loads(result.stdout)
    raise ValueError('请先构建可导出模型的程序：cargo build --locked --no-default-features --bin kestrel_headless')


def load_model(args):
    if args.config:
        m = project_model(args.config, args.vehicle)
    elif args.model_json:
        m = json.loads(args.model_json.read_text(encoding='utf-8-sig'))
    else:
        preset = json.loads((ROOT/'config/x500_px4_gps.json').read_text(encoding='utf-8-sig'))
        m = dict(model='X500', dt=preset['dt'], physics=None, project_home=preset['home'],
                 wind_ned_mps=preset['wind_ned_mps'], weather=preset.get('weather', {}),
                 esc_idle_fraction=preset['vehicles'][0]['hil_tcp']['esc_idle_fraction'])
    require(m['model'] in ('X500', 'IronMan650', 'F450') and .0005 <= m['dt'] <= .05,
            '请使用内置四旋翼模型，步长 0.0005 至 0.05 秒')
    require(len(m['wind_ned_mps']) == 3 and all(map(math.isfinite, m['wind_ned_mps'])), '项目风速无效')
    physics = m.get('physics')
    require(physics or m['model'] != 'F450', 'F450 需要启用工作台物理参数')
    if physics:
        # Snapshots are also accepted from disk. Check every value used to
        # construct the JSBSim XML, even if the caller bypassed Studio.
        def vector(v, n):
            return len(v) == n and all(math.isfinite(x) for x in v)
        body = physics['body']
        require(0 < body['mass'] <= 40000 and vector(body['cg'], 3) and vector(body['inertia'], 6), '机体参数无效')
        a, b, c, d, e, f = body['inertia']
        require(np.linalg.eigvalsh([[a, d, e], [d, b, f], [e, f, c]])[0] > 0, '惯量矩阵须正定')
        require(len(physics['motors']) == 4, '请配置四台电机')
        for motor in physics['motors']:
            require(vector(motor['pos'], 3) and isinstance(motor['ccw'], bool)
                    and all(0 < motor[k] <= 1e5 for k in ('rise', 'fall', 'omega', 'k', 'arm'))
                    and 0 <= motor.get('prop_izz', 0) <= 1, '电机参数无效')
    weather = dict(temperature_c=15., pressure_hpa=1013.25, humidity_pct=0., seed=42,
                   gust_mps=0., turbulence_mps=0.)
    weather.update(m['weather'])
    for key, value, lo, hi in [('temperature_c', args.temperature, -60, 55),
                               ('pressure_hpa', args.pressure, 850, 1100),
                               ('humidity_pct', args.humidity, 0, 100),
                               ('gust_mps', None, 0, 50), ('turbulence_mps', None, 0, 20)]:
        if value is not None:
            weather[key] = value
        require(lo <= weather[key] <= hi, f'{key} 范围 {lo} 到 {hi}')
    m['weather'] = weather
    return m


def simulate(x, info, args, model):
    cda = numbers(args.cda, 3, '机身 CdA')
    arm = numbers(args.arm, 3, '压心相对重心位置')
    require(min(cda) >= 0, '机身 CdA 不能为负')
    notes = info['notes']
    if not any(cda):
        notes.append('CdA 三轴均为 0，未启用附加机身阻力。')
        if not args.scale_rotors:
            notes.append('沿用原旋翼系数，密度仅用于大气和动压计算。要改变载荷，请填入 CdA 或启用旋翼密度修正。')
    if info['wind_source'] != 'project':
        model['weather'].update(gust_mps=0., turbulence_mps=0.)
    if info['hardware'] == 'PX4_SITL':
        notes.append('此 ULog 来自 PX4 SITL，结果仅用于检查模型与仿真日志的差异。')
    home = model.get('project_home')
    if home and not np.allclose(info['origin'], [home['lat_deg'], home['lon_deg'], home['alt_msl']],
                                rtol=0, atol=[1e-7, 1e-7, .01]):
        notes.append('项目 Home 与回放原点不同。用回放原点转换航迹并计算环境，未移动地景。')
    n, dt = len(x.times), model['dt']
    segment = n
    if args.mode == 'segmented':
        require(math.isfinite(args.segment) and 2*dt <= args.segment <= 1e5,
                f'分段长度至少为两步（{2*dt:g} 秒）')
        segment = round(args.segment/dt)
    env = args.mode == 'environment'
    reset = np.arange(n) % segment == 0
    q = ReplayQuad(model, info['origin'], x.state[0], x.command[0], cda, arm, args.scale_rotors)
    if not q.quad.p.get('drag'):
        notes.append('该机型没有预设的旋翼平面阻力和滚转力矩系数。')
    if q.quad.battery:
        notes.append('启用项目电池模型，按项目初始荷电状态起算，未由实测电压修正。')
    info.update(mode=args.mode, model=model['model'], dt=dt, n=n,
                first_s=(x.times[0]-info['start_us'])/1e6, last_s=(x.times[-1]-info['start_us'])/1e6,
                segment_s=segment*dt if args.mode == 'segmented' else None,
                reset_count=int(reset.sum())-1, initial_state=x.state[0].tolist(),
                initial_omega_rad_s=q.initial_speed, profile=q.quad.p,
                wind_initial_ned_mps=x.wind[0].tolist(), weather=model['weather'],
                density_source=args.density, scale_rotors=args.scale_rotors, cda_m2=cda,
                arm_frd_m=arm, gravity_model=int(q.f['simulation/gravity-model']),
                project_home=home, jsbsim=q.f.get_version())
    results = {}
    if not env:
        results['state'] = np.empty_like(x.state)
    for i in range(n):
        if env or reset[i]:
            q.set_state(x.state[i])
        if not env:
            results['state'][i] = q.state()
        row = q.evaluate(x.command[i], x.wind[i], x.log['density'][i, 0] if args.density == 'log' else None)
        if not i:
            results.update({k: np.empty((n, np.size(v))) for k, v in row.items()})
        for key, value in row.items():
            results[key][i] = value
        if not env and i+1 < n and not reset[i+1]:
            q.propagate(reset[i])
        if (i+1) % 1000 == 0:
            print(f'计算 {i+1} / {n} · {(i+1)*100/n:.0f}%', flush=True)
    require(all(np.isfinite(v).all() for v in results.values()), '模型计算发散，请缩短航段或检查配置')
    return results, reset


def output_dir(path):
    if path:
        require(not path.exists() or (path.is_dir() and not any(path.iterdir())), '请指定空目录，避免覆盖已有报告')
        path.mkdir(parents=True, exist_ok=True)
        return path.resolve()
    from sitl import logs_root
    root = logs_root()
    root.mkdir(parents=True, exist_ok=True)
    return Path(tempfile.mkdtemp(prefix='open-loop-', dir=root))


def main(argv):
    args = parser().parse_args(argv)
    try:
        data, metadata = read_log(args.ulog)
        info = describe(data, metadata, args.source)
        if args.inspect:
            if args.out:
                save_json(output_dir(args.out)/'inspection.json', info)
            print(json.dumps(info, ensure_ascii=False, indent=2, allow_nan=False))
            return 0
        os.environ.setdefault('JSBSIM_DEBUG', '0')
        from replay_report import write_report
        model = load_model(args)
        x = align(data, info, args, model)
        del data
        dest = output_dir(args.out)
        print(f'回放 {len(x.times)} 步 · {model["model"]} · {args.mode}', flush=True)
        results, reset = simulate(x, info, args, model)
        print('写入对比数据和曲线…', flush=True)
        save_json(dest/'model.json', model)
        write_report(dest, x, results, reset, info, native=args.native)
        print('Report', dest/('summary.json' if args.native else 'report.html'), flush=True)
        return 0
    except ImportError as e:
        print(f'回放依赖缺失：{e}。请安装 jsbsim==1.3.3、pyulog==1.4.0 和 numpy', file=sys.stderr)
    except (OSError, KeyError, ValueError, TypeError, IndexError, ArithmeticError,
            RuntimeError, subprocess.SubprocessError) as e:
        print(f'无法回放：{e}', file=sys.stderr)
    return 1


if __name__ == '__main__':
    raise SystemExit(main(sys.argv[1:]))

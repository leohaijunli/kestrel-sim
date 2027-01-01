"""PX4 ULog time bases, airborne windows and signals for offline quad replay."""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from pyulog import ULog

from ulog_align import quat_to_euler_deg, require, sha256_file

POSITION = 'vehicle_local_position'
ATTITUDE = 'vehicle_attitude'
GYRO = 'vehicle_angular_velocity'
MOTORS = 'actuator_motors'
PWM = 'actuator_outputs'
AIR = 'vehicle_air_data'
ACCEL = 'vehicle_acceleration'
STATE = (POSITION, ATTITUDE, GYRO)
TOPICS = [*STATE, MOTORS, PWM, 'vehicle_status', 'vehicle_land_detected',
          'wind', 'estimator_wind', AIR, ACCEL]
RESETS = ('xy_reset_counter', 'z_reset_counter', 'vxy_reset_counter', 'vz_reset_counter',
          'heading_reset_counter', 'ref_timestamp', 'quat_reset_counter')


def numbers(value, size, label, kind=float):
    try:
        items = [kind(s.strip()) for s in value.replace('，', ',').split(',')]
        if len(items) == size and all(map(math.isfinite, items)):
            return items
    except (ValueError, OverflowError):
        pass
    raise ValueError(f'{label} 需要 {size} 个以逗号分隔的有限数值')


def clock(name, data):
    # Motor timestamp_sample identifies the *sensor input* to PX4. Applying
    # the resulting command then would move its effect backwards in time.
    key = 'timestamp'
    if name not in (MOTORS, PWM, 'vehicle_status', 'vehicle_land_detected'):
        if 'timestamp_sample' in data and np.all(data['timestamp_sample'] > 0):
            key = 'timestamp_sample'
    t = np.asarray(data[key], dtype=np.int64)
    require(len(t) and np.all(np.diff(t) >= 0), f'{name}.{key} 时间戳倒退或为空')
    return key, t


def airborne(data, first, last):
    spans = [(first, last)]
    for name, field, value in [('vehicle_status', 'arming_state', 2),
                               ('vehicle_land_detected', 'landed', 0)]:
        if name not in data or field not in data[name]:
            continue
        _, t = clock(name, data[name])
        active = np.asarray(data[name][field]) == value
        bounds = np.flatnonzero(np.diff(np.r_[0, active.astype(int), 0])).reshape(-1, 2)
        ranges = [(int(t[i]), int(t[j]) if j < len(t) else last) for i, j in bounds]
        spans = [(max(a, c), min(b, d)) for a, b in spans for c, d in ranges
                 if max(a, c) < min(b, d)]
    return spans


def read_log(path):
    require(path.is_file() and path.suffix.lower() == '.ulg', f'请选择 PX4 .ulg 文件：{path}')
    try:
        u = ULog(str(path), TOPICS)
    except Exception as e:
        raise ValueError(f'ULog 读取失败：{e}') from e
    require(not u.file_corruption, 'ULog 损坏，请使用原始完整日志')
    data = {d.name: d.data for d in u.data_list if d.multi_id == 0}
    # An arbitrary EKF instance may not be the primary estimator.
    if sum(d.name == 'estimator_wind' for d in u.data_list) > 1:
        data.pop('estimator_wind', None)
    info = dict(name=path.name, sha256=sha256_file(path), start_us=int(u.start_timestamp),
                hardware=u.msg_info_dict.get('ver_hw', 'unknown'),
                firmware=u.msg_info_dict.get('ver_sw', 'unknown'),
                parameters={k: v for k, v in u.initial_parameters.items()
                            if k in ('CA_ROTOR_COUNT', 'MAV_TYPE', 'THR_MDL_FAC', 'SYS_AUTOSTART')
                            or k.startswith('PWM_MAIN_FUNC')},
                changes=[(int(t), k) for t, k, _ in u.changed_parameters
                         if k.startswith(('CA_ROTOR', 'THR_MDL_FAC', 'PWM_MAIN_FUNC'))],
                dropouts=[(int(d.timestamp), int(d.duration)) for d in u.dropouts])
    return data, info


def describe(data, info, source):
    t0 = info['start_us']
    topics, changes = {}, []
    for name, d in data.items():
        key, t = clock(name, d)
        delta = np.diff(t)
        positive = delta[delta > 0]
        topics[name] = dict(clock=key, n=len(t), first_us=int(t[0]), last_us=int(t[-1]),
                            hz=round(1e6/np.median(positive), 3) if len(positive) else 0.,
                            max_gap_ms=float(max(delta, default=0))/1000)
        for field in RESETS:
            if field in d:
                for j in np.flatnonzero(np.diff(d[field])) + 1:
                    changes.append(dict(field=field, time_s=(int(t[j])-t0)/1e6))
    for name in (*STATE, source):
        require(name in topics, f'ULog 缺少 {name} 实例 0；请检查日志主题或电机来源')
    first = max(t0, *(topics[n]['first_us'] for n in (*STATE, source)))
    last = min(topics[n]['last_us'] for n in (*STATE, source))
    spans = airborne(data, first, last)
    require(spans, '未找到电机、位置、姿态、角速度均有记录的空中航段')
    windows = [[(a-t0)/1e6, (b-t0)/1e6] for a, b in spans]
    start, end = max(windows, key=lambda x: x[1]-x[0])
    # The landed flag can clear during spool-up, and activate after touchdown.
    margin = min(3., (end-start)/10)
    return dict(info, topics=topics, resets=changes, source=source, windows_s=windows,
                suggested_s=[round(start+margin, 6), round(end-margin, 6)])


def grid(info, start, end, dt):
    start = info['suggested_s'][0] if start is None else start
    end = info['suggested_s'][1] if end is None else end
    require(math.isfinite(start) and math.isfinite(end) and end > start >= 0,
            '请填写相对日志起点的秒数，结束时间应晚于开始时间')
    require(any(a <= start < end <= b for a, b in info['windows_s']),
            f'请在同一空中航段内选择起止时间（日志秒）：{info["windows_s"]}')
    begin = info['start_us'] + round(start*1e6)
    stop = info['start_us'] + round(end*1e6)
    for stamp, duration in info['dropouts']:
        if stamp <= stop and stamp + 1000*duration >= begin:
            raise ValueError(f'选段包含 ULog 丢帧（{duration} ms），请缩短选段')
    for stamp, key in info['changes']:
        require(stamp > stop, f'{key} 在回放结束前发生修改，请核对电机配置后另选日志')
    n = math.ceil((stop-begin)/(dt*1e6))
    require(2 <= n <= 1_000_000, '选段须有 2 至 1,000,000 个计算时刻，请调整起止时间')
    return begin + np.arange(n)*dt*1e6


class Samples:
    """Select bracketing samples without extrapolation or interpolating over resets."""
    def __init__(self, name, data, times, max_gap_s=.25, hold=False):
        self.name = name
        d = data[name]
        _, t = clock(name, d)
        lo = np.searchsorted(t, times[0], side='right')-1
        hi = np.searchsorted(t, times[-1], side='left')
        require(lo >= 0 and hi < len(t), f'{name} 未覆盖所选航段')
        # If several samples share a timestamp the last publication wins.
        hi = np.searchsorted(t, t[hi], side='right')-1
        pick = np.r_[np.flatnonzero(np.diff(t[lo:hi+1])) + lo, hi]
        self.t = t[pick]
        require(np.all(np.diff(self.t) <= max_gap_s*1e6),
                f'{name} 采样间断超过 {max_gap_s:g} s，请另选连续航段')
        self.times = times
        self.left = np.searchsorted(self.t, times, side='right')-1
        if hold:
            pick = pick[:self.left[-1]+1]
        self.data = {key: a[pick] for key, a in d.items()}
        for key in RESETS:
            if key in self.data:
                require(not np.any(np.diff(self.data[key])),
                        f'{name}.{key} 发生重置，不能跨越重置时刻插值，请重新选段')

    def fields(self, keys):
        for k in keys:
            require(k in self.data, f'ULog 缺少 {self.name}.{k}')
        a = np.column_stack([self.data[k] for k in keys]).astype(float)
        require(np.isfinite(a).all(), f'{self.name} 存在无效值或未启用的通道：{keys}')
        return a

    def interpolate(self, keys):
        return np.column_stack([np.interp(self.times, self.t, v) for v in self.fields(keys).T])

    def angles(self):
        q = self.fields([f'q[{i}]' for i in range(4)])
        norm = np.linalg.norm(q, axis=1)
        require(np.all((norm > .9) & (norm < 1.1)), 'vehicle_attitude 存在无效四元数')
        q /= norm[:, None]
        # Interpolate on the short arc even across q/-q or a yaw wrap.
        flip = np.sum(q[1:]*q[:-1], axis=1) < 0
        q[1:] *= np.cumprod(np.where(flip, -1, 1))[:, None]
        q = np.column_stack([np.interp(self.times, self.t, v) for v in q.T])
        q /= np.linalg.norm(q, axis=1, keepdims=True)
        return np.column_stack(quat_to_euler_deg(*q.T))


def commands(data, times, info, args, model, notes):
    source = info['source']
    motors = Samples(source, data, times, hold=True)
    order = numbers(args.order, 4, '电机顺序', int)
    limit = 16 if source == PWM else 4
    require(len(set(order)) == 4 and min(order) >= 1 and max(order) <= limit,
            f'电机顺序应为 1 到 {limit} 内的 4 个不同编号')
    params = info['parameters']
    require(params.get('CA_ROTOR_COUNT', 4) == 4 and params.get('MAV_TYPE', 2) in (0, 2),
            '当前仅支持四旋翼，请核对 CA_ROTOR_COUNT 和 MAV_TYPE')
    idle, factor, pwm = args.idle, None, None
    if source == MOTORS:
        if 'reversible_flags' in motors.data:
            require(not (motors.data['reversible_flags'].astype(int) & 15).any(), '暂不支持可反转电机')
        raw = motors.fields([f'control[{i-1}]' for i in order])
        require(np.all((raw >= 0) & (raw <= 1)), '归一化电机指令必须在 [0,1] 内')
        factor = args.thrust_factor if args.thrust_factor is not None else params.get('THR_MDL_FAC')
        if factor is None:
            factor = 0.
            notes.append('缺少 THR_MDL_FAC，按 0 处理。')
        require(0 <= factor <= 1, 'THR_MDL_FAC 必须在 [0,1] 内')
        # Inverse of PX4 FunctionMotors: raw = a*x² + (1-a)*x.
        denom = (1-factor) + np.sqrt((1-factor)**2 + 4*factor*raw)
        u = np.divide(2*raw, denom, out=np.zeros_like(raw), where=denom > 0)
        if idle is None and info['hardware'] == 'PX4_SITL':
            idle = model['esc_idle_fraction']
            notes.append(f'SITL 沿用模型的怠速比例 {idle:g}，请核对原仿真器的 ESC 映射。')
    else:
        require(args.thrust_factor is None, 'PWM 已是输出量，请移除 THR_MDL_FAC 覆盖')
        pwm = numbers(args.pwm, 2, 'PWM 最小、最大值')
        require(0 < pwm[0] < pwm[1], '请核对 PWM 最小、最大值（μs）')
        raw = motors.fields([f'output[{i-1}]' for i in order])
        if 'noutputs' in motors.data:
            require(np.all(motors.data['noutputs'] >= max(order)), '所选 PWM 通道超出 noutputs')
        u = (raw-pwm[0])/(pwm[1]-pwm[0])
        require(np.all((u >= 0) & (u <= 1)), 'actuator_outputs 超出指定 PWM 范围，请检查单位、顺序和航段')
    if idle is None:
        idle = 0.
        notes.append('未指定怠速比例，使用 0。请核实指令、ESC 与转速之间的标定关系。')
    require(0 <= idle < 1, '怠速比例必须在 [0,1) 内')
    hz = info['topics'][source]['hz']
    if hz < .5/model['dt']:
        notes.append(f'电机记录约 {hz:g} Hz，模型 {1/model["dt"]:g} Hz。保持上一条指令，'
                     '无法恢复漏记的高频动作，短时峰值和轨迹漂移可能受影响。')
    info['mapping'] = dict(order=order, idle=idle, thrust_factor=factor, pwm_us=pwm,
                           hold='previous publication', initial_speed='first held target')
    return raw[motors.left], (idle + (1-idle)*u)[motors.left]


def reference(lp, override):
    if override:
        origin = numbers(override, 3, '原点纬度、经度、海拔')
    else:
        for key in ('xy_global', 'z_global'):
            if key in lp.data:
                require(np.all(lp.data[key]), '缺少全局参考，请用 --origin 指定 EKF 局部原点')
        require(all(k in lp.data for k in ('ref_lat', 'ref_lon', 'ref_alt')),
                '日志无地理参考，请用 --origin 指定 EKF 局部原点')
        loc = lp.fields(['ref_lat', 'ref_lon', 'ref_alt'])
        require(np.allclose(loc, loc[0], rtol=0, atol=1e-7), '选段内 EKF 原点发生变化，请重新选段')
        origin = loc[0].tolist()
    require(abs(origin[0]) < 90 and abs(origin[1]) <= 180 and -1000 < origin[2] < 30000,
            'EKF 原点的纬度、经度或海拔超出范围')
    return origin


def wind_series(data, times, choice, model, notes):
    if choice in ('auto', 'log'):
        for name in ('wind', 'estimator_wind'):
            if name not in data:
                continue
            try:
                sample = Samples(name, data, times, max_gap_s=2.)
                for key in ('variance_north', 'variance_east'):
                    if key in sample.data:
                        require(np.all(sample.data[key] > 0), f'{name} 风估计无效')
                v = sample.interpolate(['windspeed_north', 'windspeed_east'])
                notes.append('使用 PX4 水平风估计，垂直风设为 0；估计值可能依赖同一组 IMU 数据。')
                return np.column_stack([v, np.zeros(len(v))]), name
            except ValueError as e:
                notes.append(str(e))
        require(choice != 'log', '所选航段缺少连续有效的 PX4 风估计')
        notes.append('未找到可用风估计，使用项目风场。')
    if choice in ('auto', 'project'):
        v, name = model['wind_ned_mps'], 'project'
    else:
        v, name = numbers(choice, 3, 'NED 风速'), 'manual'
    return np.broadcast_to(v, (len(times), 3)), name


@dataclass
class Inputs:
    times: np.ndarray
    state: np.ndarray
    raw: np.ndarray
    command: np.ndarray
    wind: np.ndarray
    log: dict


def align(data, info, args, model):
    times = grid(info, args.start, args.end, model['dt'])
    notes = info['notes'] = []
    if 'vehicle_land_detected' not in data:
        notes.append('缺少落地检测，须自行确认全段在空中。')
    if 'vehicle_status' not in data:
        notes.append('缺少解锁状态，须自行确认电机已启用。')
    if 'ground_contact' in data.get('vehicle_land_detected', {}):
        d = data['vehicle_land_detected']
        active = (d['timestamp'] >= times[0]) & (d['timestamp'] <= times[-1])
        if np.any(d['ground_contact'][active]):
            notes.append('PX4 报告接地，空中模型未计算地面反力，请避开起降段。')
    lp, att, gyro = (Samples(name, data, times) for name in STATE)
    for key in ('xy_valid', 'z_valid', 'v_xy_valid', 'v_z_valid'):
        if key in lp.data:
            require(np.all(lp.data[key]), f'选段内 {POSITION}.{key} 为假')
    info['origin'] = reference(lp, args.origin)
    info['origin_source'] = 'manual' if args.origin else POSITION
    state = np.column_stack([lp.interpolate(['x', 'y', 'z', 'vx', 'vy', 'vz']),
                             att.angles(), gyro.interpolate([f'xyz[{i}]' for i in range(3)])])
    raw, command = commands(data, times, info, args, model, notes)
    wind, info['wind_source'] = wind_series(data, times, args.wind, model, notes)
    log = {}

    def optional(name, field, keys, samples=None):
        try:
            require(name in data, f'ULog 缺少 {name}')
            s = samples or Samples(name, data, times, max_gap_s=.5)
            if field == 'temperature' and 'temperature_source' in s.data:
                require(np.all(s.data['temperature_source'] != 0), 'PX4 气温含默认值，日志密度也可能受影响')
            log[field] = s.interpolate(keys)
        except ValueError as e:
            notes.append(f'{e}，跳过 {field} 对比。')

    optional(ACCEL, 'specific', [f'xyz[{i}]' for i in range(3)])
    optional(GYRO, 'angular', [f'xyz_derivative[{i}]' for i in range(3)], gyro)
    optional(POSITION, 'acceleration', ['ax', 'ay', 'az'], lp)
    for name, key in [('density', 'rho'), ('pressure', 'baro_pressure_pa'),
                      ('temperature', 'ambient_temperature')]:
        optional(AIR, name, [key])
    for field in ('density', 'pressure'):
        if field in log and not np.all(log[field] > 0):
            del log[field]
            notes.append(f'日志 {field} 存在非正值，已停用。')
    if args.density == 'log':
        require('density' in log, '缺少所选航段的有效 vehicle_air_data.rho')
    if args.mode == 'environment' and not {'angular', 'acceleration', 'specific'}.intersection(log):
        notes.append('没有可用的加速度参考，仅输出模型计算结果和可用的大气对比。')
    return Inputs(times, state, raw, command, wind, log)

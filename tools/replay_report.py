"""One set of named SI channels for the open-loop CSV, statistics and offline plots."""
from __future__ import annotations

import json
from html import escape
from pathlib import Path

import numpy as np

from flight_report import CSS, save_json
from ulog_align import angle_diff_deg, summary_stats

MODES = {'environment': '实测航迹驱动', 'continuous': '连续开环', 'segmented': '分段开环'}
STATE = ('position', 'velocity', 'attitude', 'rate')
# Order here is also the order in the report selector. Body axes are FRD.
FIELDS = {
    'specific': ('重心比力', 'xyz', 'm/s²'),
    'angular': ('角加速度', 'pqr', 'rad/s²'),
    'acceleration': ('地速加速度', 'ned', 'm/s²'),
    'position': ('局部位置', 'ned', 'm'),
    'velocity': ('地速', 'ned', 'm/s'),
    'attitude': ('姿态角', ('roll', 'pitch', 'yaw'), '°'),
    'rate': ('角速度', 'pqr', 'rad/s'),
    'raw': ('电机原始值', '1234', '1'),
    'command': ('映射后转速指令', '1234', '1'),
    'shaft_speed': ('电机转速', '1234', 'rad/s'),
    'thrust': ('单桨推力', '1234', 'N'),
    'wind': ('总风速', 'ned', 'm/s'),
    'air': ('相对气流速度', 'xyz', 'm/s'),
    'airspeed': ('真空速', ('',), 'm/s'),
    'altitude': ('海拔 MSL', ('',), 'm'),
    'latitude': ('纬度', ('',), '°'),
    'longitude': ('经度', ('',), '°'),
    'pressure': ('当地静压', ('',), 'Pa'),
    'temperature': ('当地气温', ('',), '°C'),
    'rh': ('相对湿度', ('',), '%'),
    'density': ('大气模型密度', ('',), 'kg/m³'),
    'rho_used': ('载荷计算用密度', ('',), 'kg/m³'),
    'dynamic_pressure': ('动压', ('',), 'Pa'),
    'gravity': ('当地有效重力加速度', 'ned', 'm/s²'),
    'weight': ('有效重力', 'ned', 'N'),
    'body_drag': ('机身阻力', 'xyz', 'N'),
    'body_moment': ('机身阻力矩', 'xyz', 'N·m'),
    'rotor_drag': ('旋翼平面阻力', 'xyz', 'N'),
    'rotor_moment': ('旋翼阻力矩与滚转力矩', 'xyz', 'N·m'),
    'aero_force': ('机身与旋翼阻力合计', 'xyz', 'N'),
    'aero_moment': ('机身与旋翼阻力矩合计', 'xyz', 'N·m'),
    'motor_moment': ('推力矩与反扭矩', 'xyz', 'N·m'),
    'shaft_moment': ('转子惯性修正力矩', 'xyz', 'N·m'),
    'force': ('非重力合力', 'xyz', 'N'),
    'torque': ('合力矩', 'xyz', 'N·m'),
}


def plot_points(y):
    """Keep both extrema and their actual indices in each display bucket."""
    step = max(1, len(y)//700)
    if step <= 2:
        indices = np.arange(len(y))
    else:
        start = np.arange(0, len(y)-step+1, step)
        a = y[:len(start)*step].reshape(-1, step)
        indices = np.unique(np.r_[0, start+a.argmin(axis=1), start+a.argmax(axis=1),
                                  np.arange(a.size, len(y)), len(y)-1])
    return [[int(i), float(f'{y[i]:.12g}')] for i in indices]


def channels(x, results, reset, info):
    env = info['mode'] == 'environment'
    times = (x.times - info['start_us'])/1e6
    columns = dict(time_s=times, timestamp_us=x.times, segment=np.cumsum(reset),
                   reset=reset & (not env), state_input=reset | env)
    units = dict(time_s='s', timestamp_us='µs', segment='1', reset='bool', state_input='bool')
    log, model = dict(x.log, raw=x.raw, command=x.command), dict(results)
    for j, field in enumerate(STATE):
        log[field] = x.state[:, j*3:j*3+3]
        if not env:
            model[field] = results['state'][:, j*3:j*3+3]
    metrics, vector_rms, plots = {}, {}, {}
    for field, (label, axes, unit) in FIELDS.items():
        if field == 'raw' and info['source'] == 'actuator_outputs':
            unit = 'µs'
        series = []
        data = {}
        if field in log:
            data['log' if field != 'command' else 'input'] = log[field]
        if field in model:
            data['model'] = model[field]
        if field in log and field in model:
            error = (angle_diff_deg(model[field], log[field]) if field == 'attitude'
                     else model[field] - log[field])
            data['error'] = error
            # Only state predictions are forced to match by an initialisation.
            valid = ~reset if field in STATE else slice(None)
            if len(axes) == 3 and field != 'attitude':
                vector_rms[field] = float(np.sqrt(np.mean(np.sum(error[valid]**2, axis=1))))
        for i, axis in enumerate(axes):
            key = f'{field}_{axis}' if axis else field
            heading = f'{label} {axis.upper()}'.strip()
            lines = {}
            for role, a in data.items():
                col = f'{role}_{key}'
                columns[col], units[col] = a[:, i], unit
                lines[role] = plot_points(a[:, i])
            if 'error' in data:
                metrics[key] = dict(summary_stats(error[valid, i]), label=heading, unit=unit, field=field)
            series.append(dict(name=heading, lines=lines))
        plots[field] = dict(label=label, unit=unit, series=series)
    info.update(metrics=metrics, vector_rms=vector_rms, units=units,
                residual='model - log', state_source='every sample' if env else 'segment start')
    return columns, plots


def _values(values):
    return ', '.join(f'{v:.9g}' for v in values)


def setup(info):
    m, w = info['mapping'], info['weather']
    source = {'project': '项目', 'manual': '手动恒风'}.get(info['wind_source'], info['wind_source'])
    conversion = (f"PWM {_values(m['pwm_us'])} µs" if m['pwm_us'] else f"THR_MDL_FAC = {m['thrust_factor']:g}")
    rho = 'vehicle_air_data.rho' if info['density_source'] == 'log' else 'JSBSim'
    profile = info['profile']
    home = info['project_home']
    home_line = '' if not home else _values([home['lat_deg'], home['lon_deg'], home['alt_msl']])
    rows = [
        ('模型', f"{info['model']} · {profile['mass']:.5g} kg · JSBSim {info['jsbsim']}"),
        ('回放原点 · 纬度 / 经度 / MSL 米', f"{_values(info['origin'])} · {info['origin_source']}"),
        ('项目 Home · 仅供核对', home_line or '无'),
        ('起点位置 / 地速 · NED', f"{_values(info['initial_state'][:3])} m / {_values(info['initial_state'][3:6])} m/s"),
        ('起点姿态 / 角速度', f"{_values(info['initial_state'][6:9])} ° / {_values(info['initial_state'][9:])} rad/s"),
        ('转速初值 · 首条有效指令的目标值', _values(info['initial_omega_rad_s']) + ' rad/s'),
        ('电机指令 · 右前 / 左后 / 左前 / 右后', f"{info['source']} [{_values(m['order'])}] · {conversion} · 怠速 {m['idle']:.1%}"),
        ('基础风 · 起点 NED', f"{source} · {_values(info['wind_initial_ned_mps'])} m/s"),
        ('北向阵风 / 湍流', f"{w['gust_mps']:g} / {w['turbulence_mps']:g} m/s · 种子 {w['seed']}"),
        ('海平面温压 / 起点湿度', f"{w['temperature_c']:g} °C · {w['pressure_hpa']:g} hPa · {w['humidity_pct']:g}% RH"),
        ('载荷密度 / 旋翼修正', f"{rho} · " + ('乘以 ρ / 1.225' if info['scale_rotors'] else '原系数')),
        ('机身 CdA / 压心相对重心 · FRD', f"{_values(info['cda_m2'])} m² / {_values(info['arm_frd_m'])} m"),
        ('重力', f"JSBSim 模型 {info['gravity_model']} · 有效重力包含地球自转离心项"),
        ('ULog SHA-256', info['sha256']),
    ]
    return ''.join(f'<tr><th>{k}</th><td>{escape(v)}</td></tr>' for k, v in rows)


def report(info, plots):
    mode = info['mode']
    explanation = {
        'environment': '逐步输入日志中的位置、地速、姿态和角速度，计算环境和载荷。这四组输入不参与误差统计。',
        'continuous': '仅在起点载入飞行状态，随后由模型连续积分。状态误差统计排除起点。',
        'segmented': f"每 {info['segment_s']} s 重新载入飞行状态，共重置 {info['reset_count']} 次。"
                     '电机、电池和风场保持连续。各段首帧不计入状态误差。',
    }[mode]
    first = ('specific', 'angular', 'acceleration') if mode == 'environment' else ('position', 'velocity', 'rate')
    cards = ''.join(f'<article>{FIELDS[k][0]} · 三轴合成 RMSE<b>{info["vector_rms"][k]:.4g} '
                    f'<small>{FIELDS[k][2]}</small></b></article>' for k in first if k in info['vector_rms'])
    notes = ''.join(f'<li>{escape(s)}</li>' for s in info['notes'])
    metrics = ''.join(
        f'<tr><td><a href="#curves" data-field="{s["field"]}">{s["label"]}</a></td>'
        f'<td>{s["unit"]}</td><td>{s["n"]}</td><td>{s["mean"]:.5g}</td><td>{s["rms"]:.5g}</td>'
        f'<td>{s["p95"]:.5g}</td><td>{s["max_abs"]:.5g}</td></tr>' for s in info['metrics'].values())
    topics = ''.join(f'<tr><td>{escape(k)}</td><td>{s["clock"]}</td><td>{s["n"]}</td>'
                     f'<td>{s["hz"]:g}</td><td>{s["max_gap_ms"]:g}</td></tr>' for k, s in info['topics'].items())
    default = next((k for k in first if k in info['vector_rms']), 'aero_force')
    options = ''.join(f'<option value="{k}" {"selected" if k == default else ""}>{s["label"]}</option>'
                      for k, s in plots.items())
    chart_data = dict(plots=plots, start=info['first_s'], dt=info['dt'], n=info['n'], segment=info['segment_s'])
    # Only numeric series and fixed labels enter the inline script. All ULog
    # strings (including the file name) go into escaped text nodes instead.
    script = Path(__file__).with_name('replay_plot.js').read_text(encoding='utf-8')
    return f'''<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>开环回放 · {escape(info['name'])}</title>
<style>{CSS}
.bar{{display:flex;flex-wrap:wrap;gap:12px 20px;align-items:center}}.bar h2{{margin:0 auto 0 0}}
select{{padding:7px;border:1px solid #8ca8bb;border-radius:6px;font:inherit;color:inherit}}
header p{{color:#cfe3ed}}b small{{font:16px system-ui}}#lines svg{{display:block;max-height:250px;min-width:560px}}
#lines h3{{margin:14px 0 0;font-size:15px}}#lines small{{color:#5a7081}}#legend span{{margin-right:18px}}
ul{{padding-left:20px;margin:8px 0}}li::marker{{color:#b26719}}details summary{{font-weight:600;cursor:pointer}}
td:not(:first-child){{font-variant-numeric:tabular-nums}}#setup td{{white-space:normal;overflow-wrap:anywhere}}
</style><main><header><small>KESTREL SIM　 /　 PX4 ULOG　 /　 {escape(str(info['hardware']))}</small>
<h1>开环回放 · {MODES[mode]}</h1>
<p>{escape(info['name'])}　 /　 {info['model']}　 /　 {info['first_s']:.3f} – {info['last_s']:.3f} s　 /　 {info['n']:,} 步 · {1/info['dt']:g} Hz</p>
{explanation}</header><div class="grid">{cards}</div>
<section id="curves"><div class="bar"><h2>时间历程</h2><select aria-label="变量" id="channel">{options}</select>
<div id="legend"></div></div><div id="lines"></div>
<p>横轴为距 ULog 起点的秒数。N/E/D 表示北、东、下，X/Y/Z 表示机头、右、下。图中保留分箱极值，完整数据见 CSV。</p></section>
<section><h2>数据来源与限制</h2><ul>{notes}</ul>
<p>比力为模型重心非重力合力除以质量，对照 vehicle_acceleration。地速加速度包含重力，对照局部位置估计的 ax、ay、az。角加速度对照 PX4 的角速度导数。传感器安装偏移、滤波延迟和偏置均未补偿。</p></section>
<section><h2>分轴误差 · 模型 − 日志</h2><p>时间对齐后按模型步长统计，角度差折回 ±180°。点变量名查看曲线。表中步数包含插值点。</p>
<table><tr><th>变量</th><th>单位</th><th>步数</th><th>平均偏差</th><th>RMSE</th><th>绝对值 P95</th><th>最大绝对值</th></tr>
{metrics or '<tr><td colspan="7">没有可对比的日志量。</td></tr>'}</table></section>
<section><h2>模型、坐标和初值</h2><table id="setup">{setup(info)}</table></section>
<section><details><summary>ULog 全段采样情况 · 实例 0</summary><table><tr><th>主题</th><th>对齐时钟</th><th>样本</th><th>中位频率 Hz</th><th>最大间隔 ms</th></tr>{topics}</table></details></section>
<nav class="bar"><a href="replay.csv">逐步数据 CSV</a><a href="summary.json">统计与来源 JSON</a><a href="model.json">模型快照 JSON</a></nav>
</main><script>const replay={json.dumps(chart_data, ensure_ascii=False, separators=(',', ':'), allow_nan=False)};\n{script}</script></html>'''


def write_report(dest, x, results, reset, info, *, native=False):
    columns, plots = channels(x, results, reset, info)
    with (dest/'replay.csv').open('w', encoding='utf-8', newline='') as out:
        out.write(','.join(columns)+'\n')
        for start in range(0, len(x.times), 4096):
            chunk = np.column_stack([a[start:start+4096] for a in columns.values()])
            np.savetxt(out, chunk, delimiter=',', fmt='%.14g')
    save_json(dest/'summary.json', info)
    if not native:
        (dest/'report.html').write_text(report(info, plots), encoding='utf-8')

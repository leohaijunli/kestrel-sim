# KestrelSim v0.9.3 · ULog 对齐、双后端同场回归与主分支 CI 验收

**2027-01-01，完成统一 ULog-真值对齐报告入口（`tools/ulog_align.py` / `python tools/kestrel.py align`）、Saanich 同场连续 Orbit 双后端 A-B-B-A 配对回归、Kestrel-E 着陆与单/双圈回归，以及主分支与定时真实 PX4 SITL CI 工作流。** 离线校验使用 Python 3.11+ 标准库运行 `python reports/sitl-093/verify.py`。

[复算与对齐结果](results.json) · [附件与图表 SHA-256](media.json) · [离线校验脚本](verify.py) · [报告构建脚本](build_report.py) · [对齐工具](../../tools/ulog_align.py) · [v0.9.2 Studio 诊断验收](../sitl-092/README.md)

## 1. Saanich 同场连续 Orbit 双后端配对（A-B-B-A）

使用同一 PX4 v1.18.0 Release 构建（`935addf1d6bec6e955b155494a52e7eb4b750eb3` + [锁步与分段计时补丁](../../tools/px4-118-lockstep.patch)）、同一机架 4001、同一 Saanich 原点（**48.55614° N、123.38194° W、地面 19.11 m MSL**）、同一 31 项任务（`mission_id=3787699665`）以及两端共用的连续 Orbit 助手（`tools/x500_perf/continuous_orbit.py`）。关闭 3D 渲染，由自动化测试脚本（`mission_launcher=automated_cli`）串行交替执行 `k1 → g1 → g2 → k2`，每次均保留切换时刻 MAVLink 证据（`orbit-evidence.json`）。

![X500 Saanich 60 m 连续 Orbit 双后端配对飞行与性能曲线](x500-saanich-paired.png)

| 轮次 / 后端 | 仿真时长 (s) | RTF | CPU (s/sim s) | 峰值 RSS (MiB) | 连续 Orbit 半径 RMSE (m) | Box RMSE (m) | 巡航高度 RMSE (m) | 落点偏差 (m) | EKF 相对水平 / 垂直 RMSE (m) | HIL 匹配 / 延长等待 / 缺帧 / RTT P99 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `k1` · KestrelSim | 223.632 | 0.9997 | 0.545 | 50.2 | 0.158 | 0.594 | 0.260 | 0.101 | 0.107 / 0.022 | 55,908 / 2 / 0 / 3.541 ms |
| `g1` · Gazebo 8.15 | 216.244 | 0.9996 | 0.974 | 214.2 | 0.231 | 0.414 | 0.424 | 0.051 | 0.131 / 0.051 | 不适用（物理步 P99 0.488 ms） |
| `g2` · Gazebo 8.15 | 216.352 | 0.9998 | 0.972 | 214.4 | 0.242 | 0.393 | 0.437 | 0.022 | 0.130 / 0.060 | 不适用（物理步 P99 0.536 ms） |
| `k2` · KestrelSim | 219.912 | 0.9997 | 0.518 | 50.6 | 0.162 | 0.357 | 0.438 | 0.017 | 0.074 / 0.037 | 54,978 / 0 / 0 / 3.815 ms |

- **共同结论：** 4 轮均无失效保护、GCS 断联或 ULog dropout，均以原因码 6（`Disarmed by landing`）自动上锁；PX4 实测传感器速率一致（IMU 250 Hz、磁力计 100 Hz、气压计 50 Hz、GPS 30 Hz）；KestrelSim 两轮 200 Hz 真值全网格校验通过，合计 110,886 帧 HIL 执行器回包 0 缺帧、0 提前推进。
- **口径说明：** 本表全部由自动化 CLI 触发任务（区别于 v0.9.1/v0.9.2 的真实 QGC 手动操作验收）。Gazebo 无同口径 TCP HIL 往返指标，显式标为“不适用”，另列 Gazebo 物理更新 P99。`k1`/`k2` 的 200 Hz 真值网格、RTT 与延长等待分别统计（`k1` 延长等待 2 次、超 4 ms 198 次、超 24 ms 2 次；`k2` 延长等待 0 次、超 4 ms 392 次、超 24 ms 0 次）。

## 2. ULog 与仿真真值统一时基对齐

`tools/ulog_align.py`（亦可经 `python tools/kestrel.py align <run_dir>` 调用）统一处理 X500（KestrelSim Studio/CLI、Gazebo `truth.csv`）与 Kestrel-E（着陆 8 项、QGC 单圈、脚本双圈）归档：按统一 PX4 微秒仿真时基（固定翼取 `controls.csv` 首行 `sensor_us`，X500/Gazebo 取仿真起始时间）对齐 EKF 估计、姿态设定值与真值，保留全部解锁尝试与拒绝记录（如 `x6` 首次授权拒绝 + 重试），输出分阶段时长、执行器饱和时间与上锁尾段时长。

![ULog 估计值与仿真真值统一时基对齐误差](ulog-truth-alignment.png)

| 回归样本 | 机型 / 任务 | 阶段数 / 时长 (s) | 上锁尾段 (s) | EKF 相对水平 / 垂直 RMSE (m) | EKF 三维速度 RMSE (m/s) | EKF 横滚 / 俯仰 RMSE (°) | 电机 / 舵面高饱和时长 (s) | 关键结果 |
|---|---|---:|---:|---:|---:|---:|---:|---|
| `x500-ci` | X500 · Saanich 连续 Orbit (CI 脚本) | 4 / 219.840 | 4.080 | 0.074 / 0.043 | 0.028 | 0.13 / 0.08 | 0.0 / — | `tools/x500_ci_flight.py` 无界面闭环通过 |
| `fw-landing` | Kestrel-E · 8 项弹射至草带着陆 | 8 / 183.876 | 4.004 | 0.791 / 0.024 | 0.057 | 0.08 / 0.15 | 0.0 / 0.0 | 175.804 s 接地，滑行 33.829 m，0 次弹跳，4 秒尾段完整 |
| `fw-local-2lap` | Kestrel-E · 3 项脚本双圈 | 3 / 96.784 | 0.116 | 0.568 / 0.026 | 0.059 | 0.06 / 0.08 | 0.0 / 0.0 | 首圈 66.212 s、二圈 96.153 s，同航向重复间距 0.664 m |
| `fw-local-1lap` | Kestrel-E · 3 项 QGC 单圈 (`fwqgc01`) | 3 / 66.024 | 0.344 | 0.499 / 0.032 | 0.059 | 0.04 / 0.05 | 0.0 / 0.0 | 360.019° 单圈通过，`second_turn_s=null` |

*注：X500/Gazebo 仿真真值采用 NED/FRD 约定（Gazebo ENU/FLU 四元数转换后与 PX4 `vehicle_attitude_groundtruth` 三轴 RMS 差为 0.000°）。历史含拒绝样本 `x6`（1 次拒绝、1 次成功）与失败样本 `fw5` 仍保留在 [v0.9.2 报告](../sitl-092/README.md)。*

## 3. 主分支 CI 与真实 PX4 定时闭环

| 工作流 | 触发方式 | 覆盖内容 |
|---|---|---|
| [`.github/workflows/ci.yml`](../../.github/workflows/ci.yml) | `main` push / PR | Linux 构建 `kestrel_headless`、`kestrel-wing-hil`、`kestrel-studio`、`kestrel-sim`；`cargo test --workspace`；Python SITL、对齐与动力学回归；隔离 `hil_lockstep` 3 项端点测试；Studio JSBSim 2 项测试；`sitl-091`/`sitl-092` 便携校验；内置飞控 90 s 无界面冒烟；Windows 工作区检查与单测 |
| [`.github/workflows/studio-verify.yml`](../../.github/workflows/studio-verify.yml) | `main` push / 路径 PR / 手动 | 从旧分支 `rebuild/studio-director` 切至 `main`，在 Xvfb 下验证 Studio 启动、多页截图与原生导出 |
| [`.github/workflows/px4-sitl.yml`](../../.github/workflows/px4-sitl.yml) | 每周定时 / 手动 (`quick` / `full`) | 拉取并缓存固定 PX4 `935addf1` + `tools/px4-118-lockstep.patch` 构建，串行运行 `doctor`、`tools/x500_ci_flight.py`（X500 60 m 连续 Orbit）、`kestrel-e` 8 项着陆与（`full`/定时）2 圈脚本盘旋，产出 `aligned.json`、`metrics.json` 与失败日志归档 |

## 4. 复现与校验

```bash
# 1. 校验本目录全部 42 个随附文件、4 轮配对证据与对齐 CSV（Python 3.11+ 标准库）
python reports/sitl-093/verify.py

# 2. 对任意 X500 / Gazebo / Kestrel-E 归档运行统一 ULog-真值对齐
python tools/kestrel.py align /path/to/flight_run --out aligned.json --export-csv aligned_50hz.csv

# 3. 单独执行对齐单元测试
python -m unittest discover -s tools -p test_ulog_align.py
```

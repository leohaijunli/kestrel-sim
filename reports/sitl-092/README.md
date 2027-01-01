# KestrelSim v0.9.2 · Studio PX4 联调与诊断验收

**2027-01-01，通过真实 Studio 窗口完成双机型 Saanich 全任务试飞、原生 Bevy 归档回放、7 项故障与模式回归，并记录固定翼上锁尾段失败、修复与重飞闭环。** 两次完整试飞均在独立 Xvfb 桌面、仅启用 `lo` 的 Linux 网络命名空间中运行，任务全部由真实 QGroundControl 5.1.5 上传并启动。离线校验使用 Python 3.11+ 标准库运行 `python reports/sitl-092/verify.py`。

[复算结果](results.json) · [附件与截图 SHA-256](media.json) · [离线校验脚本](verify.py) · [原始归档复算](analyze.py) · [Studio 使用说明](../../docs/studio.md#px4-联调) · [v0.9.1 全程回放](../sitl-091/index.html)

## 通过条件对照

对应 [v0.9–v1.0 计划](../../docs/px4-developer-roadmap.md#4-版本计划和验收) 的 v0.9.2 验收条目：

| 验收项 | 运行归档 | 实际结果 | 截图与证据 |
|---|---|---|---|
| 缺少动态库 | `1798757350203` | 预检在 `stage=libraries` 拦截，报告缺失 `libkestrel_wing_hil.so`，未生成 `launch.json` | [截图](check-missing-lib.jpg) · [session](traces/missing-lib/session.json) |
| 端口冲突 | `1798757518581` | 预检在 `stage=ports` 拦截 `Port 14559 (UDP): [Errno 98] Address already in use`，未生成 `launch.json` | [截图](check-port-conflict.jpg) · [session](traces/port-conflict/session.json) |
| EKF 未就绪与恢复 | `1798759557779` (`x5`) | `EKF2_REQ_NSATS=12`（模拟 10 星）触发 `issue=Ekf`、`flags=0x4a5`；恢复为 6 后转为 `issue=null`、`flags=0x3bf` | [阻塞](x5-ekf-blocked.jpg) · [恢复](x5-ekf-recovered.jpg) · [快照](traces/x5-ekf/ekf-blocked.json) |
| 解锁失败与重试 | `1798761086102` (`x6`) | `COM_ARM_AUTH_REQ=1` 触发首次解锁 `MAV_RESULT_TEMPORARILY_REJECTED (1)`，横幅显示 `Arm auth: No response`，完整重组 `Arming denied: Resolve system health failures first`；恢复为 0 后 QGC 重试解锁并飞完全程 | [拒绝](x6-studio-denied.jpg) · [快照](traces/x6/denied.json) · [事件](traces/x6/events.log) |
| 心跳中断与恢复 | `1798764720362` (`managed`) | 挂起 PX4 触发 `HeartbeatLost` 且禁用 QGC 重启；恢复 PX4 后状态回到就绪 | [中断](managed-heartbeat-lost.jpg) · [动作](traces/managed-debug/actions.jsonl) |
| 暂停 / 单步 / 恢复 / 受限重启 | `1798764720362` (`managed`) | 暂停在 `tick=4121`，单步至 `4122`（`sensor_us` +4000 µs），恢复运行；重启仅替换托管 QGC PID（`34171` → `34686`）；暂停态点击停止正常清理全部托管进程 | [暂停](managed-paused.jpg) · [重启后](managed-qgc-restarted.jpg) · [事件](traces/managed-debug/events.log) |
| 已有 QGC 保留 | `1798764637864` (`existing`) | `qgc=external`、`qgc_pid=null`、跳过 UDP 14550 独占检查；停止联调后仅清理模拟器和 PX4，外部 QGC 保持运行 | [停止后](existing-qgc-stopped.jpg) · [session](traces/existing-qgc/session.json) |
| 外部 PX4 只读监听与来源锁定 | `1798764513153` (`mirror`) | 监听 `127.0.0.1:14551`，首个 PX4 `1/1` 心跳锁定转发源端口 `46507`；暂停转发后忽略来自其他端口（`33835`）的伪造心跳且无回包；停止监听释放 14551，外部 PX4、模拟器与 QGC 全部继续运行 | [连接](mirror-connected.jpg) · [失联锁源](mirror-locked-loss.jpg) · [停止后](mirror-stopped.jpg) · [停后状态](traces/mirror/post-stop.txt) |

## Studio 托管双机型 Saanich 完整飞行

两架机均从 Studio「PX4 联调」启动（`profile=release`、`stamp=source_requested`），项目原点为温哥华岛 Saanich（**48.55614° N，123.38194° W，地面 19.11 m MSL**），使用带[锁步补丁](../../tools/px4-118-lockstep.patch)的 PX4 `v1.18.0`（`935addf1d6bec6e955b155494a52e7eb4b750eb3`）和 QGC 5.1.5。本次运行在软件渲染 Xvfb 桌面内同时运行 Studio 与 QGC，未采集与 v0.9.1 同口径的宿主负载，不做宿主性能横向对照。

| X500 · `x6` (`1798761086102`) | Kestrel-E · `fw6` (`1798762631326`) |
|---|---|
| [![Studio X500 ready](x6-studio-ready.jpg)](x6-studio-ready.jpg) | [![Studio Kestrel-E ready](fw6-studio-ready.jpg)](fw6-studio-ready.jpg) |
| [![QGC X500 31 items uploaded](x6-qgc-upload.jpg)](x6-qgc-upload.jpg) | [![QGC Kestrel-E 8 items uploaded](fw6-qgc-upload.jpg)](fw6-qgc-upload.jpg) |
| [![Studio X500 orbit](x6-studio-orbit.jpg)](x6-studio-orbit.jpg) | [![Studio Kestrel-E landing](fw6-studio-landing.jpg)](fw6-studio-landing.jpg) |
| [![Studio X500 disarmed](x6-studio-disarmed.jpg)](x6-studio-disarmed.jpg) | [![Studio Kestrel-E finished](fw6-studio-ended.jpg)](fw6-studio-ended.jpg) |
| [![X500 native Bevy preview](x6-bevy-preview.jpg)](x6-bevy-preview.jpg) | [![Kestrel-E native Bevy preview](fw6-bevy-preview.jpg)](fw6-bevy-preview.jpg) |

### 联合复算指标

| 指标 | X500 (`x6`) | Kestrel-E (`fw6`) |
|---|---:|---:|
| PX4 机架 / 任务 ID | 4001 / `3787699665` | 1032 / `461430589` |
| QGC 上传任务项 / 计划 Home 海拔 | [31 项](traces/x6/X500-Box60.plan) / 19.35 m | [8 项](traces/fw6/Kestrel-E.plan) / 20.16 m |
| 解锁尝试与 ACK（QGC 255/190） | 两次非强制解锁：`result=1`（授权拒绝）、`result=0`（重试成功） | 一次非强制解锁：`result=0` |
| 任务完成 / 自动上锁原因码 | `finished=True` / 原因码 6（`Disarmed by landing`） | `finished=True` / 原因码 6（`Disarmed by landing`） |
| 失效保护 / GCS 断联 / ULog dropout / 遥测坏包 | 0 / 0 / 0 / 0 | 0 / 0 / 0 / 0 |
| 解锁窗口内逐帧匹配 / 缺帧 / 提前推进 / 延长等待 | 54,942 / 0 / 0 / 1 | 45,871 / 0 / 0 / 8 |
| 实测 PX4 接收频率（IMU / 真值 / GPS） | 250.00 / 200.00 / 30.00 Hz | 250.00 / 200.00 / 10.00 Hz |
| HIL RTT P99 / 最大值 | 2.531 ms / 28.917 ms | 6.452 ms / 57.525 ms |
| 关键轨迹与着陆结果 | 连续 Orbit 360.009°（半径 RMSE 0.150 m）、Box RMSE 0.351 m、高度 RMSE 0.257 m；450.060 s 首次接地（15 次短暂失接），452.712 s 持续接地，455.208 s 上锁，落点偏差 0.054 m | 19.997 m/s 离轨，累计右转 396.250°；176.096 s 接地（下沉 0.593 m/s，0 次弹跳），180.420 s 滑停（滑行 33.898 m，中线最大偏 0.150 m），183.376 s CSV 上锁后完成完整 4 秒尾段（46,845 行控制全匹配） |
| 原生 Bevy 归档预览 | Studio 归档页启动 `kestrel-sim`，验证 272–287 s 选段、`Home`/`Right` 跳转、Saanich 地景与 HUD（[preview](traces/x6/preview.json)） | Studio 归档页按归档 `config.json` 自动识别 Kestrel-E 与[降落选段](fw6-archive-cue.jpg)（123.688–179.096 s），验证 `KESTREL_RAIL=1`、`f`/`Right`/`Home` 跳转与 HUD（[preview](traces/fw6/preview.json)） |

**输入一致性说明。** `x6` 与 `fw6` 使用相同的 Release `kestrel-studio`、`kestrel_headless`、`px4`、`QGroundControl`、`Cargo.lock` 和 Python 启动脚本（见 `results.json` 的 `inputs_sha256`）。仅固定翼加载的 `libkestrel_wing_hil.so` 在 `fw5` 失败后修复并重新构建（`3f4d46f9092a` → `d197f06f39d6`），`analyze.py` 对公共输入做严格一致校验并保留各自的 `libkestrel_wing_hil.so` 哈希。

## 失败试次、修复与重飞记录

- **失败试次 `fw5`（`1798762090672`）。** 通过 Studio 启动并飞完整个 8 项任务。ULog 独立确认任务完成（299.740 s）及自动上锁（301.760 s，原因码 6），无失效保护或 dropout。但在上锁后的 4 秒尾段记录期（`sensor_us=302060000`），PX4 回包延迟约 92 ms；当时 `src/wing_hil.rs` 仅在当前 `armed` 为真时启用同帧等待，上锁后退回 24 ms 上限并返回零回包，导致 `python/fw_sitl.py` 触发 `RuntimeError: PX4 actuator publication timestamp mismatch` 并提前退出，未录完 4 秒尾段。[失败状态截图](fw5-failed-tail.jpg) · [session](traces/fw5-failed/session.json) · [diagnostics](traces/fw5-failed/diagnostics.json) · [sim.log](traces/fw5-failed/sim.log)
- **修复与回归测试。** `src/wing_hil.rs` 增加 `has_armed` 状态，自首次解锁起始终保持严格同帧等待，直至着陆上锁后的完整尾段记录结束；`tests/hil_lockstep.rs` 新增隔离端点测试 `wing_requires_same_frame_through_postflight_logging`，覆盖上锁后 90 ms 延迟回包、迟到旧帧不重新解锁以及持续缺帧停机。重建 Release `libkestrel_wing_hil.so` 后使用逐字节相同的 8 项计划重飞 `fw6`，完整通过上锁后 4 秒记录和离线复算。
- **普通构建回归 `x5`（`1798759557779`）。** 使用未打补丁的普通 PX4 `px4_sitl_default` 构建（`stamp=publication`），同时验证 EKF 未就绪与恢复、首次授权拒绝与重试，以及不启动连续 Orbit 助手时由真实 QGC 飞完 31 项离散圆形航点、Box 与 RTL，并验证原生 Bevy 回放。

## 复现与校验

在仓库根目录执行：

```bash
# 1. 校验本目录全部 82 个随附文件、两次完整飞行 CSV 与 7 项回归证据（仅依赖 Python 3.11+ 标准库）
python reports/sitl-092/verify.py

# 2. 若在原验收机上保留了全量 ULog、QGC 原始遥测与逐帧追踪，可重算 results.json
python reports/sitl-092/analyze.py /path/to/1798761086102 /path/to/1798762631326 --out /tmp/results-check.json
```

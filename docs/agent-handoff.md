# KestrelSim 开发交接 · PX4 SITL v0.9.4

**当前已完成 v0.9.4（Linux / Windows + WSL2 预编译发布包、运行期路径拆分与干净环境验收）。** 查看[部署与打包说明](deployment.md)、[v0.9.3 验收报告](../reports/sitl-093/README.md)、[对齐与配对结果](../reports/sitl-093/results.json)、[v0.9.2 Studio 诊断验收](../reports/sitl-092/README.md)与[启动器说明](sitl-090.md)。从仓库根目录使用 Python 3.11+ 标准库分别执行 `python reports/sitl-093/verify.py`、`python reports/sitl-092/verify.py` 和 `python reports/sitl-091/verify.py --media` 可离线核验三批随附证据。

保留 v0.9.1 同批 Release 的双机型 QGC [验收报告](../reports/sitl-091/README.md)、[全程及着陆回放](../reports/sitl-091/index.html)和[复算结果](../reports/sitl-091/results.json)。执行 `python reports/sitl-091/verify.py --media` 核验旧版数据和视频。

仓库为 [mxmotion-lab/kestrel-sim](https://github.com/mxmotion-lab/kestrel-sim)。本批基于远端 `main` 的 [d6ded8a](https://github.com/mxmotion-lab/kestrel-sim/commit/d6ded8afd9b0fe9765fceba31b4d677e825ca098) 和本次改动。`b5767d3` 引入统一启动器，`02d1a14` 增加 Studio 初始位置和按场地生成航线，`7f2a939` 引入公共 Rust HIL 时序。接手时先核查当前分支、工作区改动、远端差异和 [AGENTS.md](../AGENTS.md)。保留未提交的修改。

## 用户已确定的方向

- 保留 JSBSim，优先用 Rust 实现新功能。两机型使用同一份 Rust Lockstep。对外动力学和 HIL_SENSOR 均为 250 Hz，按 PX4 请求提供平均 200 Hz 真值。GPS 按机型分别为 30 Hz 和 10 Hz。
- 两架机使用温哥华岛 Saanich 原试验场。项目 Home 为 **48.55614° N、123.38194° W、地面海拔 19.11 m**。60 m 为任务目标高度。固定翼的滑轨重心高 1.05 m，QGC 相对目标为 58.95 m。切勿把海拔、离地高度、Home 相对高度混为一谈。
- 任务规划、上传、启动交给 QGroundControl。无需另做航线编辑器。截图用真实运行画面，交付时直接展示。性能对照关闭 3D，记录宿主负载。
- 画质暂缓。若改植被，只在有定位数据的点位更新模型，不补种、不移动树干。不得公开分发原始授权资产。

## 已验证到哪里

### v0.9.4 · 2027-01-01

解除运行期 `CARGO_MANIFEST_DIR` 硬依赖，实现只读安装目录与用户可写目录分离，完成 Linux 与 Windows + WSL2 发布包构建与干净环境换目录/升级验收。详见[部署与打包说明](deployment.md)。

| 变更 | 验证结果 |
|---|---|
| `crates/config/src/paths.rs` 与全工作区接入 | `KESTREL_HOME` / `current_exe()` 向上探测优先，用户配置/日志/缓存写入 `KESTREL_USER_DIR` |
| `tools/package_release.py` + `.github/workflows/release.yml` | 生成 `manifest.json`、`SHA256SUMS.txt`、`install.sh`、`install.ps1`、`Start-KestrelSim-Portable.cmd`、`Start-WSL-SITL.cmd` |
| 干净环境与升级回归 | 无 Cargo 环境下解压 `linux-headless` 2.84 MB 归档，从 `/tmp` 通过 `doctor x500`/`kestrel-e` 与 5 s 仿真，升级 `0.9.4 → 0.9.4.1` 完整保留自定义配置与日志；Windows `install.ps1` 同口径通过 |

### v0.9.3 · 2027-01-01

完成统一 ULog-真值对齐、Saanich 同场连续 Orbit 双后端 A-B-B-A 配对回归与主分支/定时 CI 工作流。详见 [v0.9.3 验收报告](../reports/sitl-093/README.md)、[结果](../reports/sitl-093/results.json) 和 [离线校验](../reports/sitl-093/verify.py)。

| 项目 | 实际验证 | 备注 |
|---|---|---|
| 统一 ULog-真值对齐 | `tools/ulog_align.py`（`python tools/kestrel.py align`）实测覆盖 X500（KestrelSim/Gazebo）、Kestrel-E（8 项着陆、单圈、双圈），输出分阶段、EKF/设定值误差、执行器饱和及多轮解锁历史 | 4 项单测 `tools/test_ulog_align.py` 通过 |
| Saanich 双后端配对 (`k1→g1→g2→k2`) | 两端共用 `continuous_orbit.py` 与 `--home-from config/powered.json`（`mission_id=3787699665`）：KestrelSim RTF 0.9997 / CPU 0.518–0.545 / RSS 50.6 MiB / 110,886 帧 0 缺帧；Gazebo 8.15 RTF 0.9996–0.9998 / CPU 0.972–0.974 / RSS 214.4 MiB | 自动化 CLI 触发，保存 `orbit-evidence.json` 与对齐曲线 |
| 真实 PX4 无界面 CI 与固定翼回归 | 实跑 `tools/x500_ci_flight.py`、`kestrel-e` 8 项着陆（175.804 s 接地，0 弹跳，4.004 s 尾段）与 2 圈脚本盘旋（重复间距 0.664 m）；更新 `ci.yml`、`studio-verify.yml` 并新增 `px4-sitl.yml` | 真实 QGC 图形操作保留为独立发布验收项 |

### v0.9.2 · 2027-01-01

通过真实 Studio 窗口（独立 Xvfb、仅 loopback）完成双机型全任务试飞、故障回归与模式验收。详见 [v0.9.2 验收报告](../reports/sitl-092/README.md)、[复算结果](../reports/sitl-092/results.json) 和 [离线校验](../reports/sitl-092/verify.py)。

| 场景 / 运行 | 实际验证 | 备注 |
|---|---|---|
| `x6` · Studio 托管 X500 | 首次 `COM_ARM_AUTH_REQ=1` 触发 `MAV_RESULT_TEMPORARILY_REJECTED`，恢复后 QGC 重试解锁，完成连续 Orbit（360.009°）、Box、RTL、落点偏差 0.054 m、自动上锁；54,942 帧匹配，0 缺帧，1 次延长等待 | 源时间戳补丁构建；原生 Bevy 预览通过 |
| `fw6` · Studio 托管 Kestrel-E | 8 项 `landing` 全任务、46,845 步匹配、176.096 s 接地、180.420 s 滑停、滑行 33.898 m、183.376 s 上锁后完成完整 4 秒尾段记录；45,871 帧解锁窗口内 0 缺帧、8 次延长等待 | 修复 `fw5` 上锁后延迟回包导致尾段中断的问题并重建 `libkestrel_wing_hil.so`；原生 Bevy 预览通过 |
| 故障与模式回归 | 覆盖缺失 `libkestrel_wing_hil.so`、UDP 14559 占用、`EKF2_REQ_NSATS=12` 导致 EKF 未就绪及恢复、普通构建离散航点（`x5`）、只读监听与来源锁定、已有 QGC 保留、心跳中断恢复、暂停/单步/恢复与受限 QGC 重启 | 外部进程在停止监听或停止联调后均保持运行 |

### v0.9.1 · 2026-12-31

在本地 `wsl.exe -d Ubuntu-24.04` 中串行运行，使用同批 Rust Release、带[锁步补丁](../tools/px4-118-lockstep.patch)的 PX4 v1.18.0、JSBSim 1.3.3 和 QGC 5.1.5。CLI 启动各进程，Xvfb 桌面上的真实 QGC 负责导入、上传和启动。三次均核对计划、QGC 地图及遥测、PX4 Home 与机体位置。两机使用同一场地，按重心初始高度分别设置计划 Home。

| 运行 | 任务及结果 | 已解锁回包 / 延长等待 |
|---|---|---:|
| `fwqgc02` · [Kestrel-E 全程](../reports/sitl-091/kestrel-e-full.mp4) | 8 项 `landing`，19.997 m/s 离轨，累计右转 394.085° 后向西进近。175.732 s 接地，滑行 33.864 m，180.056 s 滑停，183.016 s PX4 自动上锁 | 45,814 / 1 |
| `xqgc01` · [X500 全程](../reports/sitl-091/x500-full.mp4) | 31 项，助手衔接连续 Orbit 360.411°、Box、RTL。首次接地后记录到 10 次短暂失去接触，稳定后自动上锁，落点距解锁位置 0.066 m | 54,768 / 2 |
| `fwqgc01` · [固定翼单圈](../reports/sitl-091/kestrel-e-qgc-local-orbit.jpg) | 原三项计划，完成 360.019° 后结束。用 `--route local` 复现，只验盘旋 | 16,593 / 0 |

三次均无缺帧、提前推进、失效保护或 GCS 断联。逐帧来源证明依赖本批 PX4 补丁。解锁窗口内的往返超 4 ms 次数、触发 24 ms 后延长等待的次数及宿主时钟跳变见[计时表](../reports/sitl-091/README.md#同批-release-与锁步)。固定翼时间以滑轨日志起点为准；X500 日志以仿真启动为准。Windows Bevy 回放与 Linux 飞行计时分开。

`results.json` 的 `kestrel_e_landing` 和 `x500` 对应两次完整飞行；`kestrel_e` 对应原单圈。着陆试飞沿用同一批二进制，变动的五项 Python 输入列在 `changed_sha256`。使用 [traces](../reports/sitl-091/traces/) 中的运行配置与 CSV 回放。全量 ULog、双向遥测和分段时钟保留在验收机的 `logs/accept091/<运行号>/evidence/`；[原始归档复算](../reports/sitl-091/README.md#用本机原始归档重算)需要这些文件。`landing01`、`landing02` 和双圈 `fwdebug02` 均由脚本启动。

### 早期记录

[v0.9.0 与早期开发结果](../reports/sitl-09/results.json)仅用于历史对照。下表记录当时的验证范围。

| 运行 | 实际观察 | 当时的限制 |
|---|---|---|
| v0.9.0 X500，QGC 上传 31 项 | 220.624 仿真秒，连续 Orbit 360.38°，半径 RMSE 0.168 m，Box 横向 RMSE 0.348 m，高度 RMSE 0.469 m，落点偏差 0.267 m，自动上锁，无失效保护 | QGC 出现拒绝解锁提示。原遥测中指令 400 回执为 ACCEPTED，约 1.82 秒后收到已解锁心跳。提示原因未确认 |
| v0.9.0 Kestrel-E，QGC 上传 3 项 | 滑轨离轨 20.00 m/s，19.676 s 进入巡航，32.516 s 进入盘旋，累计 360.04° | 当时使用旧 HIL 桥。单圈结束，不包含固定翼降落 |
| v0.9.1 开发中，固定翼 Rust HIL | 自动任务两圈 720.03°，同航向重复间距 0.676 m，回包时间戳不匹配 0 次。27,500 步时累计真值 22,000 帧、延长等待 13 次。单步 3974 → 3975 | 由脚本启动，未验证新桥的 QGC 手动任务。延长等待不等于丢帧，也不等于超过 4 ms 的总次数 |
| v0.9.1 开发中，X500 Rust HIL | 读取 Studio 保存的场地，真值计数每 250 步增加 200，单步 5823 → 5824 | 仅启动及调试检查，未重飞全航线 |

开发构建及后台编译期间的记录无法用于比较 CPU 或 RTF。[苏黎世双后端对照](../reports/x500-qgc-orbit/README.md)使用另一处地理原点，勿向 Saanich 试飞上传那份计划。

## 重新构建与联调

在本机 Ubuntu 24.04 的仓库根目录执行。先准备 PX4 SITL 和 QGC，断开真实飞控。使用独立的构建目录。端点测试需在隔离环境中运行，保持实例 0、TCP 4560 和相关 UDP 端口空闲。

```bash
git status -sb
git log -3 --oneline
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r python/requirements-fw-sitl.txt
cargo build --locked --release --no-default-features --bin kestrel_headless
cargo build --locked --release -p kestrel-wing-hil
cargo build --locked --release -p kestrel-studio
cargo build --locked --release --bin kestrel-sim  # 原生回放
cargo test --workspace
cargo test --locked --no-default-features -p kestrel-sim --lib
FLIGHT_SIM_PYTHON="$(command -v python)" cargo test --locked --no-default-features -p kestrel-sim --test hil_lockstep -- --ignored --test-threads=1
cargo test --locked -p kestrel-studio field_home
python -m unittest discover -s python -p 'test_*sitl*.py'
python -m unittest discover -s python -p 'test_powered.py'
python -m unittest discover -s python -p 'test_rail.py'
python -m unittest discover -s tools -p test_sitl.py
```

将 `PX4_BUILD` 换成实际构建目录，`QGC` 换成可执行文件。下例用于普通联调。复现本批锁步测量请使用 [px4_sitl_releaseks 及计时环境](../reports/sitl-091/README.md#重新试飞和渲染)，改动 uORB 布局后完整重编 PX4。使用实例 0、系统 ID 1。两机型串行运行，先退出前一组再启动下一组。新建输出目录由启动器负责。

```bash
export PX4_BUILD="$HOME/PX4-Autopilot/build/px4_sitl_default"
export QGC="$HOME/QGroundControl.AppImage"
export SITE="$PWD/config/powered.json"
python tools/kestrel.py doctor x500 --qgc "$QGC" --home-from "$SITE"
python tools/kestrel.py doctor kestrel-e --qgc "$QGC" --home-from "$SITE"
```

1. 在 Studio 的「初始位置与环境」核对经纬度及地面海拔，或选择 Saanich 预设并保存。可把 SITE 改成该项目路径。`--home-from` 只读取 home。X500 未指定时仍默认苏黎世。
2. X500 运行 `python tools/kestrel.py sitl x500 --qgc "$QGC" --home-from "$SITE"`。在 QGC 上传本次输出的 X500-Box60.plan。核对地图、31 项任务、Ready，再长按 Start Mission。**仅上传计划会走离散航点。** 复现连续 Orbit 还需下述助手。
3. Kestrel-E 运行 `python tools/kestrel.py sitl kestrel-e --qgc "$QGC" --home-from "$SITE"`。在 QGC 导入本次 `flight/Kestrel-E.plan`，核对默认 [8 项着陆计划](fw-sitl.md)、上传并长按 **Start Mission**。滑轨计时要求已解锁、`AUTO.MISSION`、序号 0 和逐项回读匹配。确认弹射、爬升、60 m 巡航、限时右盘旋、切线退出、进近、腹降、滑停与自动上锁。`metrics.json` 的 `landing` 另列 PX4 着陆判定和任务完成时刻。
4. 固定翼 CLI 同时省略 `--qgc` 和 `--external-qgc` 时脚本自动上传并请求启动，默认也飞 `landing`。使用 `--diagnostics` 时必须选一种地面站模式。`--route local`、`east`、`north` 保留三项盘旋回归，QGC 启动飞一圈，脚本启动飞两圈。脚本测试单独归档。
5. 保留 `launch.json`、任务文件、PX4 参数与补丁、终端输出、`px.log`、机型对应的控制及动力学日志、ULog、CSV、QGC 遥测和分阶段截图。核对指令来源、接收确认、切模、解锁和完整航段，再评价误差。记录失败试次。

### X500 连续 Orbit 的临时衔接

当前[助手](../tools/x500_perf/continuous_orbit.py)是 Python 函数，没有正式的双后端命令。下例只用于本机隔离 SITL，另开终端、激活同一环境、设置同一 PX4_BUILD，RUN 指向正在运行的 X500 输出目录。确认 QGC 已启动本次任务，在爬升时执行。助手占用 UDP 14540，切勿与其他 Offboard 客户端并用。

```bash
export RUN=/path/to/current/x500/run
export PYTHONPATH="$PWD/tools/x500_perf${PYTHONPATH:+:$PYTHONPATH}"
export PATH="$PX4_BUILD/bin:$PATH"
python - <<'PY'
import json, os, pathlib, subprocess
from continuous_orbit import fly_circle
os.chdir(os.environ["RUN"])
config = pathlib.Path("config.json")  # Studio 归档；普通 CLI 用 x500.json
home = json.loads((config if config.exists() else pathlib.Path("x500.json")).read_text())["home"]
def ctl(command, *args):
    return subprocess.check_output(["px4-" + command, *args], text=True, timeout=8)
fly_circle(ctl, home["lat_deg"], home["lon_deg"])
PY
```

助手在序号 2 切入半径 30 m、速度 3.85 m/s 的顺时针 Orbit，满一圈后切回序号 26，继续 120 × 80 m Box 和 RTL。检查 orbit.csv 和 ULog。助手使用本机 PX4 命令切回任务，地面站负责初始上传和启动。

## 代码地图与后续顺序

[公共时序](../src/hil.rs)定义源帧匹配、24 ms 等待窗口、额外 2 s 同帧等待、真值调度与调试控制。[X500](../src/sim.rs)与[固定翼](../src/wing_hil.rs)各自驱动收发循环。固定翼经 [C ABI](../crates/wing-hil/src/lib.rs) 调用 Rust，保留 [Python 任务与动力学桥](../python/fw_sitl.py)。[端点测试](../tests/hil_lockstep.rs)覆盖 200 Hz 请求、停发、恢复默认、ACK 与断线；[调试开关](sitl-090.md#v091-调试和验收)已在两机验证暂停、单步和恢复。

[Rust 诊断器](../crates/sitl/src/lib.rs)负责 MAVLink 解析、状态时效和阻塞原因，[传输线程](../crates/sitl/src/transport.rs)原样转发或只读接收遥测。[工作台](../crates/studio/src/sitl.rs)用 stdin 管道控制[统一启动器](../tools/sitl.py)。PID 只展示，按子进程句柄清理。Rust HIL 回路通过有界通道发布统计，磁盘写入在观察线程中完成。

1. **v0.9.4 已完成并验收。** Linux 无界面/桌面与 Windows + WSL2 便携包均由 `tools/package_release.py` 生成并校验；`KESTREL_HOME` 与 `KESTREL_USER_DIR` 分离安装资源和用户配置/日志/缓存，升级保留用户配置。详见[部署与打包说明](deployment.md)。
2. **跟踪 QGC 提示。** v0.9.2 的 X500 首次解锁拒绝由测试主动触发，仍未确认 v0.9.0 旧弹窗的原因。固定翼 `1 ERR` 与模拟 ESC 总数和在线位差异相符；详见[遥测与 ULog 交叉检查](../reports/sitl-091/README.md#qgc-启动与确认)。保留原提示和解锁检查，后续核对 QGC 端的判定逻辑。
3. **扩展多实例与故障注入（v0.9.5）。** 在 Docker Headless 与多实例隔离基础上，补充按种子重放的传感器/执行器故障注入以及 MAVSDK、ROS 2 联调示例。

原云工作区若仍存在，源码在 `/workspace/kestrel-px4-docs`，验收资料在 `/workspace/accept090`。其中 bc 为原试验场 X500，x 为苏黎世，fw 为固定翼 QGC 单圈，fw091.json 为新桥自动双圈。切勿把本地路径当成仓库依赖。

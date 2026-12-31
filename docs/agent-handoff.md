# KestrelSim 开发交接 · PX4 SITL v0.9.1

**下一步先用同一份 Release 构建、同一试验场、真实 QGC 重跑两架机。** 当前有 v0.9.0 的双机型完整任务记录，也有 v0.9.1 开发中的 Rust 联调记录。两批数据不能拼成 v0.9.1 的发布验收。

仓库为 [mxmotion-lab/kestrel-sim](https://github.com/mxmotion-lab/kestrel-sim)，以远端 `main` 为准。本文针对代码基线 [7f2a939](https://github.com/mxmotion-lab/kestrel-sim/commit/7f2a939f806e499088756cb8adc139a9bacdd446)。上游提交 `b5767d3` 引入统一启动器，`02d1a14` 增加 Studio 初始位置和按场地生成航线。接手时先核查当前分支、工作区改动、远端差异和 [AGENTS.md](../AGENTS.md)。已有工作区可能有多个 worktree，不要覆盖未提交修改。

## 用户已确定的方向

- 保留 JSBSim，优先用 Rust 实现新功能。两机型使用同一份 Rust Lockstep。对外动力学和 HIL_SENSOR 均为 250 Hz，按 PX4 请求提供平均 200 Hz 真值。GPS 按机型分别为 30 Hz 和 10 Hz。
- 两架机使用温哥华岛 Saanich 原试验场。项目 Home 为 **48.55614° N、123.38194° W、地面海拔 19.11 m**。60 m 为任务目标高度。固定翼的滑轨重心高 1.05 m，QGC 相对目标为 58.95 m。切勿把海拔、离地高度、Home 相对高度混为一谈。
- 任务规划、上传、启动交给 QGroundControl。无需另做航线编辑器。截图用真实运行画面，交付时直接展示。性能对照关闭 3D，记录宿主负载。
- 画质暂缓。若改植被，只在有定位数据的点位更新模型，不补种、不移动树干。不得公开分发原始授权资产。

## 已验证到哪里

详见[结构化结果](../reports/sitl-09/results.json)。这是过往试飞的指标、任务上传摘要与单步记录，不含原始 ULog、遥测全量包和地景。固定翼的首个任务点在滑轨前方，本身不等于 Home。

| 运行 | 实际观察 | 仍缺的证据 |
|---|---|---|
| v0.9.0 X500，QGC 上传 31 项 | 220.624 仿真秒，连续 Orbit 360.38°，半径 RMSE 0.168 m，Box 横向 RMSE 0.348 m，高度 RMSE 0.469 m，落点偏差 0.267 m，自动上锁，无失效保护 | QGC 出现拒绝解锁提示。原遥测中指令 400 回执为 ACCEPTED，约 1.82 秒后收到已解锁心跳。提示原因未确认 |
| v0.9.0 Kestrel-E，QGC 上传 3 项 | 滑轨离轨 20.00 m/s，19.676 s 进入巡航，32.516 s 进入盘旋，累计 360.04° | 当时使用旧 HIL 桥。单圈结束，不包含固定翼降落 |
| v0.9.1 开发中，固定翼 Rust HIL | 自动任务两圈 720.03°，同航向重复间距 0.676 m，回包时间戳不匹配 0 次。27,500 步时累计真值 22,000 帧、延长等待 13 次。单步 3974 → 3975 | 由脚本启动，未验证新桥的 QGC 手动任务。延长等待不等于丢帧，也不等于超过 4 ms 的总次数 |
| v0.9.1 开发中，X500 Rust HIL | 读取 Studio 保存的场地，真值计数每 250 步增加 200，单步 5823 → 5824 | 仅启动及调试检查，未重飞全航线 |

此前本地通过 25 项 Rust 核心库测试、1 项 Studio 位置保存测试、7 项固定翼相关 Python 测试和 6 项启动器测试。使用过 PX4 v1.18.0（935addf1d6be，带项目补丁的 px4_sitl_releaseks）、QGC 5.1.5、JSBSim 1.3.3、Python 3.12。开发构建及后台编译期间的运行不能据此比较 CPU 或 RTF。旧[苏黎世对照](../reports/x500-qgc-orbit/README.md)只作历史参考。

## 重新构建与联调

Linux，在仓库根目录执行。先准备本机 PX4 SITL 与 QGC，断开真实飞控。预留数 GB 磁盘，原云工作区交接时余量不足 100 MB，临时内存盘、虚拟环境和编译产物均可能失效。请从源码重新构建，不要混用旧二进制。

```bash
git status -sb
git log -3 --oneline
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r python/requirements-fw-sitl.txt
cargo build --locked --release --no-default-features --bin kestrel_headless
cargo build --locked --release -p kestrel-wing-hil
cargo build --locked --release -p kestrel-studio
cargo test --locked --no-default-features -p kestrel-sim --lib
cargo test --locked -p kestrel-studio field_home
python -m unittest discover -s python -p 'test_*sitl*.py'
python -m unittest discover -s tools -p test_sitl.py
```

将 PX4_BUILD 换成实际构建目录，QGC 换成可执行文件。使用实例 0、系统 ID 1。两机型串行运行，先退出前一组再启动下一组。新建输出目录由启动器负责。

```bash
export PX4_BUILD="$HOME/PX4-Autopilot/build/px4_sitl_default"
export QGC="$HOME/QGroundControl.AppImage"
export SITE="$PWD/config/powered.json"
python tools/kestrel.py doctor x500 --qgc "$QGC" --home-from "$SITE"
python tools/kestrel.py doctor kestrel-e --qgc "$QGC" --home-from "$SITE"
```

1. 在 Studio 的「初始位置与环境」核对经纬度及地面海拔，或选择 Saanich 预设并保存。可把 SITE 改成该项目路径。`--home-from` 只读取 home。X500 未指定时仍默认苏黎世。
2. X500 运行 `python tools/kestrel.py sitl x500 --qgc "$QGC" --home-from "$SITE"`。在 QGC 上传本次输出的 X500-Box60.plan。核对地图、31 项任务、Ready，再长按 Start Mission。**仅上传计划会走离散航点。** 复现连续 Orbit 还需下述助手。
3. Kestrel-E 运行 `python tools/kestrel.py sitl kestrel-e --qgc "$QGC" --home-from "$SITE"`。在 QGC 导入本次 flight/Kestrel-E.plan 并上传、启动。检查 AUTO.MISSION、序号 0 和任务回读，再核对弹射、爬升、60 m 巡航及右盘旋。无 --qgc 时脚本自动请求解锁并执行两圈，不能作为 QGC 验收。
4. 保留 launch.json、任务文件、PX4 参数与补丁、终端输出、px.log、sim.log、ULog、CSV、QGC 遥测和分阶段截图。先核对指令来源、接收确认、切模、解锁和完整航段，再评价误差。记录失败试次。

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
home = json.loads(pathlib.Path("x500.json").read_text())["home"]
def ctl(command, *args):
    return subprocess.check_output(["px4-" + command, *args], text=True, timeout=8)
fly_circle(ctl, home["lat_deg"], home["lon_deg"])
PY
```

助手在序号 2 切入半径 30 m、速度 3.85 m/s 的顺时针 Orbit，满一圈后切回序号 26，继续 120 × 80 m Box 和 RTL。检查 orbit.csv 和 ULog。助手使用本机 PX4 命令切回任务，地面站负责初始上传和启动。

## 代码地图与后续顺序

1. **完成 v0.9.1 验收。** [公共时序](../src/hil.rs)定义帧匹配、等待窗口、真值调度与调试门控。[X500](../src/sim.rs)与[固定翼](../src/wing_hil.rs)仍各自驱动收发循环。固定翼经 [C ABI](../crates/wing-hil/src/lib.rs) 在进程内调用 Rust，保留 [Python 任务与动力学桥](../python/fw_sitl.py)。验证 4 ms 步长、24 ms 正常预算、额外 2 s 同帧等待、拒绝过期和未来帧、断线与重启。核对 200 Hz 请求、停发、恢复默认和 ACK。固定翼默认 GPS 10 Hz，X500 30 Hz。用[启动指南](sitl-090.md)中的 --debug-control 验证暂停、单步和恢复。
2. **排查 QGC 提示。** 对齐 QGC 的 COMMAND_LONG、COMMAND_ACK、HEARTBEAT、PX4 commander 日志和 ULog 时间，区分 UI 超时、重复命令与实际拒绝。保留原弹窗证据，不修改解锁检查规避问题。
3. **补真实 CI。** [主 CI](../.github/workflows/ci.yml)仍主要覆盖内置飞控，[Studio 工作流](../.github/workflows/studio-verify.yml)监听旧分支。补 main 与 PR 触发、Rust 动态库构建、固定版本 PX4 无界面闭环与失败日志归档。QGC 图形操作另做发布验收。
4. **统一双后端回归。** [flight.py](../tools/x500_perf/flight.py)仍限制 Gazebo 使用连续 Orbit。先让两端共用场地、计划和助手，再做配对报告。Gazebo 世界原点也要对齐。不要直接修改锁定苏黎世基准的历史配置。性能复测关闭渲染、停止并行编译，固定 CPU 配额和日志频率，区分 4 ms 超期、延长等待和断线。详见[版本计划](px4-developer-roadmap.md)和[历史锁步说明](x500-p06.md)。

原云工作区若仍存在，源码在 `/workspace/kestrel-px4-docs`，验收资料在 `/workspace/accept090`。其中 bc 为原试验场 X500，x 为苏黎世，fw 为固定翼 QGC 单圈，fw091.json 为新桥自动双圈。切勿把本地路径当成仓库依赖。

# Linux PX4 SITL 启动器 · v0.9.0–v0.9.2

适用于本机 PX4 v1.18 的实例 0、系统 ID 1。只用于仿真，请断开真实飞控。命令从仓库根目录执行。无需安装地景或启动 Bevy。

## 准备

使用 Python 3.12、已编译的 PX4 SITL 和 Rust。固定翼自 v0.9.1 开发版起需要 Rust HIL 动态库。

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r python/requirements-fw-sitl.txt
cargo build --release --locked --no-default-features --bin kestrel_headless
cargo build --release --locked -p kestrel-wing-hil
export PX4_BUILD="$HOME/PX4-Autopilot/build/px4_sitl_default"
python tools/kestrel.py doctor x500
python tools/kestrel.py doctor kestrel-e
```

也可传 `--px4 /path/to/build/px4_sitl_custom` 或 PX4 源码根目录（选取 build/px4_sitl_default）。允许修改过的 PX4 工作树。请先自行编译，启动器仅检查构建产物，不会拉取代码、应用补丁或重新编译。自定义 Rust 输出路径用 CARGO_TARGET_DIR 指定。

doctor 检查当前解释器的依赖、机架、启动脚本、可执行文件、动态库和本机端口，打印构建版本。运行 sitl 会自动执行相同检查。端口冲突时先确认已有实例，启动器不会代为关闭。预检成功后仍需检查 PX4 的 EKF 和解锁状态。

## 启动

以下命令分别运行，请先退出上一组。加 `--out /path/to/new-directory` 可指定一个**尚不存在**的输出目录。默认写入 logs/机型/运行编号，每次保存 launch.json 和单独的 PX4 配置副本。

```sh
python tools/kestrel.py sitl x500 --headless
python tools/kestrel.py sitl x500 --home-from config/powered.json --qgc /path/to/QGroundControl
python tools/kestrel.py sitl kestrel-e --headless
python tools/kestrel.py sitl kestrel-e --home-from config/powered.json --qgc /path/to/QGroundControl
```

未指定运行模式时，`quickstart` 和 `sitl` 默认做环境检查。已设置 `QGC_EXECUTABLE` 时默认托管 QGC。仅检查可用 `doctor` 或 `quickstart --check`。两机型的 `--headless` 都会自动上传并请求解锁，仅限本机隔离仿真。使用已有 QGC 时加 `--external-qgc`，启动新的 QGC 用 `--qgc 路径`，两者都要手动上传和启动。

- **X500** 使用机架 4001，250 Hz。自动模式执行完整 Box60，在批次目录查看 `index.html` 和 `run-001/report.html`。手动模式通过本机 UDP 14550 接入 QGC，默认启用连续盘旋并在落地上锁后结束。可用 `--no-continuous-orbit` 改飞离散航点，`--no-finish-on-land` 关闭自动结束，`--duration` 限制手动模式的仿真秒数。
- **Kestrel-E** 使用机架 1032。默认 `--route landing`：弹射、爬升、巡航、限时右盘旋、切线退出、自东向西进近、草带腹降、滑停、自动上锁。使用 `--qgc` 或 `--external-qgc` 时在 QGC 上传本次生成的 `flight/Kestrel-E.plan`，确认 8 项后长按 **Start Mission**。仅显式传入 `--headless` 时自动上传任务并请求启动。滑轨启动前要求目标 PX4 已解锁、当前为 `AUTO.MISSION` 和序号 0，且回读的任务项全部匹配。`--route local`、`east`、`north` 仍用于三项盘旋回归（QGC 一圈、脚本两圈）。见[固定翼说明](fw-sitl.md)。
- **报告** 固定翼运行成功后查看 `metrics.json`。`landing` 字段分别给出接地、滑停、PX4 判定着陆及自动上锁的时间。单圈时第二圈相关字段为 null。可用 `python python/fw_metrics.py /path/to/run/flight` 复算。Studio 日志直接传含 `release.json` 的目录。旧日志缺少原点及目标高度时按原试验场和 60 m 处理。

## 诊断模式

[Studio 的 PX4 联调页](studio.md#px4-联调)与 CLI 使用同一启动器。下列示例分别演示托管 QGC、沿用已有 QGC；请串行运行。`--diagnostics` 启动仿真时必须明确选择 `--qgc` 或 `--external-qgc`，两种模式都等待地面站上传、启动。`--wing-project` 读取整个固定翼项目，与只读起点的 `--home-from` 互斥。

```bash
export QGC_EXECUTABLE="$HOME/QGroundControl.AppImage"
python tools/kestrel.py doctor x500 --diagnostics --qgc "$QGC_EXECUTABLE"
python tools/kestrel.py sitl x500 --diagnostics --debug-control \
  --home-from config/powered.json --qgc "$QGC_EXECUTABLE"
# 停止上一组，单独启动 QGC 后运行：
python tools/kestrel.py sitl kestrel-e --diagnostics --debug-control \
  --wing-project config/powered.json --external-qgc
```

`doctor --diagnostics` 也会写独立检查目录，失败时先看 `session.json` 的 `stage` 与 `error`。诊断模式检查 PX4 1.18 构建标识、机型模块、运行库和端口。QGC 的 AppRun 包装脚本可能自行设置依赖路径，实际加载失败看 `qgc.log`。`--external-qgc` 跳过 QGC 路径和 14550 独占检查，启动后核对 `255/190` 心跳。外部 PX4 请用 Studio 的只读监听。

| 端口 | 用途 |
|---|---|
| TCP 4560 | 模拟器监听，PX4 HIL 客户端连接 |
| UDP 18570 ↔ 14559 ↔ 14550 | PX4 实例 0、本机 Rust 转发器、QGC 自动连接。只修改本次运行目录的 PX4 `etc` 副本。转发器在 `127.0.0.1` 原样双向转发，不生成飞行命令 |
| UDP 14580、14280、13030 | PX4 的辅助、载荷与云台链路 |
| UDP 14562 或 14540 | X500 模拟器用 14562；Kestrel-E 回读任务用 14540。X500 连续 Orbit 助手另用 14540 |
| UDP 14551（默认） | Studio 只读监听。单独接收外部地面站转发的遥测副本，不占用 14550 |

**记录。** `session.json` 写入版本、构建提交、进程归属、PID 和启动阶段。`launch.json` 在检查通过、准备启动时生成。Rust 在独立线程写入 `events.log` 和约每 200 ms 原子替换的 `diagnostics.json`；`serial` 随采样更新，`now_ms` 是排除已确认暂停的单调会话时间。报告诊断时一并保存这些文件、计划、`px.log`、`sim.log`、`qgc.log`（若托管）、ULog 和 CSV。CLI 固定翼的 PX4 与轨迹文件在 `flight/`，Studio 的两个机型统一使用运行目录下的 `config.json`、`flight.csv` 和计划文件。

**时序。** `hil.rates` 统计最近一个完整仿真秒在 TCP 端实际发出的消息、最小和最大间隔及各自次数。RTF 为该段仿真时长除以单调时钟耗时，峰值抖动为相邻发送时间差与仿真步长之差的绝对值最大值。暂停恢复或真值请求变化后重新采样。`waits`、`holds`、`misses` 分别统计等待、延长同帧等待和超时；`rejected` 是被过滤的回包数。解锁和上锁另看 `arm`、PX4 心跳与执行器状态。

**时间戳。** `stamp=publication` 只能检查发布时钟。`source_off` 表示检测到补丁但未请求源时间戳，`source_requested` 表示检测到补丁并设置了 `KESTREL_SOURCE_STAMP`。后者仍需保留 PX4 分阶段追踪并[逐帧复核](../reports/sitl-092/README.md)，不能仅凭按钮状态认定锁步通过。

## 回归

```sh
python -m unittest discover -s python -p 'test_*sitl*.py'
python -m unittest discover -s tools -p test_sitl.py
cargo test --locked -p kestrel-sitl -p kestrel-studio
```

本入口面向开发联调。带源时间戳和补丁校验的 Saanich 试飞见[验收报告](../reports/sitl-091/README.md)。历史双后端对照使用[专项流程](x500-p06.md)。Windows 与 WSL2 打包见[后续计划](px4-developer-roadmap.md)。

## 初始位置

打开 Studio → 仿真环境 → 初始位置与环境，手动输入纬度、经度和地面海拔，或选「Saanich 试验场 · BC」（48.55614° N、123.38194° W、19.11 m MSL）。恢复已保存位置只撤回这三个字段。保存后重新启动，重新上传新生成的任务。地理原点由整个项目共享，机体相对偏移仍在 CAD 与初始状态中设置。切换坐标不会自动移动已有实景资产。

```sh
python tools/kestrel.py sitl x500 --home-from config/powered.json --qgc /path/to/QGroundControl
python tools/kestrel.py sitl kestrel-e --home-from config/powered.json --qgc /path/to/QGroundControl
```

`--home-from` 只读取已保存项目的 Home。未指定时优先读取用户的 `config/powered.json`，否则使用 Saanich 模板。复现苏黎世基准时显式传入 `--home-from config/x500_px4_gps.json`。手动 X500 联调请上传这次生成的 `X500-Box60.plan`，无需另开 Orbit 助手。

**上传前核对场地。** 在 Saanich 使用本次运行目录内的计划，检查 `mission.plannedHomePosition` 的前两项为 `[48.55614, -123.38194]`。等待 QGC 连接，确认地图上起飞点在温哥华岛 Lochside Dr 东侧的田间，再从本次 PX4 实例读取 `listener home_position` 和 `listener vehicle_global_position`。两者经纬度应与场地相符。固定翼的第一个起飞航点在滑轨以东约 330 m；用 Home 核对起点。仓库中 `reports/x500-qgc-orbit/X500-Box60.plan` 是苏黎世的历史计划。

## v0.9.1 调试和验收

两个机型共用 src/hil.rs 的时间戳匹配、回包等待窗口、节拍恢复、真值调度和单步控制。固定翼通过进程内 Rust 动态库处理 HIL TCP 与编解码，仍使用 Python 调用 JSBSim 和处理任务链路。Linux 默认加载 target/release/libkestrel_wing_hil.so，可用 KESTREL_WING_HIL 指定路径。调试构建使用 --profile debug。

启动时加 --debug-control。在本次输出目录创建空文件 pause，等待 paused 文件出现后读取帧号。每次创建 step 会推进一帧，确认帧号递增后再发下一次。删除 pause 恢复。请先确认仿真暂停再挂起 PX4，正常运行中的断线和超时保护仍生效。

[v0.9.1 验收报告](../reports/sitl-091/README.md)包含同一批 Release 构建的 Saanich 双机 QGC 记录、锁步时序和任务回读。[原生回放页](../reports/sitl-091/index.html)提供双机全程和着陆特写。X500 通过[助手](agent-handoff.md#x500-连续-orbit-的临时衔接)完成连续 Orbit，随后飞 Box、RTL 并自动上锁；Kestrel-E 完成 8 项任务和草带着陆。[v0.9.0 历史记录](../reports/sitl-09/results.json)使用了旧版固定翼桥。双后端一键报告和真实 PX4 CI 另行跟踪。

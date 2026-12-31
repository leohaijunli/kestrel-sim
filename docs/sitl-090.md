# v0.9.0 开发版 · Linux PX4 SITL 启动器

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
python tools/kestrel.py sitl x500 --headless --duration 30
python tools/kestrel.py sitl x500 --qgc /path/to/QGroundControl
python tools/kestrel.py sitl kestrel-e --headless
python tools/kestrel.py sitl kestrel-e --qgc /path/to/QGroundControl
```

- **X500** 使用机架 4001、250 Hz 和 config/x500_px4_gps.json。启动后等待外部任务，不会自动解锁。无地面站时 PX4 可能报告 GCS 未连接。已开启 QGC 时省略 --qgc，通过本机 UDP 14550 接入。--duration 按仿真秒计，建议至少 15 秒。省略时用 Ctrl+C 结束。查看 sim.log、px.log 和 logs/x500_gps.csv。启动器不负责连续 Orbit 指令切换。
- **Kestrel-E** 使用机架 1032。无 --qgc 时，脚本通过 MAVLink **自动上传任务并请求解锁**，飞完两圈退出。使用 --qgc 时，在 QGC 上传 flight/Kestrel-E.plan 并执行 Start Mission，完成一圈退出。任务只到盘旋，不含降落。启动前要求目标 PX4 已解锁、处于 AUTO.MISSION、当前序号 0，且三个任务项回读匹配。见[固定翼说明](fw-sitl.md)。
- **报告** 固定翼成功后查看 metrics.json。第二圈相关字段在单圈报告中为 null。已有 Studio 日志可用 `python python/fw_metrics.py /path/to/run` 复算，传入含 release.json 的目录。新日志记录原点、目标高度和计划圈数，旧日志按原试验场和 60 m 处理。

## 回归

```sh
python -m unittest discover -s python -p 'test_*sitl*.py'
python -m unittest discover -s tools -p test_sitl.py
```

本入口面向开发联调。带源时间戳和补丁校验的严格对照继续使用[专项流程](x500-p06.md)。Windows 与 WSL2 打包以及统一 HIL 核心见[后续计划](px4-developer-roadmap.md)。

## 初始位置

打开 Studio → 仿真环境 → 初始位置与环境，手动输入纬度、经度和地面海拔，或选「Saanich 试验场 · BC」（48.55614° N、123.38194° W、19.11 m MSL）。恢复已保存位置只撤回这三个字段。保存后重新启动，重新上传新生成的任务。地理原点由整个项目共享，机体相对偏移仍在 CAD 与初始状态中设置。切换坐标不会自动移动已有实景资产。

```sh
python tools/kestrel.py sitl x500 --home-from config/powered.json --qgc /path/to/QGroundControl
python tools/kestrel.py sitl kestrel-e --home-from config/powered.json --qgc /path/to/QGroundControl
```

--home-from 只读取保存项目的 home。X500 在输出目录生成 x500.json 和 X500-Box60.plan。未指定时 X500 保留苏黎世基准配置。连续 Orbit 仍需配合任务助手，传入同一 home 的纬度、经度。

## v0.9.1 开发进度

两个机型共用 src/hil.rs 的时间戳匹配、回包等待窗口、节拍恢复、真值调度和单步控制。固定翼通过进程内 Rust 动态库处理 HIL TCP 与编解码，仍使用 Python 调用 JSBSim 和处理任务链路。Linux 默认加载 target/release/libkestrel_wing_hil.so，可用 KESTREL_WING_HIL 指定路径。调试构建使用 --profile debug。

启动时加 --debug-control。在本次输出目录创建空文件 pause，等待 paused 文件出现后读取帧号。每次创建 step 会推进一帧，确认帧号递增后再发下一次。删除 pause 恢复。请先确认仿真暂停再挂起 PX4，正常运行中的断线和超时保护仍生效。

原试验场 v0.9.0 QGC 复测中，X500 完成连续 Orbit、Box 和返航上锁，盘旋半径 RMSE 0.168 m，Box 横向 RMSE 0.348 m，落点偏差 0.267 m。QGC 出现解锁错误提示，但 MAVLink 回执为接受，ULog 确认飞行完成。Kestrel-E 完成一次右盘旋，累计 360.04°。上述结果为开发测试，未作性能排名。v0.9.1 新桥仍在联调。双后端一键报告和真实 PX4 CI 仍待完成。

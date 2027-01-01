# KestrelSim 的 PX4 开发体验评审与 v0.9–v1.0 计划

**v0.9 优先让开发者直接启动自己的 PX4 构建、定位联调失败的原因，并在修改飞控后复现同一条任务。** 两种机型都已有闭环试飞记录，日常使用的主要障碍集中在安装、调试和回归测试。

## v0.9.4 Linux 与 Windows + WSL2 发布包 · 2027-01-01

新增运行时路径解析模块（`crates/config/src/paths.rs`），在 `kestrel-sim`、`kestrel_headless`、`kestrel-studio` 与 `tools/sitl.py` 中解除 `CARGO_MANIFEST_DIR` 运行期硬依赖，将只读安装目录（`KESTREL_HOME`）与用户可写配置/日志/缓存目录（`KESTREL_USER_DIR`）分离。新增发布打包与校验工具 `tools/package_release.py`（`python tools/kestrel.py package`）及自动打包工作流 `.github/workflows/release.yml`，支持 Linux 无界面包、Linux 桌面包与 Windows + WSL2 便携包。已在无源码、无 Cargo 的独立环境完成解压校验、换目录运行 `kestrel doctor` / `kestrel_headless` 以及跨版本升级保留用户配置与日志验证（Linux `install.sh` 与 Windows `install.ps1`）。[部署与打包说明](deployment.md)

## v0.9.3 ULog 对齐、双后端同场回归与主分支 CI · 2027-01-01

新增统一 ULog-真值对齐工具（`tools/ulog_align.py` / `python tools/kestrel.py align`），统一 X500（KestrelSim / Gazebo）与 Kestrel-E（着陆 8 项、单圈/双圈）仿真微秒时基、飞行阶段、多轮解锁历史及执行器饱和统计。解除 `tools/x500_perf/flight.py` 与 `continuous_orbit.py` 对 Gazebo 连续 Orbit 与场地原点的限制，在 Saanich 完成 A-B-B-A 4 轮双后端同场配对飞行（`mission_id=3787699665`），同步验证 Kestrel-E 8 项着陆、脚本双圈与 QGC 单圈。主分支 CI（`ci.yml`、`studio-verify.yml`）已补齐 `kestrel-wing-hil`、隔离端点测试与便携证据校验，新增固定 PX4 v1.18.0 无界面闭环工作流 `px4-sitl.yml`。[v0.9.3 验收报告](../reports/sitl-093/README.md) · [配对与对齐结果](../reports/sitl-093/results.json) · [离线校验](../reports/sitl-093/verify.py)

## v0.9.2 Studio 联调与诊断进展 · 2027-01-01

[Studio → PX4 联调](studio.md#px4-联调)和[统一启动器](sitl-090.md#诊断模式)已实现托管 PX4 + QGC、已有 QGC、外部 PX4 只读监听三种模式，并补充 Rust 诊断器和双向 UDP 转发器。已在同一隔离 Saanich 环境中完成双机型 QGC 全任务试飞、原生 Bevy 归档回放、端口占用与缺库预检、EKF 未就绪恢复、授权拒绝与重试、心跳中断恢复、步边界暂停/单步/恢复、受限 QGC 重启，以及外部进程保留验证。[v0.9.2 验收报告](../reports/sitl-092/README.md) · [飞行复算结果](../reports/sitl-092/results.json) · [附件校验](../reports/sitl-092/verify.py)

## v0.9.1 验收进展 · 2026-12-31

基于远端 `main` 的 [d6ded8a](https://github.com/mxmotion-lab/kestrel-sim/commit/d6ded8afd9b0fe9765fceba31b4d677e825ca098) 和本次改动，已在 Saanich 使用同批 Release 二进制完成两架机的 QGC 上传、启动、飞行、着陆和自动上锁。[验收报告](../reports/sitl-091/README.md) · [原生回放](../reports/sitl-091/index.html) · [复算和联调步骤](agent-handoff.md)

| 原评审项 | 当前状态 |
|---|---|
| 2.1 弹射条件 | [启动检查](../python/fw_sitl.py)要求目标 PX4 已解锁、处于 `AUTO.MISSION`、序号 0，回读匹配才允许弹射。已验证 [8 项着陆](fw-sitl.md)和原三项盘旋，另有[错模式与错任务测试](../python/test_sitl_start.py)。 |
| 2.2 报告 | [分析脚本](../python/fw_metrics.py)已复算 QGC 单圈、脚本双圈和默认 `landing`。着陆报告分列 JSBSim 接地、滑停、PX4 着陆判定、任务完成及自动上锁。 |
| 2.3 HIL 和时钟 | 两机型共用 [Rust 时序](../src/hil.rs)。两次完整任务合计 100,582 帧匹配，未丢帧或提前推进。实测传感器 250 Hz、真值约 200 Hz、X500 / 固定翼 GPS 约 30 / 10 Hz。暂停、单步、恢复及[隔离端点测试](../tests/hil_lockstep.rs)通过。源时间戳追踪依赖本次 PX4 补丁。 |
| 2.4 连续 Orbit | Saanich 的 X500 由 QGC 启动，[助手](agent-handoff.md#x500-连续-orbit-的临时衔接)将序号 2 换成连续盘旋，一圈后恢复序号 26。尚缺 Gazebo 共用入口和同场配对。 |
| 2.5 真实 PX4 CI | 本批在本机 WSL2 中运行。主分支、PR 和定时闭环回归仍待接入。 |

本次计时关闭 Bevy，QGC 在 Ubuntu 内运行，Windows 原生 Bevy 事后回放。跨系统地面站、干净环境安装、Studio 诊断页及发布包仍按第 3、4 节推进。

第 1、2 节保留 [f68e00a](https://github.com/mxmotion-lab/kestrel-sim/commit/f68e00a989f7b84423b78a9ff31d0c6b43de0faf) 时的评审结果。当时只检查代码、已有试飞记录并做离线复测。第 3 节起为开发提案和各版本的验收标准。

**发布目标**是让首次使用 KestrelSim、已有可运行 PX4 1.18 SITL 构建和 QGroundControl（QGC）的开发者，在 10 分钟内安装仿真器、选用自己的 PX4、通过 QGC 启动一次示例飞行并取得分析报告。任务规划和地面站操作继续由 QGC 负责。

## 1. 原评审的能力和证据

### X500 多旋翼

[苏黎世 60 m 闭环对照报告](../reports/x500-qgc-orbit/README.md)记录了 PX4 SITL 1.18 Release、QGC 5.1.5 和同一架型在两个后端的表现。两端均完成连续 Orbit、Box、返航降落和自动上锁。测试关闭 3D 渲染。

| 指标 | KestrelSim / JSBSim | Gazebo Harmonic / DART |
|---|---:|---:|
| 实时系数 RTF | 1.002 | 0.944 |
| 仿真器与 PX4 进程树 CPU，单逻辑核为 100% | 35.56% | 79.99% |
| 宿主 CPU 抢占比例 | 19.00% | 29.54% |
| 盘旋半径误差 RMSE | 0.174 m | 0.241 m |
| Box 横向误差 RMSE | 0.323 m | 0.513 m |
| 落点距解锁位置 | 0.250 m | 0.054 m |

这次 KestrelSim 接近实时。两轮宿主抢占比例不同，解锁与上锁边界由心跳采样，精度约为一秒。单次配对无法分离宿主负载与引擎开销。闭环航迹误差同时受控制器、估计器、传感器和动力学影响。判断模型与实机的吻合程度还需要实测数据。

### Kestrel-E 固定翼

[当时的 Studio 联调记录](https://github.com/mxmotion-lab/kestrel-sim/blob/f68e00a989f7b84423b78a9ff31d0c6b43de0faf/README.zh.md#studio-固定翼-px4-sitl-与-qgroundcontrol-联调)包含两次 Linux 试飞。QGC 上传并启动任务，PX4 SITL 1.18.0 与 JSBSim 1.3.3 以 250 Hz 完成滑轨弹射、爬升、60 m 目标高度巡航和一圈右盘旋。首轮平均巡航高度 59.58 m，累计转向 360.03°。这两次试验在盘旋后结束。当前默认任务和接地判据见[固定翼联调说明](fw-sitl.md)。

### 从 PX4 开发者的工作流程看差距

| 开发任务 | 目前的入口或限制 | 建议优先级 |
|---|---|---|
| 启动自己的飞控 | Gazebo 有 `make px4_sitl gz_x500`。KestrelSim 的[日常命令](../tools/kestrel.py)、固定翼工作台和 X500 专项脚本各有入口 | P0 |
| 切换分支调试 | [X500 严格对照准备脚本](../tools/prepare_px4_118.py)校验指定 PX4 提交、构建和补丁。开发分支需要独立运行路径 | P0 |
| 查看联调进度 | 可用 QGC、控制台和日志，需要人工判断端口、心跳、估计器就绪和任务状态 | P0 |
| 回归飞行 | 已有无界面运行、专项计时和回放工具，日常 CI 缺少真实 PX4 闭环 | P0 |
| 换一台电脑安装 | [Windows 启动脚本](../Start-KestrelSim.cmd)仍需编译环境，默认启动 F450 内置飞控。固定翼 Studio 联调入口面向 Linux | P0 |
| 算法和系统集成 | 需要多实例隔离、可重复的故障注入、MAVSDK 与 ROS 2 示例 | P1 |

P0、P1 表示本开发计划内的先后次序。现有物理参数工作台、Bevy 回放和视频导出继续保留。无界面回归应能独立运行，无需下载地景或启动图形界面。

### 成熟度判断

下表保留本次评审的主观评分，满分为 10 分，仅用于说明开发取舍。版本验收以第 4 节的可复现测试为准。

| 维度 | 评分 | 判断依据 |
|---|---:|---|
| 实时仿真性能 | 8.5 | X500 单次闭环接近实时，仍需控制宿主负载后重复测量 |
| 动力学仿真 | 8 | 已有[开环对照](x500-vv.md)，实机标定仍有限 |
| 三维可视化、物理参数配置 | 各 8 | 已有[原生场景与工作台](captures/README.md)，可回放试飞轨迹 |
| PX4 接口完整性 | 7 | 双机型已联调，真值和锁步能力有差异 |
| 开发调试、自动化回归 | 各 5 | 状态诊断分散，主分支缺少真实 SITL 验证 |
| 安装部署、第三方上手体验 | 各 4 | 首次运行仍涉及构建、选配置和手工编排多个进程 |

## 2. 原评审提出的五个问题

### 2.1 固定翼启动条件过宽

[当时的启动条件](https://github.com/mxmotion-lab/kestrel-sim/blob/f68e00a989f7b84423b78a9ff31d0c6b43de0faf/python/fw_sitl.py#L170)检查解锁状态和 AUTO 主模式。[心跳解析](https://github.com/mxmotion-lab/kestrel-sim/blob/f68e00a989f7b84423b78a9ff31d0c6b43de0faf/python/fw_sitl.py#L202)只提取主模式。离线构造 MAVLink 心跳并预设已解锁时，AUTO.MISSION、AUTO.LOITER、AUTO.RTL 和 AUTO.LAND 均通过该条件。复测只覆盖判断逻辑，未观察到实际误弹射。

**验收**要求校验目标系统与组件、AUTO.MISSION 子模式、预期任务和当前起飞项。将上述四种模式、错误系统 ID、未上传任务和错选任务纳入回归。只有目标机已解锁并执行预期起飞任务时，仿真才允许进入弹射阶段。失败时保留具体原因。

### 2.2 一圈飞行完成后无法出报告

[原 Studio 任务](https://github.com/mxmotion-lab/kestrel-sim/blob/f68e00a989f7b84423b78a9ff31d0c6b43de0faf/python/fw_sitl.py#L368)在一圈结束，命令行回归当时默认两圈。[原分析脚本](https://github.com/mxmotion-lab/kestrel-sim/blob/f68e00a989f7b84423b78a9ff31d0c6b43de0faf/python/fw_metrics.py#L33)无条件查找 720° 交点。离线复算两份 Studio 日志均出现 `ValueError: No crossing of 720 degrees`，旧的两圈日志通过。飞行已完成，失败发生在分析阶段。

**验收**要求一圈输出进入盘旋时间、半径、高度和速度误差，将第二圈重复性标为“不适用”。两圈及以上保留重复性指标。原点和目标高度从本次配置、任务及 ULog 读取。缺段、提前中止和日志错位要明确报错，不能把未完成的任务算作通过。

### 2.3 两种机型的 HIL 接口和同步语义不同

| 项目 | X500 对照配置 | Kestrel-E 联调配置 |
|---|---|---|
| 对外动力学 / HIL_SENSOR | 250 Hz / 250 Hz | 250 Hz / 250 Hz |
| HIL_GPS | 30 Hz | 10 Hz |
| HIL_STATE_QUATERNION | 可按请求平均发送 200 Hz | 当时未提供独立真值流 |
| 通信与调度 | [Rust 核心](https://github.com/mxmotion-lab/kestrel-sim/blob/f68e00a989f7b84423b78a9ff31d0c6b43de0faf/src/sim.rs)，有[严格锁步对照路径](x500-p06.md) | [原 Python 桥接](https://github.com/mxmotion-lab/kestrel-sim/blob/f68e00a989f7b84423b78a9ff31d0c6b43de0faf/python/fw_sitl.py)，独立处理回包 |

统一时钟、消息请求、超时和断线处理，GPS 按传感器模型保留不同采样率。250 Hz 对外步长为 4 ms，200 Hz 真值请求的周期为 5 ms。[调度测试](../src/sim.rs#L85)以 10 秒 2,000 帧、相邻间隔 4 或 8 ms 验证平均频率。监测面板应分别展示请求值、实测频率和间隔分布。

**验收**要求两机型都能处理真值启停和恢复默认频率。按[计时补丁说明](x500-p04.md)区分执行器源时间与发送时间。严格同步时，迟到的旧回包不能驱动新一帧。分别测试解锁过渡、超期等待同一帧、断线和重连。缺少源时间时，报告必须说明可测范围。

### 2.4 仅导入任务文件无法复现连续 Orbit

[QGC 任务文件](../reports/x500-qgc-orbit/X500-Box60.plan)保留圆形航点。原试验由助手发送 PX4 原生 Orbit 指令，累计转向超过 360° 后切回 Box。[现有基准入口](../tools/x500_perf/flight.py#L32)只允许 Kestrel 后端启用连续 Orbit 选项。

**验收**要求提交两个后端共用的任务助手、运行命令和参数。核对任务上传、模式切换、盘旋角度、Box 首个航点、返航、落地及自动上锁。报告要标明由 QGC 还是自动化程序启动任务，并保存切换时刻的 MAVLink 证据。

### 2.5 主分支 CI 缺少真实 PX4 闭环验证

[主 CI](../.github/workflows/ci.yml)覆盖 Rust 构建、测试与内置飞控无界面冒烟测试。[Studio 验证工作流](../.github/workflows/studio-verify.yml)仍监听旧分支 `rebuild/studio-director`，另可手动触发。

**验收**要求主分支及拉取请求执行快速回归，覆盖任务模式判断、一圈和两圈日志以及 Studio 启动。使用固定版本 PX4 SITL 执行无界面闭环测试，定期执行完整航线。真实 QGC 图形界面上传和启动保留为单独的发布验收项。

## 3. 开发与部署方案

已实现的命令及限制见 [v0.9.0–v0.9.1 启动说明](sitl-090.md)。

### 统一启动和诊断

选择配置时同时展示机型和控制来源。[默认配置](../config/kestrel_sim.json)和 [Box60](../config/box60.json)使用 F450 内置飞控，[PX4 Box60](../config/px4_box60.json)是 F450 HIL。[X500](../config/x500_px4_gps.json)与 [Kestrel-E](../config/powered.json)应有各自明确的 SITL 入口。

**以下为目标接口草案。开发版使用 python tools/kestrel.py，具体参数见上方启动说明。**

```sh
kestrel doctor
kestrel sitl x500 --px4 ~/PX4-Autopilot --headless
kestrel sitl kestrel-e --qgc
kestrel sitl x500 --render --qgc
kestrel benchmark x500-orbit60 --backends kestrel,gazebo --report
```

先让 CLI 和 Studio 使用同一套启动逻辑，再评估在 PX4 工程中提供 `make px4_sitl kestrel_x500` 和 `make px4_sitl kestrel_e` 目标。开发者可以选择现有 PX4 构建目录，或连接自行启动的实例。

| 运行模式 | 预期用途 | 版本策略 |
|---|---|---|
| Standard | 官方构建日常试飞 | 验证 PX4 1.18 标准构建，显示可用的诊断能力 |
| Development | 修改飞控、附加 GDB | 允许自定义分支和未提交修改，记录源码状态及构建差异 |
| Benchmark | 动力学和性能对照 | 固定提交、补丁、参数、机型与场景，条件不匹配时中止对照 |

启动前检查 Python、JSBSim、PX4 模块与动态库、QGC 实例及端口占用。当前固定翼使用 TCP 4560、UDP 14540/14580，QGC 默认监听 UDP 14550。区分应由本次进程绑定的端口和已有地面站监听的端口。退出时只清理本次启动的进程。

Studio 的 PX4 联调页按连接顺序展示状态，指出第一个未满足的条件，并提供对应日志。

1. **进程和链路**显示 PX4 版本、机架、实例、系统 ID、心跳、QGC 连接及端口。
2. **飞前检查**显示 IMU、GPS、EKF 原点、本地与全球位置、执行器反馈和解锁拒绝原因。
3. **实时运行**显示消息频率、Lockstep 状态、RTF、抖动、超时和 PX4 `STATUSTEXT`。
4. **调试**支持暂停、单步、恢复和单独重启组件。显式进入 GDB 调试等待时冻结仿真时钟，普通运行保留超时和断线保护。

### 部署路径

| 环境 | 进程安排 | 验收重点 |
|---|---|---|
| Ubuntu 原生 | PX4、Kestrel Runtime、JSBSim 同机运行，图形组件可选 | 优先提供独立的 Linux 无界面运行包，在干净环境完成两种机型试飞 |
| Windows + WSL2 | Windows 运行 Studio、QGC、Bevy。WSL2 运行 PX4、Kestrel Runtime 和 JSBSim | 高频锁步通信留在 WSL2。验证跨系统遥测、路径转换、重启和日志回传 |
| Docker Headless | 固定运行依赖，挂载指定 PX4 构建及输出目录 | 无显示器和 GPU 可运行，多实例独立分配端口、系统 ID 和日志目录 |

v0.9.4 已通过运行时路径模块将安装资源与用户可写配置、日志、缓存分离，移除对 `CARGO_MANIFEST_DIR` 的运行期硬依赖；发布 Linux 无界面包、Linux 桌面包与 Windows + WSL2 便携包，附 `manifest.json`、`SHA256SUMS.txt` 和按需下载的地景资源说明，详见[部署与打包说明](deployment.md)。

### 飞行回归与算法开发

每次运行保存 PX4 与 KestrelSim 提交号、构建选项、源码修改状态、机型配置、参数差异、任务、随机种子、ULog、真值、执行器输出与事件时间。分析时按仿真时间对齐，记录坐标系、原点和高度基准。

- **飞控与估计器**分别比较设定值、估计值与仿真真值，报告姿态、速度、位置误差和执行器饱和时间。
- **性能**分开统计仿真步超过 4 ms、HIL 往返超过预算、进入延长等待和最终断线的次数。报告 RTF、CPU、宿主抢占、P50/P95/P99 及最慢一秒对应的任务阶段。Gazebo 没有同口径 HIL 往返数据时标为“不适用”。
- **对照**使用相同 PX4 Release 构建、任务、CPU 配额和日志频率，关闭渲染，交替运行两个后端。保留失败和中断样本，按[配对测试方法](px4-118.md)报告重复性。
- **扩展**增加时间倍率、PID/TECS/NPFG 参数扫描、传感器与电机故障注入、GPS 漂移或中断、阵风和风切变。提供自定义机型模板及 MAVSDK、ROS 2 联调示例，明确各示例依赖的 PX4 模块。

## 4. 版本计划和验收

| 版本 | 交付范围 | 通过条件 |
|---|---|---|
| v0.9.0 | 统一启动器、环境诊断、任务识别与日志分析修复 | X500、Kestrel-E 各用一条命令启动。可选本地开发构建。错误模式不触发弹射，一圈与两圈日志均可分析 |
| v0.9.1 | 公共 Rust HIL 核心、严格锁步、逐帧调试和固定翼着陆 | 两机型对外 250 Hz，按请求平均输出 200 Hz 真值。暂停、单步、同帧等待和断线测试通过。真实 QGC 上传、启动，两机自动上锁。见[本机验收](../reports/sitl-091/README.md) |
| v0.9.2 | Studio PX4 联调页 | 能定位端口冲突、缺少动态库、心跳中断、EKF 未就绪和解锁失败，保留外部启动的进程。见[本机验收](../reports/sitl-092/README.md) |
| v0.9.3 | ULog 对齐、双后端回归、主分支 CI | 真实 SITL 完成 X500 60 m 全任务和 Kestrel-E 弹射至草带着陆，另测原单圈和脚本双圈。归档可复算的指标、曲线与失败日志。见[本机验收](../reports/sitl-093/README.md) |
| v0.9.4 | Linux 和 Windows + WSL2 发布包 | 在无 KestrelSim 源码和 Rust 工具链的新环境安装、换目录运行、升级并保留用户配置。见[部署与打包说明](deployment.md) |
| v0.9.5 | Docker、多实例、故障注入和开发示例 | 两个实例并行运行且互不串线。可按种子重放故障，验证 MAVSDK 和 ROS 2 示例 |
| v1.0 | 稳定发布、兼容矩阵、中英文文档及示例 | 第三方按公开说明完成首次试飞、读取诊断、导出报告并复现实验 |

### v1.0 首次使用验收

1. 准备已有 PX4 1.18 SITL 构建和 QGC 的干净环境。记录系统、硬件与依赖版本，从安装本地发布包开始计时，单列下载和 PX4 编译用时。
2. 由首次使用者选择自己的 PX4 构建，执行环境检查，启动 X500，在 QGC 上传并启动 60 m 任务。任务助手完成连续 Orbit 衔接，再飞 Box、返航、降落并自动上锁。
3. 在打开首份分析报告时停止计时。记录耗时、手工修改配置的步骤和遇到的错误。目标为 10 分钟内完成，在 Ubuntu 和 Windows + WSL2 上分别验收。
4. 另行验证 Kestrel-E 默认 8 项任务，从滑轨弹射、巡航和盘旋到进近、机腹接地、滑停和自动上锁，核对 ULog、真值和报告。独立记录这项用时，避免与首次使用目标混算。

返回[项目版本路线](roadmap.md)。

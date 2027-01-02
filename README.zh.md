*(English README: [README.md](README.md))*

# KestrelSim v1.0 Alpha

**预发布预览** · [Studio 操作指南](docs/studio.md) · [中文手册](docs/manual/README.md) · [Gazebo 对照试验](reports/kestrel-e-return/README.zh.md)

从 X500 四旋翼或 Kestrel-E 固定翼开始。在 Studio 配置机型、风场和传感器误差，通过 QGroundControl 执行 PX4 SITL 任务，飞行结束后直接分析记录。

| 工程问题 | KestrelSim 特色工作流 |
| --- | --- |
| PX4 估计的轨迹与仿真真值相差多少？ | 对齐 ULog 与真值，在联动曲线上缩放、查看同一时刻的两个读数。 |
| 四旋翼模型从哪里开始漂移？ | 分段回放日志中的电机指令，每段从记录状态重新开始，观察误差如何累积。 |
| 飞机第一次触地就停稳了吗？ | 对比接地、飞控判定着陆和自动上锁的时刻，再用四个机位查看同一段记录。 |

**与 Gazebo 的差距有多大？** 在一次同配置的 Kestrel-E 进近中，两边都复现了逐渐衰减的摆动。30 秒内横向位置、航向和滚转角的均方根差分别为 **0.37 m、0.83°、0.97°**。[归档试验](reports/kestrel-e-return/README.zh.md)支持这一工况下的可复现性。双方共用气动假设，真实飞行精度仍需实飞数据验证。

Alpha 为本次产品预览标识。下方安装包和飞行记录保留原始版本号，本次文档更新未重新执行 Alpha 版本验收。

## 打开 Studio

[桌面配置工作台 KestrelSim Studio](docs/studio.md) 支持原生 Rust 配置编辑、机架预览和仿真启动。

KestrelSim 是一个独立的轻量级飞行仿真器：基于 **JSBSim** 飞行动力学、**Bevy** PBR 三维渲染、内置 HUD，并提供通用的 **MAVLink / HIL** 接口、飞行数据监测与原生 Studio 工作台。它不绑定任何特定飞控或任务系统，外部自动驾驶仪（PX4、ArduPilot 或其他支持 MAVLink HIL 的飞控）都可以通过标准协议接入。

## 运行截图图集

[查看全部 20 张运行截图](docs/captures/README.md)

| Studio 多机位导演工作台 | Box60 前侧迎拍 | Box60 雨天飞行 |
| :---: | :---: | :---: |
| ![Studio 多机位导演工作台](docs/captures/Studio-12.jpg) | ![Box60 前侧迎拍](docs/captures/000001.jpg) | ![Box60 雨天飞行](docs/captures/Rain.jpg) |

## v0.9.4 预编译发布包

提供 Linux 无界面包（`linux-headless`）、Linux 桌面包（`linux-desktop`）与 Windows + WSL2 便携包（`windows-portable`）。无需源码和 Rust 工具链即可解压、校验、安装、换目录运行与升级；只读安装资源与用户配置/日志/缓存目录分离，升级保留已有用户配置。Windows 包含 Windows Studio/CLI 与嵌入式 Linux 无界面运行时，通过 `Start-WSL-SITL.cmd` 在 WSL2 内自动安装并运行 PX4 SITL。高分辨率地景影像不随包分发，按需下载。

### 首次使用 Studio 和 PX4

在 Studio 顶栏切换中文或英文。进入「PX4 联调」先看顶部的当前状态、阻塞原因和下一步。需要排查时再展开链路数据和历史日志。

Windows 和 Ubuntu 源码版都可运行 `python tools/kestrel.py setup --check` 只读检查环境，`setup --all` 安装依赖并构建发布版。Linux 或 WSL2 已编译 PX4 1.18 后，运行 `python tools/kestrel.py quickstart --check` 准备并检查仿真环境。解压版将 `python tools/kestrel.py` 换为 `./kestrel` 或 `.\Start-WSL-SITL.cmd`。

`quickstart` 和 `sitl` 未指定模式时默认检查环境。若已设置 `QGC_EXECUTABLE` 则进入托管模式。使用已有地面站加 `--external-qgc`，启动新地面站加 `--qgc 路径`，两者均等待手动上传和启动。断开真实飞控后才可用 `--headless` 自动上传、解锁并执行一架次仿真。详见[试用指南](docs/p0.md)。

[部署与打包说明](docs/deployment.md) · [发布打包脚本](tools/package_release.py) · [发布工作流](.github/workflows/release.yml)

## v0.9.2 Studio PX4 联调

在「项目 → PX4 联调」选择 X500（4001）或 Kestrel-E（1032），检查 PX4 1.18 构建、动态库和端口。可同时启动 PX4 与 QGroundControl、沿用已有 QGC，或只读监听外部仿真的遥测副本。结束联调时，外部进程继续运行。测试前请断开真实飞控。

在 Linux 上按[准备步骤](docs/sitl-090.md#准备)构建，激活 Python 虚拟环境并设置 `PX4_BUILD`、`QGC_EXECUTABLE`。用 `FLIGHT_SIM_PYTHON="$(command -v python)" cargo run --locked --release -p kestrel-studio -- config/powered.json` 打开原试验场项目。飞前检查通过后，在 QGC 核对并上传本次计划，返回 Fly 长按 **Start Mission**。Studio 会显示首个阻塞原因、任务回执、解锁请求与 ACK、心跳、执行器反馈和 HIL 频率。调试时可在步边界暂停、单步 4 ms 和恢复。

[工作台操作与排错](docs/studio.md#px4-联调) · [真实窗口与故障回归](reports/sitl-092/README.md) · [飞行复算结果](reports/sitl-092/results.json)

## v0.9.1 双机型全程飞行 · Saanich 原试验场

[本地播放页](reports/sitl-091/index.html) · [验收报告、QGC 截图与完整轨迹](reports/sitl-091/README.md) · [复算结果](reports/sitl-091/results.json) · [附件校验脚本](reports/sitl-091/verify.py)

本次使用 Linux 启动器、同批 Release 二进制、PX4 SITL 1.18.0 和 JSBSim 1.3.3，以 250 Hz 运行。两次任务均由 QGroundControl 5.1.5 上传和启动。原生 Bevy 按原速回放起飞前至自动上锁后的完整轨迹，保留 HUD 和英文标注。本地打开 `reports/sitl-091/index.html`，可在全程和着陆特写间切换、跳转章节、逐帧查看。

| [Kestrel-E 全程 · 3 分 07 秒](reports/sitl-091/kestrel-e-full.mp4) | [X500 全程 · 3 分 48 秒](reports/sitl-091/x500-full.mp4) |
|---|---|
| 滑轨弹射、爬升、巡航、右盘旋、向西进近和草带腹降。 | 垂直起飞、连续盘旋、矩形航线、返航和降落。 |
| [![Kestrel-E 机腹接地](reports/sitl-091/kestrel-e-touchdown.jpg)](reports/sitl-091/kestrel-e-landing.jpg) | [![X500 首次接地](reports/sitl-091/x500-low.jpg)](reports/sitl-091/x500-landing.jpg) |
| [着陆特写 · 18 秒](reports/sitl-091/kestrel-e-landing.mp4) · 第 8.00 秒机腹接地，沿模拟草带滑行 33.86 m 后停稳。 | [着陆特写 · 12 秒](reports/sitl-091/x500-landing.mp4) · 第 5.80 秒首次接地，短暂弹跳后停稳，上锁时距解锁位置约 6.6 cm。 |

两机的动力学和 `HIL_SENSOR` 步长均为 4 ms。PX4 请求每 5,000 µs 发送一次 `HIL_STATE_QUATERNION`，两端在达到发送时刻的首个仿真步提供最新真值，间隔为 4 或 8 ms，平均 200 Hz；未请求时默认 10 Hz。本次 X500 的 `HIL_GPS` 为 30 Hz，Kestrel-E 为 10 Hz。[PX4 实收频率与锁步记录](reports/sitl-091/README.md#同批-release-与锁步)

[启动器](docs/sitl-090.md)优先读取用户的 powered.json，缺省使用 BC 省 Saanich 试验场。复现苏黎世基准时传入 `--home-from config/x500_px4_gps.json`。手动运行时请上传本次生成的计划。X500 默认自动衔接连续盘旋、Box 和 RTL。

## Studio 固定翼 PX4 SITL 与 QGroundControl 联调

在「PX4 联调」选择 Kestrel-E，也可以从「物理参数工作台 → 试飞任务」启动托管会话。复制本次 **8 项** `Kestrel-E.plan` 的路径，在 QGC 核对、上传和启动。默认 `landing` 任务包括滑轨弹射、爬升、60 m 巡航、限时右盘旋、向西进近和草带腹降。滑停并自动上锁后继续记录 4 秒。[启动说明与依赖](docs/fw-sitl.md#从-studio-启动)

早期两次 Studio 联调在单圈盘旋后结束。命令行使用 `--route local` 可复现该 QGC 回归。[早期 Studio 入口](docs/images/kestrel-e-qgc/studio-entry.png) · [当时的 QGC 画面](docs/images/kestrel-e-qgc/qgc-mission.jpg) · [当时的 Bevy 回放](docs/images/kestrel-e-qgc/bevy-replay.jpg)

## X500 闭环 QGroundControl 对照

[苏黎世历史对照：60 m 连续 Orbit、Box 与返航降落报告，含 QGC 截图和曲线](reports/x500-qgc-orbit/README.md)

QGroundControl 5.1.5 向两端的 PX4 SITL 1.18 下发并启动同一份 60 m 任务。两端均完成连续盘旋、Box、返航降落和自动上锁。测试关闭了 3D 渲染。

| 最新对照结果 | KestrelSim | Gazebo Harmonic |
|---|---:|---:|
| 盘旋姿态波动 RMS（横滚 / 俯仰 / 偏航） | 0.201° / 0.056° / 0.110° | 0.178° / 0.078° / 0.141° |
| 盘旋半径误差 RMSE | 0.174 m | 0.241 m |
| Box 横向误差 RMSE | 0.323 m | 0.513 m |
| RTF | 1.002 | 0.944 |
| 仿真器与 PX4 的 CPU 占用，单逻辑核为 100% | 35.56% | 79.99% |
| 宿主 CPU 抢占比例 | 19.00% | 29.54% |

KestrelSim 本轮约为实时。RTF 的起止时间由心跳采样，边界精度约为一秒。两轮宿主抢占不同，这组结果无法单独量化引擎性能差异。

## X500 开环动力学验证

[V&V 0.1 / 0.2 协议与复跑说明](docs/x500-vv.md) · [交互曲线与误差](reports/x500-vv-0.2/report.html) · [PDF 报告](reports/x500-vv-0.2/report.pdf)

D01–D08 使用同一组四路电机指令，旁路 PX4 和 EKF，逐拍比较 Kestrel / JSBSim 与 Gazebo 的模型真值。可用 Python 和 NumPy 离线复算，或在 Linux 重新采集。D03 仅观察，结论限于模型间对照。

## 功能概览

- **飞行动力学**：常驻 Python 进程中的 JSBSim 桥接（`python/jsbsim_bridge.py`，每个飞行器一个 `FGFDMExec` 实例），支持四旋翼（`quad_x`，如 F450）与固定翼（`fixed_wing`）。
- **三维场景与 HUD**：Bevy 渲染地形、飞机网格与螺旋桨动画。HUD 顶栏显示当前模式和 `ARMED` 或 `DISARMED`，动力学模型检测到接地时显示 `GROUND`。没有飞行器状态时显示 `NO SIM`。
- **通用 MAVLink / HIL 接口**：每架飞行器独立的 UDP MAVLink 端点，可选 HIL MAVLink TCP 服务端；支持 `HIL_SENSOR` / `HIL_GPS` / `HIL_STATE_QUATERNION` 下行与 `HIL_ACTUATOR_CONTROLS` / `SET_ACTUATOR_CONTROL_TARGET` 上行。
- **数据监测**：在 Studio 中读取 CSV、实时监测轨迹与通道、叠加开环模型与日志曲线。
- **[Studio 工作台](docs/studio.md)** 支持多机编辑、JSON 草稿预览和导出、环境检查、飞行与分析。无需浏览器。
- **可选传感器模型**：IMU / 气压计 / 磁罗盘 / GPS 的偏置、噪声、漂移与尺度误差建模。

## 目录结构

```
KestrelSim/
├─ Cargo.toml               # Rust 包 kestrel-sim（库 kestrel_sim）
├─ config/kestrel_sim.json  # 默认配置
├─ src/                     # Rust 源码
│  ├─ main.rs               # Bevy 应用入口（窗口、相机、截图、快捷键）
│  ├─ terrain.rs            # 地形高度场与影像加载
│  ├─ aircraft.rs           # 飞机/螺旋桨网格与动画
│  ├─ hud.rs                # egui HUD
│  ├─ stl.rs                # STL 加载
│  ├─ lib.rs                # 仿真核心库
│  ├─ config.rs             # 配置结构与校验
│  ├─ sim.rs                # 定步长多飞行器仿真循环 + CSV 日志
│  ├─ link.rs               # UDP / HIL TCP 链路
│  ├─ mavlink_io.rs         # MAVLink 消息编解码
│  ├─ autopilot/             # 内置 direct 模式自驾仪（mod.rs 协议处理 + demo_mission/multirotor/fixed_wing）
│  ├─ sensor_model.rs       # 传感器误差模型
│  ├─ main_types.rs         # 主线程/仿真线程共享快照类型
│  ├─ math.rs               # 向量/四元数/大地测量工具
│  ├─ fdm/                  # 飞控动力学后端（JSBSim Python 桥）
│  └─ bin/kestrel_headless.rs # 无渲染模式入口（`cargo build --bin kestrel_headless`）
├─ python/jsbsim_bridge.py  # JSBSim 常驻桥接进程
├─ assets/
│  ├─ aircraft/             # 飞机 STL / 螺旋桨 DAE
│  └─ terrain/              # 高度图、元数据与本地生成的地表影像
├─ tools/
│  ├─ config_gui.py         # Studio 启动与配置校验
│  ├─ setup_env.py          # 环境检查与一键配置
│  ├─ fetch_scene.py        # 按 home 坐标生成地形（DEM + 影像）
│  └─ *_template.html       # 控制台 / 编辑器 / 3D 视图模板
├─ monitor/
│  ├─ monitor_gui.py        # Studio CSV 监测启动与离线导出
│  ├─ monitor_analysis.py   # CSV 解析与通用飞行统计
│  └─ dashboard_template.html
├─ logs/                    # 运行日志、截图、报告（git 忽略）
└─ THIRD_PARTY_LICENSES.md  # 第三方许可与数据署名
```

## 环境要求

- **Rust** stable 工具链（`cargo` / `rustc`）。
- **Python 3.10+**，以及项目虚拟环境 `.venv`，其中安装 `jsbsim==1.3.3`、`numpy`、`pillow`、`rasterio`。
- 仅在重新生成地形影像时需要网络访问（Copernicus DEM 与 Esri World Imagery）。

初始化环境（二选一）：

```powershell
# 使用环境检查与一键配置脚本
python tools/setup_env.py --check
python tools/setup_env.py --setup venv terrain build

# 或手动
python -m venv .venv
.venv\Scripts\pip install jsbsim==1.3.3 numpy pillow rasterio
.venv\Scripts\python tools/fetch_scene.py --config config/kestrel_sim.json
cargo build --release
```

`setup_env.py` 支持三个动作：

| 动作 | 作用 |
| --- | --- |
| `venv` | 创建 `.venv` 并安装 JSBSim / numpy / pillow / rasterio |
| `terrain` | 运行 `tools/fetch_scene.py`，依据配置中的 `home` 生成地形高度图、地表影像和元数据 |
| `build` | 执行 `cargo build --release` 编译仿真器可执行文件 |

## 构建与运行

```powershell
cargo build --release
.\target\release\kestrel-sim.exe
```

默认加载 `config/kestrel_sim.json`（路径相对于 crate 目录）。可通过环境变量指定其他配置：

```powershell
$env:KESTREL_SIM_CONFIG = "C:\path\to\my_config.json"
.\target\release\kestrel-sim.exe
```

运行时行为：

- 窗口标题 `KestrelSim`，默认 1280×720，可自由缩放；`F11` 切换无边框全屏，`Esc` 退出。
- 时间控制：`Space` 暂停/恢复仿真，`.`（句点）在暂停状态下单步推进一个仿真周期。
- 原生 HUD 底栏左侧的 **MAP** 按钮可展开或收纳小地图，显示主飞行器的北向朝上轨迹与相对高度历史。轨迹按仿真时间最高以 5 Hz 采样，回放跳转后重新记录。 [HUD 小地图运行截图](docs/images/hud-minimap.jpg)
- 左下角叠加机头摄像头（离屏渲染）画面；当前仅用于画面预览，尚未做 GPU→CPU 回读供外部视觉算法或 MAVLink 视频流消费。机头摄像头位置/朝向为近似值，可按需要调整。
- IBL 环境光照：当前仓库未附带 `assets/environment/diffuse.ktx2` 与 `assets/environment/specular.ktx2`，缺失时自动回退为方向光 + 环境光（日志会提示资源缺失，不影响运行）；放入这两个 ktx2 文件即可启用金属漆面反射。
- 按 `H` 显隐 HUD。`HIL | EXTERNAL` 表示配置的控制来源，飞控连接前也可见。核对连接时检查 PX4 是否收到传感器数据，并确认仿真器收到 `HIL_ACTUATOR_CONTROLS`。该回包提供解锁状态。
- 默认配置 `input_mode = "direct"` 且 `demo_mission = "sweep"`：启动约 1 秒内自动解锁并起飞，依次完成绕圈、扫掠、RTL/降落，无需任何外部程序；HUD 会绘制 3D 飞行路径拖尾（`T` 键开关）。如需手动/外部地面站控制，将 `demo_mission` 置空并连接 MAVLink 即可。
- 若配置了 `log_csv`，CSV 日志按相对 crate 目录解析（默认 `logs/kestrel_sim.csv`），父目录会自动创建。
- 自动截图：运行到 12 s 与 16 s 时分别写出 `logs/terrain_shot1.png`、`logs/terrain_shot2.png`，供控制台 3D 画面卡片与 `/view/` 弹窗轮询展示。该功能仅在 debug 构建中启用（`cargo build`）；`--release` 构建不写截图。

### 无渲染模式（headless）

仿真核心不依赖 Bevy，可脱离窗口与 GPU 运行，适合批量参数扫描、CI 回归或无显示环境：

```powershell
cargo build --release --bin kestrel_headless
.\target\release\kestrel_headless.exe --config config/kestrel_sim.json --duration 60
```

参数：

| 参数 | 作用 |
| --- | --- |
| `--config PATH` | 配置文件；缺省时依次取 `$KESTREL_SIM_CONFIG`、当前目录下的 `config/kestrel_sim.json` |
| `--duration SECS` | 仿真时长（秒）；省略则运行到 Ctrl-C |
| `--realtime` | 按墙钟节奏推进；省略则以 FDM 后端允许的最快速度运行 |

CSV 日志与窗口模式共用同一套列定义（`time_s` … `act3`），输出路径仍由配置中的 `log_csv` 决定，可直接拖入 Studio 的「CSV 监测」分析。配置加载失败或仿真步进失败时返回非零退出码。

## 使用手册

配置参考、自定义 JSBSim 模型、Studio 工作台、direct 模式/演示任务/PX4 参数、
HIL 与 PX4 配对、无头工具与数据监测的完整说明都在手册中：
**[中文](docs/manual/README.md)** | **[English](docs/manual/en/README.md)**。

- [01 · 快速入门](docs/manual/01-getting-started.md)：环境、构建、首次运行、无头冒烟、常见问题
- [02 · 配置文件参考](docs/manual/02-configuration.md)：加载规则、全部字段、环境变量、校验规则
- [03 · 自定义 JSBSim 模型](docs/manual/03-custom-jsbsim-model.md)：动力学模型路径与 fcs/* 接口约定、可视 STL 网格
- [04 · Studio 工作台](docs/manual/04-web-console.md)：启动入口、项目管理、配置编辑与交互曲线
- [05 · Direct 模式](docs/manual/05-direct-mode.md)：内置自驾仪模式、sweep 演示任务、PX4 参数对照表、Rhai 脚本覆盖
- [06 · HIL 模式与 PX4 配对](docs/manual/06-hil-px4.md)：HIL 链路与编码、PX4 SITL 配对步骤、实测案例
- [07 · 无头运行、工具与监测](docs/manual/07-headless-tools-monitoring.md)：无头运行器、冒烟测试、统一 CLI 入口、数据监测与报告、环境检查 CLI

各次补丁的测试内容与结果记录在 [`docs/test-report-2026-12-21.md`](docs/test-report-2026-12-21.md)。

## 地形与数据来源

- 高程数据：Copernicus GLO-30 DEM（ESA/Copernicus 开放数据，可再分发）。
- 地表影像：Esri World Imagery（© Esri 及其许可方，仅允许带署名本地使用，**不得作为数据集再分发**）。因此 `assets/terrain/terrain_albedo*.png|jpg`、 `assets/_cache/` 均已加入 `.gitignore`，克隆后需在本地运行 `tools/fetch_scene.py` 生成。
- 详细许可见 [THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md)。

### 高清演示场景

默认场地已附带 3 × 3 公里激光雷达裸地高程。按上文安装 Python 依赖后，在项目根目录运行以下命令，仅更新本地影像并保留高程。

```sh
python tools/fetch_scene.py --imagery-only --zoom 18 --albedo-px 7570
```

显存有限时可改为 4096。影像来自 Esri 及其许可方，发布视频前请核对使用许可与署名要求。切换场地时先按新配置生成地形，原场地激光雷达数据不会套用到不同坐标。其他场地可用 rasterio 和 tools/lidar_surface.py 导入有坐标系、以米为单位的裸地 GeoTIFF，详见 --help。

按 2 近距跟随，3 拉远，C 环绕，H 隐藏或显示仪表，T 切换航迹。地形仅用于画面，起降区保留平整处理，远山为程序生成，默认场地叠加树木、草丛、灌木和局部农场建筑模型，其他建筑仍为影像。

### 林缘光影对比

Box60 的林带在起点以北约 200 米。使用同一份飞行记录，在 Studio 选择自定义跟拍，设置距离 5 m、方位 58°、俯角 22°、垂直视场 22°。开启场景阴影和 4× MSAA，在 83、85、87 秒检查树冠和田边小路。

局部遮光来自树木与灌木根部的位置和估算尺寸。内层树冠、灌木群和田间车辙是依据场地特征补充的视觉细节，不属于测量数据。关闭场景阴影后仍会保留根部遮光以及航空影像拍摄时已有的明暗。默认场景从起点向外 260 米保留完整的 1 米地形采样间距。新增动态投影使用四级阴影贴图，最远覆盖 640 米。

原生导出会记录地表影像、地形、树木和着色器的文件摘要。替换这些资源后请新建帧目录，旧版没有资源摘要的帧目录也需要重新导出。

### 林缘低空演示

先运行上面的高清影像命令。在 Studio 选「林缘低空巡航 · 12 m」，或在项目根目录使用以下命令运行独立示例（Linux）。

```sh
KESTREL_SIM_CONFIG=config/orchard.json cargo run --locked -p kestrel-sim --bin kestrel-sim
```

该 Direct 模式示例自动解锁，在起点上方 12 米高度向北飞至农田边缘，再转向西侧，最后返航。高度相对起点，不随地形自动调整。仅用于仿真演示。数字键 4、5、6 查看场地固定机位，2 切回跟飞，H 隐藏仪表。姿态球的金色三角读取横滚角，白色俯仰梯间隔 5°，长线标注 10° 倍数，短折线朝向地平线。

默认加载 assets/tiles/tileset.json。支持本地 3D Tiles 1.1 显式 ADD 层级、相对路径 GLB 第一场景和逐级变换。以起点为原点，东、北、上为正，单位米。一次性加载，适合小场景。未实现 ECEF、在线流式加载、隐式分块和 REPLACE 层级。KESTREL_NO_TILES=1 可关闭，切换到其他场地坐标后自动跳过默认植被。

复建植被时，先在独立的地形目录副本中用 tools/lidar_surface.py 将同一场地 DSM 投影成 terrain_surface.png，再用安装了 scipy、numpy、Pillow 的 Python 运行如下命令。保留原目录中的裸地 DTM。脚本使用高度差峰值粗估树木位置、树高，平屋顶过滤可能漏判或误判。树种和冠幅为示意，模型不参与碰撞。

```sh
python tools/canopy_tiles.py /path/to/dsm/terrain_surface.png --radius 600
```

### 100 米俯视和低空画面对比

在 Studio 选「林缘俯瞰 · 100 m」沿相同水平航点飞行。独立配置 config/orchard100.json 还将起飞速度参数设为 3 m/s，日志写入 logs/orchard100.csv。高度相对起点，非实时离地高度。按 7 切到北向上的垂直俯视，8 看西北农场，9 向北斜俯视，2 恢复跟飞。俯视相机位于机体参考点下方 0.36 米，垂直视场约 63°。

```sh
KESTREL_SIM_CONFIG=config/orchard100.json cargo run --locked -p kestrel-sim --bin kestrel-sim
KESTREL_SIM_CONFIG=config/orchard.json KESTREL_STOP_TICK=11856 cargo run --locked -p kestrel-sim --bin kestrel-sim
```

第二条命令在 0.004 秒步长下运行至 47.424 秒时暂停，空格恢复。姿态球采用右倾为正、左倾为负的约定。顶部固定刻度读角度大小，两端 L- 和 R+ 指方向。俯仰梯正值实线表示抬头，负值虚线表示低头。高度和姿态读数始终指飞机，包括固定地面观察机位。

草地着色使用航拍底色与双尺度草纹，随屏幕采样范围淡出。局部草丛、灌木和建筑按默认场地布设，模型为目视参考，不参与碰撞。设置 KESTREL_NO_DETAIL=1 可恢复原地表材质，关闭新增地物以比较性能。使用其他地图时可通过这一选项避免对非草地应用颜色推断。

### 60 米盘旋和矩形航线视频

在 Studio 选择「盘旋、矩形航线、降落 · 60 m」或打开 config/box60.json。内置 Direct 模式在起飞点垂直爬升到相对高度 60 米，沿东侧半径 30 米的圆顺时针飞一圈，再飞北 120 米、西 80 米、南 120 米、东 80 米四段，闭合后返航降落。圆周由 24 个航点拟合，转弯和高度以仿真记录为准。巡航指令 5 m/s。

在 Linux 上准备默认高清场地和 Python 的 moderngl、Pillow、numpy，以及 EGL、DejaVu 字体、带 libx264 的 FFmpeg，执行以下命令重新生成演示视频。

```sh
cargo run --locked -p kestrel-sim --bin kestrel_headless -- --config config/box60.json --duration 300
python tools/box_replay.py Box60.mp4
```

回放工具专用于 box60 和默认地图，输出 1280 × 720、24 fps、四倍速无声 MP4。轨迹、高度、地速和姿态来自 logs/box60.csv，着陆解除武装后约 4 秒结束。离线 OpenGL 渲染器使用同一 STL、地形、影像和部分植被，采用独立跟拍镜头、旋翼效果、光照和轨迹面板。未复用 Bevy 的完整材质、农舍、植被及姿态球。对外使用视频前请核实影像授权和所需署名。

### Bevy 原生逐帧导出

需要图形会话、加载完整地图的资源、FFmpeg 和 Python 3。先在项目根目录编译，再运行脚本。默认生成 60 米全程的 4 倍速视频，24 fps、1212 帧，保留 Bevy 的镜头、材质、植被、阴影和仪表。按本机显卡速度决定导出时间。软件光栅化可能需要数小时。

```sh
cargo build --locked --release -p kestrel-sim --bin kestrel-sim
python tools/native_video.py native.mp4
python tools/native_video.py turn.mp4 --start 87 --seconds 5.333333 --fps 12 --speed 2 --frames turn-frames
```

Windows 使用 --binary target/release/kestrel-sim.exe。--start 和 --seconds 单位均为仿真秒。默认使用 config/box60.json。不要同时运行占用相同 UDP 端口的实例。导出只支持 Direct 模式，会重新仿真并在指定仿真步读取主窗口。请不要改变窗口尺寸或操作镜头，避免成片中途切换视角。每帧按起点和帧编号计算目标步数，取最接近的整数步。未指定 --frames 时 PNG 写入临时目录，编码结束后删除。注意为长视频保留足够的临时磁盘空间。请勿覆盖已有文件。原生视频发布前需按影像许可添加相应署名。

## 固定翼滑轨试验

[试验场、离轨动力学和摄像机操作说明](docs/rail.md) · Windows 入口 `Start-Rail.cmd`。

## v0.8.5 地景与数据边界

[M 键标注覆盖范围，N 键按需加载高清影像](docs/saanich-085.md)

## v0.8.3 动力固定翼

[打开 Kestrel-E 气动工作台和试飞说明](docs/powered.md) · Windows 入口 `Start-Powered.cmd`。

[Saanich 分块地景和越界试验](docs/sector-stream.md) · 按 N 开启影像、高程、LiDAR 树冠和建筑按需加载，按 M 查看数据范围和驻留块数。原生外圈渲染仅限试验场，地景不参与飞控避障。

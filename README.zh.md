*(English README: [README.md](README.md))*

# KestrelSim

[桌面配置工作台 KestrelSim Studio](docs/studio.md) 支持原生 Rust 配置编辑、机架预览和仿真启动。

KestrelSim 是一个独立的轻量级飞行仿真器：基于 **JSBSim** 飞行动力学、**Bevy** PBR 三维渲染、内置 HUD，并提供通用的 **MAVLink / HIL** 接口、飞行数据监测与 Web 控制台。它不绑定任何特定飞控或任务系统，外部自动驾驶仪（PX4、ArduPilot 或其他支持 MAVLink HIL 的飞控）都可以通过标准协议接入。

## 功能概览

- **飞行动力学**：常驻 Python 进程中的 JSBSim 桥接（`python/jsbsim_bridge.py`，每个飞行器一个 `FGFDMExec` 实例），支持四旋翼（`quad_x`，如 F450）与固定翼（`fixed_wing`）。
- **三维场景与 HUD**：Bevy 渲染地形、飞机网格与螺旋桨动画；HUD 顶栏直接由 `VehicleSnapshot` 推导（显示 `KESTREL <mode> | ARMED/DISARMED`、`KESTREL HIL | EXTERNAL` 或 `KESTREL NO SIM`）。
- **通用 MAVLink / HIL 接口**：每架飞行器独立的 UDP MAVLink 端点，可选 HIL MAVLink TCP 服务端；支持 `HIL_SENSOR` / `HIL_GPS` / `HIL_STATE_QUATERNION` 下行与 `HIL_ACTUATOR_CONTROLS` / `SET_ACTUATOR_CONTROL_TARGET` 上行。
- **数据监测**：CSV 日志记录、实时仪表盘（本地 HTTP 轮询）、自包含 HTML 报告生成。
- **Web 控制台**：本地启动/停止仿真进程、配置可视化编辑器、环境检查与一键修复、实时数据监测、独立 3D 画面弹窗。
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
│  ├─ config_gui.py         # 控制台 + 配置编辑器 Web 服务
│  ├─ setup_env.py          # 环境检查与一键配置
│  ├─ fetch_scene.py        # 按 home 坐标生成地形（DEM + 影像）
│  └─ *_template.html       # 控制台 / 编辑器 / 3D 视图模板
├─ monitor/
│  ├─ monitor_gui.py        # 数据仪表盘与 HTML 报告生成（--live 实时模式）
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
- 左下角叠加机头摄像头（离屏渲染）画面；当前仅用于画面预览，尚未做 GPU→CPU 回读供外部视觉算法或 MAVLink 视频流消费。机头摄像头位置/朝向为近似值，可按需要调整。
- IBL 环境光照：当前仓库未附带 `assets/environment/diffuse.ktx2` 与 `assets/environment/specular.ktx2`，缺失时自动回退为方向光 + 环境光（日志会提示资源缺失，不影响运行）；放入这两个 ktx2 文件即可启用金属漆面反射。
- 地面站/外部链路交互见下文；未连接外部飞控时，HUD 顶栏显示 `KESTREL NO SIM` 或由内置自驾仪模式决定的状态。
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

CSV 日志与窗口模式共用同一套列定义（`time_s` … `act3`），输出路径仍由配置中的 `log_csv` 决定，可直接交给数据监测页面或 `monitor/monitor_gui.py` 分析。配置加载失败或仿真步进失败时返回非零退出码。

## 使用手册

配置参考、自定义 JSBSim 模型、Web 控制台（GUI）、direct 模式/演示任务/PX4 参数、
HIL 与 PX4 配对、无头工具与数据监测的完整说明都在手册中：
**[中文](docs/manual/README.md)** | **[English](docs/manual/en/README.md)**。

- [01 · 快速入门](docs/manual/01-getting-started.md)：环境、构建、首次运行、无头冒烟、常见问题
- [02 · 配置文件参考](docs/manual/02-configuration.md)：加载规则、全部字段、环境变量、校验规则
- [03 · 自定义 JSBSim 模型](docs/manual/03-custom-jsbsim-model.md)：动力学模型路径与 fcs/* 接口约定、可视 STL 网格
- [04 · Web 控制台（GUI）](docs/manual/04-web-console.md)：启动参数、主页四卡片、编辑器分区与操作流程、路由与 API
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

按 2 近距跟随，3 拉远，C 环绕，H 隐藏或显示仪表，T 切换航迹。地形仅用于画面，起降区保留平整处理，远山为程序生成，默认场地另叠加局部树木模型，房屋仍为影像。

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

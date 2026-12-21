*(English README: [README.md](README.md))*

# KestrelSim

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

## 配置说明（`config/kestrel_sim.json`）

| 字段 | 说明 |
| --- | --- |
| `dt` | 固定仿真步长（秒），默认 `0.004`（250 Hz） |
| `home` | 本地 NED 原点对应的地理坐标 `lat_deg` / `lon_deg` / `alt_msl` |
| `wind_ned_mps` | 常值风向量（NED，m/s） |
| `log_csv` | CSV 日志路径；留空/null 关闭日志 |
| `snapshot_udp` | 可选，JSON 状态快照 UDP 目标（如 `127.0.0.1:14600`） |
| `vehicles[]` | 1..16 架飞行器，每架拥有独立的 MAVLink 端点与 sysid |

单架飞行器主要字段：

| 字段 | 说明 |
| --- | --- |
| `name` | 飞行器名称（默认 `kestrel_quad`） |
| `sysid` / `compid` | MAVLink 系统号 / 组件号 |
| `udp_bind` | 该飞行器绑定的 UDP MAVLink 端点，默认 `127.0.0.1:14560` |
| `input_mode` | `hil`：由外部飞控 HIL 执行器指令驱动；`direct`：由内置自驾仪通过 MAVLink 任务/姿态/位置指令驱动 |
| `demo_mission` | 可选，`"sweep"` 时为 direct 模式的内置演示任务：启动后自动解锁并飞「起飞 → 绕圈 → 扫地(lawnmower) 扫掠 → RTL/降落」，无需外部地面站；仅 `input_mode = "direct"` 时生效 |
| `hil_encoding` | HIL 执行器通道解码方式：`unit`（0..1）、`signed`（油门 0..1，舵面 -1..1）、`centered`（全部 -1..1，油门居中映射） |
| `hil_channels` | 可选，FDM 通道索引到输入 `controls[]` 索引的映射 |
| `hil_failsafe_timeout_s` | HIL 模式下超过该时间未收到执行器指令则归零；`0` 关闭 |
| `hil_tcp` | 可选，HIL MAVLink TCP 服务端（`{ "bind": "0.0.0.0:4560" }`）；仅 `input_mode = hil` 时有效 |
| `initial` | 初始位置（NED）、姿态、空速或速度 |
| `autopilot` | 内置自驾仪参数覆盖（direct 模式） |
| `script_path` | 可选，direct 模式下每个仿真步执行的 Rhai 脚本（`.rhai`），`on_tick(sim_time, pos_n, pos_e, pos_d, airspeed_mps, armed)` 返回 `#{ speed_mps, throttle_pct }` 覆盖巡航速度/油门；脚本缺失或加载失败仅告警，不影响飞行。可直接从 `assets/scripts/examples/speed_override.rhai` 复制改写 |
| `sensors` | 高保真传感器误差模型（IMU / 气压计 / 磁罗盘 / GPS） |
| `fdm` | `{ "type": "jsbsim", "model": "F450", "control": "quad_x" }` 等 JSBSim 模型配置 |

## 自定义 JSBSim 模型

每架飞行器由两部分组成：**动力学模型**（JSBSim，在配置里指定）和**可视网格**（STL，从 `assets/aircraft/` 加载）。两者相互独立——网格纯粹是外观，但合理的配置应让两者描述同一架飞行器。

动力学模型（`vehicles[].fdm`）：

```json
"fdm": {
  "type": "jsbsim",
  "model": "F450",
  "control": "quad_x",
  "root_dir": null,
  "aircraft_path": null,
  "engine_path": null,
  "systems_path": null,
  "start_engines": true,
  "init_properties": { "fcs/throttle-cmd-norm": 0.0 },
  "ground_clearance_m": null
}
```

| 字段 | 说明 |
| --- | --- |
| `model` | JSBSim 飞行器目录名（如 `F450`、`c172p`、`pa28`） |
| `control` | 执行器映射：`quad_x`（4 路电机指令）或 `fixed_wing`（油门 + 副翼/升降舵/方向舵） |
| `root_dir` | 可选，自定义 JSBSim 根目录，替代默认数据根 |
| `aircraft_path` / `engine_path` / `systems_path` | 可选，分别覆盖 `aircraft` / `engine` / `systems` 子目录；任一被设置时按显式路径加载模型（`load_model_with_paths`） |
| `start_engines` | 初始化后启动活塞/喷气发动机（固定翼模型） |
| `init_properties` | 初始化后再设置的一组 JSBSim 属性，如油门怠速 |
| `ground_clearance_m` | 初始状态距地面的最小高度（`quad_x` 默认 0.2 m，`fixed_wing` 默认 1.5 m） |

要使用不在 Python 包默认 JSBSim 数据集里的模型：把你的飞行器目录（含 `<model>.xml` 及其系统/发动机文件）放在磁盘任意位置，让 `aircraft_path` 指向它的父目录，并把 `model` 设为目录名；如需自定义发动机/系统目录，再同时设置 `engine_path` / `systems_path`，省略的项回落到 JSBSim 默认值。

以上所有字段都可以在 Web 控制台（`python tools/config_gui.py`，飞行器编辑器 → **JSBSim FDM** 区）直接配置：`model`（带建议列表的自由文本）、`control` 下拉框、`start_engines`、`ground_clearance_m`、四个可选路径字段（留空 = 包内默认）、以及可增删行的 `init_properties` 编辑器。（可视 STL 网格是唯一不在 GUI 里配置的部分，见下文。）

自定义模型要让内置自驾仪（direct 模式）与 HIL 执行器映射真正驱动起来，必须满足：

- 桥接层驱动的 JSBSim 属性是固定的——模型不暴露这些属性时指令不会有响应：`quad_x` → `fcs/cmdFR_ext_nd`、`fcs/cmdAL_ext_nd`、`fcs/cmdFL_ext_nd`、`fcs/cmdAR_ext_nd`（0..1，顺序为前右/后左/前左/后右）；`fixed_wing` → `fcs/throttle-cmd-norm`、`fcs/aileron-cmd-norm`、`fcs/elevator-cmd-norm`、`fcs/rudder-cmd-norm`。
- `autopilot` 中 PX4 风格的默认值按原厂 F450 调校，悬停集体油门 `mpc_thr_hover` 为 0.413。换用其他多旋翼时，请实测其悬停油门并据此设置 `mpc_thr_hover`，否则高度控制会漂移；速率/姿态增益可能也需重调。
- `control` 必须与内置自驾仪的飞行器种类一致（以及 HIL 编码默认值）：多旋翼用 `quad_x`，固定翼用 `fixed_wing`。

可视网格：从 `assets/aircraft/iris.stl` 加载（路径为 `src/aircraft.rs` 中的 `AIRCRAFT_STL` 常量；替换该文件，或把常量指向 `assets/` 下自己的 `.stl`）。网格按 Gazebo 坐标系创作——x 前、y 左、z 上、单位米、原点在模型中心——`sync_aircraft_transform` 的变换正是以此坐标系为假设。螺旋桨毂位置在 `spawn_aircraft` 中写死为 iris 布局（x ±0.124 m、y ±0.195 m、z 0.05 m）；若换用尺寸差异很大的机体，需同步调整桨毂位置，否则旋转的桨会脱离电机位置。STL 缺失时回落为占位盒。

## MAVLink / HIL 接口

- **UDP 端点**：`vehicles[].udp_bind`（默认 `127.0.0.1:14560`），用于地面站或内置自驾仪（`direct` 模式）的 MAVLink 通信。多飞行器时需为每架分配不同端口。
- **HIL TCP 服务端**：当配置了 `hil_tcp` 且 `input_mode = "hil"` 时，外部飞控 / HIL 桥接程序作为 TCP 客户端连接到该地址（默认端口 4560）。时序传感器消息（`HIL_SENSOR`、`HIL_GPS`、`HIL_STATE_QUATERNION`）仅在该连接上下发，来自该连接的 `HIL_ACTUATOR_CONTROLS` / `SET_ACTUATOR_CONTROL_TARGET` 驱动 FDM。地面站应连接飞控自身的 GCS 链路，而不是直连本端口。
- **链路方向**：仿真器发送传感器与状态，飞控返回执行器指令；`hil_encoding` 与 `hil_channels` 用于适配不同飞控的通道约定。

## Web 控制台

```powershell
python tools/config_gui.py            # 默认 http://127.0.0.1:8768/，自动打开浏览器
python tools/config_gui.py --no-open  # 不自动打开浏览器
python tools/config_gui.py --check    # 仅校验配置并退出
python tools/config_gui.py --host 0.0.0.0 --port 0
```

主页 `/` 包含四个卡片：

1. **Simulation run**：使用编辑器中的配置启动/停止本地 `kestrel-sim` 进程（从 `KESTREL_SIM_BIN`、`target/release`、`target/debug` 依次查找可执行文件），显示 PID、运行状态、日志与控制台输出。
2. **Environment**：调用 `tools/setup_env.py` 检查 Python、`.venv`、JSBSim、Rust 工具链、可执行文件、地形资源、飞机模型、配置与日志；支持一键执行 `venv + terrain + build`。
3. **Data monitor**：内嵌 `/monitor/` 实时仪表盘，跟随 `logs/kestrel_sim.csv`；可生成并打开报告（`POST /api/report` -> `/report/`）。
4. **3D view**：显示最新截图，点击或按钮在独立弹窗打开 `/view/`。

启动参数：位置参数 `config` 指定要编辑的配置文件（默认仓库根目录的 `config/kestrel_sim.json`）；`--host` 绑定地址（默认 `127.0.0.1`）；`--port` 端口（默认 `8768`，`0` 表示系统自动分配空闲端口）；`--no-open` 不自动打开浏览器；`--check` 只校验配置文件并打印结果后退出。也可经统一入口运行：`python tools/kestrel.py config-gui`。

### 配置编辑器 `/editor/`

从主页按钮/弹窗打开，或直接访问 `/editor/`。分区自上而下：

| 分区 | 内容 |
| --- | --- |
| Simulation | `dt`、home 经纬度/海拔、常值风、CSV 日志路径、快照 UDP |
| Vehicle & HIL | 名称、sysid/compid、UDP 绑定、`input_mode`、`demo_mission`、HIL 编码/通道映射/失效保护、HIL TCP 服务端绑定、初始状态 |
| JSBSim FDM | 模型、控制映射、发动机启动、离地间隙、可选 JSBSim 路径、`init_properties` 行编辑（见「自定义 JSBSim 模型」一节） |
| Multirotor autopilot | 按控制环分组的 PX4 `MPC_*` / `MC_*` 参数，每组可单独重置默认值 |
| Fixed-wing autopilot | `fw_*` 制导/控制增益，可重置 |
| Sensors | IMU/气压计/磁罗盘/GPS 误差模型参数 |
| JSON preview | 当前配置的实时序列化结果（即保存后的文件内容） |

左侧面板是飞行器列表：**Add**（最多 16 架）、**Duplicate**、**Remove**（最后一架不可删除）；右侧摘要卡显示选中飞行器的名称、系统号、输入模式、FDM 模型/控制映射、离地间隙、传感器、自驾仪类型与 HIL TCP 绑定。

编辑流程：

- 每次修改后会自动重新校验（防抖约 350 ms），规则与 `src/config.rs::validate` 一致；状态徽标显示 `VALID` 或 `N issues`，错误列在横幅中（服务端保存时同样会拒绝非法配置）。
- **Save**（按钮或 `Ctrl+S`）校验通过后原子写入文件（临时文件 + 重命名）。若文件在加载后被外部改动过，保存会因 revision 冲突被拒绝——请重新加载后再保存。
- **Download** 把当前 JSON 下载到浏览器下载目录，不写磁盘文件。
- 各分区的 **Reset ... defaults** 只重置该区默认值；**Reset all to defaults** 重置整个编辑器。

其他路由与 API：

| 路径 | 说明 |
| --- | --- |
| `/editor/` | 配置可视化编辑器（`config/kestrel_sim.json`，支持校验、冲突检测与原子保存） |
| `/view/` | 独立 3D 画面弹窗（运行中每 3 秒刷新截图） |
| `/monitor/`、`/api/monitor` | 实时数据仪表盘与其 JSON 数据接口 |
| `/report/` | 已生成的 `logs/monitor_report.html` |
| `/api/config`（GET/POST） | 读取 / 校验 / 保存配置 |
| `/api/validate`（POST） | 仅校验配置 |
| `/api/env/check`、`/api/env/setup`、`/api/env/setup/status` | 环境检查与后台配置任务 |
| `/api/run/status`、`/api/run/start`、`/api/run/stop`、`/api/run/logs`、`/api/run/screenshot` | 本地仿真进程控制 |
| `/api/report`（POST） | 由当前 CSV 生成 `logs/monitor_report.html` |

运行目录默认为仓库根目录（日志位于 `logs/`），可通过 `KESTREL_RUN_DIR` 覆盖。控制台启动仿真时会把当前配置写入 `logs/run_config.json`，并通过 `KESTREL_SIM_CONFIG` 传给子进程；进程标准输出写入 `logs/kestrel_sim_console.log`。

相关环境变量：

| 变量 | 说明 |
| --- | --- |
| `KESTREL_SIM_CONFIG` | 指定仿真器启动时读取的配置文件 |
| `KESTREL_SIM_BIN` | 指定控制台启动的仿真器可执行文件 |
| `KESTREL_RUN_DIR` | 指定控制台使用的运行目录（日志位于其 `logs/` 子目录） |
| `KESTREL_ALBEDO` | 覆盖地表影像文件名（默认 `terrain_albedo.png`） |
| `KESTREL_LOG_DIR` | `monitor_gui.py` 默认日志目录 |
| `FLIGHT_SIM_BRIDGE` / `FLIGHT_SIM_PYTHON` | 覆盖 JSBSim 桥脚本 / Python 解释器路径 |

## 数据监测与报告

```powershell
# 由 CSV 生成自包含 HTML 报告（默认 logs/monitor_report.html，自动打开浏览器）
python monitor/monitor_gui.py logs/kestrel_sim.csv
python monitor/monitor_gui.py logs/kestrel_sim.csv --out report.html --no-open

# 实时仪表盘（本地 HTTP，页面自动轮询 CSV）
python monitor/monitor_gui.py logs/kestrel_sim.csv --live --port 8765
```

仪表盘展示：统计卡片（行数、时长、最大高度、路径长度、空中/解锁时间、最大速度、爬升/下沉极值）、N/E 地面轨迹图（区分地面/空中状态）、高度与地速时间曲线、最新样本、模式分布与日志元信息。页面也支持拖放任意兼容的 CSV 在浏览器本地解析查看，数据不会上传。

CSV 列（每架飞行器每个日志周期一行）由 `src/sim.rs` 定义：

```
time_s,vehicle,lat_deg,lon_deg,alt_msl_m,alt_rel_m,pos_n_m,pos_e_m,pos_d_m,
vn_mps,ve_mps,vd_mps,roll_deg,pitch_deg,yaw_deg,p_rps,q_rps,r_rps,
airspeed_mps,throttle,on_ground,armed,mode,act0,act1,act2,act3
```

## 环境检查 CLI

```powershell
python tools/setup_env.py --check
python tools/setup_env.py --setup venv terrain build
python tools/setup_env.py --all
```

`--all` 按依赖顺序执行全部动作。检查项包括：Python 解释器、`.venv`、JSBSim 库、Rust 工具链、可执行文件、地形资源、飞机模型、配置校验、日志与报告。

## 开发者工具

### 统一开发入口 `tools/kestrel.py`

`tools/` 下现有的脚本各自有一套参数风格，记起来麻烦。`tools/kestrel.py` 是一个纯粹的转发层——不重新实现任何逻辑，只是把常用操作收敛成几条统一命令：

```powershell
python tools/kestrel.py setup            # 等价于 setup_env.py --setup venv terrain build
python tools/kestrel.py terrain          # 等价于 fetch_scene.py
python tools/kestrel.py build            # cargo build --release
python tools/kestrel.py run              # cargo run --release --bin kestrel-sim
python tools/kestrel.py headless --duration 60
python tools/kestrel.py smoke            # tools/smoke_test.py
python tools/kestrel.py monitor logs/kestrel_sim.csv
python tools/kestrel.py config-gui
```

每个子命令后面的参数会原样转发给底层脚本/`cargo`，所以已有的脚本参数文档仍然适用；这只是减少了"记住每个脚本自己的调用方式"这件事。

### 无头冒烟测试 `tools/smoke_test.py`

用于在合入前快速发现控制律退化（例如本次修复的速率环振荡）：跑一段无头仿真，断言飞行器确实解锁、离地，并检查末尾一段时间内 `p_rps`/`q_rps`/`r_rps` 的标准差没有超过阈值——如果控制律又出现极限环振荡，这里会先于人工测试发现。

```powershell
cargo build --release --bin kestrel_headless
python tools/smoke_test.py --config config/kestrel_sim.json --duration 90
# 或：python tools/kestrel.py smoke --config config/kestrel_sim.json --duration 90
```

默认配置（`demo_mission = "sweep"`）无需任何外部程序即可跑完整条起飞/绕圈/扫掠/RTL 航线，适合直接接入 CI。

### PX4 参数对照表

Direct 模式下的多旋翼控制栈（`src/autopilot/px4_mc.rs`）逐一对照移植自 PX4 v1.18.0 的位置/姿态/速率控制与控制分配，字段命名和默认值都直接沿用 PX4，方便有 PX4 调参经验的工程师套用。`config/kestrel_sim.json` 里 `vehicles[].autopilot` 的常用字段对照：

| KestrelSim 字段 | PX4 参数名 | 默认值 | 含义 |
| --- | --- | --- | --- |
| `mpc_xy_p` | `MPC_XY_P` | 0.95 | 水平位置环比例增益 |
| `mpc_z_p` | `MPC_Z_P` | 1.0 | 垂直位置环比例增益 |
| `mpc_xy_vel_p_acc` | `MPC_XY_VEL_P_ACC` | 1.8 | 水平速度环比例增益（输出为加速度） |
| `mpc_z_vel_p_acc` | `MPC_Z_VEL_P_ACC` | 4.0 | 垂直速度环比例增益 |
| `mpc_xy_vel_max` | `MPC_XY_VEL_MAX` | 12.0 m/s | 水平速度上限 |
| `mpc_z_vel_max_up` / `mpc_z_vel_max_dn` | `MPC_Z_VEL_MAX_UP` / `_DN` | 3.0 / 1.5 m/s | 爬升/下降速度上限 |
| `mpc_tiltmax_air_deg` | `MPC_TILTMAX_AIR` | 45° | 空中最大倾角 |
| `mpc_thr_min` / `mpc_thr_max` | `MPC_THR_MIN` / `_MAX` | 0.12 / 1.0 | 油门限幅 |
| `mpc_thr_hover` | `MPC_THR_HOVER` | 0.413（F450 实测值，PX4 默认 0.5） | 悬停油门前馈 |
| `mpc_xy_cruise` | `MPC_XY_CRUISE` | 5.0 m/s | 任务巡航速度 |
| `mpc_jerk_auto` | `MPC_JERK_AUTO` | 4.0 m/s³ | 任务航段急动度限制 |
| `mc_roll_p` / `mc_pitch_p` / `mc_yaw_p` | `MC_ROLL_P` / `MC_PITCH_P` / `MC_YAW_P` | 4.0 / 4.0 / 2.8 | 姿态环比例增益 |
| `mc_yaw_weight` | `MC_YAW_WEIGHT` | 0.4 | 偏航优先级权重 |
| `mc_rollrate_p/i/d/k` 等 | `MC_ROLLRATE_P/I/D/K` 等 | 见 `config.rs::AutopilotConfig` | 速率环 PID（俯仰/偏航同名替换轴） |
| `mc_airmode` | `MC_AIRMODE` | 0（关闭） | 控制分配去饱和策略 |
| `mc_slew_rate_s` | `CA_R*_SLEW` | 0.0（关闭） | 执行器输出变化率限制 |
| `nav_acc_rad` | `NAV_ACC_RAD` | 10.0 m | 航点接受半径默认值 |
| `com_spoolup_time` | `COM_SPOOLUP_TIME` | 1.0 s | 解锁后电机起转缓冲时间 |

完整字段列表及默认值见 `src/config.rs::AutopilotConfig`（字段按 PX4 参数分组注释：`MPC_*` 位置环、`MC_*` 姿态/速率环、`CA_*` 控制分配）。

## 地形与数据来源

- 高程数据：Copernicus GLO-30 DEM（ESA/Copernicus 开放数据，可再分发）。
- 地表影像：Esri World Imagery（© Esri 及其许可方，仅允许带署名本地使用，**不得作为数据集再分发**）。因此 `assets/terrain/terrain_albedo*.png|jpg`、 `assets/_cache/` 均已加入 `.gitignore`，克隆后需在本地运行 `tools/fetch_scene.py` 生成。
- 详细许可见 [THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md)。

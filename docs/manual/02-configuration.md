# 02 · 配置文件参考

*(English version: [en/02-configuration.md](en/02-configuration.md))*

配置文件默认在 `config/kestrel_sim.json`。所有字段都有内置默认值，缺省字段自动补齐（旧字段名会被忽略），但推荐把完整文件作为基线修改。

## 加载规则（哪个文件被读到，一眼可查）

| 二进制 | 优先级（先者胜） | 启动日志 |
| --- | --- | --- |
| 窗口版 `kestrel-sim` | `KESTREL_SIM_CONFIG` 环境变量 → 当前目录已有相对路径 → 用户配置目录（`KESTREL_USER_DIR/config/`） → 安装根目录（`KESTREL_HOME` 或可执行文件向上探测；仅无源码开发树最后回退编译期 `CARGO_MANIFEST_DIR`） | `resolved config path: <绝对路径>`，并逐行打印已设置的环境变量覆写（`env override: ...`） |
| 无头版 `kestrel_headless` | `--config` → `KESTREL_SIM_CONFIG` → 当前目录相对路径 → 用户配置目录 → 安装根目录（同样仅开发树回退 `CARGO_MANIFEST_DIR`） | `using config ...` 或回退原因；都找不到时报错并列出候选路径 |
| Studio `kestrel-studio` | 第 1 个参数 → `KESTREL_SIM_CONFIG` → 用户配置目录的 `kestrel_sim.json`（若存在）→ 安装根目录的 `config/kestrel_sim.json` | 编辑器显示实际打开的项目文件；联调运行目录写入用户日志目录 |

预编译发布包（见[部署与打包说明](../deployment.md)）不再要求源码树或 `CARGO_MANIFEST_DIR`：只读安装资源位于 `KESTREL_HOME`，用户可写配置、日志与缓存默认位于 Linux `~/.local/share/kestrel-sim` 或 Windows `%LOCALAPPDATA%\KestrelSim`，可用 `KESTREL_USER_DIR`、`KESTREL_LOG_DIR`、`KESTREL_CACHE_DIR` 分别覆写。

通过 Web 控制台启动仿真时，当前编辑配置会被写入运行目录的 `logs/run_config.json` 并以 `KESTREL_SIM_CONFIG` 传入子进程（见 [04](04-web-console.md)）。修改配置文件后需重启仿真进程才生效（无热重载）。

CLI 校验：`python tools/config_gui.py --check [配置文件]` 只校验并退出。

## 顶层字段

| 字段 | 说明 |
| --- | --- |
| `dt` | 固定仿真步长（秒），默认 `0.004`（250 Hz），合法范围 0.0005–0.05 |
| `home` | 本地 NED 原点对应的地理坐标 `lat_deg` / `lon_deg` / `alt_msl` |
| `wind_ned_mps` | 常值风向量（NED，m/s） |
| `log_csv` | CSV 日志路径（相对运行目录）；留空/null 关闭日志 |
| `snapshot_udp` | 可选，JSON 状态快照 UDP 目标（如 `127.0.0.1:14600`） |
| `vehicles[]` | 1..16 架飞行器，每架拥有独立的 MAVLink 端点与系统号 |

## 单架飞行器字段

| 字段 | 说明 |
| --- | --- |
| `name` | 飞行器名称（默认 `kestrel_quad`），日志中标识，须唯一 |
| `sysid` / `compid` | MAVLink 系统号 / 组件号；sysid 须唯一且在 1..=254，compid 非 0 |
| `udp_bind` | 该飞行器绑定的 UDP MAVLink 端点（默认 `127.0.0.1:14560`），多机时须唯一（端口 0 表示任意空闲端口，测试可用） |
| `input_mode` | `hil`：由外部飞控 HIL 执行器指令驱动；`direct`：由内置自驾仪通过 MAVLink 任务/姿态/位置指令驱动 |
| `demo_mission` | 可选，`"sweep"` 时为 direct 模式内置演示任务（自动解锁起飞→绕圈→扫掠→返航降落）；仅 `input_mode = "direct"` 时生效 |
| `hil_encoding` | HIL 执行器通道解码：`unit`（0..1）、`signed`（油门 0..1、舵面 -1..1）、`centered`（全通道 -1..1、油门居中映射）；省略时按机型默认（多旋翼 `unit`、固定翼 `signed`） |
| `hil_channels` | 可选，FDM 通道索引 → 外部 `controls[]` 索引映射（如 `[4,5,6,7]`）；省略为恒等映射 |
| `hil_failsafe_timeout_s` | 超过该时长收不到 HIL 指令则执行器输出归零；`0` 关闭该检查 |
| `hil_tcp` | 可选，HIL MAVLink TCP 服务端（`{ "bind": "0.0.0.0:4560" }`）；仅 `input_mode = "hil"` 时有效，外部飞控作 TCP 客户端连入 |
| `initial` | 初始位置 `pos_ned`（NED，相对 home）、姿态 `roll_deg/pitch_deg/yaw_deg`、`vel_ned`（可选）或 `airspeed_mps` |
| `autopilot` | 内置自驾仪参数覆盖（direct 模式）。多旋翼字段沿用 PX4 v1.18 参数名与默认值（对照表见 [05](05-direct-mode.md)）；固定翼为 `fw_*` 字段 |
| `script_path` | 可选，direct 模式下每步执行的 Rhai 脚本路径；见 [05](05-direct-mode.md) |
| `sensors` | 高保真传感器误差模型（IMU/气压计/磁罗盘/GPS）；`enabled: false` 时走旧版 HIL 流（与外部飞控联调时建议关闭，PX4 对传感器误差较敏感，见 [06](06-hil-px4.md)） |
| `fdm` | JSBSim 动力学模型配置，见 [03](03-custom-jsbsim-model.md) |

## 校验规则（与 `crates/config/src/config.rs` 一致）

- `dt`、home 经纬度、风向量、初始状态等必须为有限数且在范围内；
- sysid 唯一（1..=254）、compid 非 0、车辆名唯一，`udp_bind` 与 `hil_tcp.bind` 端口不得重复（0 除外）；
- `hil_tcp` 只能在 `input_mode = "hil"` 时出现，且必须是合法 `IP:port` 字面量；
- 自驾仪关键限幅/增益必须为有限正数，倾角上限须在 (0°, 90°)，`mpc_thr_hover` 须在 (0, 1)，固定翼 `fw_cruise_airspeed_mps` 须大于 `fw_min_airspeed`；
- JSBSim 模型名非空，`init_properties` 的值必须为有限数。

Web 编辑器在保存前用同一套规则后台校验（见 [04](04-web-console.md)），非法配置写盘前会被拒绝。

## 环境变量总表

| 变量 | 作用于 | 说明 |
| --- | --- | --- |
| `KESTREL_HOME` | 全工作区 / 发布包脚本 | 只读安装根目录（含 `config/`、`python/`、`tools/`、`assets/` 等）；未设置时按可执行文件目录向上探测 |
| `KESTREL_USER_DIR` | 全工作区 / 发布包脚本 | 用户可写根目录，默认 Linux `$XDG_DATA_HOME/kestrel-sim` 或 `$HOME/.local/share/kestrel-sim`，Windows `%LOCALAPPDATA%\KestrelSim` |
| `KESTREL_LOG_DIR` | 仿真器 / Studio / 联调脚本 / `monitor_gui.py` | 日志与飞行归档目录，默认 `$KESTREL_USER_DIR/logs`（开发树为仓库 `logs/`） |
| `KESTREL_CACHE_DIR` | 仿真器 / 扇区与地景缓存 | 可写瓦片/扇区缓存目录，默认 `$KESTREL_USER_DIR/cache`（开发树为 `assets/_cache/`） |
| `KESTREL_ASSETS_DIR` | 窗口版 / Studio | 覆写 `assets/` 目录位置，默认 `$KESTREL_HOME/assets` |
| `KESTREL_BIN_DIR` | 发布包 / Studio 联调 | 预编译包二进制目录（通常为安装根目录下的 `bin/`） |
| `KESTREL_WING_HIL` | 固定翼联调 | `libkestrel_wing_hil.so` 路径（Linux 发布包默认 `lib/libkestrel_wing_hil.so`） |
| `KESTREL_SIM_CONFIG` | 窗口版 / 无头版 / GUI 启动的子进程 | 指定要读取的配置文件路径 |
| `KESTREL_SIM_BIN` | Web 控制台 | 指定要启动的仿真器可执行文件（省略时依次找 `target/release`、`target/debug`） |
| `KESTREL_RUN_DIR` | Web 控制台 | 运行目录（日志位于其 `logs/` 子目录），默认仓库根目录 |
| `KESTREL_ALBEDO` | 窗口版 | 覆盖地表影像文件名（默认 `terrain_albedo.png`） |
| `FLIGHT_SIM_BRIDGE` | 仿真器 | 覆盖 JSBSim 桥脚本路径（默认安装根目录内 `python/jsbsim_bridge.py`） |
| `FLIGHT_SIM_PYTHON` | 仿真器 / 联调 | 指定启动 JSBSim 桥和联调脚本的 Python 解释器（须装有 `jsbsim` 包） |

窗口版启动时，所有已设置的上述变量会被逐行打印（`env override: 变量名=值`），方便排查“改了配置为什么没生效”。

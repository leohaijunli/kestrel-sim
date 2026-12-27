# 04 · Web 控制台（GUI）使用指南

*(English version: [en/04-web-console.md](en/04-web-console.md))*

GUI 是一个零依赖的 Python HTTP 服务（`tools/config_gui.py`，仅用标准库）加两个内嵌前端模板（`tools/control_template.html`、`tools/config_gui_template.html`）。同一套页面同时负责配置编辑、启停仿真和实时监控。

## 启动

```powershell
python tools/config_gui.py                          # 默认配置，http://127.0.0.1:8768/，自动打开浏览器
python tools/config_gui.py path/to/config.json      # 编辑其他配置文件
python tools/config_gui.py --no-open                # 不自动打开浏览器
python tools/config_gui.py --check                  # 只校验配置并退出
python tools/config_gui.py --host 0.0.0.0 --port 0  # 绑定地址；端口 0 = 系统分配空闲端口
python tools/kestrel.py config-gui                  # 经统一入口（见 07）
```

参数：位置参数 `config`（默认仓库的 `config/kestrel_sim.json`）、`--host`（默认 `127.0.0.1`）、`--port`（默认 `8768`）、`--no-open`、`--check`。

## 主页 `/`：四张卡片

1. **Simulation run**：用编辑器当前配置启动/停止本地 `kestrel-sim` 进程（二进制查找顺序：`KESTREL_SIM_BIN` → `target/release` → `target/debug`），显示 PID、运行状态、日志与控制台输出（写入 `logs/kestrel_sim_console.log`）。启动时把当前配置写入 `logs/run_config.json` 并经 `KESTREL_SIM_CONFIG` 传给子进程。
2. **Environment**：调用 `tools/setup_env.py` 检查 Python、`.venv`、JSBSim、Rust 工具链、可执行文件、地形资源、飞机模型、配置与日志；支持一键执行 `venv + terrain + build`。
3. **Data monitor**：内嵌 `/monitor/` 实时仪表盘（跟随 `logs/kestrel_sim.csv`）；可生成并打开报告（`POST /api/report` → `/report/`）。
4. **3D view**：显示最新截图（debug 构建在 12 s/16 s 自动截图），点开在独立弹窗 `/view/` 查看（运行中每 3 秒刷新）。

## 配置编辑器 `/editor/`

分区自上而下：

| 分区 | 内容 |
| --- | --- |
| Simulation | `dt`、home 经纬度/海拔、常值风、CSV 日志路径、快照 UDP |
| Vehicle & HIL | 名称、sysid/compid、UDP 绑定、`input_mode`、`demo_mission`、HIL 编码/通道映射/失效保护、HIL TCP 服务端绑定、初始状态 |
| JSBSim FDM | 模型、控制映射、发动机启动、离地间隙、可选 JSBSim 路径、`init_properties` 行编辑（见 [03](03-custom-jsbsim-model.md)） |
| Multirotor autopilot | 按控制环分组的 PX4 `MPC_*` / `MC_*` 参数（见 [05](05-direct-mode.md) 对照表），每区可单独重置默认值 |
| Fixed-wing autopilot | `fw_*` 制导/控制增益，可重置 |
| Sensors | IMU/气压计/磁罗盘/GPS 误差模型参数 |
| JSON preview | 当前配置的实时序列化结果（即保存后的文件内容） |

左侧是飞行器列表：**Add**（最多 16 架）、**Duplicate**、**Remove**（最后一架不可删除）；摘要卡显示选中飞行器的名称、系统号、输入模式、FDM 模型/控制映射、离地间隙、传感器、自驾仪类型与 HIL TCP 绑定。

编辑流程：

- 每次修改后自动重新校验（防抖约 350 ms），规则与 `crates/config/src/config.rs::validate` 一致；状态徽标显示 `VALID` 或 `N issues`，错误列在横幅中。服务端保存时同样校验，非法配置会被拒绝并返回逐条错误。
- **Save**（按钮或 `Ctrl+S`）：校验通过后原子写入（临时文件 + 重命名），并提示保存路径与字节数。
- **冲突检测**：若文件在加载后被外部改动（revision 不一致），保存会被拒绝——重新加载后再保存，避免覆盖他人的修改。
- **Download**：把当前 JSON 下载到浏览器目录，不写磁盘文件。
- **Reset**：各分区有单独的“重置默认值”按钮；**Reset all to defaults** 重置整个编辑器为内置默认配置。

## 路由与 API

| 路径 | 说明 |
| --- | --- |
| `/`、`/index.html`、`/control.html` | 主页（四卡片） |
| `/editor/` | 配置可视化编辑器 |
| `/view/` | 独立 3D 画面弹窗 |
| `/monitor/`、`/api/monitor` | 实时数据仪表盘与其 JSON 数据接口 |
| `/report/`、`/report/monitor_report.html` | 已生成的 `logs/monitor_report.html` |
| `/api/config`（GET/POST） | 读取 / 校验 / 保存配置（POST 带 revision 时做冲突检测） |
| `/api/validate`（POST） | 仅校验配置 |
| `/api/env/check`、`/api/env/setup`、`/api/env/setup/status` | 环境检查与后台配置任务 |
| `/api/run/status`、`/api/run/start`、`/api/run/stop`、`/api/run/logs`、`/api/run/screenshot` | 本地仿真进程控制 |
| `/api/report`（POST） | 由当前 CSV 生成 `logs/monitor_report.html` |
| `/api/health` | 健康检查（返回配置文件路径） |

运行目录默认为仓库根目录（日志位于 `logs/`），可用 `KESTREL_RUN_DIR` 覆盖。相关环境变量见 [02](02-configuration.md) 的环境变量总表。

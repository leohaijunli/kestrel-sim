# 07 · 无头运行、冒烟测试、统一入口与数据监测

*(English version: [en/07-headless-tools-monitoring.md](en/07-headless-tools-monitoring.md))*

## 无头运行器 `kestrel_headless`

```powershell
kestrel_headless [--config PATH] [--duration SECS] [--realtime]
```

- `--config`：配置文件。缺省取值优先级：`KESTREL_SIM_CONFIG` 环境变量 → 当前目录相对的 `config/kestrel_sim.json` → 清单目录下的同名路径（回退并在 stderr 打印原因）。两处都找不到时，报错信息会同时列出两个候选绝对路径。
- `--duration`：仿真时长（秒）；省略则一直运行，需 Ctrl-C 中断。
- `--realtime`：按真实时钟节拍运行（与窗口版一致的实时节拍，HIL 联调时用）；缺省为尽可能快跑完，适合批处理/回归。

启动时会逐行打印已设置的 `KESTREL_SIM_CONFIG` / `FLIGHT_SIM_PYTHON` / `FLIGHT_SIM_BRIDGE` 环境变量（`env override: ...`），方便排查路径问题。日志 CSV 路径与列定义与窗口版一致（见下面监测一节），由配置 `log_csv` 决定。

## 冒烟测试 `tools/smoke_test.py`

无构建动作，先自行构建：

```powershell
cargo build --release --bin kestrel_headless
python tools/smoke_test.py --config config/kestrel_sim.json --duration 90
```

脚本用临时配置副本（日志指向临时目录，不动仓库配置/日志）跑一段无头仿真并断言：飞行器确实解锁过、确实离地过、且运行末尾 `--tail-seconds`（默认 15 s）内 `p_rps`/`q_rps`/`r_rps` 的标准差均不超过 `--max-rate-std`（默认 0.5 rad/s）。速率 std 超标即判定疑似速率环极限环振荡并逐轴报告数值，退出码为 1；全部通过退出码 0。CI（`.github/workflows/ci.yml`）正是用它守住 PX4 移植后的防抖回归。

## 统一入口 `tools/kestrel.py`

纯转发层（参数原样传给底层脚本/`cargo`，退出码透传）：

```powershell
python tools/kestrel.py setup            # setup_env.py --setup venv terrain build
python tools/kestrel.py terrain          # fetch_scene.py
python tools/kestrel.py build [args]     # cargo build --release [args]
python tools/kestrel.py run [args]       # cargo run --release --bin kestrel-sim [args]
python tools/kestrel.py headless [args]  # cargo run --release --bin kestrel_headless -- [args]
python tools/kestrel.py smoke [args]     # tools/smoke_test.py [args]
python tools/kestrel.py monitor <csv> [args]
python tools/kestrel.py config-gui [args]
```

未知子命令退出码 2；不带子命令时打印帮助并退出码 1。

## 数据监测与报告

```powershell
python monitor/monitor_gui.py logs/kestrel_sim.csv                              # 生成自包含 HTML 报告并打开
python monitor/monitor_gui.py logs/kestrel_sim.csv --out report.html --no-open  # 只生成指定文件，不打开浏览器
python monitor/monitor_gui.py logs/kestrel_sim.csv --live --port 8765           # 本地 HTTP 实时仪表盘，页面自动轮询 CSV
```

仪表盘展示：统计卡片（行数、时长、最大高度、路程长度、空中/解锁时间、最大速度、爬升/下沉极值）、N/E 地面轨迹图（区分地面/空中）、高度与地速时间曲线、最新样本、模式分布与日志元信息；支持把任意兼容 CSV 拖放到页面在本地解析（不上传）。经 Web 控制台也可一键生成：主页第 3 张卡片的报告功能 → `/report/`（见 [04](04-web-console.md)）。

CSV 列（每架飞行器每个日志周期一行，定义在 `src/sim.rs`）：

```
time_s,vehicle,lat_deg,lon_deg,alt_msl_m,alt_rel_m,pos_n_m,pos_e_m,pos_d_m,
vn_mps,ve_mps,vd_mps,roll_deg,pitch_deg,yaw_deg,p_rps,q_rps,r_rps,
airspeed_mps,throttle,on_ground,armed,mode,act0,act1,act2,act3
```

## 环境检查 CLI

```powershell
python tools/setup_env.py --check                       # 只检查，不改任何东西
python tools/setup_env.py --setup venv terrain build    # 按需执行指定动作
python tools/setup_env.py --all                         # 全部动作按依赖顺序执行
```

检查项包括：Python 解释器、`.venv`、JSBSim 库、Rust 工具链、可执行文件、地形资源、飞机模型、配置校验、日志与报告。经统一入口即 `python tools/kestrel.py setup`。

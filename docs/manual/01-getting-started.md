# 01 · 快速入门：环境、构建与首次运行

*(English version: [en/01-getting-started.md](en/01-getting-started.md))*

## 环境要求

- Rust 工具链（stable）；
- Python 3，项目根目录 `.venv` 里装有 `jsbsim`（JSBSim 桥进程由该解释器启动）；可用 `python tools/setup_env.py --check` 检查，或 `--all` 一键配置（见 [07](07-headless-tools-monitoring.md)）；
- 地形资源：`assets/terrain/terrain_albedo.png`、`terrain_height.png`、`terrain_meta.json` 缺失时启动会报错，可先运行 `python tools/fetch_scene.py --config config/kestrel_sim.json` 按配置的 `home` 生成；
- `assets/environment/*.ktx2`（IBL 环境图）仓库不附带，缺失时自动回退方向光+环境光，仅日志提示，不影响运行。

## 构建

```powershell
cargo build --release                       # 窗口版 + 无头版
cargo build --release --bin kestrel_headless # 只需要无头版时
cargo build -j 1 --bin kestrel-sim           # debug 构建（自动截图等调试功能仅 debug 生效）
```

Windows debug 链接偶发 `LNK1318: Unexpected PDB error; LIMIT (12)`（调试 PDB 过大）：结束残留的 `mspdbsrv` 进程、删除 `target\debug\deps\*.pdb` 与 `incremental` 后重试，或以 `$env:CARGO_PROFILE_DEV_DEBUG="0"` 构建。注意磁盘空间：`target\debug` 可达数十 GB，C 盘空间不足时链接/编译会以误导性错误失败，先确认剩余空间。

## 首次运行（默认配置自动飞行）

仓库默认 `config/kestrel_sim.json` 是 `input_mode = "direct"` + `demo_mission = "sweep"`：

```powershell
.\target\release\kestrel-sim.exe
```

启动约 1 秒后飞行器自动解锁并依次完成：起飞到 20 m → 绕圈 → 5 条航线扫掠 → 返航下降落地并上锁，全程不需要任何外部程序。窗口内按 `T` 开关 3D 飞行轨迹（HUD 拖尾），`Esc` 或点右上角 × 退出。左下角是朝下的机腹摄像头小窗；轨迹与地面投影只在三维主视图里显示，不会进入摄像头画面。

## 无头冒烟（不打开窗口）

```powershell
cargo build --release --bin kestrel_headless
python tools/smoke_test.py --config config/kestrel_sim.json --duration 90
# 期望输出：SMOKE TEST PASSED
```

或直接跑无头二进制：`.\target\release\kestrel_headless.exe --config config/kestrel_sim.json --duration 90`（参数与路径回退规则见 [07](07-headless-tools-monitoring.md)）。

## 图形方式启动

```powershell
cargo build --release --locked -p kestrel-studio
python tools/kestrel.py config-gui
```

核对当前项目后点击「保存并启动」。详见 [Studio](04-web-console.md)。

## 常见问题

| 现象 | 排查 |
| --- | --- |
| `JSBSim bridge exited before handshake` | `.venv` 缺失或解释器无 `jsbsim` 包。日志会打出一行 `no project .venv python found (tried: ...)` 并给出修法；或设 `FLIGHT_SIM_PYTHON` 指向装有 jsbsim 的解释器。 |
| `failed to load config ... The system cannot find the file` | 看启动日志的配置路径行：窗口版打 `resolved config path: <绝对路径>`，无头版打 `using config ...` / 回退说明；用 `--config` 或 `KESTREL_SIM_CONFIG` 给绝对路径最稳妥。 |
| 端口占用（4560 / 14560） | 已有实例在跑（如另一窗口或上次未退出的进程）。先停掉旧实例；`netstat -ano \| findstr :4560` 可定位占用 PID。 |
| 链接 `LNK1318` | 见上面「构建」一节的 PDB 处理方法。 |
| 地形加载失败/全黑 | 确认 `assets/terrain/` 三件套存在；缺失时跑 `fetch_scene.py` 重新生成（会按当前 `home` 下载影像与高程）。 |
| 磁盘空间不足导致各种怪错误 | 先看剩余空间。WSL 虚拟磁盘、旧构建产物（`target\debug\*.pdb`、incremental）经常是占大头的文件，清理前确认是可再生文件。 |

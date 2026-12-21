# 测试记录：DX 改进补丁、Release Readiness 补丁与 PX4 SITL HIL 连接

日期：2026-12-21
对象：`kestrelsim_dx_improvements_combined.patch`（已提交 `ca37435`）、
`kestrelsim_release_readiness_combined.patch`（本次一并提交）、PX4 控制栈回归、PX4 SITL HIL 连接飞行。

## 1. dx_improvements 补丁测试（8 项）

| # | 项目 | 方法 | 结果 |
| --- | --- | --- | --- |
| 1 | 编译 | `cargo build --release`、`cargo build --release --bin kestrel_headless` | 通过。两处新增代码均可编译：`src/fdm/jsbsim.rs` 的 `tracing::warn!(...)`、`src/main.rs` 的 `info!` 宏。 |
| 2 | 窗口版路径日志 | 启动 `target/release/kestrel-sim.exe`，检查日志 | 通过（修复后）：打印 `resolved config path: <绝对路径>`；不设环境变量时不打印 `env override` 行。 |
| 3 | 无头路径回退 | (A) 仓库根目录运行；(B) 在 `C:\temp` 不传 `--config` 运行；另测不存在的配置文件名 | 全部符合预期：A 打印 `using config config/kestrel_sim.json`；B 打印回退到清单目录的绝对路径且正常运行；错误文件名时报错同时列出 cwd 与清单目录两个候选绝对路径。 |
| 4 | JSBSim bridge 诊断 | 临时改名 `.venv` 后启动窗口版，再恢复 | 通过：`WARN ... no project .venv python found (tried: ...)` 列出全部候选路径并提示 `setup_env.py --setup venv` / `FLIGHT_SIM_PYTHON`。.venv 已恢复。 |
| 5 | Rhai 示例脚本 | 临时配置加 `"script_path": ".../assets/scripts/examples/speed_override.rhai"`，无头跑 75 s 看 CSV | 部分通过：脚本无警告加载；速度覆盖生效（最大地速由 30–40 s 的约 5.8 m/s 降到 55–65 s 的约 3.4 m/s，与脚本 8→3 m/s 曲线一致）。**发现**：示例脚本的油门部分（`throttle_pct`）对多旋翼无效——`src/` 中只有固定翼路径消费 `throttle_override`，前 8 s 油门最高约 0.49 而非满油门；示例注释对四旋翼不成立，建议注明该半段仅固定翼有效。 |
| 6 | 冒烟测试脚本 | `python tools/smoke_test.py --config config/kestrel_sim.json --duration 90`；再以 `--max-rate-std 0.01` 重跑 | 通过且双向有效：默认阈值 **PASS**（退出码 0，1730 行）；过严阈值正确 **FAIL**（退出码 1），逐轴报告 `p_rps` 标准差 0.173、`q_rps` 0.151、`r_rps` 0.016 超过 0.010 阈值。 |
| 7 | `tools/kestrel.py` 转发 | `smoke --duration 30`、`config-gui --port 8770`、`build`、未知子命令、坏参数 | 全部通过：参数原样转发（`--duration 30` 确实传入 `smoke_test.py`）；`config-gui` 在 8770 端口健康检查 200；`build` 退出码 0；未知子命令与坏参数均向下传播退出码 2。 |
| 8 | README 渲染 | 检查新增「开发者工具」章节、PX4 参数表、`script_path` 行 | 通过：表格未被撑破。修正一处描述：原文称每个字段都有 PX4 参数名注释，实际为分组注释，已改准。 |

### 测试中发现并修复的问题

- **环境变量日志在窗口版不输出**：`log_env_overrides()` 原在 `main()` 第一行调用，tracing 订阅者尚未安装，`info!` 被静默丢弃。已把调用移到 `setup_simulation()`（与 `resolved config path` 同处），设置 `KESTREL_ALBEDO` 后可正常看到 `env override: KESTREL_ALBEDO=...` 行。已并入提交 `ca37435`。

## 2. PX4 控制栈回归（dx 补丁基线，230 s 完整 sweep 任务）

无头跑默认 `direct + sweep` 配置 230 s：模式序列 AUTO → RTL → LAND → LOITER，落地距离_home 约 0.003 m 并自动上锁；电机指令逐样本变化均值约 0.0008（旧控制器约 0.41），p/q 最大约 0.5/1.13 rad/s（旧约 ±7），滚转/俯仰约 ±21°（旧约 ±50°），无发散。`cargo test --lib` 原有 14 个测试全部通过。

## 3. release_readiness 补丁

应用 `kestrelsim_release_readiness_combined.patch`（7 个文件）：

- 删除未使用的 `rapier3d` 依赖（全仓 grep 无引用；`Cargo.lock` 同步更新）；
- `src/autopilot/px4_mc.rs` 新增 11 个单元测试：矩阵求逆（单位阵/奇异阵）、`constrain_xy`、最大速度衰减公式、两向量四元数、AlphaFilter、以及控制分配的纯推力均匀分配与饱和限幅检查；
- 新增双许可证 `LICENSE-MIT`、`LICENSE-APACHE`；
- 新增 CI 工作流 `.github/workflows/ci.yml`（ubuntu 上构建 release 双二进制、`cargo test --release`、安装 `jsbsim==1.3.3` 后跑 90 s 无头冒烟测试）；
- `README.md` 改英文主版，新增中文版 `README.zh.md`。

测试：`cargo test --lib` — **25 passed; 0 failed**（原有 14 个 + 新增 11 个 `px4_mc` 测试全部通过）。

## 4. PX4 SITL 连接 KestrelSim（HIL）飞行测试

目的：验证 PX4 v1.18 SITL 能以 HIL 客户端连接 KestrelSim（通用 MAVLink/HIL 协议，替代 gazebo-rs 的 PX4 后端），并在 SITL 中实际完成起飞、盘旋 3 圈、降落。

环境与配置：

- KestrelSim：`target/release/kestrel-sim.exe`，临时配置（仓库默认配置副本）把飞行器改成 `"input_mode": "hil"`、`"demo_mission": null`、`"hil_tcp": {"bind": "0.0.0.0:4560"}`、传感器关闭，经 `KESTREL_SIM_CONFIG` 环境变量加载；启动日志确认 `hil_tcp=[Some(0.0.0.0:4560)]` 监听。
- PX4：WSL（Ubuntu）中 `/home/dev/px4/build/px4_sitl_default/bin/px4`，启动参数与 gazebo-rs 的 `docker/entrypoint.sh` 一致：`PX4_SIM_HOST_ADDR=127.0.0.1 PX4_SYS_AUTOSTART=10016 PX4_SIM_MODEL=none PX4_INSTANCE=0 bin/px4 -d -w . -s etc/init.d-posix/rcS`。
- 任务编排：PX4 就绪后 `px4-param set MIS_TAKEOFF_ALT 15`；offboard 脚本（pymavlink，UDP 18570）先行启动占住 GCS 链路；`px4-commander arm` + `takeoff` 起飞；脚本切 OFFBOARD，用位置设定点飞半径 20 m、高 15 m 的圆（按累计转角计满 3 圈，约 61 s），返航至原点后发 `NAV_LAND`，等待落地自动上锁。日志留存于 WSL 的 `/tmp/px4_hil.log` 与 `/tmp/circle3.log`，飞行 CSV 为 KestrelSim 侧 HIL 日志（临时路径）。

结果：

- PX4 约 6 s 进入 `Ready for takeoff!`，说明 HIL 传感器/GPS 数据被 EKF 接受，连接建立；
- 解锁起飞至 15 m，盘旋 3 圈全程高度保持 15.0 m、半径保持 20.0 m；
- `NAV_LAND` 应答正常（result=0），PX4 日志出现 `Landing detected` 与 `Disarmed by landing`；
- KestrelSim 侧 CSV：最高高度 15.34 m，最终高度 0.15 m、停在 (−0.51, 0.32) m，`on_ground=1`；高于 13 m 样本的水平半径均值约 16.9 m、最大 20.9 m（进入/退出圈段拉低均值）。

结论：PX4 SITL ↔ KestrelSim HIL 链路可用，PX4 任务可直接在 KestrelSim 的 JSBSim F450 动力学上飞行（起飞/盘旋/降落全流程），也可作为 gazebo-rs 之外的 PX4 后端替代进行回归。

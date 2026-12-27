# 05 · Direct 模式：内置自驾仪、演示任务与脚本覆盖

*(English version: [en/05-direct-mode.md](en/05-direct-mode.md))*

`input_mode = "direct"` 时，仿真进程内置的自驾仪（`src/autopilot/`）通过 MAVLink 接收地面站指令并输出执行器命令，无需外部飞控固件。多旋翼控制栈是 PX4 v1.18.0 的 Rust 移植（`src/autopilot/px4_mc.rs`）。

## 支持的飞行模式与指令

| 模式（HEARTBEAT.custom_mode） | 触发方式 |
| --- | --- |
| AUTO (3) | 上传任务后 `MAV_CMD_MISSION_START`，或 `MAV_CMD_DO_SET_MODE` |
| GUIDED (4) | `SET_POSITION_TARGET_*` / `SET_ATTITUDE_TARGET` / `MAV_CMD_DO_REPOSITION` |
| LOITER (5) | `MAV_CMD_DO_SET_MODE`；任务结束自动进入 |
| RTL (6) | `MAV_CMD_NAV_RETURN_TO_LAUNCH` 或任务项 |
| LAND (9) | `MAV_CMD_NAV_LAND` 或任务项 |
| TAKEOFF (13) | `MAV_CMD_NAV_TAKEOFF`（参数 7 为高度）或任务项 |

还支持：解锁/上锁（`MAV_CMD_COMPONENT_ARM_DISARM`）、任务上传/下载/清除/设置当前项（`MISSION_*`）、`MAV_CMD_DO_CHANGE_SPEED`（速度/油门覆盖）、`MAV_CMD_SET_MESSAGE_INTERVAL`。不支持的指令返回 `MAV_RESULT_UNSUPPORTED` 并在状态文本中说明；不支持的任务项会被跳过并发送 `MISSION_ITEM_REACHED`。

多旋翼控制链（PX4 对应实现）：位置/速度/加速度设定点 → `PositionControl` → 姿态四元数（参考模型 + yaw 权重）→ 速率 PID（抗风up、yaw 力矩低通）→ 控制分配（效能矩阵伪逆 + 顺序去饱和）→ quad-X 混控。AUTO 航段经 jerk 受限的位置平滑生成轨迹，起飞走动力学平滑爬升（spoolup + ramp）。

## 内置演示任务 `demo_mission = "sweep"`

仅 direct 模式生效：启动约 1 秒后自动解锁，依次执行起飞（20 m）→ 8 点盘旋圈 → 5 条航线扫掠 → RTL 降落并上锁，无需地面站（实现见 `src/autopilot/demo_mission.rs`）。同一航线也有 MAVLink 地面站版脚本 `mission/sweep_land.py`（连 `udp_bind` 端口，如 `--udp 127.0.0.1:14560`），用于外部程序驱动时对照。

任务项约定：起飞项取目标高度（无目标时默认 15 m）；航点接受半径取任务项 `param2`（>0.1 时），否则配置的 `nav_acc_rad`；`MAV_CMD_DO_CHANGE_SPEED` 的 `param1` 为巡航速度、`param2 < 0` 表示不动油门。

## PX4 参数对照表（常用）

多旋翼字段位于 `vehicles[].autopilot`，命名和默认值逐项沿用 PX4 v1.18.0（角度类在配置里以 `_deg` 给出）。完整字段见 `crates/config/src/config.rs::AutopilotConfig` 的分组注释。

| KestrelSim 字段 | PX4 参数 | 默认值 | 含义 |
| --- | --- | --- | --- |
| `mpc_xy_p` | `MPC_XY_P` | 0.95 | 水平位置环比例增益 |
| `mpc_z_p` | `MPC_Z_P` | 1.0 | 垂直位置环比例增益 |
| `mpc_xy_vel_p_acc` | `MPC_XY_VEL_P_ACC` | 1.8 | 水平速度环比例增益（输出为加速度） |
| `mpc_z_vel_p_acc` | `MPC_Z_VEL_P_ACC` | 4.0 | 垂直速度环比例增益 |
| `mpc_xy_vel_max` | `MPC_XY_VEL_MAX` | 12.0 m/s | 水平速度上限 |
| `mpc_z_vel_max_up` / `mpc_z_vel_max_dn` | `MPC_Z_VEL_MAX_UP` / `_DN` | 3.0 / 1.5 m/s | 爬升/下降速度上限 |
| `mpc_tiltmax_air_deg` | `MPC_TILTMAX_AIR` | 45° | 空中最大倾角 |
| `mpc_thr_min` / `mpc_thr_max` | `MPC_THR_MIN` / `_MAX` | 0.12 / 1.0 | 油门限幅 |
| `mpc_thr_hover` | `MPC_THR_HOVER` | 0.413（F450 实测；PX4 默认 0.5） | 悬停油门前馈 |
| `mpc_xy_cruise` | `MPC_XY_CRUISE` | 5.0 m/s | 任务巡航速度 |
| `mpc_jerk_auto` | `MPC_JERK_AUTO` | 4.0 m/s³ | 任务航段 jerk 限制 |
| `mc_roll_p` / `mc_pitch_p` / `mc_yaw_p` | `MC_ROLL_P` / `MC_PITCH_P` / `MC_YAW_P` | 4.0 / 4.0 / 2.8 | 姿态环比例增益 |
| `mc_yaw_weight` | `MC_YAW_WEIGHT` | 0.4 | 偏航优先级权重 |
| `mc_rollrate_p/i/d/k` 等 | `MC_ROLLRATE_P/I/D/K` 等 | 见 `config.rs` | 速率环 PID（俯仰/偏航同名替换轴） |
| `mc_airmode` | `MC_AIRMODE` | 0（关闭） | 控制分配去饱和策略 |
| `mc_slew_rate_s` | `CA_R*_SLEW` | 0.0（关闭） | 执行器输出变化率限制 |
| `nav_acc_rad` | `NAV_ACC_RAD` | 10.0 m | 航点接受半径默认值 |
| `com_spoolup_time` | `COM_SPOOLUP_TIME` | 1.0 s | 解锁后电机起转缓冲时间 |

固定翼走 `fw_*` 字段（`src/autopilot/fixed_wing.rs` 的 bank-to-turn/俯仰控高制导），与 PX4 参数无对应关系；默认值按原厂 c172p 类模型调校。

## Rhai 脚本覆盖（`script_path`）

在飞行器上设置 `"script_path": "path/to/script.rhai"` 后，每个仿真步调用脚本的 `on_tick(sim_time, pos_n, pos_e, pos_d, airspeed_mps, armed)`，返回 map 可包含 `speed_mps` 与 `throttle_pct`，经与 `MAV_CMD_DO_CHANGE_SPEED` 相同的通道生效；缺失的键不改变对应覆盖。脚本缺失/加载失败仅告警，不影响飞行。示例：`assets/scripts/examples/speed_override.rhai`（速度随时间斜降 + 低空满油门）。

已知限制（2026-12-21 实测）：`throttle_pct` 目前只被固定翼路径消费，多旋翼控制栈不读油门覆盖——示例脚本的油门半段对四旋翼无效，速度半段有效。地面站 `DO_CHANGE_SPEED` 的油门参数对多旋翼同样无效（与 PX4 行为一致）。

## GUI 里怎么配

Direct 模式相关字段都在 Web 编辑器里：Vehicle & HIL 区的 `input_mode` / `demo_mission` 下拉、多旋翼/固定翼自驾仪参数区（见 [04](04-web-console.md)）。

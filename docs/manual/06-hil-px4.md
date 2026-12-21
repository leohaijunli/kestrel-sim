# 06 · HIL 模式与 PX4 配对

*(English version: [en/06-hil-px4.md](en/06-hil-px4.md))*

`input_mode = "hil"` 时，仿真进程不再用内置自驾仪闭环，而是通过 MAVLink HIL 协议把传感器/状态喂给外部飞控（PX4/ArduPilot 等），并执行飞控返回的执行器指令。

## 链路与端口

| 链路 | 端点 | 用途 |
| --- | --- | --- |
| HIL TCP 服务端 | `hil_tcp.bind`（默认 `0.0.0.0:4560`） | 外部飞控作 TCP 客户端连入；`HIL_SENSOR`、`HIL_GPS`、`HIL_STATE_QUATERNION` 只在这条连接上下发，`HIL_ACTUATOR_CONTROLS` / `SET_ACTUATOR_CONTROL_TARGET` 从这里接收并驱动动力学 |
| 通用 MAVLink UDP | `udp_bind`（默认 `127.0.0.1:14560`） | 常规遥测/状态通道（direct 模式的主链路；HIL 模式下仍发送心跳与遥测给地面站类客户端） |

注意：地面站应连接飞控自身的 GCS 链路（如 PX4 SITL 的 UDP 18570），不要直连 4560。

启动日志会打印绑定结果，例如 `simulation bound: udp=[127.0.0.1:14560] hil_tcp=[Some(0.0.0.0:4560)]`。

## KestrelSim 侧配置要点

```json
{
  "input_mode": "hil",
  "demo_mission": null,
  "hil_tcp": { "bind": "0.0.0.0:4560" },
  "sensors": { "enabled": false },
  "fdm": { "type": "jsbsim", "model": "F450", "control": "quad_x" }
}
```

- `hil_tcp` 只在 `hil` 模式合法；`demo_mission` 在 HIL 下被忽略。
- `sensors.enabled`：开启后 HIL 输出叠加 IMU/气压计/磁罗盘/GPS 误差模型。PX4 v1.18 对误差较敏感（可能触发 `Attitude failure (roll)` / `Compass 0 fault` 预检或 EKF 拒绝），与 PX4 联调时建议先关闭（默认），确有需要时再从小量级开始调。
- `hil_encoding` / `hil_channels` / `hil_failsafe_timeout_s` 见 [02](02-configuration.md)。

## PX4 SITL 配对步骤（以 WSL 本机构建为例）

1. 先启动 KestrelSim（窗口版，带上面的 HIL 配置；可用 `KESTREL_SIM_CONFIG` 指向临时配置文件），确认 4560 正在监听。
2. 在 WSL 里启动 PX4（与 gazebo-rs 的 `docker/entrypoint.sh` 相同参数）：

```bash
cd /home/dev/px4/build/px4_sitl_default
PX4_SIM_HOST_ADDR=127.0.0.1 PX4_SYS_AUTOSTART=10016 PX4_SIM_MODEL=none PX4_INSTANCE=0 \
  ./bin/px4 -d -w . -s etc/init.d-posix/rcS
```

3. 等 PX4 日志出现 `Ready for takeoff!`（约数秒）即表示 HIL 传感器/GPS 已被 EKF 接受、连接建立；接管方式随飞控配置（解锁、起飞、offboard 或任务）而定，链路本身与 direct 模式共用。

## 实测案例（2026-12-21）

环境：Windows 主机运行 KestrelSim release 版（HIL 配置，F450/`quad_x`，传感器关闭），WSL（Ubuntu）运行 PX4 SITL（autostart 10016，经 HIL 连回 `127.0.0.1:4560`）。

飞行流程（`px4-commander` + offboard 脚本）：设置 `MIS_TAKEOFF_ALT=15` → 解锁起飞 → offboard 位置设定点飞半径 20 m、高 15 m 的圆，累计转角满 **3 圈**（约 61 s）→ 返航至原点 → `NAV_LAND`。

结果：PX4 约 6 s 进入 Ready；盘旋全程高度 15.0 m、半径保持 20.0 m；`NAV_LAND` 应答正常，日志出现 `Landing detected` / `Disarmed by landing`。KestrelSim 侧 CSV：最高 15.34 m，最终高度 0.15 m、停在 (−0.51, 0.32) m。结论：PX4 SITL ↔ KestrelSim HIL 链路可用，PX4 任务可直接在该 JSBSim 动力学上飞行。细节见 [测试记录](../test-report-2026-12-21.md) 第 4 节。

## 遥测速率

HIL 传感器消息按固定仿真步长（`dt`，默认 250 Hz 节拍）节流发送，具体速率与消息构成见根 `README.md`「Current HIL telemetry rates」一节及 `src/link.rs`。

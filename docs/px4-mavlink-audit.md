# KestrelSim 与 PX4 v1.18.0 Simulator MAVLink API 核查

核查基准为 [PX4 main 文档](https://docs.px4.io/main/en/simulation/#simulator-mavlink-api)、[v1.18.0 的 SimulatorMavlink.cpp](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/simulation/simulator_mavlink/SimulatorMavlink.cpp)、该版本依赖的 MAVLink common.xml 和 [VehicleLocalPosition.msg](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/msg/versioned/VehicleLocalPosition.msg)。主文档列的是接口能力。具体消息、请求间隔与解码以目标版本为准。这里检查 SITL TCP 路径，不覆盖真实硬件 HITL。

## 现有覆盖

| 接口 | 结论 |
|---|---|
| TCP 4560 | X500 在 127.0.0.1 监听，PX4 主动连接。QGC 由 PX4 通过 UDP 14550 连接。同步模式拒绝 UDP 控制替代 TCP 回包。 |
| HIL_SENSOR | 机体比力、角速率、磁场及压力送入 PX4。X500 在 4 ms 步长用 fields_updated 分频，IMU 250、磁力计 100、气压计 50 Hz。该掩码假设 250 Hz。通用模式每步标记全部字段，未反映传感器独立刷新。 |
| HIL_GPS | X500 的 gz_navsat 分支以 30 Hz 目标采样，精度字段 90/178 在 PX4 端为 0.90/1.78 m，航迹角由速度计算。通用路径见下。 |
| HIL_STATE_QUATERNION | 位置、四元数、角速度及 NED 速度与解码一致。已在本轮支持 PX4 请求的 5000 µs。实测四路真值 200 Hz。main 表格本身没有规定通用 200 Hz。 |
| HIL_ACTUATOR_CONTROLS | 已接收 16 路值并检查有限性、单调性、时间窗与解锁位。PX4 此处设置 custom 和 armed，不能硬性要求 HIL_ENABLED 位。 |
| HIL_OPTICAL_FLOW、RC | 未看到模拟光流或原始 RC 注入。该航线是 GPS 自主任务。若要加 RC，v1.18.0 的接收分支为 RC_CHANNELS，文档表列的 HIL_RC_INPUTS_RAW 不在该 switch 中。距离计、视觉里程计也可按任务选配。 |

## 优先修复

1. **同步完整性**。src/sim.rs 的 Timing::accept 使用的是 PX4 发包时读取的 hrt_absolute_time()。同一时刻的回包不保证来自同一采样。没有验证 flags 的 Lockstep 位。当前仅解锁后等待，允许过期一拍的有效值更新缓存，缺当拍时继续前进，连续缺 8 拍退出。建议把宽限实时模式和严格回放模式分开。严格模式验证协商能力，按控制源 timestamp_sample 另行追踪，缺采样应显式中止，不能靠扩大超时证明一致。保留启动和上锁阶段的例外。
2. **通用 GPS**。crates/config/src/sensor_model.rs 的 gps_fix 返回米和度，src/mavlink_io.rs 的 hil_gps_message 直接 round，PX4 除以 100。默认示例 3/6 m 被解作 0.03/0.06 m，90° 被解作 0.90°。通用和 legacy 路径还使用机头朝向代替地面航迹。建议按测量速度计算水平速率和航迹，低速无效值 65535，负角归一，角度取百分之一度并对 36000 取模。eph、epv 乘 100。按卫星数和有效状态设置 fix_type。通用 GPS 目前固定每 0.2 s 发送，需与模型 period_s 联动。单测覆盖侧飞、静止、负角和卫星不足。此缺陷不在本次 X500 的 gz_navsat 分支。
3. **加速度真值**。Kestrel 写入 FRD 机体比力，单位 mG。PX4 直接除以 1000 写入要求 NED 速度导数、单位 m/s² 的真值字段。巡航 vz=0.01 时观察到 az=-1.001，落地静止 vz=0 时 az=-1.000。建议保留 MAVLink 标准单位，单独在真值适配层用旋转矩阵和重力补偿得到 NED 线加速度，或用真值速度差分校核。不要改动 HIL_SENSOR 的比力。位置轨迹 RMSE 没用这三个加速度字段。
4. **链路生命周期**。src/link.rs 清除了 TCP 重组缓存，但重连时车辆的已接受时间戳、解锁状态及间隔请求没有统一重置。非阻塞 write_all 遇到短写后 WouldBlock 会断开，发送失败未显式计入该步的传输错误。建议按连接代次清空旧控制，增加有界发送队列、背压和断线测试。间隔请求目前仅处理 115，未校验目标组件或返回 COMMAND_ACK。PX4 当前启动请求为广播且不等 ACK。
5. **其他保真度**。ind_airspeed 和 true_airspeed 共用同一个空速值。固定翼和高海拔测试应按动压与密度分开建模。X500 的低速 COG 也需无效值保护。

Gazebo Harmonic 经 gz_bridge 通信，不走此 HIL API。两组能比较的是 PX4 内部窗口、物理步及轨迹。不能将 Gazebo HIL 超时记作 0。

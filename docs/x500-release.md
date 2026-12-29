# X500 Release 联调与 PX4 计时

## 复现实验

沿用 [P0 事件驱动实验](x500-event.md) 的站点、机架、任务和 Gazebo 探针。Linux 下在干净的 PX4 v1.18.0 工作树执行一次 `git apply /path/to/tools/px4-118-stages.patch`。该补丁已包含 P0 收发计时。不要再叠加旧补丁。构建时使用 `CMAKE_BUILD_TYPE=Release`，板名为 px4_sitl_releaseks。板配置见 tools/releaseks.px4board，放到 PX4 的 boards/px4/sitl 下。此配置关闭 uXRCE-DDS 及 PX4 自带的 gz_plugins 编译，使用已安装的 Gazebo 插件。

在 KestrelSim 根目录执行以下命令，替换 PX4 与 OUT 所指路径。

```sh
cargo build --release --locked --no-default-features --bin kestrel_headless
python3 tools/prepare_px4_118.py --px4 "$PX4" --output "$OUT" --board px4_sitl_releaseks --stages
export KESTREL_TIMING=1 KESTREL_STAGES=1
```

对两组分别建立空目录。加载相应的 x500-*.env，使用相同的 QGroundControl 和单独的资源观测进程。在原有启动命令前加 `python3 /path/to/tools/x500_schedule.py`，在 PX4 启动完成且尚未解锁时运行 `python3 /path/to/tools/x500_schedule.py --inspect "$(cat pxpid)" >scheduling.json`。计时器允许的合并延迟设为 1 µs，正式对照保留全核调度。可选的 `--tune` 在至少四核时限制指定线程到第二和第三个逻辑 CPU，首轮绑定线程时返航出现 8 次连续缺帧，未纳入完整飞行结果。保留普通调度策略，其他线程仍可用这些核。只用于实验，未修改用户默认设置。每次实验仅使用一个隔离的 SITL 实例。

落地后保存 ULog，按 P0 流程计算轨迹、物理步、HIL 时间。在两组目录上分别运行 `python3 tools/x500_stages.py <目录>`。每个二进制文件记录四个小端 64 位整数，依次为仿真采样时间 µs、主机单调时钟 ns、当前线程 CPU 时间 ns、线程号。以 ULog 的解锁到上锁为窗口。按相同采样时间连接两个端点，丢弃重复时间戳和逆序配对。端点匹配率和所有中间点可追踪的比例分开统计。未匹配记录不等于超时。线程 CPU 差仅对相同线程计算，墙钟减 CPU 还包括阻塞和采样误差。

## 测量边界

- imu_begin 到 output_end 从 PX4 处理 HIL_SENSOR 或 gz IMU 回调开始，到混控接口成功调用 updateOutputs 返回为止。没有覆盖两端传输。Gazebo 的时间戳来自回调时的 PX4 时钟，可能重复。
- gyro_pub 到 angular_pub 包含传感器发布、线程唤醒和角速度处理。pid、att、pos 单独记录计算区间，后两者不与速率环串行求和。
- sender_wake 是 HIL 发送线程唤醒时读取的仿真时钟，不能据此断言电机输出与某一回包有因果关系。完整 HIL 往返按 P0 双端日志另算。4 ms 是单步预算，等待截止时间为上次发送时刻加 24 ms。
- PX4 v1.18.0 的 SimulatorMavlink::request_hil_state_quaternion 发出命令 511，消息 115，间隔 5000 µs。Kestrel 仅在 HIL TCP 上接受该请求，按仿真时间跨过 5 ms 边界时发最新真值，每步最多一帧。250 Hz 下真值帧距为 4 或 8 ms。间隔 -1 停发，0 恢复默认 10 Hz，UDP 逻辑保持原样。没有插值到均匀的 5 ms，也没有改变飞控反馈频率。

## 运行模式与异常试次

两次默认实时模式没有完成任务。ks5 双核绑定时在返航阶段累计缺 789 拍，末两次发送相隔 239.1 ms。ks6 恢复全核，盘旋时累计缺 247 拍，末两次发送相隔 519.5 ms。两次都连续 8 拍缺回复后保护停机，不能据此断定绑核改善或恶化。证据包保留这两次的收发日志、阶段尾部 128 条记录和巡航观测。末尾的仿真进程中止可能导致缓冲记录不全。

正式 ks7 与 gz7 使用同一份补充 barrier_begin 计时点的 PX4 Release 二进制，均未绑核。启动 Kestrel 时额外设置 `KESTREL_HOLD_LOCKSTEP=1`。此开关仅改变启用同步的 HIL 在解锁后的行为。当 24 ms 后检查仍未收到当前时间戳，增加 deadline_holds 计数，保持仿真时钟暂停，最多额外等 2 s，仍未收到则退出。不补帧。该机制只适用于离线验证，未达到硬实时要求。Gazebo 由 gz_bridge 原生调度，不消费该开关。

在 ks7 的 53,825 个同步周期中，4,598 个往返超过 4 ms，其中 3,692 个最长段在 PX4 收到传感器至发送之间。780 个超过 24 ms，其中 568 个最长段在 PX4 内部，146 个在去程，66 个在回程。638 次在截止时间后检查时仍缺回包，全部等到。其余超期帧在应用检查前已有数据可读。P0 的首尾按 Rust 同步状态切片，内部阶段按 ULog 解锁窗口取样，首尾相差两帧。不要直接相减。

按同一仿真时间戳交叉核算，780 个慢回包里有 243 个组件等待窗口本身超过 24 ms，229 个 IMU 到电机输出窗口超过 24 ms。两个集合可重叠。barrier_begin 位于 px4_lockstep_wait_for_components 调用前，sender_wake 位于返回后。计时包含线程未获调度的时间，无法据此点名某个组件。首次发送没有早于同时间戳的 motors_pub 打点，23 次早于 output_end 返回。两个线程并行，需继续传递源时间戳确认因果。

证据包的 hold/manifest.json 为起飞前静态校验记录，实际结果见 hold/paired.json、ks7 和 gz7。可在包根目录用安装了 numpy 和 pyulog 的 Python 运行以下命令。

```sh
python tools/x500_metrics.py gz7 ks7
python tools/x500_stages.py ks7
python tools/x500_stages.py gz7
python tools/x500_timing.py ks7
python tools/x500_timing.py gz7
python tools/x500_hil_trace.py ks7
python tools/overlap.py ks7
```

## 完整飞行结果

X500，任务 377191504，起飞、60 m 盘旋、矩形、返航落地。两份 ULog 均通过任务序列、上锁、无 failsafe 检查。QGC 在线。Gazebo 下降阶段有一次加速度计 TIMEOUT 日志，Kestrel 的完整试次没有这类告警。两端使用不含 DDS 客户端的板配置，启动脚本有相应缺失提示。

| 指标 | Kestrel + JSBSim | Gazebo 8.16.0 |
|---|---:|---:|
| 仿真秒 / 墙钟秒 | 215.31 / 345.72 | 216.28 / 306.46 |
| RTF | 0.623 | 0.706 |
| CPU 秒 / 仿真秒 | 0.864 | 1.210 |
| 进程组峰值 RSS MiB | 46.6 | 208.5 |
| PX4 IMU 到输出匹配数 / 输入数 | 53827 / 53827 | 53585 / 54071 |
| 同一窗口均值 / P99 ms | 0.837 / 7.853 | 0.540 / 4.284 |
| 同一窗口 >4 ms / >24 ms | 1052 / 229 | 585 / 125 |
| 步间隔 >8 ms | 3376 | 2689 |
| 水平航迹 RMSE m | 0.285 | 0.291 |
| 巡航高度 RMSE m | 0.061 | 0.202 |
| 盘旋 / 矩形 RMSE m | 0.123 / 0.343 | 0.167 / 0.342 |
| EKF 相对水平 / 垂直 RMSE m | 0.073 / 0.034 | 0.133 / 0.136 |
| 上锁距起点 m | 0.042 | 0.022 |

水平误差按盘旋和矩形各自的最近计划线段计算，重采样为 50 Hz。Gazebo 物理调用超过 4 ms 共 634 次，JSBSim 内部 fdm.run 为 130 次，包含桥接的 Kestrel 动力学调用为 1733 次。这些边界不等价。HIL RTT 均值 2.645 ms，P99 46.263 ms。Gazebo 没有这条链路。各一次无渲染复测，不代表物理模型对实机的绝对精度。CPU 统计包含 PX4 与仿真进程组，不含 QGC。两端 RTF 都低于此前 Debug 实验，宿主机负荷、插桩、真值频率与等待模式都可能影响结果，无法证明 Release 或调度策略带来了提速。

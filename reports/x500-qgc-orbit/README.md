# X500 连续 Orbit 闭环对照

**历史场地：苏黎世（47.3979711° N、8.5461637° E）。** 本页的任务文件和 QGC 截图均来自这次对照。温哥华岛 Saanich 试飞请按[场地设置](../../docs/sitl-090.md#初始位置)重新生成任务。

使用 PX4 SITL 1.18 Release、QGroundControl 5.1.5 和 X500 机架 4001。两端上传同一个 [QGC 任务文件](X500-Box60.plan)，由界面上的 Start Mission 切换任务模式并解锁。空中飞控均由 PX4 执行。

起飞目标为 60 m。第一个圆形任务项激活时，测试助手发送 PX4 原生 Orbit 指令。半径 30 m，顺时针，目标速度 3.85 m/s，机头沿切线。累计转角超过 360° 后，助手将任务切回 Box 的第一个航点。Box 为 120 × 80 m，之后由 PX4 自动返航降落。QGC 地图仍显示任务文件中的圆形航点，它们用作任务衔接，比较采用 Orbit 模式的实际飞行数据。

## 实际 QGC 操作

[任务上传与启动的 MAVLink 证据](groundstation-evidence.json)记录了 QGC 源组件、任务验收和模式切换。两次上传的 31 项任务逐项核对一致。

| KestrelSim | Gazebo |
|---|---|
| ![KestrelSim 的 QGC 实际任务启动](kestrel-start.jpg) | ![Gazebo 的 QGC 实际任务启动](gazebo-start.jpg) |
| ![KestrelSim 的 QGC Orbit 状态](kestrel-orbit.jpg) | ![Gazebo 的 QGC Orbit 状态](gazebo-orbit.jpg) |
| ![KestrelSim 的 QGC Box 航段](kestrel-box.jpg) | ![Gazebo 的 QGC Box 航段](gazebo-box.jpg) |
| ![KestrelSim 的 QGC 返航降落](kestrel-rtl.jpg) | ![Gazebo 的 QGC 返航降落](gazebo-rtl.jpg) |

## 航迹与姿态

![连续 Orbit 和全程航迹、高度](gazebo-track.png)

![连续 Orbit 实际姿态与姿态设定值](gazebo-attitude.png)

姿态采用每个引擎的仿真真值，并与 PX4 姿态设定值对照。盘旋 RMS 计算去掉首尾各 5 秒，横滚和俯仰减均值，偏航减线性转向趋势。位置统一到本次解锁位置，圆形误差相对于 30 m 目标圆计算，Box 误差相对于 120 × 80 m 的航段计算。高度指标取盘旋和 Box 航段相对于 60 m 的误差。

## 性能口径

同一台云主机、同一个 QGC 进程、同一个 PX4 Release 二进制，依次执行两组。两边都关闭 3D 渲染、沿用自由调度和相同日志主题。采集 QGC 接收的首个解锁心跳至解除武装的墙钟时间。RTF 为这段墙钟对应的 PX4 解锁飞行时长之比。CPU 占用以单逻辑核为 100% 计，统计 PX4 与仿真器进程树，不计 QGC 和记录器进程。宿主 CPU 另外从 /proc/stat 统计，包含共享环境的调度波动。

<!-- RESULTS -->

## 实测结果

| 指标 | KestrelSim / JSBSim | Gazebo Harmonic 8.16 / DART |
|---|---:|---:|
| 完成一圈并落地自动上锁 | 通过 | 通过 |
| 实际横滚波动 RMS（°） | 0.201 | 0.178 |
| 实际俯仰波动 RMS（°） | 0.056 | 0.078 |
| 实际偏航波动 RMS（°） | 0.110 | 0.141 |
| 圆形航段半径 RMSE（m） | 0.174 | 0.241 |
| Box 横向 RMSE（m） | 0.323 | 0.513 |
| 巡航高度 RMSE（m） | 0.401 | 0.445 |
| 落点距解锁位置（m） | 0.250 | 0.054 |
| 飞行仿真时长（s） | 221.50 | 220.69 |
| 解锁窗口墙钟（s） | 221.03 | 233.71 |
| RTF | 1.002 | 0.944 |
| 仿真栈 CPU（单核 %） | 35.56 | 79.99 |
| 每仿真秒 CPU 时间（s） | 0.355 | 0.847 |
| 宿主仿真栈以外忙碌比例（%） | 3.97 | 1.47 |
| 宿主 steal（%） | 19.00 | 29.54 |

两端使用同一 PX4 提交 935addf1d6be。实际累计转角分别为 360.59° 与 360.38°，稳定盘旋平均地速分别为 3.80 与 3.81 m/s。

两组使用相同的测试进程及调度设置，宿主仍是共享云主机。Gazebo 窗口的 steal 为 29.54%，KestrelSim 为 19.00%，实际宿主负载未达等同条件。因此这组 RTF 和 CPU 是运行观测，不能用来归因引擎间的净性能差。RTF 的墙钟边界来自 MAVLink 心跳，存在约一秒的边界量化，接近 1 的结果应按约实时解读。一次配对只描述本次运行，不能给出性能统计置信区间。

[完整测量值](gazebo-metrics.json) · [QGC 任务文件](X500-Box60.plan) · [MAVLink 启动与上传证据](groundstation-evidence.json)

# Kestrel-E 返航进近对照试验

[English](README.md) · [Studio 操作指南](../../docs/studio.md) · [项目首页](../../README.zh.md)

**两套仿真器均复现了逐渐衰减的航向摆动。** 首次穿过进近中心线后的 30 秒内，两边横向位置的均方根差小于 1 米，航向和滚转角的均方根差均小于 1°。这支持使用该配置研究返航转弯。单次对照无法确定真实飞行精度，也无法把摆动完全归因于控制器。

![青色为 KestrelSim，橙色为 Gazebo。依次为横向偏差、相对正西的航向、滚转角和两者航向差](return.png)

| 指标 | 均方根差 | 最大绝对差 |
| --- | ---: | ---: |
| 横向位置 | 0.3712 m | 0.6613 m |
| 航向 | 0.8311° | 1.6798° |
| 滚转角 | 0.9717° | 2.1030° |

## 对照条件

KestrelSim 基准来自 [v0.9.1 Saanich 归档](../sitl-091/README.md)中的 `fwqgc02` 航次。Gazebo Harmonic 另行执行相同的 8 项任务。两边质量均为 5.02 kg，翼展 2.4384 m，配平空速 19 m/s，无风，步进频率 250 Hz，PX4 1.18 的 36 项指定参数一致。末段沿任务航线向西进近，以 LAND 结束。v1.0 Alpha 预览引用了这些历史数据。

Gazebo 使用 Kestrel-E 受力插件，与 JSBSim 基准共用气动假设。本次保留机体模型和飞控，更换刚体求解器。KestrelSim 和 Gazebo 首次越过中心线后的偏移峰值分别为 42.95 m 和 42.64 m。滚转指令首次过零到机翼实际回平分别用时 1.544 s 和 1.536 s。上述事件值来自原始高频日志。

## 如何复算

在仓库根目录执行以下命令。仅需 Python 3 标准库。

```sh
python reports/kestrel-e-return/recompute.py
```

CSV 中 `k_` 代表 KestrelSim，`gz_` 代表 Gazebo。进近中心线位于当地原点以南 80 m。两机首次自南向北穿线的时间分别为 109.732 s、109.760 s，各自作为时间零点。曲线展示的时长超过统计窗口。脚本以 10 Hz 核对从第 0 秒至第 30 秒的 301 对采样点，包含两端。先用 Gazebo 值减去 KestrelSim 值，将角度差折回 ±180°，再对差值平方取均值并开方。这一指标衡量两套仿真结果之间的一致性。

## 证据和适用范围

原工作流在首次接地后因启动日志检查失败而标红。场景文件指定 DART，但控制台日志为空，无法从启动信息独立确认实际加载的后端。后续复核确认 43,929 帧控制回包时间戳匹配，并将 43,454 行完整插件记录与飞控接口轨迹逐行核对。其余时段缺少完整的独立插件记录。下方 CSV 为降采样后的对照数据。

[X500 Box60 基准](../x500-vv-0.3.2/README.md)计算的是各自相对目标航线的跟踪误差，统计口径不同。[固定翼开环试验](../fw-vv-0.4/README.md)还发现失速后俯仰力矩存在差异。上述进近结论不能直接推广到失速、阵风或地面滑行。

[CSV](return.csv) · [PNG](return.png) · [Python](recompute.py) · [Kestrel-E.plan](../sitl-091/traces/fwqgc02/Kestrel-E.plan) · [powered.json](../sitl-091/traces/fwqgc02/powered.json) · [Gazebo run](https://github.com/mxmotion-lab/kestrel-sim/actions/runs/53256013597) · [ULog audit](https://github.com/mxmotion-lab/kestrel-sim/actions/runs/53257415160)

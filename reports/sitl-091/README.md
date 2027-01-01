# KestrelSim v0.9.1 · Saanich 双机型 PX4 SITL 验收

**2026-12-31，两架机均由 QGroundControl 5.1.5 上传、启动任务，完成着陆并由 PX4 自动上锁。** Kestrel-E 机腹接地后沿模拟草带滑行 33.86 m；X500 返航后距解锁位置约 6.6 cm。两次完整飞行共核对 100,582 帧已解锁的执行器回包，缺帧和提前推进均为 0。

**[打开双机播放页](index.html)** · [复算结果](results.json) · [媒体与附件 SHA-256](media.json) · [附件校验](verify.py) · [原始日志复算](recompute.py)

| Kestrel-E · `fwqgc02` | X500 · `xqgc01` |
|---|---|
| **[全程 3:07.04](kestrel-e-full.mp4)** · [着陆特写 18 秒](kestrel-e-landing.mp4) | **[全程 3:48.12](x500-full.mp4)** · [着陆特写 12 秒](x500-landing.mp4) |
| [![Rail launch, climb, level cruise and right-hand orbit](kestrel-e-mission.jpg)](kestrel-e-mission.jpg) | [![Vertical takeoff, continuous orbit, box pattern and return to launch](x500-mission.jpg)](x500-mission.jpg) |
| [![Westbound approach, flare, belly touchdown and disarm](kestrel-e-landing.jpg)](kestrel-e-landing.jpg) | [![Final descent, first contact, PX4 landing confirmation and disarm](x500-landing.jpg)](x500-landing.jpg) |
| 全程 **2:55.76** 机腹接地，**3:03.04** 可见上锁。特写从进近开始，第 **8.00** 秒接地。 | 全程 **3:36.52** 首次接地，**3:41.12** 可见上锁。特写第 **5.80** 秒首次接地，第 **7.44** 秒起持续接地。 |

在本地打开 `index.html`，选择 **Full flight** 或 **Landing**。点击英文阶段名可暂停在对应帧，`−1` / `+1` 每次移动 40 ms。`Video` 是片内时间，`Log` 是该帧的轨迹时间。GitHub 上可下载 MP4，或将此目录连同附件一起取到本地播放。

正式计时期间关闭 Bevy。视频和上方图集由 Windows 原生 Bevy 回放对应飞行的配置与 CSV，保留 HUD，叠加英文标注。下方 QGC 截图来自飞行时的真实窗口，PNG 转为 JPEG，保留地图缺块和状态提示。所有飞行均为本机无风仿真。

## 任务和场地核对

| 运行 | PX4 机架、任务 ID | QGC 上传 | 结果及用途 |
|---|---|---:|---|
| `fwqgc02` | 1032 · `461430589` | [8 项](traces/fwqgc02/Kestrel-E.plan) | 默认 `landing`。从锁止、弹射到滑停和自动上锁，固定翼全部视频来自这次飞行。 |
| `xqgc01` | 4001 · `3787699665` | [31 项](traces/xqgc01/X500-Box60.plan) | 垂直起飞、连续 Orbit、Box、RTL、自动上锁。助手只在起飞后衔接 Orbit 和 Box。 |
| `fwqgc01` | 1032 · `429747573` | [3 项](kestrel-e-qgc-local-plan.jpg) | 旧 `local` 回归。19.688 s 巡航，32.868 s 入圆，66.264 s [完成 360.019406° 右转](kestrel-e-qgc-local-orbit.jpg)后结束，未执行着陆。 |

项目原点为温哥华岛 Saanich，**48.55614° N，123.38194° W，地面海拔 19.11 m**。三次都用 `--home-from config/powered.json`。X500 默认基准仍在[苏黎世](../x500-qgc-orbit/README.md)，复现时须重新生成并上传计划。固定翼首个 TAKEOFF 航点在滑轨以东 330 m，起点以 Home 和锁止时的机体位置为准。

| 检查项 | Kestrel-E | X500 |
|---|---:|---:|
| [计划 Home](../../docs/sitl-090.md#初始位置) 海拔 | 20.16 m（重心高 1.05 m） | 19.35 m（初始偏移 0.24 m） |
| 解锁时 PX4 Home 海拔 / 机体海拔，ULog | 20.1604 / 20.1604 m | 19.3696 / 19.3696 m |
| 机体距计划 Home 水平距离，ULog 最后一次解锁前或同刻定位 | 0.0023 m | 0.0303 m |
| QGC 遥测中的 Home / 机体水平偏差 | 0 / 0 m | 0.0185 / 0.0267 m |
| 起飞前 PX4 实例读取值 | [Home 与机体](traces/fwqgc02/site.txt) · [预检](traces/fwqgc02/preflight.txt) | [Home 与机体](traces/xqgc01/site.txt) · [预检](traces/xqgc01/preflight.txt) |

两张上传图均可见 **Vancouver Island**。X500 起点在 Lochside Dr 东侧，固定翼盘旋点靠近 Welch Rd。使用隔离用户目录、空任务目录和本机地图缓存副本；网络命名空间只有 `lo`。部分缩放级别及航线东端没有离线瓦片，QGC 报 `Network Not Available`。定位另由计划、遥测及 PX4 的 `home_position` 和 `vehicle_global_position` 交叉核对。

| Kestrel-E · [完整航线](kestrel-e-qgc-route.jpg) | X500 · [解锁后](x500-qgc-armed.jpg) |
|---|---|
| [![QGC · Kestrel-E · Vancouver Island · eight items](kestrel-e-qgc-upload.jpg)](kestrel-e-qgc-upload.jpg) | [![QGC · X500 · Vancouver Island · 31 items](x500-qgc-upload.jpg)](x500-qgc-upload.jpg) |
| [Start Mission](kestrel-e-qgc-start.jpg) · [Orbit](kestrel-e-qgc-orbit.jpg) · [Approach](kestrel-e-qgc-approach.jpg) · [Flare](kestrel-e-qgc-low.jpg) · [Rollout](kestrel-e-qgc-rollout.jpg) | [Start Mission](x500-qgc-start.jpg) · [Orbit](x500-qgc-orbit.jpg) · [Box](x500-qgc-box.jpg) · [Return to launch](x500-qgc-rtl.jpg) |
| [![QGC · Kestrel-E · Flight Plan complete](kestrel-e-qgc-complete.jpg)](kestrel-e-qgc-complete.jpg) | [![QGC · X500 · Flight Plan complete](x500-qgc-complete.jpg)](x500-qgc-complete.jpg) |

## QGC 启动与确认

Linux 启动器打开真实 QGC。在 1440 × 900 的 Xvfb 桌面上用 xdotool 操作 **Plan → Open → Upload → Fly → Start Mission**，长按约 2 秒。每次上传前核对本次生成的文件与导入副本；启动前核对任务有效、序号 0、GCS 心跳及 `Preflight check: OK`。界面操作程序只负责鼠标、按键和截图。脚本自动上传和请求启动的测试另列在下文。

三份 QGC 双向遥测均记录 `255/190` 向 PX4 `1/1` 上传预定各项，`MISSION_ACK=0` 后切入 `AUTO.MISSION`，再发出一次解锁命令 400，强制参数为 0。ACK 均为 `ACCEPTED`，首个已解锁心跳均为 `AUTO.MISSION`。ULog 未见脚本启动命令 300。三次均无失效保护、GCS 断联、ULog dropout 或遥测解析坏包。两次完整任务均有 `finished=True`、`failure=False`、`Disarmed by landing` 和自动上锁原因码 6。

| 毫秒 | `fwqgc02` | `xqgc01` | `fwqgc01` |
|---|---:|---:|---:|
| 长按开始 → 首个获已解锁回包的传感器批次发出，单调时钟 | 1311.275 | 902.111 | 954.464 |
| 长按开始 → 该回包到达 Rust，单调时钟 | 1312.382 | 903.452 | 956.237 |
| 解锁命令 → ACK，QGC 日志时间 | 0 | 0 | 1 |
| 解锁命令 → 首个已解锁心跳，QGC 日志时间 | 2767 | 957 | 845 |

QGC 的 0 ms 表示落在同一毫秒。心跳有采样延迟，Unix 时钟还出现跳变，不能用这行代替控制链延迟。本批未复现早期 X500 的拒绝解锁提示，历史弹窗原因仍待确认。

**固定翼右上角 `1 ERR`。** 1032 的第一台电机在 `PWM_MAIN_FUNC5`，最后一个非空输出在 9。PX4 `SimulatorMavlink` 按最高输出序号生成模拟 ESC 总数 9，`ESC_INFO` 只按电机功能填在线位，三包索引 `[0,4,8]` 的在线字节为 `[1,0,0]`。该差异与界面提示相符。逐包检查 `fwqgc02` 的 370 组、`fwqgc01` 的 289 组及 X500 的 398 组，错误计数和失败标志全为 0；ULog 的 ESC、停转和电机故障掩码也为 0。保留提示，未禁用解锁检查。模拟 ESC 数据不能证明真实硬件健康。

## Kestrel-E：从滑轨到草带

[弹射](kestrel-e-rail.jpg) · [爬升](kestrel-e-climb.jpg) · [巡航](kestrel-e-cruise.jpg) · [右盘旋](kestrel-e-orbit.jpg) · [进近](kestrel-e-approach.jpg) · [拉平](kestrel-e-flare.jpg) · [接地](kestrel-e-touchdown.jpg) · [上锁](kestrel-e-disarmed.jpg)

PX4 已解锁、心跳为 `AUTO.MISSION`、序号为 0 且 UDP 14540 回读匹配后，才开始滑轨计时。八项命令依次为 `[22,16,19,16,16,16,16,21]`。核对命令、坐标、相对高度、自动继续、盘旋和 LAND 参数；TAKEOFF `param1` 上传为 10，PX4 1.18 回读为 0。锁止重心高于地面 1.05 m，场地上方 60 m 对应 Home 相对高度 58.95 m，LAND 为 −1.05 m。详见[任务表与接地判据](../../docs/fw-sitl.md)。

| 事件 | 轨迹时间（秒） | 全程视频 | 着陆特写 |
|---|---:|---:|---:|
| 轨上锁止 / 滑车启动 | 0 / 1.252 | 0:00.00 / 0:01.28 | — |
| 离轨，19.997 m/s | 1.848205 | 0:01.88 | — |
| 巡航 / 右盘旋 | 19.724 / 32.852 | 0:19.76 / 0:32.88 | — |
| 累计 360° / 切线退出 | 66.230319 / 69.068 | 1:06.24 / 1:09.08 | — |
| LAND 航段 / 拉平 | 123.404 / 173.820 | 2:03.44 / 2:53.84 | 已在进近 / 0:06.12 |
| 机腹接地 / 滑停 | 175.732 / 180.056 | 2:55.76 / 3:00.08 | 0:08.00 / 0:12.36 |
| PX4 判定着陆 / 任务完成 | 180.980 / 180.996 | 3:01.00 / 3:01.00 | 0:13.28 / 0:13.28 |
| PX4 自动上锁 / CSV 首次显示上锁 | 183.016 / 183.020 | 3:03.04 | 0:15.32 |

`flight.csv` 零秒对应 `controls.csv` 首个 `sensor_us=185956000`，比 PX4 解锁晚 0.236 s。PX4 上锁时间为 368.972 s，首个上锁回包为 368.976 s，轨迹到 187.020 s 结束。46,756 行控制均与轨迹一一对应，传感器和回包时间戳相等。原始控制命令用于下一积分区间。视频时间取事件所落的首个可显示帧，HUD 的上锁以 CSV 状态为准。

- **空中段。** 峰值高度 63.320 m。半径 90 m 的 `LOITER_TIME` 参数为 `[32,1,90,1]`，完成一圈后对准出航切线，累计航向变化 394.084614°。巡航高度 RMSE 0.496 m；含入圆过渡的首圈高度 / 半径 RMSE 为 0.465 / 2.302 m，最大径向误差 15.602 m。圆心取 ULog 设定值，航向展开后线性求 360° 交点。此任务没有第二圈。
- **进近。** 最后两项间直线长 750 m，自东向西。草带范围为原点以东 0–250 m、以南 50–110 m；中线在南 80 m。最后 10 秒中线最大偏差 0.110 m，进近段低于 10 m 至接地前最大绝对横滚 0.379°。
- **接地和滑停。** 以局部北/东米数计，瞄准点为 −80 / 185，接地为 −79.941 / 136.153，越过瞄准点 48.847 m。接地前一拍下沉 0.594 m/s，接地地速 15.104 m/s。滑行 33.864 m，终点 −79.767 / 102.288，接地后最大中线偏差 0.233 m，未丢失接触，未触发翼尖接地保护。持续接地且三维速度低于 0.1 m/s 才算滑停，上锁前须保持至少 0.5 秒。
- **模型边界。** JSBSim 使用 4 个机腹、1 个机尾和 2 个翼尖 `STRUCTURE` 接触点。刚度 3000 N/m、阻尼 75 N·s/m、静/动摩擦系数 0.55/0.38 为干草地仿真假设。地面为水平面，无测距仪、土壤形变、螺旋桨碰撞或实景障碍物碰撞。停桨方位为回放示意。本次滑行距离尚无实机标定。

## X500：连续 Orbit、Box 与 RTL

[起飞](x500-takeoff.jpg) · [连续盘旋](x500-orbit.jpg) · [矩形](x500-box.jpg) · [返航](x500-rtl.jpg) · [下降](x500-descent.jpg) · [首次接地](x500-low.jpg) · [确认着陆](x500-ground.jpg) · [上锁](x500-disarmed.jpg)

QGC 上传的计划保留 24 个圆形航点。PX4 抵达序号 2 后，[助手](../../tools/x500_perf/continuous_orbit.py)以 `253/191` 发送 `MAV_CMD_DO_ORBIT`，半径 30 m，顺时针，3.85 m/s，机头沿切线。ULog 记录 207.012 s 收到指令 34，207.024 s 确认。累计满一圈后助手恢复序号 26 并切回任务。Box 尺寸 120 × 80 m，随后由 PX4 执行 RTL。仅导入计划会沿离散航点飞行。[复现助手调用](../../docs/agent-handoff.md#x500-连续-orbit-的临时衔接)

| 事件 | 仿真日志（秒） | 全程视频 | 着陆特写 |
|---|---:|---:|---:|
| PX4 解锁 / CSV 首次显示解锁 | 180.416 / 180.440 | 0:02.04 | — |
| CSV 首次离地 | 183.456 | 0:05.04 | — |
| 圆形航段激活 / 开始计角 | 206.924 / 208.412 | 0:28.52 / 0:30.00 | — |
| Box / RTL | 259.240 / 346.036 | 1:20.84 / 2:47.64 | — |
| 首次记录接地 / 持续接地 | 394.940 / 396.552 | 3:36.52 / 3:38.16 | 0:05.80 / 0:07.44 |
| PX4 判定着陆 | 397.476 | 3:39.08 | 0:08.36 |
| PX4 自动上锁 / CSV 首次显示上锁 | 399.484 / 399.516 | 3:41.12 | 0:10.40 |

解锁至上锁共 219.068 仿真秒。PX4 在 346.040 s 已标记计划完成，实际着陆和上锁由后续 RTL 完成。7,818 行真值 CSV 每 52 ms 记录一次，首次接地后记录到 **10 次短暂失去接触**，持续接地后未再离地，399.672 s 平均转速降至 1 rpm 以下。接触次数以此采样率为限。图集标注为相对解锁的秒数；HUD 与 `Log` 保留仿真时间。

`orbit.csv` 共 499 个位置样本，208.412–258.212 s 绕北/东 `(0,30)` m 计角 **360.410892°**。将真值在解锁至上锁前按 50 Hz 线性插值，以解锁点为原点。连续盘旋航段半径 RMSE 0.1694 m，Box 至最近有限边的距离 RMSE 0.4172 m，盘旋及 Box 相对 60 m 的高度 RMSE 0.4343 m，峰值 60.068 m。上锁前最后一个网格点水平偏差 **0.06597 m**。

## 同批 Release 与锁步

基于 [main · d6ded8a](https://github.com/mxmotion-lab/kestrel-sim/commit/d6ded8afd9b0fe9765fceba31b4d677e825ca098) 加本次工作树改动。在本机 `wsl.exe -d Ubuntu-24.04` 内使用独立 PX4 源码副本和 Cargo target，Rust/Cargo 1.99.0、Python 3.12、JSBSim 1.3.3、PX4 `v1.18.0`（`935addf1d6bec6e955b155494a52e7eb4b750eb3`），`px4_sitl_releaseks`、CMake Release `-O3 -DNDEBUG`，启用锁步。每次开始和退出时检查摘要，三次退出码均为 0。下列二进制相同：

| 产物 | SHA-256 |
|---|---|
| `kestrel_headless` | `f6364982297422aa8be7b9165dd915b5c6cdd9a5cb0d201803d2aec62f7e41f2` |
| `libkestrel_wing_hil.so` | `d80e2a994526459df4aa2470255a06df91f5c40cfb2574caa34dc8947176808f` |
| `px4` | `7fb35e13fd93077fdd187f561d82de4349c518c0bd56ff57f7656d4bc0a451d1` |

`xqgc01` 与 `fwqgc01` 的输入清单完全相同。加入着陆后，`fwqgc02` 的 `sitl.py`、`fw_sitl.py`、`rail.py`、`powered.py`、`fw_metrics.py` 五项输入有变化。完整摘要见 `results.json` 顶层 `sha256` 和 `kestrel_e_landing.changed_sha256`。Studio 完成 Release 构建；这三次使用 CLI 启动。查看器另在 Windows 构建，未计入飞行性能。

两个机型共用 [Rust 时序与等待逻辑](../../src/hil.rs)。[X500](../../src/sim.rs) 和[固定翼](../../src/wing_hil.rs)各自驱动收发循环，后者经进程内 [C ABI](../../crates/wing-hil/src/lib.rs) 接收 Python 提供的 JSBSim 样本。外部动力学与 HIL_SENSOR 步长 4 ms。PX4 请求消息 115 的周期为 5000 µs，跨过截止时间时提供最新真值，实际间隔为 4 或 8 ms。GPS 的帧距为固定翼 100 ms、X500 32 或 36 ms。

| 解锁窗口，含首尾两帧 | `fwqgc02` | `xqgc01` | `fwqgc01` |
|---|---:|---:|---:|
| 源时间范围（仿真秒） | 185.720–368.972 | 180.416–399.484 | 225.468–291.836 |
| 逐帧匹配 / 缺帧 / 提前推进 | 45,814 / 0 / 0 | 54,768 / 0 / 0 | 16,593 / 0 / 0 |
| HIL_SENSOR，Hz | 250 | 250 | 250 |
| PX4 收到真值，帧 / Hz | 36,651 / 199.998909 | 43,814 / 199.998174 | 13,275 / 200.009040 |
| PX4 收到 GPS，帧 / Hz | 1,832 / 9.996944 | 6,572 / 29.999270 | 664 / 10.004219 |
| HIL 往返 P50 / P95 / P99，ms | 1.468 / 2.231 / 2.746 | 1.308 / 1.996 / 2.597 | 1.521 / 2.349 / 2.930 |
| 最长往返，ms | 68.723 | 43.390 | 23.904 |
| 往返 >4 ms / >24 ms / 延长等待次数 | 92 / 1 / 1 | 182 / 5 / 2 | 66 / 0 / 0 |
| 发包间隔 >4 ms / >8 ms | 20,821 / 43 | 26,584 / 113 | 7,079 / 32 |
| 发包间隔相对 4 ms 的绝对偏差 P99，ms | 0.993 | 0.946 | 1.153 |
| 最慢滑动 1 仿真秒，起始阶段 / RTF | 进近 / 0.901 | RTL / 0.922 | 巡航 / 0.860 |

按时间戳逐帧核对发送、PX4 接收、IMU、角速度、分配、电机发布、混控输出源、PX4 发送及 Rust 接收的次序；X500 另核对速率环入口和回包序列。频率为 `250 × 接收数 / 窗口帧数`。往返从 Rust 发出至读到对应执行器回包。检查 24 ms 截止时间时若仍缺已解锁回包，冻结时钟并额外等同一帧最多 2 秒。检查时已可读的慢包无需延长等待。固定翼唯一一次延长等待在 `sensor_us=330808000`。终端累计的 2 次拒收含启动期，已解锁窗口无缺帧；上锁后又逐帧核对 1,001 个回包（4 秒，含两端）。

X500 完整动力学调用均值 / P99 为 0.573 / 1.058 ms，37 次超过 4 ms；其中 JSBSim 积分均值 / P99 为 0.023 / 0.074 ms，1 次超过 4 ms。固定翼没有同口径的分段计时。

### 宿主负载和时钟

同机串行、普通调度、12 个可用逻辑 CPU，不绑核，[timer slack 1 µs](../../tools/x500_perf/schedule.py)。每秒采样一次。仿真进程树包括启动器、PX4 和动力学，QGC 单列，使用软件图形渲染。Windows 和 WSL 为各自系统的整体占用。窗口内未采到编译进程、WSL steal 增量或 cgroup 节流。

| 指标 | `fwqgc02` | `xqgc01` | `fwqgc01` |
|---|---:|---:|---:|
| 仿真 / 单调时钟耗时，秒 | 183.252 / 183.262 | 219.068 / 219.068 | 66.368 / 66.368 |
| 单调时钟 RTF | 0.999944 | 1.000000 | 0.999996 |
| Unix 墙钟估算 RTF / 偏移跳变 >100 ms | 0.942150 / 6 次 | 0.955106 / 6 次 | 0.950218 / 2 次 |
| 仿真进程树 / QGC CPU，单逻辑核为 100% | 82.64% / 199.20% | 75.72% / 199.01% | 85.30% / 200.32% |
| 仿真进程树 / QGC 峰值 RSS，MiB | 98.7 / 455.0 | 91.7 / 469.3 | 98.6 / 450.5 |
| Windows / WSL 整体 CPU | 59.98% / 24.14% | 60.35% / 24.96% | 63.58% / 22.14% |

单调时钟 RTF 用首末 HIL 发送时刻直接计算。Unix 耗时由宿主样本插值，`CLOCK_REALTIME − CLOCK_MONOTONIC` 多次正向跳变，详见 `host.clock`。平均节拍接近目标；峰值延迟及墙钟差异仍然存在。本轮只覆盖这台 WSL2 主机、每项任务一次，不能推断硬实时、渲染帧率或与 Gazebo 的性能差异。

## 联调、失败试次和回归

- **电机时间戳。** `fw-initial` 静止检查的 2,497 次发送均为零源时间。1032 的舵机先于电机分配，原补丁取错输出提供者。[更新后的 PX4 补丁](../../tools/px4-118-lockstep.patch)按功能查找电机时间戳，并增加 GPS、真值接收记录。重编后 `fw-motor` 的 2,750 次发送均有源时间，启动拒收 1 次，无延长等待或缺帧。Rust 仍拒绝过期、未来、重复和非有限回包。
- **自动试降。** `landing01` 在 178.360 s 接地，越过草带西端 6.999 m，被 `Outside recovery strip` 拒绝。保留原草带边界，设置 `FW_THR_MIN=0`、`FW_LND_THRTC_SC=0.5` 后，`landing02` 在 175.804 s 接地、180.120 s 滑停、181.048 s 判定着陆、183.116 s 自动上锁，滑行 33.771 m。这两次由脚本启动，未用于正式视频。
- **调试和故障。** `xdebug02` 未解锁时暂停、单步 3036 → 3037 后恢复；`fwdebug02` 单步 2305 → 2306 后完成脚本双圈 720.016284°，同航向重复间距 0.662 m。[端点测试](../../tests/hil_lockstep.rs)覆盖 200 Hz 请求、无效请求拒绝、停发、恢复默认 10 Hz、ACK、断线重启和同帧等待。[X500 Release 故障测试](../../tools/x500_perf/faults.py)的 flag、delay、reconnect、stall 均通过。
- **构建和检查。** Rust 核心 26 项、隔离端点 2 项、Studio `field_home` 1 项、固定翼 SITL 17 项、启动器 8 项、动力和滑轨 8 项通过。离线准备校验 2 个案例和 57 项 X500 对齐检查。测试板裁剪了 uXRCE-DDS，启动日志有对应的参数及客户端缺失提示；未测试 DDS。Windows 全工作区测试遇到分页文件不足、依赖读取失败及 MSVC `LNK1102`；`cargo check --workspace --all-targets` 和单独链接的原生查看器 26 项测试通过。

## 复算与复现

### 直接使用本目录的附件

从仓库根目录执行。仅需 Python 3.11+ 标准库，无需 PX4、地景、网络或 GPU。

```sh
python reports/sitl-091/verify.py
python reports/sitl-091/verify.py --media
```

第一条校验 `results.json` 及 19 份原始附件、任务与机架、起点、结束状态，逐行重算固定翼转角、控制时间、接地、滑停和滑行距离，以及 X500 盘旋、Box、高度和落点误差。第二条再按 `media.json` 核对 37 张 JPEG 和 4 段 MP4，共 61 个文件。此处 PX4 事件边界引用 `results.json`，独立核实事件来源和锁步需要下面的原始归档。

| 附件 | Kestrel-E | X500 |
|---|---|---|
| 输入 | [运行配置](traces/fwqgc02/powered.json) · [PX4 参数](traces/fwqgc02/params.txt) · [计划](traces/fwqgc02/Kestrel-E.plan) | [运行配置](traces/xqgc01/x500.json) · [PX4 参数](traces/xqgc01/params.txt) · [计划](traces/xqgc01/X500-Box60.plan) |
| 轨迹 | [flight.csv](traces/fwqgc02/flight.csv) · [controls.csv](traces/fwqgc02/controls.csv) · [release.json](traces/fwqgc02/release.json) | [x500_gps.csv](traces/xqgc01/x500_gps.csv) · [orbit.csv](traces/xqgc01/orbit.csv) |
| PX4 结束状态 | [任务](traces/fwqgc02/finish.txt) · [上锁](traces/fwqgc02/final-status.txt) | [任务](traces/xqgc01/finish.txt) · [上锁](traces/xqgc01/final-status.txt) |

### 用本机原始归档重算

`logs/accept091/<运行号>/evidence/` 保留完整 ULog、QGC 遥测、界面操作、PNG、HIL 收发及分段时钟、宿主采样和启动信息。三次共 277 个文件、658,277,002 字节，逐项核对同级 `manifest.json`；各清单摘要列在 `media.json` 的 `sources`。完整原始归档仅在验收机上，未纳入仓库。使用 [Python 3.12 环境](../../python/requirements-fw-sitl.txt)在仓库根目录运行：

```sh
python reports/sitl-091/recompute.py logs/accept091/xqgc01/evidence \
  logs/accept091/fwqgc01/evidence --landing logs/accept091/fwqgc02/evidence \
  --out logs/accept091/verify-results.json
```

再次复算得到的 45,131 字节与本目录 `results.json` 完全一致，SHA-256 为 `23f07e89b6a1ae2ed25a57a3ee815913a156b61dbf462ca148af8d0b45152fc7`。`x500` 和 `kestrel_e_landing` 是两次完整飞行，`kestrel_e` 是原三项单圈。`media.json` 的 SHA-256 为 `53807f1289dea44f343743abb0f3724ffe197b9b063034314a60537bac94fc7d`。

### 重新试飞和渲染

按[构建与联调步骤](../../docs/agent-handoff.md#重新构建与联调)准备独立的本机 SITL 环境，断开真实飞控。严格计时只在干净的 PX4 v1.18.0 源码上应用一次本次锁步补丁，将 [releaseks.px4board](../../tools/releaseks.px4board) 放到 `boards/px4/sitl/`，完整构建 `PX4_CMAKE_BUILD_TYPE=Release make px4_sitl_releaseks`，设置 `PX4_BUILD`、`QGC`。普通 PX4 的发送时间无法提供相同的执行器来源证明。以下两次启动需分别运行，前一组退出后再启动下一组：

```sh
export KESTREL_SOURCE_STAMP=1 KESTREL_BODY_MG=1 KESTREL_HOLD_LOCKSTEP=1
export KESTREL_STAGES=1 KESTREL_TIMING=1 OPENBLAS_NUM_THREADS=1
python tools/x500_perf/schedule.py python -u tools/kestrel.py sitl kestrel-e \
  --home-from config/powered.json --qgc "$QGC" --route landing --out logs/new-wing
python tools/x500_perf/schedule.py python -u tools/kestrel.py sitl x500 \
  --home-from config/powered.json --qgc "$QGC" --out logs/new-x500
```

按[启动指南](../../docs/sitl-090.md)操作 QGC。X500 起飞后运行连续 Orbit 助手。新试飞需另存界面、遥测和宿主记录；启动器输出本身不包含本次归档的全部观测项。

全程回放用 [replay.py](replay.py) 读取 `traces` 下的原始配置及轨迹。需原生 `kestrel-sim`、Python 3.11+、Pillow、FFmpeg、ffprobe 和本地场景资源。下例使用验收机保留的 `assets/terrain/terrain_albedo_accept17.png`；可用 `--albedo` 指定本地可用纹理的文件名。换纹理、字体、显卡或编码器后像素及文件摘要可能变化。

```sh
cargo build --locked --bin kestrel-sim
python reports/sitl-091/replay.py kestrel-e logs/replay-wing
python reports/sitl-091/replay.py x500 logs/replay-x500
```

四段视频均为 1280 × 720、静音 H.264、`yuv420p`、25 fps、1×、`faststart`。每帧相隔 10 个仿真步。固定翼全程 4,676 帧，日志 0–187.000 s；X500 全程 5,703 帧，日志 178.420–406.500 s。两段均一次导出，逐帧检查 Bevy 时刻和 MP4 显示时间，各含 12 个英文关键帧章节。着陆特写为 450 / 300 帧，在播放页另有 6 / 5 个事件。固定翼特写从第 287 帧续导，前后 tick 为 44783、44793，帧序连续。索引中的原帧总摘要由按帧序拼接的 32 字节 SHA-256 再取 SHA-256；全程取加字幕前的 BGRA8，特写取 PNG 文件字节。

两机使用同一片 Saanich 地景，局部底图为 3794 × 3794、约 0.79 m/px。未更改地理原点、地形元数据、树木定位或飞行轨迹。原始影像和缓存只留在本地。Powered by Esri - World Imagery (Sources: Esri, Maxar, Earthstar Geographics, and the GIS User Community) · NRCan HRDEM · Copernicus GLO-30 · Poly Haven.

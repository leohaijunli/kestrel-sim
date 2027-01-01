# Kestrel-E 与 PX4 1.18 SITL：弹射至草带着陆

[统一启动器与环境检查](sitl-090.md) · [v0.9.2 Studio 诊断验收](../reports/sitl-092/README.md) · [v0.9.1 双机型验收](../reports/sitl-091/README.md) · [弹射至自动上锁全程](../reports/sitl-091/kestrel-e-full.mp4) · [着陆特写](../reports/sitl-091/kestrel-e-landing.mp4)

本试验使用 Linux、Python 3.12、JSBSim 1.3.3、pymavlink、pyulog 和 NumPy。先构建带 simulator_mavlink 和固定翼模块的 PX4 v1.18.0 SITL 及项目的 Rust HIL 动态库。QGroundControl（QGC）需启用本机 UDP 14550 自动连接。使用空闲的 PX4 实例 0 和新目录。只用于本机仿真，请断开真实飞控。以下命令均从仓库根目录运行。

## 从 Studio 启动

在 Linux 上打开 `config/powered.json`，进入[「PX4 联调」](studio.md#px4-联调)，选择 Kestrel-E。填写 PX4 1.18 SITL 构建目录（含 `bin/px4`）和 QGroundControl 可执行文件。也可用 `PX4_BUILD` 和 `QGC_EXECUTABLE` 预填路径。使用 `FLIGHT_SIM_PYTHON` 选择已安装下列依赖的 Python 环境。「物理参数工作台 → 试飞任务」保留同一个托管启动入口。

检查环境通过后点击「保存并启动 PX4 + QGC」，或选择「已有 QGC」并仅启动本次仿真和 PX4。Studio 在项目旁的 `logs/powered/<运行编号>/` 下生成 `Kestrel-E.plan`，可直接复制计划路径。QGC 显示 Ready 后，在 Plan 中打开本次生成的 **8 项**计划。检查 Home、向东的起飞段、右盘旋和自东向西的最后进近，上传后确认 `MISSION_ACK=ACCEPTED`，返回 Fly，长按 **Start Mission**。任务等待上限为 240 秒，Studio 和启用 `--debug-control` 的命令行使用仿真时钟，暂停不计入。

只有 PX4 已解锁、处于 `AUTO.MISSION`、当前序号为 0 且回读任务匹配，滑轨才开始计时。落地、滑停及自动上锁后，仿真继续记录 4 秒，保存轨迹和 PX4 ULog，随后关闭本次启动的进程并生成 `metrics.json`。运行中可点击「停止联调」。已有 QGC 保持运行。工作台的普通「保存并启动」是[单独的动力试验](powered.md)，只飞到盘旋结束。

## 默认任务 `landing`

配置为 `config/powered.json` 的单机无风 Kestrel-E。Saanich 原点为 48.55614° N、123.38194° W，地面 19.11 m MSL。下表为相对原点的局部米数，南向为负北距。PX4 Home 设在锁止时的重心，海拔 20.16 m。场地上方 60 m 对应相对 Home **58.95 m**，草带地面对应 **−1.05 m**。飞控的估计值可有小量偏差。

| PX4 序号 | MAVLink 命令 | 北 / 东（m） | 相对 Home（m） |
|---:|---|---:|---:|
| 0 | TAKEOFF (22) | 0 / 330 | 58.95 |
| 1 | WAYPOINT (16) | 0 / 580 | 58.95 |
| 2 | LOITER_TIME (19) | −90 / 600 | 58.95 |
| 3 | WAYPOINT | −250 / 950 | 58.95 |
| 4 | WAYPOINT | −250 / 1160 | 58.95 |
| 5 | WAYPOINT | −80 / 1160 | 58.95 |
| 6 | WAYPOINT | −80 / 935 | 58.95 |
| 7 | LAND (21) | −80 / 185 | −1.05 |

起飞、巡航和着陆空速设定分别为 18、19 和 15.5 m/s。第 2 项参数为 `[32, 1, 90, 1]`，顺时针盘旋 32 秒后沿切线退出。因入圆和对准下一段需要时间，实际累计航向变化可超过 360°；不足一圈会报错。最后 750 m 为直线进近，LAND 点为下滑线瞄准点，首次接地位置由 PX4 拉平和 JSBSim 运动决定。工作台沿用保存的机体、气动参数和目标高度，表内数值与验收仅适用于默认预设。

**接地模型。** 这条航线启用 JSBSim `STRUCTURE` 接触点：机腹 4 点、机尾 1 点和左右翼尖各 1 点。弹簧刚度 3000 N/m、阻尼 75 N·s/m、静/动摩擦系数 0.55/0.38，均为模拟干草地的假设值。地面取发射场水平面，未模拟土壤形变、桨叶碰撞或实景障碍物。无测距仪，PX4 使用给定着陆高度；电动机允许零怠速和零最小油门。回放中低空停桨后的水平桨位只作示意。

`flight.csv` 的 `on_ground` 取自 JSBSim 实际接触标记，`armed` 取自 HIL 回包。必须沿西向接地，接地前下沉速度不超过 2 m/s，接地速度不超过 22 m/s，横滚和俯仰绝对值分别不超过 8° 和 18°。拒绝翼尖触地、接地后重心离开草带（东 0–250 m、南 50–110 m）、提前上锁或再次解锁。滑停要求持续接地且三维速度小于 0.1 m/s，上锁前至少稳定 0.5 秒。`fw_metrics.py` 再从 CSV 和 ULog 分别核对拉平、接触、稳定停止、PX4 着陆判定、任务完成和着陆上锁（原因码 6）。这些条件仅用于此模拟试验。

## 命令行回归

```sh
python -m pip install -r python/requirements-fw-sitl.txt
cargo build --release --locked -p kestrel-wing-hil
export PX4_BUILD=/path/to/PX4-Autopilot/build/px4_sitl_default
python tools/kestrel.py sitl kestrel-e --home-from config/powered.json --route landing \
  --qgc /path/to/QGroundControl --out logs/fw-landing
python python/fw_metrics.py logs/fw-landing/flight
python -m unittest discover -s python -p 'test_*sitl*.py'
```

- 启动器在独立目录复制 PX4 启动配置，选择单 IMU、1032 弹射机型。QGC 导入 `logs/fw-landing/flight/Kestrel-E.plan`。本机 UDP 14540/14580 负责回读，PX4 负责预飞检查和解锁。请勿并发上传另一条任务。成功后在运行目录查看 `metrics.json`；Studio 日志可将含 `release.json` 的目录传给 `fw_metrics.py`。
- 用 `--external-qgc` 保留已有地面站，由 QGC 手动上传与启动。隔离的 SITL 回归须显式加 `--headless` 才会自动上传任务并请求启动。未指定模式时默认只检查环境，设置了 `QGC_EXECUTABLE` 时默认托管 QGC。诊断模式禁止该自动路径。默认同样执行 `landing`。如需复现旧的 3 项盘旋，显式传 `--route local`、`--route east` 或 `--route north`，QGC 飞一圈、脚本飞两圈，随后结束。可直接运行 `python python/fw_sitl.py "$PX4_BUILD" logs/fw-local --route local`。
- TCP 4560 发送 250 Hz HIL_SENSOR 和 10 Hz HIL_GPS。惯性测量用 NED 速度差分、重力补偿与机体系旋转计算。磁场、标准大气和空速管使用简化模型。种子 84 的高斯噪声用于避免锁止期传感器读数恒定。GPS 无随机漂移。Rust HIL 桥可按 PX4 请求平均发送 200 Hz HIL_STATE_QUATERNION。从首次已解锁回包到上锁后记录结束，每一步都等待同一帧的回包。超过 24 ms 则在原帧多等最多 2 秒，仍无匹配回包时停止并报错。
- 电机、舵面直接取自 PX4 HIL_ACTUATOR_CONTROLS。滑轨约束期间禁用推力，离轨后由原有执行器模型和 JSBSim 积分。`controls.csv` 的原始命令用于下一积分区间，首个 `sensor_us` 对应轨迹的零秒。`flight.csv` 的 `act0–3` 为执行器状态，旧盘旋航线的 `armed` 仍表示滑轨释放。启用 `KESTREL_TIMING=1` 保存 `wing_hil.csv`。验证电机源时间戳需要[带补丁的 PX4](../reports/sitl-091/README.md)，普通发布时钟只能核对回包。`--pace` 为直接调用脚本时的节拍倍率。
- 参考日志为 tecs_status、fixed_wing_lateral_guidance_status、launch_detection_status 和 position_setpoint_triplet。1.18 的横向控制使用 lib/npfg/DirectionalGuidance。以收到 MISSION_CURRENT=2 前一个积分点作为航向累计基准，在展开航向 360° 和 720° 处线性插值。第一圈包括提前转场。第二圈首尾间距衡量同航向重复性。径向误差使用 ULog 的双精度目标圆心，无拟合。高度、航迹与速度均使用 JSBSim 真值。

## 原生回放

```sh
cargo build --locked --bin kestrel-sim
# 可选。依赖 tools/fetch_scene.py 的 rasterio、NumPy、Pillow
python tools/fetch_orbit.py
KESTREL_RAIL=1 KESTREL_CLEAN=0 KESTREL_REPLAY_CSV="$PWD/logs/fw-landing/flight/flight.csv" \
KESTREL_SIM_CONFIG="$PWD/logs/fw-landing/powered.json" target/debug/kestrel-sim
```

空格播放，`H` 显隐仪表，`J` 自动切镜，`R` 轨侧，`F` 尾追，`U` 侧前。接地后 HUD 显示 `GROUND`，上锁后显示 `DISARMED`。以下例子用本次日志的接地时间截取前 8 秒至后 10 秒，以 1 倍速导出 25 fps 原生视频。需要 FFmpeg，输出路径必须尚不存在，区间须落在该次日志内。

```sh
START=$(python -c 'import json; print(json.load(open("logs/fw-landing/metrics.json"))["landing"]["touchdown_s"]-8)')
KESTREL_RAIL=1 KESTREL_RAIL_CAMERA=front KESTREL_CLEAN=0 KESTREL_RESOLUTION=1280x720 \
  python tools/native_video.py logs/fw-landing/landing.mp4 --binary target/debug/kestrel-sim \
  --config logs/fw-landing/powered.json --replay logs/fw-landing/flight/flight.csv \
  --start "$START" --seconds 18 --speed 1 --fps 25
```

Saanich 场景使用与试飞原点一致的东、南坐标。可选 800 m 局部影像中心在东 600 m、南 90 m。Esri World Imagery z19 原始采样约 0.198 m/px，输出 4096 方纹理。通过多级纹理和边缘混合衔接原图。设置 KESTREL_NO_ORBIT_INSET=1 关闭局部图层。影像和缓存只在本地使用，遵循原有许可，禁止分发原始图层。未增加树木或移动已有定位点。

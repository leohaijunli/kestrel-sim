# v0.8.4 · Kestrel-E 与 PX4 1.18 SITL 联调

[v0.9.0 开发版统一启动器与环境检查](sitl-090.md)

本试验使用 Linux、Python 3.12、JSBSim 1.3.3、pymavlink、pyulog 和 NumPy。先构建带 simulator_mavlink 和固定翼模块的 PX4 v1.18.0 SITL，再启动 QGroundControl，开启本机 UDP 14550 自动连接。使用空闲的 PX4 实例 0 和新目录。只用于仿真。请勿连接真实飞控。

## 从 Studio 启动

在 Linux 上打开 `config/powered.json`，进入「物理参数工作台 → 试飞任务」。填写 PX4 1.18 SITL 构建目录（含 `bin/px4`）和 QGroundControl 可执行文件。也可用 `PX4_BUILD` 和 `QGC_EXECUTABLE` 预填路径。使用 `FLIGHT_SIM_PYTHON` 选择已安装下列依赖的 Python 环境。

点击「保存并启动 PX4 + QGC」。Studio 保存配置并启动联调，在项目 `logs/powered/<运行编号>/` 下生成 `Kestrel-E.plan`，底栏显示实际位置。QGC 显示 Ready 后，在 Plan 中打开并上传该文件，返回 Fly 长按 **Start Mission**。PX4 收到 QGC 命令后开始弹射、爬升、巡航及右盘旋。联调沿用工作台的机体、气动参数和目标高度，空速为 19 m/s，盘旋半径为 90 m。完成一圈后自动保存仿真轨迹和 PX4 ULog，并结束本次启动的 PX4 和 QGC。运行中可点击 Studio 的「停止仿真」。

## 命令行回归

```sh
python -m pip install -r python/requirements-fw-sitl.txt
cargo build --release --locked -p kestrel-wing-hil
python python/fw_sitl.py /path/to/PX4-Autopilot/build/px4_sitl_default logs/fw84
python python/fw_metrics.py logs/fw84 > logs/fw84/metrics.json
python -m unittest discover -s python -p 'test_fw_sitl.py'
```

- 脚本在独立目录复制 PX4 启动配置，选择单 IMU、1032 弹射机型。原始 PX4 文件不变。每次运行启动自己的 PX4，结束后退出。固定使用 config/powered.json 的单机无风 Kestrel-E。航线与飞控参数为专门的 60 m 试验预设，未映射全部 GUI 控件。
- 通过本机 UDP 14540/14580 发送三条 MAVLink 任务项，分别为向东起飞、向东巡航和右盘旋。收到任务 ACK 后请求正常启动任务，PX4 负责预飞检查和解锁。QGC 提供地面站连接及遥测监看。请勿在试验中并发上传另一条任务。测试结束不执行着陆。
- 高度基准为场地基准面。PX4 的 Home 在锁止的重心处，高出基准 1.05 m，因此任务相对高度为 58.95 m。地面站读数还包含状态估计误差。目标空速 19 m/s，起飞段设定 18 m/s。盘旋圆心为东 600 m、南 90 m，顺时针半径 90 m。坐标变换与 HIL GPS 使用同一局部比例。
- TCP 4560 发送 250 Hz HIL_SENSOR 和 10 Hz HIL_GPS。惯性测量用 NED 速度差分、重力补偿与机体系旋转计算。磁场、标准大气和空速管使用简化模型。种子 84 的高斯噪声用于避免锁止期传感器读数恒定。GPS 无随机漂移。v0.9.1 开发版使用 Rust HIL 桥，可按 PX4 请求平均发送 200 Hz HIL_STATE_QUATERNION。
- 电机、舵面直接取自 PX4 HIL_ACTUATOR_CONTROLS。滑轨约束期间禁用推力，离轨后由原有执行器模型和 JSBSim 积分。controls.csv 的原始命令用于下一积分区间。flight.csv 的 act0–3 为执行器状态，armed 沿用原有滑轨解锁语义。飞行期间回包检查使用 PX4 的发布时钟，不能据此断言传感器到混控的内部延迟为零。--pace 为墙钟节拍上限。
- 参考日志为 tecs_status、fixed_wing_lateral_guidance_status、launch_detection_status 和 position_setpoint_triplet。1.18 的横向控制使用 lib/npfg/DirectionalGuidance。以收到 MISSION_CURRENT=2 前一个积分点作为航向累计基准，在展开航向 360° 和 720° 处线性插值。第一圈包括提前转场。第二圈首尾间距衡量同航向重复性。径向误差使用 ULog 的双精度目标圆心，无拟合。高度、航迹与速度均使用 JSBSim 真值。

## 原生回放

```sh
cargo build --locked --bin kestrel-sim
# 可选。依赖 tools/fetch_scene.py 的 rasterio、NumPy、Pillow
python tools/fetch_orbit.py
KESTREL_RAIL=1 KESTREL_CLEAN=1 KESTREL_REPLAY_CSV="$PWD/logs/fw84/flight.csv" \
KESTREL_SIM_CONFIG="$PWD/config/powered.json" KESTREL_FRAMES="$PWD/logs/fw84/frames" \
KESTREL_RESOLUTION=1280x720 KESTREL_START_SEC=0.6 KESTREL_FRAME_STEP=10 \
KESTREL_FRAME_COUNT=6 target/debug/kestrel-sim
```

Saanich 场景使用与试飞原点一致的东、南坐标。可选 800 m 局部影像中心在东 600 m、南 90 m。Esri World Imagery z19 原始采样约 0.198 m/px，输出 4096 方纹理。通过多级纹理和边缘混合衔接原图。设置 KESTREL_NO_ORBIT_INSET=1 关闭局部图层。影像和缓存只在本地使用，遵循原有许可，禁止分发原始图层。未增加树木或移动已有定位点。

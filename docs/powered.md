# v0.8.3 · Kestrel-E 动力固定翼

本项目自带的虚拟电动固定翼用于飞行软件回归。机体和气动参数均为示例，未经风洞或实机标定。它与 v0.8.2 的 minisgs 无动力科目相互独立。

## 启动

安装项目要求的 Rust 与 Python 环境，包括 jsbsim 1.3.3。Windows 双击 Start-Powered.cmd。Linux 在仓库根目录执行以下命令，可用 FLIGHT_SIM_PYTHON 指定含 jsbsim 的解释器。

```sh
cargo build --release --locked -p kestrel-studio -p kestrel-sim --bin kestrel-studio --bin kestrel-sim
target/release/kestrel-studio config/powered.json
```

在「物理参数工作台」修改气动、惯量、推进、舵效和任务。点「保存并启动」，计算结束后原生窗口停在起点。场景加载完按空格，H 显隐仪表，J 自动切镜，R 轨侧，F 尾追，U 侧前，I 轨端。开启归档时，每次试验单独保存到配置目录的 logs/powered/时间戳。工作台的设计点按标准大气和理想协调转弯估算。实际盘旋半径会受滚转跟踪、侧滑及转弯过渡影响。

要在盘旋后继续进近、腹降和滑停，请使用 Linux 上的「保存并启动 PX4 + QGC」，按[固定翼 SITL 说明](fw-sitl.md)上传 8 项计划。该模式的 `armed` 记录 PX4 实际解锁状态，`on_ground` 记录 JSBSim 接触。下文仅描述不连接 PX4 的独立试验。

## 单独运行与导出

```sh
python python/rail.py --config config/powered.json --out logs/powered
KESTREL_FRAMES=logs/powered/frames KESTREL_START_SEC=1.6 KESTREL_FRAME_COUNT=7 KESTREL_FRAME_STEP=10 python python/rail.py --config config/powered.json --out logs/powered --viewer target/release/kestrel-sim
python python/test_powered.py -v
```

## 试验定义

- 固定步长 4 ms。原有滑轨求解器定位轨端时刻。轨上推力为零，离轨后电机和舵机按一阶响应接通。工作台的静推力上限随密度变化，动态上限由输入功率、效率和空速决定。未建模电池耗尽、螺旋桨扭矩或真实转速，桨叶旋转只作示意。
- Python 在每步根据相对气流和机体角速度计算气动力及力矩，按机体前右下坐标施加到 JSBSim，由 JSBSim 积分六自由度状态。升力系数限幅，阻力为零升阻力、诱导阻力、侧滑和操舵附加阻力之和。模型适用于正常飞行，不覆盖深失速或尾旋。
- 专用试飞控制器闭环调节速度、高度、滚转和偏航。仅支持无风、单机、离线计算和原生回放。本版没有运行 PX4 SITL、QGC 或实机。回放用本地东、北坐标及相对发射场高度。盘旋按滚转指令进行，累计航向变化满 360° 即停止，未要求回到指定航点。未执行返航与着陆。
- 高度误差小于 0.7 m 且垂速小于 0.55 m/s 后切入巡航，12 s 后转入右盘旋。release.json 记录控制切换时刻。flight.csv 的模式表示刚完成的积分区间，因此新模式的第一行晚一个采样周期。离轨首步按精确剩余时间计算。
- CSV 的 act0 是滤波后的推力比例，act1–3 依次是副翼、升降舵和方向舵的归一化实际偏角，乘配置中的 throw_deg 得度数。正方向依次对应右滚、抬头、右偏。thrust_n、alpha_deg、beta_deg、cl、cd 是该步施加的力和所用气动状态。armed 表示锁止已释放。alt_rel_m 是相对发射基准面的高度。

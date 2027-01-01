# v0.8.1–0.8.2 固定翼虚拟试验场

在仓库根目录运行。依赖 Rust、Python 3.10+ 和含 minisgs 数据的 jsbsim 1.3.3。Windows 可用 Start-Rail.cmd，或执行下列命令。在 Windows 将最后一项换成 target/release/kestrel-sim.exe。若设置了 CARGO_TARGET_DIR，请使用相应目录。

```sh
cargo build --locked --release --bin kestrel-sim
python python/rail.py --viewer target/release/kestrel-sim
```

脚本先计算一次完整的开环试验，再将 logs/rail/flight.csv 交给原生渲染器。离轨交接状态在 logs/rail/release.json。仅计算时省略 --viewer。用 --config 选择 config/rail.json 的副本，用 --out 分开保存各次结果。配置中的 rail 是试验脚本专用字段。直接把 JSON 交给旧版通用 HIL 入口会绕过滑轨。

场景载入后按空格开始或暂停，Home 回到起点，L 循环。H 显隐仪表，J 自动切换，K 滑轨全景，B 机头视角，R 轨侧跟踪，I 固定轨端，F 尾追，U 侧前跟飞，O 回收场俯瞰。J 模式包含一次回收区切镜，飞机继续沿原航向滑翔。逐帧导出时，`KESTREL_RAIL_CAMERA` 可选 `exit`、`chase` 或 `front` 锁定机位。默认显示 HUD，设 `KESTREL_CLEAN=1` 可清屏。

## 场地与模型范围

- Saanich 的农田为背景。虚拟设施包括朝正东的滑轨、支架、滑车和独立的 250 × 60 m 腹降草带。草带相对原点东向 0–250 m、南向 50–110 m，带侧边标志、阈值线与中线。现有树木点位不变。场地已根据目录做局部净空检查，不代表实地航测。默认开启地表细节。无本地 Esri 影像时使用随包 Sentinel 中心瓦片。
- 试验机为约 2.44 m 翼展的无动力滑翔机。外形为示意模型。minisgs 原 XML 翼面积 42.23 ft²，临时副本按翼展 8 ft 乘平均弦长 0.5682 ft 估算为 4.5456 ft²。未标定，也未改动安装目录。这个模型不能代替具体实机验证。
- 在轨阶段约束其余五个自由度。飞机与滑车总质量沿轨受恒定驱动、重力分量、等效摩擦及速度平方阻力作用。无风。支持零阻力分支和驱动力不足时拒绝发射。未建模轨道柔性、滑车制动冲击和在轨升力对摩擦的影响。
- 锁止、沿轨和自由滑翔分别记作 LOCKED、RAIL 和 GLIDE。以解析解求首次到达轨端的时刻，传递姿态、速度、位置与零角速率，离轨后取消全部轨道约束，使用 JSBSim 六自由度积分。第一步只推进到下一个采样时刻，之后每步 4 ms。滑车停在末端。日志中的 armed 字段仅表示已释放。
- 该科目只验证弹射和最初约 5 s 的自由滑翔，地面参考为发射场基准平面。无动力滑翔不含接地模型。带 PX4 的动力机草带腹降见 [Kestrel-E SITL](fw-sitl.md)。场地与动力学假设只适用于虚拟验证。

## 回归与原生导出

```sh
python python/test_rail.py -v
cargo test --locked --bin kestrel-sim
KESTREL_FRAMES=logs/rail/shots KESTREL_START_SEC=0.4 KESTREL_FRAME_COUNT=7 KESTREL_FRAME_STEP=0.6 python python/rail.py --viewer target/release/kestrel-sim
KESTREL_RAIL_CAMERA=exit KESTREL_FRAMES=logs/rail/exit KESTREL_START_SEC=1.808 KESTREL_FRAME_COUNT=3 KESTREL_FRAME_STEP=0.04 python python/rail.py --viewer target/release/kestrel-sim
```

导出的时间范围必须在轨迹内。时间按 250 Hz 对齐，离轨瞬间以 release.json 为准。数值连续性只检查模型之间的状态交接。

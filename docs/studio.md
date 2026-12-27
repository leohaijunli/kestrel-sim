# KestrelSim Studio 使用说明

在仓库根目录运行以下命令。使用与主项目相同的 Rust stable 工具链。Linux 桌面需安装 Noto Sans CJK SC 字体，Windows 使用微软雅黑，macOS 使用苹方。

```sh
cargo build --locked -p kestrel-sim --bins
cargo run --locked -p kestrel-studio -- config/kestrel_sim.json
```

仅编辑配置时可跳过第一条命令。Studio 使用 Iced 和软件渲染，不依赖 Bevy、浏览器或 Python。实际飞行仍需按主文档准备 JSBSim Python 环境。发布构建请给两条命令都加上 `--release`，以便启动器在同目录找到仿真程序。

## 配置与启动

1. 命令行第一个参数选择已有项目。省略时依次使用 `KESTREL_SIM_CONFIG` 和仓库默认 JSON。启动时要求项目通过共享配置校验。
2. 右侧按编号选择飞行器。初始位置采用北、东、下坐标，因此向上 10 米对应下向位置 −10。外观模型和 JSBSim 动力学模型分别设置。
3. 仿真设置中的步长以秒为单位。频率由步长换算。分辨率、MSAA、阴影、无头模式仅影响本次工作台会话，不写入场景 JSON。
4. 在通信页设置 HIL TCP 时填写 JSON 对象，例如 `{"bind":"127.0.0.1:4560"}`。清空可关闭 TCP。通道索引示例为 `[0,1,2,3]`。JSBSim 初始化属性使用 JSON 对象。
5. “撤销全部”清空所有飞行器的待保存编辑。“保存并启动”会写入所选文件。检查通过仅表示配置格式与取值符合当前 Rust 规则，模型文件、运行环境与端口仍需在启动时验证。
6. “停止仿真”关闭启动器持有的控制管道。关闭工作台也会请求子进程退出。无头模式使用实时节拍。运行中保存的参数在下次启动时生效。

## 模型和界面范围

示例使用 `visual_model = "tarot650"` 和 F450 动力学。外观来自 CrazyS 的 Tarot 650，电机对角距已调整为 650 mm，无法确认具体为 Iron Man 版本。旧项目省略该字段时继续显示 Iris。两种外观均为四旋翼，固定翼场景暂未配套专用外观。详情见[模型来源和处理记录](../THIRD_PARTY_LICENSES.md)。

工作台预览通过 CPU 从编译时嵌入的 STL 生成静态正交图。替换模型后请重新构建。飞行界面由 Bevy 加载磁盘 STL 并另外绘制旋翼。旧版 Web 控制台仍提供环境安装、日志与数据监测。

## 验证

```sh
cargo test --locked -p kestrel-config -p kestrel-studio
cargo check --locked -p kestrel-sim --all-targets
python tools/config_gui.py --check config/kestrel_sim.json
```

### Terrain and camera

For the bundled Saanich site run `python tools/fetch_scene.py --imagery-only --zoom 18 --albedo-px 7570` before launching. Set KESTREL_BASE_DEM=1 to compare against Copernicus. HRDEM covers 92.15% of samples. The terrain affects visuals only. Use 2/3 for chase/wide views, C for orbit, H for a clean frame and T for the trail.

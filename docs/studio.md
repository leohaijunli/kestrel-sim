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

工作台预览通过 CPU 从编译时嵌入的 STL 生成静态正交图。在机型页先选择源文件单位，再拖入二进制或 ASCII STL。导入的静态网格保存在项目的 models 子目录，使用 X 向前、Y 向左、Z 向上的坐标。重新拖放即可更新，不会修改动力学或为外部网格添加桨叶。飞行界面由 Bevy 加载磁盘 STL 并另外绘制旋翼。旧版 Web 控制台仍提供环境安装、日志与数据监测。

## 验证

```sh
cargo test --locked -p kestrel-config -p kestrel-studio
cargo check --locked -p kestrel-sim --all-targets
python tools/config_gui.py --check config/kestrel_sim.json
```

### Terrain and camera

For the bundled Saanich site run `python tools/fetch_scene.py --imagery-only --zoom 18 --albedo-px 7570` before launching. Set KESTREL_BASE_DEM=1 to compare against Copernicus. HRDEM covers 92.15% of samples. The terrain affects visuals only. Use 2/3 for chase/wide views, C for orbit, H for a clean frame and T for the trail.

## 记录和回放

Studio 默认在项目旁的 logs/项目名/时间戳 下记录配置、外部机体模型和 flight.csv。关闭记录选项后沿用原 log_csv 配置。在「飞行记录与回放」选择记录，空格暂停，左右键跳转 5 秒，Home 回到开头。只读取存档，不启动 JSBSim 和 MAVLink。位置按采样间隔线性插值，姿态作四元数球面插值，离散状态在采样点切换。

在「摄像机」编辑当前镜头。回放和 MP4 导出使用归档中的天气与当前项目的镜头草稿。F1 至 F6 依次为尾追、迎拍、侧拍、斜俯、正俯和环绕，F7 按飞行时间每 8 秒换镜，F8 自定义跟拍，F9 固定位置跟踪飞机，F10 固定位置和朝向。位置以场景原点为准，高度不随地形变化。首架飞机为镜头目标。

需安装 FFmpeg，输出文件不可已存在。以下命令在仓库根目录执行。

```sh
python tools/native_video.py demo.mp4 --binary target/release/kestrel-sim --config recording/config.json --replay recording/flight.csv --start 20 --seconds 30 --speed 1 --fps 30 --shot auto --clean
```

## 天气与模型

气压和温度以海平面为基准。阵风是沿北向的 12 秒正弦信号，湍流采用指定种子的三轴相关噪声。能见度控制雾衰减，降雨控制屏幕雨线。降水不改变机体载荷。记录中保留参数，回放不重新计算动力学。

JSBSim 初始化属性页可查询已安装模型的属性目录，选择可写项后写入草稿，保存并重启后应用。基准值来自独立加载的模型，不是飞行中的遥测值。飞行控制页可搜索内置控制器参数并恢复单项默认值，不修改外部 PX4 固件。

中断恢复仅支持从已记录 CSV 渲染的帧。首次导出指定 `--frames frames/movie1`，中断后用相同参数加 `--resume`。渲染器完成 PNG 写入后才发布帧号。工具核对可执行文件、配置、CSV、时间设置和镜头选项。场景纹理和外部模型需保持不变。若编码阶段中断，改用新的输出文件名。

## 多机位导演

在「飞行记录与回放」选择已录制的航次，再打开「多机位导演」。四个机位独立保存名称、焦距对应的垂直视场角、姿态和位置。「从主镜头复制」只改选中的机位。保存项目会持久化四组预设和时间轴。

- 点击「四画面预览」同步显示四路 640×360 原生相机。G 在四画面和节目画面之间切换，单击监看画面临时选中该路，Enter 返回自动切镜。F1 至 F10 仍可临时使用独立机位。
- 时间轴使用从飞行起点算起的绝对秒数。选择机位，输入秒数，点击「切至 CAM」。相同时间覆盖，首个镜头固定从 0 秒开始。点击已添加的时间可将回放起点设到该处。Box60 模板按示例时长安排，使用前可根据实际记录调整。
- 勾选「按时间轴播放和导出」后输出单路全分辨率成片。监看窗口的临时切换不会改写切镜表。可勾选「隐藏 HUD」输出净画面。命令行显式传入 `--shot` 时优先使用指定镜头。每段为硬切。

## 日照、湿地与植被

天气页的太阳方位从正北顺时针计算，太阳高度以地平线为 0°，支持 1 至 90°。太阳位置、光源方向和阴影使用相同的坐标变换。云量影响天空和光照，降雨改变地表颜色和粗糙度。视觉降雨不会改变旋翼载荷。草地按 24 m 网格分组，在 65 至 105 m 内淡出。建筑和草地布置仅针对内置的 Saanich 地形。

视频可选 3840×2160，实际尺寸受显示设备、系统缩放和 GPU 限制。建议先试短片段。原生回归截图使用 Linux 软件 Vulkan 设备，采用 4096 像素影像、同一份 60 m 航线轨迹、第 48 秒同一尾追镜头。晴天、低太阳高度和降雨渲染仅用于同一轨迹下的视觉对比。

固定跟踪可勾选「自动变焦」，保持相机位置不动，以目标距离计算约 3 米高的竖向构图。自动视场角在 1.25° 和用户指定的广角上限之间。内置导演第三机位默认开启此功能。固定朝向和其他跟拍预设不受影响。

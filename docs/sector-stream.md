# Saanich 分块地景与 Kestrel-E 越界试验

## 操作

安装依赖，使用包含 Saanich 基础地形、影像、树位与远景的原生渲染器。Python 解释器可用 FLIGHT_SIM_PYTHON 指定。

```sh
python -m pip install Pillow numpy scipy rasterio shapely mapbox-earcut
cargo build --locked --bin kestrel-sim
```

默认离线。按 N 或设置 KESTREL_STREAM=1 开启网络与缓存读取，按 M 查看旧边界、Z19 图层和外圈驻留块数。关闭后保留已显示的块，在途请求可能写完缓存。在线模式会将请求的影像行列号和高程文件字节范围发送给对应数据服务。请遵守影像提供方的许可。缓存位于 assets/_cache/sector1，限本地使用，禁止打包分发影像或原始扫描模型。

- 原点 48.55614° N、123.38194° W。中心 ±1500 m 使用既有数据与按需 Z19，外圈为 600 m 的方格，中心对齐 600 m 整数倍，最外侧 ±4500 m。相机任一轴超出试验区后退回远景。该区域依赖加拿大指定数据集覆盖。飞行高度、飞控和碰撞模型不读取新网格。
- 按相机位置排序，满足两轴距块中心均不超过 740 m 的外圈块才参与加载。最多同时驻留 9 块。后台一次装配一块，完整后再替换对应范围的远景。离开窗口时释放模型和纹理。磁盘缓存不会自动删除。断网或缺失时保留原有远景，60 s 后可重试。固定帧导出等待请求结束，窗口不变时不反复重试失败块。
- NRCan 2018 1 m DSM、DTM 使用 HTTP Range 读取 Cloud Optimized GeoTIFF 所需行段。源 EPSG:3979 投影到与试验场一致的局部米制网格。网格水平坐标向东、向南为正。树冠记录使用东、北坐标。地形抽样间距 4 m，高度相对于场地 19.11 m。无高程的点以既有 Copernicus 60 m 网格双线性插值，整块缺测时跳过。基础地形缺测点采用同一网格。两种数据的分辨率、测绘年代和垂直基准可能有差异。
- DSM 减 DTM 的局部峰值生成树冠。裁剪使用半开区间，72 m 外扩用于边缘滤波及屋顶排除。未检测到树冠的位置不种树。Microsoft Canada 021230000 区域压缩包按发布版本校验 SHA-256，下载后仅提取对应轮廓。按质心确定唯一所属块。高度取轮廓内相对高度的第 65 百分位，异常时才用来源估高。屋顶和窗为示意。Z18 影像源约 0.395 m/像素，拼接后重采样至 2048 × 2048。详见 [许可和来源](../THIRD_PARTY_LICENSES.md)。
- 预热可运行 `python tools/stream_sector.py 600 -1800`。工具针对固定的 NRCan BigTIFF 目录布局，源格式改变需要重新核查。外圈只在渲染器具备基础地形时启用。外圈不会补齐旧 1.4 km 树冠圈与 3 km 方形边界之间的空白。

## 验证

参考 [PX4 联调说明](fw-sitl.md) 准备 PX4 1.18、QGC、JSBSim 和本地 SITL 环境。仅限仿真。v0.9.1 默认路线为 `landing`；用 `--route local` 复现原盘旋任务。east 盘旋圆心在东 1800 m、南 90 m，north 在东 600 m、北 1800 m。两条越界任务结束后退出仿真，不含着陆。下列指令在仓库根目录执行。

```sh
python python/fw_sitl.py "$PX4_BUILD" logs/north --route north
python tools/check_sector_flight.py logs/north/flight.csv
KESTREL_STREAM=1 KESTREL_RAIL=1 KESTREL_SIM_CONFIG=config/powered.json \
 KESTREL_REPLAY_CSV=logs/north/flight.csv KESTREL_CLEAN=0 \
 KESTREL_START_SEC=104 KESTREL_FRAME_STEP=10 KESTREL_FRAME_COUNT=4 \
 KESTREL_RESOLUTION=1280x720 KESTREL_FRAMES=logs/north/frames target/debug/kestrel-sim
python -m unittest discover -s tools -p 'test_stream*.py'
python -m unittest discover -s python -p 'test_fw_sitl.py'
cargo test --locked --bin kestrel-sim
```

本次北线第 99.708 s 越界，至第 175.764 s 结束。两圈盘旋均在旧地形以北。60 m 是场地相对高度。同步复核航迹经过位置的 1 m DSM 时，109.056–109.264 s 的 53 个参考点低于表面，最小差值 −1.86 m。这里只比较机体参考点与最近栅格，未考虑翼展、栅格年代误差或真实碰撞。不能作为航线净空合格的证明。

## 低空渲染选项

- 开启 N 后，外圈优先读取已缓存的 `rgb19.jpg`，读取失败则使用 `rgb.jpg`。在启动进程前设置 `KESTREL_SECTOR_Z19=1` 可在加载每个新块时请求 Z19。默认只自动请求 Z18。Z19 的源像素间距约为 0.20 m，重采样为 4096 × 4096，实际清晰度取决于影像源。一次需要约 150–170 张瓦片，每块的 RGBA 纹理含 mipmap 约占 85 MiB，Z18 约占 21 MiB。网络慢时建议只预热航线附近的块，避免延迟首次载入。
- 海面根据场地海平面高程和影像颜色估计，在基础区、外圈及远景采用一致的视角着色。低洼海滩、潮间带或低于海平面的非水域仍可能误判。这是视觉近似，不含水动力学或真实海浪模拟。
- 地面纹理按像素投影足迹过滤，用受限局部对比度提高田块可读性。建筑加载 4 组共享砖墙和瓦片纹理及法线图。窗格、门、窗台和材料根据轮廓及高度派生，未逐栋实测。未修改建筑定位和树木目录。
- 本轮北线测试预热 4 块 Z19，其他区域继续使用 Z18。下面是 Linux 示例，Windows PowerShell 中可先设置 `$env:KESTREL_SECTOR_Z19="1"`，预热后用 `Remove-Item Env:KESTREL_SECTOR_Z19` 恢复默认下载等级。

```sh
KESTREL_SECTOR_Z19=1 python tools/stream_sector.py 600 -1800
KESTREL_SECTOR_Z19=1 python tools/stream_sector.py 600 -2400
KESTREL_SECTOR_Z19=1 python tools/stream_sector.py 0 -1800
KESTREL_SECTOR_Z19=1 python tools/stream_sector.py 1200 -1800
```

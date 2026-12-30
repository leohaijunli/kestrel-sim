# v0.8.5 · Saanich 地景与覆盖边界

## 操作

- M 显示或隐藏地理数据边界。橙色表示旧树位目录的 600 m 半径，青色表示 1.4 km 裁剪范围内 LiDAR 地表和地面高程同时有效的边界，绿色表示 Z19 影像范围。边界只用于观察，不参与飞控、碰撞或航线约束。默认关闭，可用 KESTREL_BOUNDS=1 开启。
- N 开启或暂停按需下载，也可用 KESTREL_STREAM=1 启动。默认离线。在线模式会向 Esri 请求相机附近的影像瓦片，需安装 Python 3 和 Pillow，可用 FLIGHT_SIM_PYTHON 指定解释器。关掉下载后，已驻留图块继续显示，已发出的请求可能写完本地缓存。
- 相机在固定 800 m 高清图层中心的任一水平轴偏移达到 290 m 后，允许预取 Z19 的 400 m 方形图块。固定图层缺失时从当前位置开始。新图块中心按 200 m 网格对齐，离开驻留图块中心 128 m 后请求下一块。后台仅一个拼接任务，最多四个并行 HTTP 请求。使用 assets/_cache，完整图块原子写入，过期结果不替换当前视图。失败时保留原影像，同一失败位置等 60 秒后重试。图块边缘渐变，墙标示数据外框而非全权重区域。
- 仅在 Saanich 原点、3 km 地形方块内使用。远方仍用原有 Sentinel 和 DEM。此版不会随飞行下载新的三维高程、树位或建筑，影像也不提供碰撞数据。扫描资产需自行取得许可，缺失时沿用本地模型。请勿提交影像缓存和 Megascans 原始资产。

## 生成与验证

原点 48.55614° N、123.38194° W。DSM 和 DTM 使用 NRCan 2018 年 BC Vancouver Island Sunshine Coast 1 m HRDEM，源 EPSG:3979。通过双线性重采样转换为与地形相同的 EPSG:3857 原点局部米制网格，乘原点纬度余弦。平面 X 向东，树冠第二坐标向北，建筑和边界第二坐标向南。树根和建筑基底相对 19.11 m 发射基准。参考数据及许可见 THIRD_PARTY_LICENSES.md。

保留原始 665 个定位点。新增数据仅取 600–1400 m 环带。DSM − DTM 经高斯平滑后在 9 × 9 窗内找局部最高点，使用未平滑高度 4–55 m，剔除缺测邻域、孤立点、平整屋顶和距识别建筑过近的候选。三维位置不使用随机数。树种和冠幅为示意，林冠峰值与树干实测位置可能不同。边界按联合有效栅格提取，简化容差 1.5 m。墙内不保证每棵树都可识别。

建筑来自 Microsoft 影像识别轮廓，避免在原有西侧农场模型位置重复生成。屋高使用轮廓内相对高度第 65 百分位，异常值改用来源估高，二者均缺失时跳过。四边形凸轮廓按长轴加屋脊，其他轮廓使用三角剖分。墙、窗、屋脊和配色是示意，数据年代差异可能造成建筑或树冠与底图错位。

高精度实例按主摄像机三维距离排序，170 m 内按可用树型选取最多 24 个，已显示实例享有 16 m 保留余量。首次接近才请求共享 Aspen 和 Willow 资产，驻留后复用。中景模型进入和退出阈值分别为 370 和 410 m，更远使用共用简化网格。切换使用同一根部平移，远景只近似树冠形状。

```sh
python -m pip install numpy scipy Pillow rasterio shapely mapbox-earcut
python tools/saanich_survey.py dsm.tif dtm.tif canada-021230000.csv.gz
python tools/test_stream_patch.py -v
cargo test --locked --bin kestrel-sim
cargo build --locked --bin kestrel-sim
```

重建需先生成 assets/terrain/terrain_surface.png 和 terrain_meta.json。可直接使用仓库已生成的外圈数据。NRCan 文件地址前缀为 https://canelevation-dem.s3.ca-central-1.amazonaws.com/hrdem-lidar/BC-Vancouver_Island_Sunshine_Coast_2018-1m- ，后接 dsm.tif 或 dtm.tif。可用覆盖试验场的地理参考裁剪图。Microsoft 文件见 [索引](https://minedbuildings.z5.web.core.windows.net/global-buildings/dataset-links.csv)，Canada 021230000，2026-02-23，SHA256 1edbb5991a77d807b165659817993331fdca97cecce6ff07580ac03fe0db992c。

固定翼回放参见 [v0.8.4](fw-sitl.md)，以同一 flight.csv 设置 KESTREL_START_SEC=40.6、KESTREL_FRAME_STEP=10、KESTREL_FRAME_COUNT=3。X500 回归使用 VV033/pool/logs/x500_gps.csv，16 s、6 m 跟拍、无 HUD，日志原点与地景不同，按相对位置回放。以上画面不用于真实导航。

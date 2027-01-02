# 04 · KestrelSim Studio

Studio 是桌面工程入口。安装桌面版或构建源码后，可用以下命令打开项目或监测 CSV。

```sh
cargo build --release --locked -p kestrel-studio -p kestrel-sim --bins
python tools/kestrel.py config-gui config/box60.json
python tools/kestrel.py monitor logs/kestrel_sim.csv --live
```

## 操作入口

| 任务 | Studio 入口 |
| --- | --- |
| 打开项目、重新载入、保存、导出 JSON | 文件 |
| 新增、复制、删除飞行器 | 项目概览 |
| 检查依赖、配置源码环境 | 仿真 → 本机环境检查 |
| 查看 CSV 航迹、实时曲线、分机统计 | 视图 → CSV 监测 |
| 归档回放、四旋翼开环对比、单飞报告 | 飞行记录与回放 |

曲线支持滚轮缩放、左键拖动、悬停读数和右键复位。完整流程见 [Studio 使用说明](../studio.md)。

## 兼容入口

直接运行 `tools/config_gui.py` 和 `monitor/monitor_gui.py` 也会打开 Studio。原 HTTP 监听参数已停用。配置脚本的 `--check` 仍只校验并退出。监测脚本显式指定 `--out` 或 `--no-open` 时只写离线报告，不启动浏览器。

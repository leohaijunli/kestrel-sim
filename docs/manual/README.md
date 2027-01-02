# KestrelSim 使用手册

**v1.0 Alpha · 预发布预览** · [English manual](en/README.md) · [Studio 操作指南](../studio.md) · [Gazebo 对照试验](../../reports/kestrel-e-return/README.zh.md)

本手册按主题拆分到多个文件，由本入口文件统一管理。主题速览和项目介绍见仓库根目录的 `README.md`（英文）与 `README.zh.md`（中文）；一切以代码为准，手册与代码不一致时以代码为准并欢迎提 issue 修正。

## 快速上手（30 秒）

```powershell
# 1. 构建（首次请先跑环境检查/一键配置，见 01-getting-started.md）
cargo build --release

# 2. 窗口模式：默认配置自动解锁起飞，飞完绕圈+扫掠+返航降落全程
.\target\release\kestrel-sim.exe

# 3. 或无头冒烟验证（90 秒仿真）
python tools/smoke_test.py --config config/kestrel_sim.json --duration 90

# 4. 打开 Studio 图形化配置与启动
cargo build --release --locked -p kestrel-studio
python tools/kestrel.py config-gui
```

## 章节目录

| 文件 | 内容 | 适合 |
| --- | --- | --- |
| [01-getting-started.md](01-getting-started.md) | 环境要求、构建、首次运行、无头冒烟、常见问题 | 第一次用 KestrelSim |
| [02-configuration.md](02-configuration.md) | 配置文件加载规则、全部字段、环境变量、校验规则 | 改任何参数之前 |
| [03-custom-jsbsim-model.md](03-custom-jsbsim-model.md) | 换 JSBSim 动力学模型与可视 STL 模型 | 自定义机型 |
| [04-web-console.md](04-web-console.md) | Studio、项目文件、多机管理和交互曲线 | 用图形界面配置/启动/监控 |
| [05-direct-mode.md](05-direct-mode.md) | 内置自驾仪模式、演示任务、PX4 参数对照、Rhai 脚本覆盖 | 不连外部飞控飞行 |
| [06-hil-px4.md](06-hil-px4.md) | HIL 协议与编码、与 PX4 SITL 配对、实测案例 | 外部飞控 / PX4 联调 |
| [07-headless-tools-monitoring.md](07-headless-tools-monitoring.md) | 无头运行器、冒烟测试、统一 CLI 入口、数据监测与报告、环境检查 CLI | 脚本化与回归测试 |

## 阅读路径建议

- **只想先飞一次**：[01](01-getting-started.md) → 运行窗口版（默认配置自动飞完整演示任务，无需任何外部程序）。
- **想换个模型**：[02](02-configuration.md) → [03](03-custom-jsbsim-model.md)；图形化操作走 [04](04-web-console.md) 的编辑器。
- **想接 PX4**：[06](06-hil-px4.md)（含 2026-12-21 的 SITL 连接实测结论）。
- **想做回归/自动化**：[07](07-headless-tools-monitoring.md)。

## 相关文档

- [测试记录（2026-12-21）](../test-report-2026-12-21.md)：DX 补丁 8 项测试、PX4 控制栈回归数据、PX4 SITL HIL 连接飞行结果。
- [第三方许可证](../../THIRD_PARTY_LICENSES.md)：地形影像/高程数据来源与使用限制。
- 仓库根目录 `README.md` / `README.zh.md`：项目速览、快速启动、目录结构、地形与许可声明（配置参考等细节已移入本手册）。

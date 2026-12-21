# 03 · 自定义 JSBSim 模型

*(English version: [en/03-custom-jsbsim-model.md](en/03-custom-jsbsim-model.md))*

每架飞行器由两部分组成：**动力学模型**（JSBSim，在配置里指定）和**可视网格**（STL，从 `assets/aircraft/` 加载）。两者相互独立——网格纯粹是外观，但合理的配置应让两者描述同一架飞行器。

## 动力学模型（`vehicles[].fdm`）

```json
"fdm": {
  "type": "jsbsim",
  "model": "F450",
  "control": "quad_x",
  "root_dir": null,
  "aircraft_path": null,
  "engine_path": null,
  "systems_path": null,
  "start_engines": true,
  "init_properties": { "fcs/throttle-cmd-norm": 0.0 },
  "ground_clearance_m": null
}
```

| 字段 | 说明 |
| --- | --- |
| `model` | JSBSim 飞行器目录名（如 `F450`、`c172p`、`pa28`；Python 包自带约 60 个模型目录可选） |
| `control` | 执行器映射：`quad_x`（4 路电机指令）或 `fixed_wing`（油门 + 副翼/升降舵/方向舵） |
| `root_dir` | 可选，自定义 JSBSim 根目录，替代默认数据根 |
| `aircraft_path` / `engine_path` / `systems_path` | 可选，分别覆盖 `aircraft` / `engine` / `systems` 子目录；任一被设置时按显式路径加载模型（`load_model_with_paths`） |
| `start_engines` | 初始化后启动活塞/喷气发动机（固定翼模型） |
| `init_properties` | 初始化后再设置的一组 JSBSim 属性，如油门怠速 |
| `ground_clearance_m` | 初始状态距地面的最小高度（`quad_x` 默认 0.2 m，`fixed_wing` 默认 1.5 m） |

要使用不在 Python 包默认 JSBSim 数据集里的模型：把你的飞行器目录（含 `<model>.xml` 及其系统/发动机文件）放在磁盘任意位置，让 `aircraft_path` 指向它的父目录，并把 `model` 设为目录名；如需自定义发动机/系统目录，再同时设置 `engine_path` / `systems_path`，省略的项回落到 JSBSim 默认值。

以上所有字段都可以在 Web 控制台（`python tools/config_gui.py`，飞行器编辑器 → **JSBSim FDM** 区）直接配置：`model`（带建议列表的自由文本）、`control` 下拉框、`start_engines`、`ground_clearance_m`、四个可选路径字段（留空 = 包内默认）、以及可增删行的 `init_properties` 编辑器（见 [04](04-web-console.md)）。

## 自定义模型必须满足的接口约定

自定义模型要让内置自驾仪（direct 模式）与 HIL 执行器映射真正驱动起来，必须满足：

- 桥接层驱动的 JSBSim 属性是固定的——模型不暴露这些属性时指令不会有响应：
  - `quad_x` → `fcs/cmdFR_ext_nd`、`fcs/cmdAL_ext_nd`、`fcs/cmdFL_ext_nd`、`fcs/cmdAR_ext_nd`（0..1，顺序为前右/后左/前左/后右，即通道 0..3 分别对应 FR、AL、FL、AR）；
  - `fixed_wing` → `fcs/throttle-cmd-norm`、`fcs/aileron-cmd-norm`、`fcs/elevator-cmd-norm`、`fcs/rudder-cmd-norm`。
- `autopilot` 中 PX4 风格的默认值按原厂 F450 调校，悬停集体油门 `mpc_thr_hover` 为 0.413。换用其他多旋翼时，请实测其悬停油门并据此设置 `mpc_thr_hover`，否则高度控制会漂移；速率/姿态增益可能也需重调。
- `control` 必须与内置自驾仪的飞行器种类一致（以及 HIL 编码默认值）：多旋翼用 `quad_x`，固定翼用 `fixed_wing`。

## 可视网格（STL）

从 `assets/aircraft/iris.stl` 加载（路径为 `src/aircraft.rs` 中的 `AIRCRAFT_STL` 常量；替换该文件，或把常量指向 `assets/` 下自己的 `.stl`）。网格按 Gazebo 坐标系创作——x 前、y 左、z 上、单位米、原点在模型中心——`sync_aircraft_transform` 的变换正是以此坐标系为假设。螺旋桨毂位置在 `spawn_aircraft` 中写死为 iris 布局（x ±0.124 m、y ±0.195 m、z 0.05 m）；若换用尺寸差异很大的机体，需同步调整桨毂位置，否则旋转的桨会脱离电机位置。STL 缺失时回落为占位盒。

注意：可视网格路径目前不在 GUI/配置里，是代码常量；多架飞行器共用同一个网格（配置里没有按飞行器指定网格的字段）。

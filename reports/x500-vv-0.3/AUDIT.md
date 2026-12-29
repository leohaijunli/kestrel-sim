# KestrelSim 代码完整性核查

> 后续更新：本地 c50d852 已恢复 HIL TCP 115 号消息的请求、停止、恢复默认、超频拒绝及检测到断线时的频率清理。下文描述 92eb701 基线。严格同帧等待和其余缺口仍待移植。
基准为 GitHub rebuild/studio-director 的 92eb701。P0.6 源码包 SHA-256 为 467302dedeb18f5864e36faa342dee1665c7860208c9279cf8825b45b3a1e58d。148 个归档文件与 KestrelSim-v07 的已跟踪及非忽略未跟踪文件逐字节一致。对 92eb701 逐路径核验得到 118 相同、17 不同、13 缺失。见 code-audit.csv。另对 8 份历史源码包核查源码文件路径，并抽查其他工作树。未对每个历史文件作功能等价证明。

## 查到的运行逻辑缺口

|优先级|位置|与 P0.6 的差异和风险|
|---|---|---|
|P0|src/sim.rs 的等待循环与 Timing|当前允许晚一拍的单调回包通过，未强制检查 LOCKSTEP 标志。预检阶段缺少有效时间戳触发的同帧等待。解锁后超出 24 ms 预算即可推进，连续八次未命中才停止。旧版记录超期，冻结同一拍最多额外 2 s。当前设置 KESTREL_HOLD_LOCKSTEP 不会启用旧逻辑。|
|P0|src/sim.rs 的连接状态|缺少 P0.6 的解锁中断线立即失败、未解锁断线清空同步状态和真值频率请求。|
|P0|tools/prepare_px4_118.py 及 PX4 补丁|缺少 --stages 和 --lockstep，干净检出无法按原流程准备含执行器源时间和机体 mG 转 NED 加速度的 PX4。此次已准备的本地 PX4 源码通过旧版 lockstep 补丁的反向应用检查，二进制哈希匹配 P0.6 清单。这个能力仍在本机，复现入口未随仓库发布。|
|P1|src/sim.rs 真值调度|未处理 115 号 HIL_STATE_QUATERNION 的间隔请求，默认每 25 步一帧，即 10 Hz。PX4 ULog 飞行窗口内两个真值主题各 2177 样本，中位间距 100 ms。旧版按 5000 µs 请求跨越离散时间边界，平均可达 200 Hz。250 Hz IMU 不受此条影响。|
|P1|src/mavlink_io.rs、crates/config/src/sensor_model.rs、src/sim.rs|通用 GPS 精度米转厘米、速度求航迹角、低速无效值和卫星不足处理未完整带入。通用 HIL_GPS 固定 5 Hz，采样与发布缺少统一的非整数周期边界。此次 X500 使用独立 gz_navsat 路径，uORB 实测 GPS 30 Hz，不应归为通用 5 Hz。|
|P1|src/sim.rs 调度|当前延迟超过 1 ms 就丢弃累计相位。旧版保留理想相位，计划释放最短间隔 3 ms，长暂停重置。当前 scheduler.csv 少了绝对发帧时间列，0.3 从 rust_hil.csv 的发送记录计时。|
|P1|src/fdm/jsbsim.rs 与 python/jsbsim_bridge.py|缺少 Rust 请求和响应缓冲复用、Python readinto/pack_into、批处理校验及相应回归测试。用归档中的双机重置测试运行当前桥接程序通过，未发现协议本身失效。|
|P2|工具|旧版 x500_timing.py 能兼容六列和七列，当前版本对七列输入会解包失败。x500_hil_trace.py 没有 deadline_holds 字段。当前 0.3 工作区已单独复用计时器精度启动器。|

## 13 个路径缺失

- PX4 集成文件为 tools/px4-118-lockstep.patch、tools/px4-118-stages.patch、tools/releaseks.px4board。不同阶段补丁不能叠加。
- 回归测试为 python/test_bridge_protocol.py。
- 分析与验证工具为 tools/x500_pacing.py、tools/x500_schedule.py、tools/x500_source_check.py、tools/x500_stages.py、tools/x500_validation_plan.py。最后一项是多工况试验计划生成器，不能当作已执行的试验。
- 文档为 docs/px4-mavlink-audit.md、docs/x500-p04.md、docs/x500-p06.md、docs/x500-release.md。

## 其他历史工作树

KestrelSim-v06 在 26edd5a 上有五个本地改动，包含未提交的 crates/studio/src/review.rs、航线及高度预览、飞行统计、航段选取和导出进度。当前 src/replay.rs 支持 KESTREL_START_SEC，但没有旧草稿的 KESTREL_END_SEC 和选区循环。该草稿不属于 P0.6。

refactor/iced-studio 还有旧的 src/replay_cache.rs、tools/scene_replay.py 离屏渲染路径。当前有独立的原生回放和视频导出实现。旧版 rain.rs、weather.json、windows.yml 没有同名文件，但当前仍有 HUD 降雨、四套天气预设和 Windows CI，不能按文件名认定功能消失。

## 恢复边界

src/sim.rs 等关键文件的最后修改来自 d2f9086 的 P0 导入。9fd9d2b 到 92eb701 未删除文件。保留 0.2.2 对惯量、旋翼、工作台、57 项参数检查及 D01–D15 的改进。先单独移植同步和 PX4 复现链，再分批恢复真值与 GPS、调度与 IPC，各阶段按同一任务重复配对。旧版 GUI 草稿另行移植。recovery.zip 是审阅和找回源码的备份，尚未合入或推送。

use super::{Action, Mode, Panel, Section};
use crate::horizontal_rule;
use crate::i18n::tr;
use crate::{Msg, Studio, BLUE, MUTED};
use iced::{
    widget::{
        button, checkbox, column, horizontal_space, pick_list, row, text, text_input, Column,
    },
    Color, Element,
    Length::Fill,
};
use kestrel_sitl::{Issue, Rate, Snapshot};

use crate::icons::{icon, Icon, GOLD as AMBER, GREEN, RED};

impl std::fmt::Display for Mode {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Mode::Managed => tr("托管 QGC", "Managed QGC"),
            Mode::ExternalQgc => tr("已有 QGC", "Existing QGC"),
            Mode::Monitor => tr("外部 PX4 · 只读", "Listen only"),
        })
    }
}

fn path_style(missing: bool, theme: &iced::Theme, status: text_input::Status) -> text_input::Style {
    let mut style = text_input::default(theme, status);
    if missing && !matches!(status, text_input::Status::Focused) {
        style.border.color = RED;
        style.background = RED.scale_alpha(0.07).into();
    }
    style
}

fn section(p: &Panel, key: Section, label: &'static str, summary: String) -> Element<'static, Msg> {
    let expanded = p.expanded == Some(key);
    let (glyph, tint) = match key {
        Section::Connection => (Icon::Link, crate::icons::TEAL),
        Section::Mission => (Icon::Route, AMBER),
        Section::Diagnostics => (Icon::Graph, crate::icons::LILAC),
    };
    let heading = row![
        icon(glyph, tint, 18),
        text(label).size(16),
        horizontal_space(),
        text(if expanded { String::new() } else { summary })
            .size(14)
            .color(MUTED),
        icon(if expanded { Icon::Down } else { Icon::Right }, tint, 16),
    ]
    .align_y(iced::Center)
    .spacing(12);
    column![
        horizontal_rule(1),
        button(heading)
            .style(move |_, s| crate::icons::tinted(expanded, tint, s))
            .padding([8, 9])
            .width(Fill)
            .on_press(Msg::Sitl(Action::Toggle(key))),
    ]
    .spacing(3)
    .into()
}

fn action(name: &'static str, a: Action, enabled: bool, primary: bool) -> Element<'static, Msg> {
    button(text(name).size(14))
        .padding([6, 11])
        .style(if primary {
            button::primary
        } else {
            button::secondary
        })
        .on_press_maybe(enabled.then_some(Msg::Sitl(a)))
        .into()
}

fn reading(name: &'static str, value: impl Into<String>, color: Color) -> Element<'static, Msg> {
    // Position the whole value with the spacer. Tiny-skia clips partial
    // repaints of right-aligned paragraphs near a scrollable's right edge.
    row![
        text(name).size(14).color(MUTED),
        horizontal_space(),
        text(value.into()).size(14).color(color)
    ]
    .align_y(iced::Center)
    .spacing(8)
    .into()
}

fn mark(pass: bool) -> Color {
    if pass {
        GREEN
    } else {
        AMBER
    }
}
fn yes(pass: bool) -> &'static str {
    if pass {
        crate::i18n::tr("通过", "Ready")
    } else {
        crate::i18n::tr("待确认", "Pending")
    }
}
fn armed(value: bool) -> &'static str {
    if value {
        crate::i18n::tr("已解锁", "Armed")
    } else {
        crate::i18n::tr("已上锁", "Disarmed")
    }
}

fn geo(v: Option<[f64; 3]>) -> String {
    v.map(|[lat, lon, h]| format!("{lat:.7}   {lon:.7}   /   {h:.2} m MSL"))
        .unwrap_or_else(|| crate::i18n::tr("未收到", "Not received").into())
}

fn age(s: &Snapshot, time: Option<u64>) -> String {
    time.map(|t| {
        tr_format!(
            "{:.1} s 前",
            "{:.1} s ago",
            s.now_ms.saturating_sub(t) as f64 / 1000.
        )
    })
    .unwrap_or_else(|| crate::i18n::tr("未收到", "Not received").into())
}

fn mode([main, sub]: [u8; 2]) -> String {
    match (main, sub) {
        (3, 0) => "POSCTL".into(),
        (3, 1) => "POSCTL.ORBIT".into(),
        (4, 1) => "AUTO.READY".into(),
        (4, 2) => "AUTO.TAKEOFF".into(),
        (4, 3) => "AUTO.LOITER".into(),
        (4, 4) => "AUTO.MISSION".into(),
        (4, 5) => "AUTO.RTL".into(),
        (4, 6) => "AUTO.LAND".into(),
        (4, 11..=18) => format!("AUTO.EXTERNAL{}", sub - 10),
        _ => format!("{main}/{sub}"),
    }
}

fn step_name(stage: &str) -> &'static str {
    match stage {
        "project" => crate::i18n::tr("项目与起点", "Project and Home"),
        "python" => crate::i18n::tr("Python 与 JSBSim", "Python and JSBSim"),
        "px4" => crate::i18n::tr("PX4、机架与可执行文件", "PX4, airframe and binaries"),
        "libraries" => crate::i18n::tr("动态库与依赖", "Libraries and dependencies"),
        "ports" => crate::i18n::tr("端口检查", "Port check"),
        "checked" => crate::i18n::tr("启动前检查", "Preflight"),
        "starting" => crate::i18n::tr("启动仿真与 PX4", "Starting simulator and PX4"),
        "running" => crate::i18n::tr("仿真运行", "Simulation"),
        "report" => crate::i18n::tr("生成飞行报告", "Flight report"),
        _ => crate::i18n::tr("启动器", "Launcher"),
    }
}

fn reason(issue: Issue) -> (&'static str, &'static str) {
    use Issue::*;
    match issue {
        Hil => (
            crate::i18n::tr("等待 HIL 数据", "Waiting for HIL data"),
            crate::i18n::tr(
                "检查模拟器日志及 TCP 4560 连接。",
                "Check the simulator log and TCP 4560.",
            ),
        ),
        Heartbeat => (
            crate::i18n::tr("等待 PX4 心跳", "Waiting for PX4 heartbeat"),
            crate::i18n::tr(
                "检查 MAVLink 数据流，目标为 PX4 系统 1、组件 1。",
                "Check MAVLink traffic from PX4 system 1, component 1.",
            ),
        ),
        HeartbeatLost => (
            crate::i18n::tr("PX4 心跳中断", "PX4 heartbeat lost"),
            crate::i18n::tr(
                "超过 3 秒未收到心跳。检查 PX4 进程、调试器和 UDP 链路。",
                "No heartbeat for 3 s. Check PX4, debugger and UDP.",
            ),
        ),
        Vehicle => (
            crate::i18n::tr("心跳机型与选择不符", "Unexpected aircraft type"),
            crate::i18n::tr(
                "请核对机架编号和 HEARTBEAT 中的机型。",
                "Check airframe ID against the HEARTBEAT vehicle type.",
            ),
        ),
        GroundStation => (
            crate::i18n::tr("等待 QGC 心跳", "Waiting for QGC"),
            crate::i18n::tr(
                "检查 QGC 的 UDP 14550 自动连接和 255/190 心跳。",
                "Check QGC auto-connect on UDP 14550 and heartbeat 255/190.",
            ),
        ),
        Imu => (
            crate::i18n::tr("IMU 未就绪", "IMU not ready"),
            crate::i18n::tr(
                "检查 SYS_STATUS 中的陀螺仪与加速度计健康位。",
                "Check gyro and accelerometer health in SYS_STATUS.",
            ),
        ),
        Gps => (
            crate::i18n::tr("GPS 未就绪", "GPS not ready"),
            crate::i18n::tr(
                "等待健康的三维定位。核对 GPS_RAW_INT 和 HIL_GPS 频率。",
                "Wait for a healthy 3D fix. Check GPS_RAW_INT and HIL_GPS rates.",
            ),
        ),
        Ekf => (
            crate::i18n::tr("EKF 未就绪", "EKF not ready"),
            crate::i18n::tr(
                "核对 ESTIMATOR_STATUS 的姿态、速度、位置和辅助源有效位。",
                "Check attitude, velocity, position and aiding flags in ESTIMATOR_STATUS.",
            ),
        ),
        Origin => (
            crate::i18n::tr("尚未收到 EKF 原点", "EKF origin unavailable"),
            crate::i18n::tr(
                "GPS_GLOBAL_ORIGIN 在原点建立或变化时发送。稍后接入可能错过。",
                "GPS_GLOBAL_ORIGIN is sent when set or changed. A late listener may miss it.",
            ),
        ),
        Local => (
            crate::i18n::tr("等待本地位置", "Waiting for local position"),
            crate::i18n::tr(
                "检查 LOCAL_POSITION_NED 是否持续更新。",
                "Check LOCAL_POSITION_NED updates.",
            ),
        ),
        Global => (
            crate::i18n::tr("等待全球位置", "Waiting for global position"),
            crate::i18n::tr(
                "检查 GLOBAL_POSITION_INT 是否持续更新。",
                "Check GLOBAL_POSITION_INT updates.",
            ),
        ),
        Actuator => (
            crate::i18n::tr("执行器反馈中断", "Actuator feedback lost"),
            crate::i18n::tr(
                "近 0.5 仿真秒内没有匹配的 HIL_ACTUATOR_CONTROLS。",
                "No matching HIL_ACTUATOR_CONTROLS for 0.5 s of simulation.",
            ),
        ),
        Prearm => (
            crate::i18n::tr("PX4 飞前检查未通过", "Preflight failed"),
            crate::i18n::tr(
                "检查 PX4 的 Preflight Fail 日志及 QGC 健康报告。",
                "Check PX4 Preflight Fail messages and the QGC health report.",
            ),
        ),
        Denied => (
            crate::i18n::tr("PX4 拒绝解锁", "PX4 rejected arming"),
            crate::i18n::tr(
                "查看命令 400 回执、STATUSTEXT 和 PX4 日志中的拒绝原因。",
                "Check command 400 ACK, STATUSTEXT and the PX4 log.",
            ),
        ),
        NoAck => (
            crate::i18n::tr("缺少解锁回执", "Missing arm ACK"),
            crate::i18n::tr(
                "请求后 3 秒内没有最终 COMMAND_ACK，请核对 QGC 和 PX4 日志。",
                "No final COMMAND_ACK within 3 s. Check QGC and PX4 logs.",
            ),
        ),
        NotArmed => (
            crate::i18n::tr(
                "解锁回执成功，心跳仍未确认",
                "Arm accepted, waiting for heartbeat",
            ),
            crate::i18n::tr(
                "检查心跳的解锁位和执行器反馈。",
                "Check the heartbeat armed flag and actuator feedback.",
            ),
        ),
        Lockstep => (
            crate::i18n::tr("锁步超时", "Lockstep timeout"),
            crate::i18n::tr(
                "已停止推进。查看模拟器日志中的最后一帧和回包时间。",
                "Simulation halted. Check the last frame and reply times in the simulator log.",
            ),
        ),
    }
}

impl Panel {
    fn headline(&self) -> (Color, String, String) {
        let stage = self.session["stage"].as_str().unwrap_or_default();
        if let Some(e) = self.session["error"].as_str() {
            if stage == "ports" && e.contains("Address already in use") {
                return (
                    RED,
                    crate::i18n::tr("端口已被占用", "Port in use").into(),
                    e.into(),
                );
            }
            if stage == "libraries" {
                return (
                    RED,
                    crate::i18n::tr("动态库检查失败", "Library check failed").into(),
                    e.into(),
                );
            }
            if self
                .snapshot
                .as_ref()
                .is_some_and(|s| s.issue == Some(Issue::Lockstep))
            {
                return (
                    RED,
                    crate::i18n::tr("锁步超时，仿真已停止", "Lockstep timeout · stopped").into(),
                    e.into(),
                );
            }
            return (
                RED,
                tr_format!("{}失败", "{} failed", step_name(stage)),
                e.into(),
            );
        }
        if let Some(e) = &self.error {
            return (
                RED,
                e.clone(),
                if self.mode == Mode::Monitor {
                    tr(
                        "核对本机转发端口后重新监听。",
                        "Check the local forwarding port and retry.",
                    )
                } else {
                    tr(
                        "核对连接方式和路径，再点击「检查环境」。",
                        "Review the connection and paths, then click Check setup.",
                    )
                }
                .into(),
            );
        }
        if self.active && self.stopping {
            return (
                BLUE,
                crate::i18n::tr("正在停止", "Stopping").into(),
                crate::i18n::tr(
                    "正在保存日志并清理本次启动的进程。",
                    "Saving logs and closing managed processes.",
                )
                .into(),
            );
        }
        if self.dir.is_none() {
            if self.mode == Mode::Monitor {
                return (
                    BLUE,
                    crate::i18n::tr("等待只读接入", "Listen to external PX4").into(),
                    crate::i18n::tr("确认转发端口，点击「开始只读监听」。停止监听不会关闭外部程序。", "Confirm the forwarding port and select Listen only. Stopping keeps external apps running.").into(),
                );
            }
            return (
                BLUE,
                crate::i18n::tr("等待环境检查", "Ready to check").into(),
                crate::i18n::tr(
                    "断开真实飞控，填写连接设置，点击「检查环境」。",
                    "Disconnect real hardware, enter connection settings and click Check setup.",
                )
                .into(),
            );
        }
        if !self.active {
            if self.doctor && stage == "checked" {
                return (
                    GREEN,
                    crate::i18n::tr("环境检查通过", "Environment ready").into(),
                    crate::i18n::tr(
                        "确认机型和起点，再点击右上角的「保存并启动」。",
                        "Check the vehicle and Home. Use Save & run in the toolbar.",
                    )
                    .into(),
                );
            }
            if stage == "finished"
                && self
                    .dir
                    .as_ref()
                    .is_some_and(|d| d.join("aligned_50hz.csv").is_file())
            {
                return (
                    GREEN,
                    crate::i18n::tr("运行结束 · 报告已保存", "Flight ended · report saved").into(),
                    crate::i18n::tr(
                        "点击「查看单飞报告」在 Studio 内核对航迹和估计误差。",
                        "Select Flight report to review tracks and estimation errors in Studio.",
                    )
                    .into(),
                );
            }
            return (
                MUTED,
                if stage == "finished" {
                    crate::i18n::tr("运行结束", "Flight ended")
                } else {
                    crate::i18n::tr("已停止", "Stopped")
                }
                .into(),
                crate::i18n::tr(
                    "查看最后一次采样。需要排查时，展开下方的诊断和历史日志。",
                    "Review the last sample. Open diagnostics and history for troubleshooting.",
                )
                .into(),
            );
        }
        if stage == "report" {
            return (
                BLUE,
                crate::i18n::tr("正在生成报告", "Building report").into(),
                crate::i18n::tr(
                    "正在对齐 ULog 与仿真真值，请等待写入完成。",
                    "Wait while ULog and simulation truth are aligned and saved.",
                )
                .into(),
            );
        }
        if self.stale() {
            return (
                RED,
                crate::i18n::tr("诊断数据已中断", "Diagnostics interrupted").into(),
                crate::i18n::tr(
                    "超过 2 秒没有新快照，请检查模拟器和日志目录。",
                    "No snapshot for 2 s. Check the simulator and log folder.",
                )
                .into(),
            );
        }
        let Some(s) = &self.snapshot else {
            return (
                BLUE,
                tr_format!("正在检查 · {}", "Checking · {}", step_name(stage)),
                crate::i18n::tr("等待检查完成。如长时间没有进展，展开诊断区查看启动日志。", "Wait for checks to finish. If progress stops, open diagnostics and review the launcher log.").into(),
            );
        };
        if let Some(tick) = s.paused_tick {
            return (
                AMBER,
                tr_format!("已暂停   /   第 {tick} 帧", "Paused · frame {tick}"),
                crate::i18n::tr(
                    "仿真时钟已冻结，可挂接调试器。恢复前请先让 PX4 继续执行。",
                    "Clock frozen. Attach the debugger now. Resume PX4 before continuing.",
                )
                .into(),
            );
        }
        if self.pause_requested {
            return (
                BLUE,
                crate::i18n::tr("正在暂停", "Pausing").into(),
                crate::i18n::tr(
                    "等待仿真确认帧号后再挂起 PX4。",
                    "Wait for frame confirmation before suspending PX4.",
                )
                .into(),
            );
        }
        if let Some(issue) = s.issue {
            let (name, hint) = reason(issue);
            let color = if matches!(
                issue,
                Issue::HeartbeatLost
                    | Issue::Denied
                    | Issue::NotArmed
                    | Issue::NoAck
                    | Issue::Lockstep
                    | Issue::Vehicle
            ) {
                RED
            } else {
                AMBER
            };
            if issue == Issue::GroundStation && s.gcs_ms.is_some() {
                return (
                    RED,
                    crate::i18n::tr("QGC 心跳中断", "QGC heartbeat lost").into(),
                    self.session["qgc_error"].as_str().unwrap_or(hint).into(),
                );
            }
            let detail = if issue == Issue::GroundStation {
                self.session["qgc_error"].as_str()
            } else {
                s.current_rejection()
            };
            if issue == Issue::Ekf && !s.ekf_fresh() {
                return (
                    color,
                    name.into(),
                    crate::i18n::tr(
                        "缺少最新的 ESTIMATOR_STATUS，请检查估计器和遥测转发。",
                        "No recent ESTIMATOR_STATUS. Check the estimator and telemetry forwarding.",
                    )
                    .into(),
                );
            }
            if issue == Issue::Ekf && !s.gps_healthy {
                return (
                    color,
                    name.into(),
                    crate::i18n::tr("接收机已有定位，PX4 尚未确认 GPS 健康。请检查 EKF2 的 GNSS 融合和质量门限。", "GPS has a fix but PX4 has not confirmed health. Check EKF2 GNSS fusion and quality limits.")
                        .into(),
                );
            }
            return (color, name.into(), detail.unwrap_or(hint).into());
        }
        if s.monitor_only {
            return (
                GREEN,
                crate::i18n::tr("外部遥测已连接", "Telemetry connected").into(),
                crate::i18n::tr(
                    "只读监听。无法从单向转发确定 GCS 连接、执行器反馈或 HIL 时序。",
                    "Read-only. GCS status, actuator feedback and HIL timing are unavailable.",
                )
                .into(),
            );
        }
        if let Some(error) = self.session["qgc_error"].as_str() {
            return (
                AMBER,
                crate::i18n::tr("请检查 QGC", "Check QGC").into(),
                error.into(),
            );
        }
        if self.session["orbit"] == "failed" && !self.wing && !s.monitor_only {
            return (
                RED,
                tr("盘旋助手已停止", "Orbit helper stopped").into(),
                tr(
                    "在 QGC 核对模式并接管飞行，查看 orbit.log。",
                    "Check mode and take control in QGC. See orbit.log.",
                )
                .into(),
            );
        }
        if s.armed {
            return (
                GREEN,
                match s.mission {
                    Some(index) => tr_format!("已解锁 · {} · 任务序号 {index}", "Armed · {} · Item {index}", mode(s.mode)),
                    None => tr_format!("已解锁 · {}", "Armed · {}", mode(s.mode)),
                },
                tr("在 QGC 监控航线进度和飞行模式，确认落地上锁后再结束联调。",
                   "Monitor progress and flight mode in QGC. Confirm landing and disarming before ending the session.").into(),
            );
        }
        if let Some(a) = s.arm {
            if a.disarmed_ms.is_some() {
                return (
                    BLUE,
                    crate::i18n::tr("已重新上锁", "Disarmed after flight").into(),
                    crate::i18n::tr(
                        "核对任务进度和飞行记录中的落地状态。",
                        "Check mission progress and landing in the flight log.",
                    )
                    .into(),
                );
            }
            return (
                BLUE,
                tr("正在确认解锁", "Confirming arm request").into(),
                tr(
                    "等待 PX4 确认解锁状态。请勿重复发送解锁请求。",
                    "Wait for PX4 to confirm arming before sending any further request.",
                )
                .into(),
            );
        }
        if !self.can_control() {
            return (
                BLUE,
                crate::i18n::tr("正在启动", "Starting").into(),
                crate::i18n::tr(
                    "等待 PX4 完成启动脚本。",
                    "Wait for the PX4 startup script.",
                )
                .into(),
            );
        }
        if let Some(upload) = s.upload {
            match upload.result {
                Some(0) => {
                    let expected = if self.wing { 8 } else { 31 };
                    if upload.count != expected {
                        return (
                            AMBER,
                            crate::i18n::tr("上传项数与本次计划不符", "Unexpected mission length")
                                .into(),
                            tr_format!(
                                "PX4 接收了 {} 项，预计 {expected} 项。请在 QGC 重新核对 {}。",
                                "PX4 received {} items, expected {expected}. Check {} in QGC.",
                                upload.count,
                                self.plan()
                            ),
                        );
                    }
                    return (GREEN,crate::i18n::tr("PX4 已接收任务 · 已上锁", "Mission accepted · disarmed").into(),tr_format!("已接收 {} 项。请在 QGC 核对航线和起点，返回 Fly 后长按 Start Mission。", "{} items accepted. Check the route and Home, go to Fly and hold Start Mission.",upload.count));
                }
                Some(n) if n != 0 => {
                    return (
                        RED,
                        crate::i18n::tr("PX4 拒绝任务", "PX4 rejected the mission").into(),
                        tr_format!(
                            "MISSION_ACK = {n}。请在 QGC 检查任务和飞控提示。",
                            "MISSION_ACK = {n}. Check mission and PX4 messages in QGC."
                        ),
                    )
                }
                None => {
                    return (
                        BLUE,
                        crate::i18n::tr("等待任务上传回执", "Waiting for upload ACK").into(),
                        tr_format!(
                            "QGC 提交了 {} 项，尚未收到 PX4 的 MISSION_ACK。",
                            "QGC sent {} items. Waiting for MISSION_ACK from PX4.",
                            upload.count
                        ),
                    )
                }
                _ => (),
            }
        }
        (
            GREEN,
            crate::i18n::tr("飞前检查通过   /   已上锁", "Preflight passed · disarmed").into(),
            tr_format!(
                "复制计划路径，在 QGC 打开并核对 {}。上传后等待 PX4 确认。",
                "Copy the plan path. Open and verify {} in QGC, upload it and wait for PX4 to confirm.",
                self.plan()
            ),
        )
    }

    fn banner(&self, enabled: bool) -> Element<'static, Msg> {
        let control = if self.can_check() {
            Some(action(
                tr("检查环境", "Check setup"),
                Action::Check,
                enabled,
                self.needs_check(),
            ))
        } else {
            None
        };
        self.guidance().view(control)
    }

    pub(super) fn guidance(&self) -> crate::status::Status {
        let (color, title, hint) = self.headline();
        let paused = self
            .snapshot
            .as_ref()
            .is_some_and(|s| s.paused_tick.is_some());
        let blocked = (color == AMBER && !paused) || color == RED;
        let (state, blocker) = if blocked {
            let state = if !self.active {
                if self.dir.is_none() {
                    tr("尚未启动", "Not started")
                } else if self.doctor {
                    tr("环境检查未通过", "Setup check failed")
                } else {
                    tr("已停止", "Stopped")
                }
            } else if self.doctor {
                tr("正在检查环境", "Checking setup")
            } else if self.stale() {
                tr("实时状态未知", "Live state unavailable")
            } else if self.mode == Mode::Monitor {
                tr("只读监听中", "Listening")
            } else if self
                .snapshot
                .as_ref()
                .is_some_and(|s| s.armed && s.fresh(s.px_ms))
            {
                tr("已解锁", "Armed")
            } else {
                tr("联调中", "Session active")
            };
            (state.to_owned(), Some(title))
        } else {
            (title, None)
        };
        let action = if let Some(e) = self.session["error"].as_str() {
            if e.contains("E_ACCESSDENIED") {
                tr(
                    "检查 WSL 权限，运行 wsl -l -v 后重试。",
                    "Check WSL access and run wsl -l -v before retrying.",
                )
            } else {
                match self.session["stage"].as_str() {
                    Some("ports") => {
                        tr("释放冲突端口后重新检查。", "Free the port and check again.")
                    }
                    Some("libraries") => tr(
                        "检查库路径和依赖，再重新检查环境。",
                        "Check library paths and dependencies, then retry.",
                    ),
                    Some("report") => {
                        tr("核对本次日志及报告。", "Review this run's logs and report.")
                    }
                    _ => tr(
                        "查看启动日志，修正后重试。",
                        "Review launcher logs, correct the issue and retry.",
                    ),
                }
            }
        } else if blocked && self.error.is_none() && self.active && !self.stale() {
            self.snapshot
                .as_ref()
                .and_then(|s| s.issue)
                .map(|issue| reason(issue).1)
                .or_else(|| {
                    self.session["qgc_error"].as_str().map(|_| {
                        tr(
                            "核对 QGC 连接与日志。",
                            "Check the QGC connection and logs.",
                        )
                    })
                })
                .unwrap_or("")
        } else {
            ""
        };
        let (detail, next) = if !action.is_empty() && hint != action {
            (Some(hint), action.to_owned())
        } else {
            (None, hint)
        };
        crate::status::Status {
            state,
            blocker,
            detail,
            next,
            color,
        }
    }

    fn logs(&self) -> Element<'static, Msg> {
        let mut tabs = row![action(
            crate::i18n::tr("相关日志", "Relevant logs"),
            Action::Log(None),
            true,
            self.log.is_none()
        )]
        .spacing(5);
        if self.mode != Mode::Monitor {
            for (name, file) in [
                (crate::i18n::tr("启动器", "Launcher"), "sitl.log"),
                ("PX4", "px.log"),
                (crate::i18n::tr("模拟器", "Simulator"), "sim.log"),
                ("QGC", "qgc.log"),
                (crate::i18n::tr("事件", "Events"), "events.log"),
            ] {
                if file == "qgc.log" && self.mode != Mode::Managed {
                    continue;
                }
                tabs = tabs.push(action(
                    name,
                    Action::Log(Some(file)),
                    true,
                    self.log == Some(file),
                ));
            }
        }
        column![
            tabs.wrap(),
            text(tr_format!(
                "{}  ·  最新 8 行",
                "{}  ·  Last 8 lines",
                self.log_name()
            ))
            .size(12)
            .color(MUTED),
            text(if self.tail.is_empty() {
                crate::i18n::tr("暂无输出", "No output yet").into()
            } else {
                self.tail.clone()
            })
            .size(13)
        ]
        .spacing(6)
        .into()
    }
}

fn preflight(s: &Snapshot) -> Element<'static, Msg> {
    let px = if s.fresh(s.px_ms) {
        format!(
            "{}    {}   ·   {}",
            age(s, s.px_ms),
            mode(s.mode),
            armed(s.armed)
        )
    } else {
        tr_format!("{}   ·   状态未知", "{}   ·   Unknown", age(s, s.px_ms))
    };
    let stars = if s.satellites == 255 {
        crate::i18n::tr("星数未知", "Satellites unknown").into()
    } else {
        tr_format!("{} 星", "{} sats", s.satellites)
    };
    let gps = if s.fresh(s.gps_ms) {
        format!("Fix {}   ·   {stars}   ·   {}", s.fix, yes(s.gps_ready()))
    } else {
        age(s, s.gps_ms)
    };
    let mut body = column![
        reading("PX4  1/1", px, mark(s.fresh(s.px_ms))),
        reading(
            "QGC  255/190",
            if s.monitor_only && s.gcs_ms.is_none() {
                crate::i18n::tr("转发未提供", "Not forwarded").into()
            } else {
                age(s, s.gcs_ms)
            },
            if s.monitor_only {
                MUTED
            } else {
                mark(s.fresh(s.gcs_ms))
            }
        ),
        horizontal_rule(1),
        reading(
            "IMU   /   GPS",
            format!("{}   /   {gps}", yes(s.fresh(s.health_ms) && s.imu)),
            mark(s.imu && s.gps_ready())
        ),
        reading(
            crate::i18n::tr("EKF 估计", "EKF"),
            if s.ekf_fresh() {
                format!("{}   ·   flags 0x{:03x}", yes(s.ekf_ready()), s.flags)
            } else {
                age(s, s.ekf_ms)
            },
            mark(s.ekf_ready())
        ),
        reading(
            crate::i18n::tr("EKF 原点", "EKF origin"),
            geo(s.origin),
            mark(s.origin.is_some())
        ),
        reading("PX4 Home", geo(s.home), MUTED),
        reading(
            crate::i18n::tr("本地 NED", "Local NED"),
            s.local
                .filter(|_| s.fresh(s.local_ms))
                .map(|[n, e, d]| format!("{n:.2}    {e:.2}    {d:.2} m"))
                .unwrap_or_else(|| age(s, s.local_ms)),
            mark(s.fresh(s.local_ms))
        ),
        reading(
            crate::i18n::tr("全球位置", "Global position"),
            if s.fresh(s.global_ms) {
                geo(s.global)
            } else {
                age(s, s.global_ms)
            },
            mark(s.fresh(s.global_ms))
        ),
        horizontal_rule(1),
        reading(
            crate::i18n::tr("PX4 飞前检查", "PX4 preflight"),
            yes(s.fresh(s.health_ms) && s.prearm),
            mark(s.fresh(s.health_ms) && s.prearm)
        ),
    ]
    .spacing(7);
    if let Some(u) = s.upload {
        let ack = match u.result {
            Some(0) => "ACCEPTED".into(),
            Some(n) => tr_format!("拒绝 {n}", "Rejected {n}"),
            None => crate::i18n::tr("等待回执", "Awaiting ACK").into(),
        };
        body = body.push(reading(
            crate::i18n::tr("任务上传", "Mission upload"),
            tr_format!(
                "{} 项   ·   MISSION_ACK  {ack}",
                "{} items   ·   MISSION_ACK  {ack}",
                u.count
            ),
            mark(u.result == Some(0)),
        ));
    }
    if !s.monitor_only {
        let feedback = s.hil_ready() && s.hil.is_some_and(|h| h.feedback());
        body = body.push(reading(
            crate::i18n::tr("执行器反馈", "Actuator feedback"),
            s.hil
                .filter(|_| feedback)
                .map(|h| {
                    tr_format!(
                        "匹配  ·  {}   /   {} µs",
                        "Matched  ·  {}   /   {} µs",
                        armed(h.armed),
                        h.reply_us
                    )
                })
                .unwrap_or_else(|| crate::i18n::tr("待确认", "Pending").into()),
            mark(feedback),
        ));
    }
    if let Some(a) = s.arm {
        body = body
            .push(reading(
                crate::i18n::tr("解锁请求 400", "Arm request 400"),
                format!(
                    "{:.3} s   ·   {}   ·   confirmation {}",
                    a.sent_ms as f64 / 1000.,
                    if a.force {
                        crate::i18n::tr("强制", "Force")
                    } else {
                        crate::i18n::tr("常规", "Normal")
                    },
                    a.confirmation
                ),
                BLUE,
            ))
            .push(reading(
                "COMMAND_ACK",
                format!(
                    "{}   {}",
                    a.ack(),
                    a.ack_ms
                        .map(|t| format!("+{} ms", t.saturating_sub(a.sent_ms)))
                        .unwrap_or_default()
                ),
                mark(a.result == Some(0)),
            ));
    } else {
        body = body.push(reading(
            crate::i18n::tr("解锁请求 400", "Arm request 400"),
            crate::i18n::tr("未观测到", "Not observed"),
            MUTED,
        ));
    }
    if let Some(line) = &s.status_text {
        body = body.push(
            text(tr_format!(
                "上次 STATUSTEXT   ·   {line}",
                "Previous STATUSTEXT · {line}"
            ))
            .color(MUTED)
            .size(13),
        );
    }
    body.into()
}

fn rate(r: Rate) -> String {
    let ms = |v: u64| v as f64 / 1000.;
    let gap = match r.gap_us {
        None => "—".into(),
        Some([lo, hi]) if lo == hi => format!("{} ms", ms(lo)),
        Some([lo, hi]) => format!(
            "{}×{} / {}×{} ms",
            ms(lo),
            r.gap_counts[0],
            ms(hi),
            r.gap_counts[1]
        ),
    };
    format!("{:.0} Hz    {gap}", r.hz)
}

impl Studio {
    pub fn sitl_page(&self) -> Element<'static, Msg> {
        let p = &self.sitl;
        let enabled = !p.active && self.child.is_none() && !self.listening;
        let monitor = p.mode == Mode::Monitor;
        let banner = if p.active || enabled {
            p.banner(enabled)
        } else {
            let (reason, next) = if self.child.is_some() {
                (
                    tr(
                        "其他仿真或导出任务正在运行",
                        "Another simulation or export is running",
                    ),
                    tr(
                        "等待任务结束，或使用右上角的停止按钮。",
                        "Wait for it to finish or use Stop in the toolbar.",
                    ),
                )
            } else {
                (
                    tr("正在监听 MAVLink 快照", "Snapshot listener is active"),
                    tr(
                        "等待快照接收结束后再检查环境。",
                        "Wait for the snapshot listener to finish before checking setup.",
                    ),
                )
            };
            crate::status::Status {
                state: tr("联调尚未启动", "Session not started").into(),
                blocker: Some(reason.into()),
                detail: None,
                next: next.into(),
                color: AMBER,
            }
            .view(None)
        };
        let mut body = column![banner].spacing(12);
        if !p.active {
            let project_wing = p.wing && self.project.data.get("powered").is_some();
            let aircraft = ["X500  ·  4001", "Kestrel-E  ·  1032"];
            let selected = aircraft[usize::from(p.wing)];
            body = body.push(section(
                p,
                Section::Connection,
                tr("连接设置", "Connection"),
                format!(
                    "{}  /  {}",
                    if p.wing { "Kestrel-E" } else { "X500" },
                    p.mode
                ),
            ));
            if p.expanded == Some(Section::Connection) {
                body = body.push(
                    row![
                        column![
                            text(tr("机型", "Vehicle")).size(14).color(MUTED),
                            pick_list(aircraft, Some(selected), move |v| Msg::Sitl(Action::Model(
                                v == aircraft[1]
                            )))
                            .text_size(15)
                            .padding(8)
                            .width(Fill)
                        ]
                        .spacing(6)
                        .width(Fill),
                        column![
                            text(tr("连接方式", "Ground station")).size(14).color(MUTED),
                            pick_list(
                                [Mode::Managed, Mode::ExternalQgc, Mode::Monitor],
                                Some(p.mode),
                                |mode| Msg::Sitl(Action::Connect(mode))
                            )
                            .text_size(15)
                            .padding(8)
                            .width(Fill)
                        ]
                        .spacing(6)
                        .width(Fill),
                    ]
                    .spacing(14),
                );
                if monitor {
                    body = body.push(
                        row![
                            text("127.0.0.1").size(14).color(MUTED),
                            text_input("14551", &p.port)
                                .on_input(|s| Msg::Sitl(Action::Port(s)))
                                .width(90)
                                .size(14)
                                .padding(7),
                            text(crate::i18n::tr(
                                "在外部地面站启用 UDP 转发",
                                "Enable UDP forwarding in the GCS"
                            ))
                            .size(14)
                        ]
                        .align_y(iced::Center)
                        .spacing(10),
                    );
                } else {
                    let missing_px4 = p.error.is_some() && self.px4_build.trim().is_empty();
                    let missing_qgc =
                        p.error.is_some() && !missing_px4 && self.qgc_executable.trim().is_empty();
                    if cfg!(windows) {
                        body = body.push(
                            text(crate::i18n::tr(
                                "WSL2 请填写 Linux 路径。首次检查会准备依赖。",
                                "Use Linux paths in WSL2. The first check prepares dependencies.",
                            ))
                            .size(14)
                            .color(MUTED),
                        );
                    }
                    body = body.push(
                        row![
                            text("PX4").width(46).color(MUTED).size(14),
                            text_input(
                                crate::i18n::tr(
                                    "PX4 SITL 构建目录或源码目录",
                                    "PX4 SITL build or source directory"
                                ),
                                &self.px4_build
                            )
                            .style(move |theme, state| path_style(missing_px4, theme, state))
                            .on_input(Msg::Px4Build)
                            .size(14)
                            .padding(7)
                        ]
                        .align_y(iced::Center),
                    );
                    if p.mode == Mode::Managed {
                        body = body.push(
                            row![
                                text("QGC").width(46).color(MUTED).size(14),
                                text_input(
                                    crate::i18n::tr(
                                        "QGroundControl 可执行文件",
                                        "QGroundControl executable"
                                    ),
                                    &self.qgc_executable
                                )
                                .style(move |theme, state| path_style(missing_qgc, theme, state))
                                .on_input(Msg::QgcExecutable)
                                .size(14)
                                .padding(7)
                            ]
                            .align_y(iced::Center),
                        );
                    } else {
                        body = body.push(
                        text(crate::i18n::tr("保留已有 QGC，等待本机 UDP 14550。固定翼也由 QGC 手动上传和启动。 ", "Use existing QGC on UDP 14550. Upload and start both missions manually."))
                            .color(MUTED)
                            .size(14),
                    );
                    }
                }
            }
            if !monitor {
                let site = if p.use_project_home || project_wing {
                    tr("项目起点", "Project Home")
                } else {
                    "Saanich"
                };
                let plan = if p.wing {
                    tr("固定翼着陆", "Landing")
                } else if p.continuous_orbit {
                    tr("连续盘旋", "Continuous orbit")
                } else {
                    tr("离散航点", "Waypoints")
                };
                body = body.push(section(
                    p,
                    Section::Mission,
                    tr("起点与任务", "Home and mission"),
                    format!("{site}  /  {plan}"),
                ));
                if p.expanded == Some(Section::Mission) {
                    if project_wing {
                        body = body.push(
                            text(crate::i18n::tr(
                                "使用当前项目的 Home、滑轨和固定翼参数",
                                "Use project Home, rail and wing parameters",
                            ))
                            .size(14)
                            .color(BLUE),
                        );
                    } else {
                        body = body.push(
                            checkbox(
                                crate::i18n::tr("采用当前项目的 Home", "Use project Home"),
                                p.use_project_home,
                            )
                            .text_size(14)
                            .on_toggle(|v| Msg::Sitl(Action::Home(v))),
                        );
                    }
                    let home = if p.use_project_home || project_wing {
                        tr_format!(
                            "项目   /   {}    {}    {} m MSL",
                            "Project   /   {}    {}    {} m MSL",
                            self.project.value("/home/lat_deg"),
                            self.project.value("/home/lon_deg"),
                            self.project.value("/home/alt_msl")
                        )
                    } else {
                        "Saanich   /   48.55614    −123.38194    19.11 m MSL".into()
                    };
                    body = body.push(text(home).size(14).color(MUTED));
                    if !p.wing {
                        body = body.push(
                            checkbox(
                                crate::i18n::tr(
                                    "Box60 自动连续盘旋一圈，随后恢复矩形航线",
                                    "Box60 · Fly one continuous orbit, then resume the box",
                                ),
                                p.continuous_orbit,
                            )
                            .text_size(14)
                            .on_toggle(|v| Msg::Sitl(Action::Orbit(v))),
                        );
                    }
                }
            }
        }
        if p.active
            && !monitor
            && !p.doctor
            && !p.wing
            && p.continuous_orbit
            && p.session["stage"] == "running"
            && p.snapshot
                .as_ref()
                .is_some_and(|s| s.armed && s.issue.is_none())
        {
            let note = match p.session["orbit"].as_str() {
                Some("complete") => Some(tr("已请求恢复矩形航线", "Box resume requested")),
                Some("checking") => Some(tr(
                    "正在核对任务或跟踪盘旋进度",
                    "Checking mission or tracking orbit",
                )),
                _ => None,
            };
            if let Some(note) = note {
                body = body.push(text(note).size(14).color(MUTED));
            }
        }
        if p.active && !monitor && !p.doctor {
            let control = p.can_control();
            let paused = p.snapshot.as_ref().and_then(|s| s.paused_tick).is_some();
            let plan_available = p.dir.as_ref().is_some_and(|d| d.join(p.plan()).is_file());
            let awaiting_upload = control
                && !paused
                && !p.pause_requested
                && p.snapshot.as_ref().is_some_and(|s| {
                    !s.armed
                        && s.arm.is_none()
                        && s.issue.is_none()
                        && s.upload.is_none_or(|u| {
                            u.result.is_some()
                                && (u.result != Some(0) || u.count != if p.wing { 8 } else { 31 })
                        })
                });
            let mut buttons = row![
                action(
                    tr("复制计划路径", "Copy plan path"),
                    Action::Copy(true),
                    plan_available,
                    awaiting_upload
                ),
                action(
                    crate::i18n::tr("暂停", "Pause"),
                    Action::Pause,
                    control && !p.pause_requested,
                    false
                ),
                action(
                    crate::i18n::tr("单步", "Step"),
                    Action::Step,
                    control && paused && p.pause_requested && p.stepping.is_none(),
                    false
                ),
                action(
                    crate::i18n::tr("恢复", "Resume"),
                    Action::Resume,
                    p.pause_requested && !p.stopping,
                    p.pause_requested
                )
            ]
            .spacing(7);
            if p.mode == Mode::Managed {
                buttons = buttons.push(action(
                    crate::i18n::tr("重启 QGC", "Restart QGC"),
                    Action::RestartQgc,
                    p.can_restart_qgc(),
                    false,
                ));
            }
            body = body.push(buttons.wrap());
        }
        if let Some(s) = &p.snapshot {
            if p.stale() {
                body = body.push(
                    text(crate::i18n::tr(
                        "以下为中断前的最后采样",
                        "Last sample before interruption",
                    ))
                    .size(14)
                    .color(AMBER),
                );
            } else if !p.active {
                body = body.push(
                    text(crate::i18n::tr(
                        "最后一次采样   /   时间相对采样时刻",
                        "Last sample · times relative to capture",
                    ))
                    .size(14)
                    .color(MUTED),
                );
            }
            if p.expanded != Some(Section::Diagnostics) {
                body = body
                    .push(reading(
                        "PX4",
                        if s.fresh(s.px_ms) {
                            format!("{} · {}", mode(s.mode), armed(s.armed))
                        } else {
                            age(s, s.px_ms)
                        },
                        MUTED,
                    ))
                    .push(reading("PX4 Home", geo(s.home), MUTED));
                if let Some(upload) = s.upload {
                    body = body.push(reading(
                        tr("任务上传", "Upload"),
                        format!(
                            "{} · {}",
                            upload.count,
                            match upload.result {
                                Some(0) => tr("已接收", "Accepted"),
                                Some(_) => tr("已拒绝", "Rejected"),
                                None => tr("等待回执", "Awaiting ACK"),
                            }
                        ),
                        MUTED,
                    ));
                }
            }
        }
        body = body.push(section(
            p,
            Section::Diagnostics,
            tr("诊断与日志", "Diagnostics and logs"),
            tr("链路、传感器和历史记录", "Links, sensors and history").into(),
        ));
        if p.expanded == Some(Section::Diagnostics) {
            if p.dir.is_none() {
                body = body.push(
                    text(tr(
                        "检查环境或启动会话后可查看日志。",
                        "Run a check or start a session to see logs.",
                    ))
                    .size(14)
                    .color(MUTED),
                );
            }
            if let Some(s) = &p.snapshot {
                body = body.push(preflight(s));
            }
            if p.dir.is_some() {
                body = body
                    .push(horizontal_rule(1))
                    .push(
                        text(tr(
                            "历史日志 · 以顶部状态为准",
                            "Log history · see current status above",
                        ))
                        .size(13)
                        .color(MUTED),
                    )
                    .push(p.logs());
            }
        }
        body.into()
    }

    pub fn sitl_sidebar(&self) -> Column<'static, Msg> {
        let p = &self.sitl;
        let mut side = column![
            crate::icons::heading(tr("本次会话", "Session"), Icon::Sim, crate::icons::TEAL),
            text(if p.wing {
                "Kestrel-E   /   1032"
            } else {
                "X500   /   4001"
            })
            .color(BLUE),
            text(match p.mode {
                Mode::Managed => tr("托管 PX4 和 QGC", "Managed PX4 and QGC"),
                Mode::ExternalQgc => tr("保留已有 QGC", "Existing QGC"),
                Mode::Monitor => tr("只读监听", "Listen only"),
            })
            .size(14)
            .color(MUTED)
        ]
        .padding(if self.compact { 12 } else { 18 })
        .spacing(10);
        if p.mode == Mode::Monitor {
            side = side
                .push(reading(crate::i18n::tr("监听", "Listening"), format!("UDP {}", p.port), BLUE))
                .push(
                text(crate::i18n::tr("仅接受 PX4 1/1。首次收到有效心跳后锁定来源地址。启动参数与 HIL 指标不可用。", "PX4 1/1 only. Source locks on the first valid heartbeat. No startup or HIL metrics."))
                    .size(14)
                    .color(MUTED),
            );
        } else {
            let session = &p.session;
            let version = session["version"]
                .as_str()
                .unwrap_or(crate::i18n::tr("1.18.x 目标", "Target 1.18.x"));
            side = side.push(reading("PX4", version, MUTED));
            let (mission, route) = if p.wing {
                (
                    tr("着陆任务 · 8 项", "Landing · 8 items"),
                    tr(
                        "滑轨弹射、右盘旋、草带腹降。",
                        "Rail launch, right orbit and belly landing.",
                    ),
                )
            } else if p.continuous_orbit {
                (
                    tr("Box60 · 31 项", "Box60 · 31 items"),
                    tr(
                        "连续盘旋一圈，沿矩形航线飞行后返航。",
                        "One continuous orbit, a box and return to launch.",
                    ),
                )
            } else {
                (
                    tr("Box60 · 31 项", "Box60 · 31 items"),
                    tr(
                        "沿圆形航点和矩形航线飞行后返航。",
                        "Circular waypoints, a box and return to launch.",
                    ),
                )
            };
            side = side
                .push(horizontal_rule(1))
                .push(crate::icons::heading(mission, Icon::Route, AMBER))
                .push(text(route).size(14).color(MUTED));
            if p.expanded == Some(Section::Diagnostics) {
                side = side
                    .push(horizontal_rule(1))
                    .push(text(tr("通信与时序", "Links and timing")).size(16))
                    .push(
                        text(if p.wing {
                            "JSBSim 250 Hz   /   GPS 10 Hz"
                        } else {
                            "JSBSim 250 Hz   /   GPS 30 Hz"
                        })
                        .size(14)
                        .color(MUTED),
                    )
                    .push(reading(
                        tr("实例 / 系统 ID", "Instance / SYSID"),
                        "0   /   1",
                        MUTED,
                    ));
                if let Some(commit) = session["commit"].as_str() {
                    side = side.push(reading(
                        crate::i18n::tr("构建", "Build"),
                        commit.chars().take(12).collect::<String>(),
                        MUTED,
                    ));
                }
                if p.active && !p.doctor {
                    for (label, key) in [
                        (crate::i18n::tr("模拟器 PID", "Sim PID"), "sim_pid"),
                        ("PX4 PID", "px_pid"),
                        ("QGC PID", "qgc_pid"),
                    ] {
                        if let Some(id) = session[key].as_u64() {
                            side = side.push(reading(label, id.to_string(), BLUE));
                        }
                    }
                }
                side = side
                    .push(reading("HIL  /  TCP", "4560", MUTED))
                    .push(reading("PX4  /  UDP", "18570 → 14559", MUTED))
                    .push(reading(
                        "QGC  /  UDP",
                        if p.mode == Mode::Managed {
                            "14550"
                        } else {
                            crate::i18n::tr("14550 · 外部", "14550 · external")
                        },
                        MUTED,
                    ))
                    .push(reading(
                        crate::i18n::tr("辅助  /  UDP", "Aux / UDP"),
                        if p.wing {
                            "14540 / 14580"
                        } else {
                            "14562 / 14580"
                        },
                        MUTED,
                    ))
                    .push(reading(
                        crate::i18n::tr("载荷与云台", "Payload"),
                        "14280 / 13030",
                        MUTED,
                    ));
                let stamp = match session["stamp"].as_str() {
                    Some("source_requested") => crate::i18n::tr(
                        "已请求源时间戳 · 需逐帧复核",
                        "Source stamps requested · verify per frame",
                    ),
                    Some("source_off") => crate::i18n::tr(
                        "检测到补丁 · 未启用源时间戳",
                        "Patch detected · source stamps off",
                    ),
                    Some(_) => crate::i18n::tr(
                        "发布时钟 · 无法证明执行器源帧",
                        "Publication time · source frame unknown",
                    ),
                    None => crate::i18n::tr(
                        "环境检查会识别时间戳能力",
                        "Setup check detects timestamp support",
                    ),
                };
                side = side.push(text(stamp).size(13).color(MUTED));
                if let Some(h) = p.snapshot.as_ref().and_then(|s| s.hil) {
                    let live = p.active
                        && !p.stale()
                        && p.snapshot.as_ref().is_some_and(|s| s.fresh(s.hil_ms));
                    side = side
                        .push(horizontal_rule(1))
                        .push(
                            text(if live {
                                crate::i18n::tr("HIL  /  最近 1 仿真秒", "HIL / last sim second")
                            } else {
                                crate::i18n::tr("HIL  /  最后采样", "HIL / last sample")
                            })
                            .size(16),
                        )
                        .push(reading(
                            crate::i18n::tr("真值请求", "Truth request"),
                            match h.truth_us {
                                None => crate::i18n::tr("默认 10 Hz", "Default 10 Hz").into(),
                                Some(0) => crate::i18n::tr("停发", "Off").into(),
                                Some(n) => format!("{:.1} Hz", 1e6 / n as f64),
                            },
                            BLUE,
                        ));
                    if let Some(r) = h.rates {
                        for (label, value) in [
                            (crate::i18n::tr("传感器", "Sensors"), r.sensor),
                            ("GPS", r.gps),
                            (crate::i18n::tr("真值", "Truth"), r.truth),
                        ] {
                            side = side.push(reading(label, rate(value), BLUE));
                        }
                        side = side
                            .push(reading(
                                crate::i18n::tr("实时倍率", "Real-time factor"),
                                format!("{:.3} ×", r.rtf),
                                GREEN,
                            ))
                            .push(reading(
                                crate::i18n::tr("峰值抖动", "Peak jitter"),
                                format!("{} µs", r.peak_jitter_us),
                                MUTED,
                            ));
                    } else {
                        side = side.push(
                            text(crate::i18n::tr("正在采样…", "Sampling…"))
                                .color(MUTED)
                                .size(14),
                        );
                    }
                    side = side
                        .push(horizontal_rule(1))
                        .push(reading(
                            crate::i18n::tr("锁步", "Lockstep"),
                            if h.stalled {
                                crate::i18n::tr("超时", "Timeout")
                            } else if !live {
                                crate::i18n::tr("无实时数据", "No live data")
                            } else if h.feedback() {
                                crate::i18n::tr("回包匹配", "Matched")
                            } else {
                                crate::i18n::tr("等待反馈", "Waiting")
                            },
                            mark(live && h.feedback() && !h.stalled),
                        ))
                        .push(reading(
                            crate::i18n::tr("接收 / 拒绝", "Accepted / rejected"),
                            format!("{} / {}", h.accepted, h.rejected),
                            MUTED,
                        ))
                        .push(reading(
                            crate::i18n::tr("等待帧数", "Wait frames"),
                            h.waits.to_string(),
                            MUTED,
                        ))
                        .push(reading(
                            crate::i18n::tr("延长 / 超时", "Extended / timeout"),
                            format!("{} / {}", h.holds, h.misses),
                            mark(h.misses == 0),
                        ))
                        .push(reading(
                            crate::i18n::tr("最长等待", "Max wait"),
                            format!("{:.2} ms", h.max_wait_us as f64 / 1000.),
                            MUTED,
                        ));
                }
            }
        }
        if let Some(dir) = &p.dir {
            side = side.push(horizontal_rule(1));
            if dir.join("aligned_50hz.csv").is_file() {
                side = side.push(action(
                    tr("查看单飞报告", "Flight report"),
                    Action::Report,
                    true,
                    true,
                ));
            }
            side = side.push(action(
                tr("复制日志目录", "Copy log path"),
                Action::Copy(false),
                true,
                false,
            ));
            if p.expanded == Some(Section::Diagnostics) {
                side = side.push(text(dir.display().to_string()).size(12).color(MUTED));
            }
        }
        side
    }
}

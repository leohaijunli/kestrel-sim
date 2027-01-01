use super::{Action, Mode, Panel};
use crate::{Msg, Studio, BLUE, MUTED};
use iced::{
    widget::{
        button, checkbox, column, container, horizontal_rule, horizontal_space, row, text,
        text_input, Column,
    },
    Color, Element,
    Length::Fill,
    Theme,
};
use kestrel_sitl::{Issue, Rate, Snapshot};

const GREEN: Color = iced::color!(0x58d6aa);
const AMBER: Color = iced::color!(0xffbc73);
const RED: Color = iced::color!(0xff8580);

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
        "通过"
    } else {
        "待确认"
    }
}
fn armed(value: bool) -> &'static str {
    if value {
        "已解锁"
    } else {
        "已上锁"
    }
}

fn geo(v: Option<[f64; 3]>) -> String {
    v.map(|[lat, lon, h]| format!("{lat:.7}   {lon:.7}   /   {h:.2} m MSL"))
        .unwrap_or_else(|| "未收到".into())
}

fn age(s: &Snapshot, time: Option<u64>) -> String {
    time.map(|t| format!("{:.1} s 前", s.now_ms.saturating_sub(t) as f64 / 1000.))
        .unwrap_or_else(|| "未收到".into())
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
        "project" => "项目与起点",
        "python" => "Python 与 JSBSim",
        "px4" => "PX4、机架与可执行文件",
        "libraries" => "动态库与依赖",
        "ports" => "端口检查",
        "checked" => "启动前检查",
        "starting" => "启动仿真与 PX4",
        "running" => "仿真运行",
        "report" => "生成飞行报告",
        _ => "启动器",
    }
}

fn reason(issue: Issue) -> (&'static str, &'static str) {
    use Issue::*;
    match issue {
        Hil => ("等待 HIL 数据", "检查模拟器日志及 TCP 4560 连接。"),
        Heartbeat => (
            "等待 PX4 心跳",
            "检查 MAVLink 数据流，目标为 PX4 系统 1、组件 1。",
        ),
        HeartbeatLost => (
            "PX4 心跳中断",
            "超过 3 秒未收到心跳。检查 PX4 进程、调试器和 UDP 链路。",
        ),
        Vehicle => (
            "心跳机型与选择不符",
            "请核对机架编号和 HEARTBEAT 中的机型。",
        ),
        GroundStation => (
            "等待 QGC 心跳",
            "检查 QGC 的 UDP 14550 自动连接和 255/190 心跳。",
        ),
        Imu => ("IMU 未就绪", "检查 SYS_STATUS 中的陀螺仪与加速度计健康位。"),
        Gps => (
            "GPS 未就绪",
            "等待健康的三维定位。核对 GPS_RAW_INT 和 HIL_GPS 频率。",
        ),
        Ekf => (
            "EKF 未就绪",
            "核对 ESTIMATOR_STATUS 的姿态、速度、位置和辅助源有效位。",
        ),
        Origin => (
            "尚未收到 EKF 原点",
            "GPS_GLOBAL_ORIGIN 在原点建立或变化时发送。稍后接入可能错过。",
        ),
        Local => ("等待本地位置", "检查 LOCAL_POSITION_NED 是否持续更新。"),
        Global => ("等待全球位置", "检查 GLOBAL_POSITION_INT 是否持续更新。"),
        Actuator => (
            "执行器反馈中断",
            "近 0.5 仿真秒内没有匹配的 HIL_ACTUATOR_CONTROLS。",
        ),
        Prearm => (
            "PX4 飞前检查未通过",
            "检查 PX4 的 Preflight Fail 日志及 QGC 健康报告。",
        ),
        Denied => (
            "PX4 拒绝解锁",
            "查看命令 400 回执、STATUSTEXT 和 PX4 日志中的拒绝原因。",
        ),
        NoAck => (
            "缺少解锁回执",
            "请求后 3 秒内没有最终 COMMAND_ACK，请核对 QGC 和 PX4 日志。",
        ),
        NotArmed => (
            "解锁回执成功，心跳仍未确认",
            "检查心跳的解锁位和执行器反馈。",
        ),
        Lockstep => (
            "锁步超时",
            "已停止推进。查看模拟器日志中的最后一帧和回包时间。",
        ),
    }
}

impl Panel {
    fn headline(&self) -> (Color, String, String) {
        let stage = self.session["stage"].as_str().unwrap_or_default();
        if let Some(e) = self.session["error"].as_str() {
            if stage == "ports" && e.contains("Address already in use") {
                return (RED, "端口已被占用".into(), e.into());
            }
            if stage == "libraries" {
                return (RED, "动态库检查失败".into(), e.into());
            }
            if self
                .snapshot
                .as_ref()
                .is_some_and(|s| s.issue == Some(Issue::Lockstep))
            {
                return (RED, "锁步超时，仿真已停止".into(), e.into());
            }
            return (RED, format!("{}失败", step_name(stage)), e.into());
        }
        if let Some(e) = &self.error {
            return (RED, "请检查当前操作".into(), e.clone());
        }
        if self.active && self.stopping {
            return (
                BLUE,
                "正在停止".into(),
                "正在保存日志并清理本次启动的进程。".into(),
            );
        }
        if self.dir.is_none() {
            if self.mode == Mode::Monitor {
                return (
                    BLUE,
                    "只读接入外部 PX4".into(),
                    "仅接收本机转发的 MAVLink。停止监听会释放此端口，外部程序继续运行。".into(),
                );
            }
            return (
                BLUE,
                "等待环境检查".into(),
                "限本机 SITL。请断开真实飞控。任务由 QGroundControl 上传和启动。".into(),
            );
        }
        if !self.active {
            if self.doctor && stage == "checked" {
                return (
                    GREEN,
                    "环境检查通过".into(),
                    "启动时会再次检查依赖和端口。任务文件将保存在新运行目录中。".into(),
                );
            }
            if stage == "finished"
                && self
                    .dir
                    .as_ref()
                    .is_some_and(|d| d.join("report.html").is_file())
            {
                return (
                    GREEN,
                    "运行结束 · 报告已保存".into(),
                    "复制报告路径，用浏览器打开 report.html 查看航迹、阶段和估计误差。".into(),
                );
            }
            return (
                MUTED,
                if stage == "finished" {
                    "运行结束"
                } else {
                    "已停止"
                }
                .into(),
                "下方保留最后一次采样和日志。".into(),
            );
        }
        if stage == "report" {
            return (
                BLUE,
                "正在生成报告".into(),
                "正在对齐 ULog 与仿真真值，请等待写入完成。".into(),
            );
        }
        if self.stale() {
            return (
                RED,
                "诊断数据已中断".into(),
                "超过 2 秒没有新快照，请检查模拟器和日志目录。".into(),
            );
        }
        let Some(s) = &self.snapshot else {
            return (
                BLUE,
                format!("正在检查 · {}", step_name(stage)),
                "启动器输出见下方日志。".into(),
            );
        };
        if let Some(tick) = s.paused_tick {
            return (
                BLUE,
                format!("已暂停   /   第 {tick} 帧"),
                "仿真时钟已冻结，可挂接调试器。恢复前请先让 PX4 继续执行。".into(),
            );
        }
        if self.pause_requested {
            return (
                BLUE,
                "正在暂停".into(),
                "等待仿真确认帧号后再挂起 PX4。".into(),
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
                    "QGC 心跳中断".into(),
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
                    "缺少最新的 ESTIMATOR_STATUS，请检查估计器和遥测转发。".into(),
                );
            }
            if issue == Issue::Ekf && !s.gps_healthy {
                return (
                    color,
                    name.into(),
                    "接收机已有定位，PX4 尚未确认 GPS 健康。请检查 EKF2 的 GNSS 融合和质量门限。"
                        .into(),
                );
            }
            return (color, name.into(), detail.unwrap_or(hint).into());
        }
        if s.monitor_only {
            return (
                GREEN,
                "外部遥测已连接".into(),
                "只读监听。无法从单向转发确定 GCS 连接、执行器反馈或 HIL 时序。".into(),
            );
        }
        if let Some(error) = self.session["qgc_error"].as_str() {
            return (AMBER, "请检查 QGC".into(), error.into());
        }
        if s.armed {
            return (
                GREEN,
                format!("已解锁   /   {}", mode(s.mode)),
                format!(
                    "当前任务序号：{}",
                    s.mission
                        .map(|m| m.to_string())
                        .unwrap_or_else(|| "—".into())
                ),
            );
        }
        if let Some(a) = s.arm {
            if a.disarmed_ms.is_some() {
                return (
                    BLUE,
                    "已重新上锁".into(),
                    "核对任务进度和飞行记录中的落地状态。".into(),
                );
            }
            return (
                AMBER,
                "正在确认解锁".into(),
                format!("QGC 命令 400   /   ACK {}   /   等待已解锁心跳", a.ack()),
            );
        }
        if !self.can_control() {
            return (BLUE, "正在启动".into(), "等待 PX4 完成启动脚本。".into());
        }
        if let Some(upload) = s.upload {
            match upload.result {
                Some(0) if upload.count > 0 => {
                    let expected = if self.wing { 8 } else { 31 };
                    if upload.count != expected {
                        return (
                            AMBER,
                            "上传项数与本次计划不符".into(),
                            format!(
                                "PX4 接收了 {} 项，预计 {expected} 项。请在 QGC 重新核对 {}。",
                                upload.count,
                                self.plan()
                            ),
                        );
                    }
                    return (GREEN,"PX4 已接收任务   /   已上锁".into(),format!("{} 项，MISSION_ACK 成功。请在 QGC 核对航线和起点，返回 Fly 后长按 Start Mission。",upload.count));
                }
                Some(n) if n != 0 => {
                    return (
                        RED,
                        "PX4 拒绝任务".into(),
                        format!("MISSION_ACK = {n}。请在 QGC 检查任务和飞控提示。"),
                    )
                }
                None => {
                    return (
                        BLUE,
                        "等待任务上传回执".into(),
                        format!(
                            "QGC 提交了 {} 项，尚未收到 PX4 的 MISSION_ACK。",
                            upload.count
                        ),
                    )
                }
                _ => (),
            }
        }
        (
            GREEN,
            "飞前检查通过   /   已上锁".into(),
            format!(
                "在 QGC 核对并上传 {}，返回 Fly 后长按 Start Mission。",
                self.plan()
            ),
        )
    }

    fn banner(&self) -> Element<'static, Msg> {
        let (color, title, hint) = self.headline();
        container(column![text(title).size(20).color(color), text(hint).size(14)].spacing(5))
            .padding([12, 15])
            .width(Fill)
            .style(move |_: &Theme| {
                container::Style::default()
                    .background(Color { a: 0.075, ..color })
                    .border(
                        iced::Border::default()
                            .rounded(7)
                            .width(1)
                            .color(Color { a: 0.35, ..color }),
                    )
            })
            .into()
    }

    fn logs(&self) -> Element<'static, Msg> {
        let mut tabs = row![action(
            "相关日志",
            Action::Log(None),
            true,
            self.log.is_none()
        )]
        .spacing(5);
        if self.mode != Mode::Monitor {
            for (name, file) in [
                ("启动器", "sitl.log"),
                ("PX4", "px.log"),
                ("模拟器", "sim.log"),
                ("QGC", "qgc.log"),
                ("事件", "events.log"),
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
            text(format!("{}  ·  最新 8 行", self.log_name()))
                .size(12)
                .color(MUTED),
            text(if self.tail.is_empty() {
                "暂无输出".into()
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
        format!("{}   ·   状态未知", age(s, s.px_ms))
    };
    let stars = if s.satellites == 255 {
        "星数未知".into()
    } else {
        format!("{} 星", s.satellites)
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
                "转发未提供".into()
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
            "EKF 估计",
            if s.ekf_fresh() {
                format!("{}   ·   flags 0x{:03x}", yes(s.ekf_ready()), s.flags)
            } else {
                age(s, s.ekf_ms)
            },
            mark(s.ekf_ready())
        ),
        reading("EKF 原点", geo(s.origin), mark(s.origin.is_some())),
        reading("PX4 Home", geo(s.home), MUTED),
        reading(
            "本地 NED",
            s.local
                .filter(|_| s.fresh(s.local_ms))
                .map(|[n, e, d]| format!("{n:.2}    {e:.2}    {d:.2} m"))
                .unwrap_or_else(|| age(s, s.local_ms)),
            mark(s.fresh(s.local_ms))
        ),
        reading(
            "全球位置",
            if s.fresh(s.global_ms) {
                geo(s.global)
            } else {
                age(s, s.global_ms)
            },
            mark(s.fresh(s.global_ms))
        ),
        horizontal_rule(1),
        reading(
            "PX4 飞前检查",
            yes(s.fresh(s.health_ms) && s.prearm),
            mark(s.fresh(s.health_ms) && s.prearm)
        ),
    ]
    .spacing(7);
    if let Some(u) = s.upload {
        let ack = match u.result {
            Some(0) => "ACCEPTED".into(),
            Some(n) => format!("拒绝 {n}"),
            None => "等待回执".into(),
        };
        body = body.push(reading(
            "任务上传",
            format!("{} 项   ·   MISSION_ACK  {ack}", u.count),
            mark(u.result == Some(0)),
        ));
    }
    if !s.monitor_only {
        let feedback = s.hil_ready() && s.hil.is_some_and(|h| h.feedback());
        body = body.push(reading(
            "执行器反馈",
            s.hil
                .filter(|_| feedback)
                .map(|h| format!("匹配  ·  {}   /   {} µs", armed(h.armed), h.reply_us))
                .unwrap_or_else(|| "待确认".into()),
            mark(feedback),
        ));
    }
    if let Some(a) = s.arm {
        body = body
            .push(reading(
                "解锁请求 400",
                format!(
                    "{:.3} s   ·   {}   ·   confirmation {}",
                    a.sent_ms as f64 / 1000.,
                    if a.force { "强制" } else { "常规" },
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
        body = body.push(reading("解锁请求 400", "未观测到", MUTED));
    }
    if let Some(line) = &s.status_text {
        body = body.push(
            text(format!("上次 STATUSTEXT   ·   {line}"))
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
        let mut body = column![].spacing(11);
        if !p.active {
            let project_wing = p.wing && self.project.data.get("powered").is_some();
            let model = row![
                action("X500  ·  4001", Action::Model(false), true, !p.wing),
                action("Kestrel-E  ·  1032", Action::Model(true), true, p.wing),
                horizontal_space(),
                text("外部飞控   /   PX4 SITL").color(BLUE).size(14)
            ]
            .spacing(8)
            .align_y(iced::Center);
            let modes = row![
                action(
                    "启动 PX4 + QGC",
                    Action::Connect(Mode::Managed),
                    true,
                    p.mode == Mode::Managed
                ),
                action(
                    "已有 QGC",
                    Action::Connect(Mode::ExternalQgc),
                    true,
                    p.mode == Mode::ExternalQgc
                ),
                action(
                    "外部 PX4 · 只读",
                    Action::Connect(Mode::Monitor),
                    true,
                    monitor
                ),
            ]
            .spacing(8);
            body = body.push(model).push(modes);
            if monitor {
                body = body.push(
                    row![
                        text("127.0.0.1").size(14).color(MUTED),
                        text_input("14551", &p.port)
                            .on_input(|s| Msg::Sitl(Action::Port(s)))
                            .width(90)
                            .size(14)
                            .padding(7),
                        text("在外部地面站启用 UDP 转发").size(14)
                    ]
                    .align_y(iced::Center)
                    .spacing(10),
                );
            } else {
                if cfg!(windows) {
                    body = body.push(text("WSL2 联调 · 填写 Linux 内的 PX4 和 QGC 路径。首次检查会准备依赖，进度见 sitl.log。").size(14).color(BLUE));
                }
                body = body.push(
                    row![
                        text("PX4").width(46).color(MUTED).size(14),
                        text_input("PX4 SITL 构建目录或源码目录", &self.px4_build)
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
                            text_input("QGroundControl 可执行文件", &self.qgc_executable)
                                .on_input(Msg::QgcExecutable)
                                .size(14)
                                .padding(7)
                        ]
                        .align_y(iced::Center),
                    );
                } else {
                    body = body.push(
                        text("保留已有 QGC，等待本机 UDP 14550。固定翼也由 QGC 手动上传和启动。 ")
                            .color(MUTED)
                            .size(14),
                    );
                }
                if project_wing {
                    body = body.push(
                        text("使用当前项目的 Home、滑轨和固定翼参数")
                            .size(14)
                            .color(BLUE),
                    );
                } else {
                    body = body.push(
                        checkbox("采用当前项目的 Home", p.use_project_home)
                            .text_size(14)
                            .on_toggle(|v| Msg::Sitl(Action::Home(v))),
                    );
                }
                let home = if p.use_project_home || project_wing {
                    format!(
                        "项目   /   {}    {}    {} m MSL",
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
                            "Box60 自动连续盘旋一圈，随后恢复矩形航线",
                            p.continuous_orbit,
                        )
                        .text_size(14)
                        .on_toggle(|v| Msg::Sitl(Action::Orbit(v))),
                    );
                }
            }
            let mut buttons = row![].spacing(8);
            if !monitor {
                buttons = buttons.push(action("检查环境", Action::Check, enabled, false));
            }
            body = body.push(buttons.push(action(p.start_label(), Action::Launch, enabled, true)));
        } else {
            let aircraft = if p.wing {
                "Kestrel-E   /   1032"
            } else {
                "X500   /   4001"
            };
            let connection = match p.mode {
                Mode::Managed => "本次启动 PX4 + QGC",
                Mode::ExternalQgc => "本次启动 PX4   /   外部 QGC",
                Mode::Monitor => "外部 PX4   /   只读监听",
            };
            body = body.push(reading(aircraft, connection, BLUE));
        }
        body = body.push(p.banner());
        if p.active && !monitor && !p.doctor && !p.wing && p.session["stage"] == "running" {
            let (message, color) = match p.session["orbit"].as_str() {
                Some("failed") => (
                    "盘旋助手已退出，请在 QGC 检查模式和航线，并查看 orbit.log",
                    RED,
                ),
                Some("complete") => ("连续盘旋已完成，已请求恢复矩形航线", GREEN),
                Some("checking") => ("盘旋助手正在核对任务或跟踪盘旋进度", BLUE),
                _ => (
                    "在 QGC 上传本次 31 项计划并启动，落地上锁后将自动生成报告",
                    MUTED,
                ),
            };
            body = body.push(text(message).size(14).color(color));
        }
        if p.active && !monitor && !p.doctor {
            let control = p.can_control();
            let paused = p.snapshot.as_ref().and_then(|s| s.paused_tick).is_some();
            let mut buttons = row![
                action("暂停", Action::Pause, control && !p.pause_requested, false),
                action(
                    "单步",
                    Action::Step,
                    control && paused && p.pause_requested && p.stepping.is_none(),
                    false
                ),
                action(
                    "恢复",
                    Action::Resume,
                    p.pause_requested && !p.stopping,
                    p.pause_requested
                )
            ]
            .spacing(7);
            if p.mode == Mode::Managed {
                buttons = buttons.push(action(
                    "重启 QGC",
                    Action::RestartQgc,
                    p.can_restart_qgc(),
                    false,
                ));
            }
            body = body.push(
                buttons
                    .push(action(
                        "复制计划路径",
                        Action::Copy(true),
                        p.dir.as_ref().is_some_and(|d| d.join(p.plan()).is_file()),
                        false,
                    ))
                    .wrap(),
            );
        }
        if let Some(s) = &p.snapshot {
            if p.stale() {
                body = body.push(text("以下为中断前的最后采样").size(14).color(AMBER));
            } else if !p.active {
                body = body.push(
                    text("最后一次采样   /   时间相对采样时刻")
                        .size(14)
                        .color(MUTED),
                );
            }
            body = body.push(preflight(s));
        }
        if p.dir.is_some() {
            body = body.push(horizontal_rule(1)).push(p.logs());
        }
        body.into()
    }

    pub fn sitl_sidebar(&self) -> Column<'static, Msg> {
        let p = &self.sitl;
        let mut side = column![text("会话与链路").size(18)]
            .padding(if self.compact { 12 } else { 18 })
            .spacing(10);
        if p.mode == Mode::Monitor {
            side = side
                .push(reading("监听", format!("UDP {}", p.port), BLUE))
                .push(
                text("仅接受 PX4 1/1。首次收到有效心跳后锁定来源地址。启动参数与 HIL 指标不可用。")
                    .size(14)
                    .color(MUTED),
            );
        } else {
            let session = &p.session;
            let version = session["version"].as_str().unwrap_or("1.18.x 目标");
            side = side.push(reading("PX4", version, BLUE)).push(reading(
                "实例 / 系统 ID",
                "0   /   1",
                MUTED,
            ));
            if let Some(commit) = session["commit"].as_str() {
                side = side.push(reading(
                    "构建",
                    commit.chars().take(12).collect::<String>(),
                    MUTED,
                ));
            }
            if p.active && !p.doctor {
                for (label, key) in [
                    ("模拟器 PID", "sim_pid"),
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
                        "14550 · 外部"
                    },
                    MUTED,
                ))
                .push(reading(
                    "辅助  /  UDP",
                    if p.wing {
                        "14540 / 14580"
                    } else {
                        "14562 / 14580"
                    },
                    MUTED,
                ))
                .push(reading("载荷与云台", "14280 / 13030", MUTED));
            let stamp = match session["stamp"].as_str() {
                Some("source_requested") => "已请求源时间戳 · 需逐帧复核",
                Some("source_off") => "检测到补丁 · 未启用源时间戳",
                Some(_) => "发布时钟 · 无法证明执行器源帧",
                None => "环境检查会识别时间戳能力",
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
                            "HIL  /  最近 1 仿真秒"
                        } else {
                            "HIL  /  最后采样"
                        })
                        .size(16),
                    )
                    .push(reading(
                        "真值请求",
                        match h.truth_us {
                            None => "默认 10 Hz".into(),
                            Some(0) => "停发".into(),
                            Some(n) => format!("{:.1} Hz", 1e6 / n as f64),
                        },
                        BLUE,
                    ));
                if let Some(r) = h.rates {
                    for (label, value) in [("传感器", r.sensor), ("GPS", r.gps), ("真值", r.truth)]
                    {
                        side = side.push(reading(label, rate(value), BLUE));
                    }
                    side = side
                        .push(reading("实时倍率", format!("{:.3} ×", r.rtf), GREEN))
                        .push(reading(
                            "峰值抖动",
                            format!("{} µs", r.peak_jitter_us),
                            MUTED,
                        ));
                } else {
                    side = side.push(text("正在采样…").color(MUTED).size(14));
                }
                side = side
                    .push(horizontal_rule(1))
                    .push(reading(
                        "锁步",
                        if h.stalled {
                            "超时"
                        } else if !live {
                            "无实时数据"
                        } else if h.feedback() {
                            "回包匹配"
                        } else {
                            "等待反馈"
                        },
                        mark(live && h.feedback() && !h.stalled),
                    ))
                    .push(reading(
                        "接收 / 拒绝",
                        format!("{} / {}", h.accepted, h.rejected),
                        MUTED,
                    ))
                    .push(reading("等待帧数", h.waits.to_string(), MUTED))
                    .push(reading(
                        "延长 / 超时",
                        format!("{} / {}", h.holds, h.misses),
                        mark(h.misses == 0),
                    ))
                    .push(reading(
                        "最长等待",
                        format!("{:.2} ms", h.max_wait_us as f64 / 1000.),
                        MUTED,
                    ));
            } else {
                side = side
                    .push(horizontal_rule(1))
                    .push(
                        text(if p.wing {
                            "Kestrel-E  ·  8 项任务\n滑轨弹射、右盘旋、草带腹降。"
                        } else {
                            "X500  ·  31 项任务\n圆形航点、Box 与 RTL。连续 Orbit 需另启助手。"
                        })
                        .size(14),
                    )
                    .push(
                        text(if p.wing {
                            "JSBSim 250 Hz   /   GPS 10 Hz"
                        } else {
                            "JSBSim 250 Hz   /   GPS 30 Hz"
                        })
                        .size(14)
                        .color(MUTED),
                    );
            }
        }
        if let Some(dir) = &p.dir {
            side = side
                .push(horizontal_rule(1))
                .push(action("复制日志目录", Action::Copy(false), true, false))
                .push(text(dir.display().to_string()).size(12).color(MUTED));
            if dir.join("report.html").is_file() {
                side = side.push(action("复制报告路径", Action::Report, true, true));
            }
        }
        side
    }
}

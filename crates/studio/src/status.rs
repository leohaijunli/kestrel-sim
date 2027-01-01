//! The first item on Overview and PX4: the live state, a blocker when present,
//! and one suggested action. Diagnostic history stays in its own section.
use crate::horizontal_rule;
use crate::{
    i18n::tr,
    icons::{icon, Icon, GOLD, GREEN, RED},
    Msg, Studio, BLUE, MUTED,
};
use iced::{
    widget::{column, container, row, text},
    Color, Element,
    Length::Fill,
    Theme,
};

pub struct Status {
    pub state: String,
    pub blocker: Option<String>,
    pub detail: Option<String>,
    pub next: String,
    pub color: Color,
}

impl Status {
    pub fn view(self, control: Option<Element<'static, Msg>>) -> Element<'static, Msg> {
        let color = self.color;
        let badge = if self.blocker.is_some() {
            Icon::Alert
        } else if color == GREEN {
            Icon::Check
        } else if color == GOLD {
            Icon::Clock
        } else {
            Icon::Info
        };
        let label = tr("当前状态", "Current status");
        let (header, title) = match self.blocker {
            Some(reason) => (
                text(format!("{label} · {}", self.state)).size(17),
                column![
                    text(tr("当前阻塞原因", "Blocking issue"))
                        .size(13)
                        .color(color),
                    text(reason).size(21).color(color)
                ]
                .spacing(4),
            ),
            None => (
                text(label).size(14).color(MUTED),
                column![text(self.state).size(22).color(color)],
            ),
        };
        let mut top = row![icon(badge, color, 19), header.width(Fill)]
            .spacing(8)
            .align_y(iced::Center);
        if let Some(control) = control {
            top = top.push(control);
        }
        let mut card = column![top, title].spacing(6);
        if let Some(detail) = self.detail {
            card = card.push(text(detail).size(14).color(MUTED));
        }
        card = card
            .push(horizontal_rule(1))
            .push(
                row![
                    icon(Icon::Arrow, color, 16),
                    text(tr("下一步", "Next step")).size(14).color(MUTED)
                ]
                .spacing(6)
                .align_y(iced::Center),
            )
            .push(text(self.next).size(16));
        container(card)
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
}

impl Studio {
    pub fn overview_status(&self, error: Option<&str>) -> Element<'static, Msg> {
        let mut status = Status {
            state: tr("项目配置已通过检查", "Project settings validated").into(),
            next: tr(
                "核对机型和起点后，点击「保存并启动」。使用外部飞控时，进入「PX4 联调」。",
                "Check the vehicle and Home, then choose Save & run. For PX4, open PX4 SITL.",
            )
            .into(),
            color: GREEN,
            blocker: None,
            detail: None,
        };
        if self.sitl.active() {
            status.state = tr("PX4 会话进行中", "PX4 session active").into();
            status.next = tr(
                "进入「PX4 联调」查看实时状态和下一步。",
                "Open PX4 SITL for live status and next steps.",
            )
            .into();
            status.color = BLUE;
        } else if self.child.is_some() {
            status.color = BLUE;
            if self.output.is_some() {
                status.state = tr("正在导出视频", "Exporting video").into();
                status.next = tr(
                    "等待导出完成，再启动下一次仿真。",
                    "Wait for the export to finish before starting another run.",
                )
                .into();
            } else {
                status.state = tr("仿真程序运行中", "Simulator running").into();
                status.next = tr(
                    "使用右上角的「停止仿真」结束本次运行。修改的参数将在下次启动时生效。",
                    "Use Stop sim to end this run. Changes apply to the next run.",
                )
                .into();
            }
        } else if let Some(cause) = error {
            status.color = RED;
            status.state = tr("配置检查未通过", "Invalid settings").into();
            status.blocker = Some(cause.to_owned());
            status.next = tr(
                "修正提示中的参数，或选择「文件 → 撤销全部修改」恢复已保存配置。",
                "Correct the indicated value or use File → Undo all changes to restore the saved settings.",
            )
            .into();
        } else if let Some(cause) = &self.launch_error {
            status.color = RED;
            status.state = tr("上次启动失败", "Last launch failed").into();
            status.blocker = Some(cause.clone());
            status.next = tr(
                "按提示检查配置文件和仿真程序，再点击「保存并启动」。",
                "Check the configuration and simulator executable, then try Save & run again.",
            )
            .into();
        } else if !self.project.edits.is_empty() {
            status.state = tr("参数已修改，尚未保存", "Unsaved changes").into();
            status.color = GOLD;
            status.next = tr(
                "核对修改后点击「保存」。需要立即仿真时，点击「保存并启动」。",
                "Review the changes and choose Save, or Save & run to start the simulation.",
            )
            .into();
        }
        status.view(None)
    }
}

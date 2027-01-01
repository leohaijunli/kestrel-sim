use crate::{i18n::tr, icons::*, sitl, Msg, Studio, BLUE, MUTED};
use iced::{
    widget::{
        button, column, container, horizontal_rule, horizontal_space, mouse_area, opaque, row,
        stack, text, Column, Space,
    },
    Background, Color, Element,
    Length::Fill,
    Theme,
};

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Menu {
    File,
    Simulation,
    View,
}

impl Menu {
    fn label(self) -> &'static str {
        match self {
            Self::File => tr("文件", "File"),
            Self::Simulation => tr("仿真", "Simulation"),
            Self::View => tr("视图", "View"),
        }
    }
    fn width(self) -> u16 {
        match self {
            Self::Simulation if crate::i18n::english() => 118,
            _ => 78,
        }
    }
    fn left(self, brand: u16) -> u16 {
        brand
            + match self {
                Self::File => 0,
                Self::Simulation => Self::File.width(),
                Self::View => Self::File.width() + Self::Simulation.width(),
            }
    }
}

pub fn subtle(active: bool, status: button::Status) -> button::Style {
    let bg = match status {
        button::Status::Hovered => Some(iced::color!(0x2d4359)),
        button::Status::Pressed => Some(iced::color!(0x182e42)),
        _ if active => Some(iced::color!(0x233e55)),
        _ => None,
    };
    button::Style {
        background: bg.map(Background::Color),
        text_color: if status == button::Status::Disabled {
            iced::color!(0x798695)
        } else if active {
            iced::color!(0x8edaff)
        } else {
            iced::color!(0xe4edf6)
        },
        border: iced::Border::default().rounded(5),
        ..Default::default()
    }
}

fn item(label: &'static str, glyph: Icon, color: Color, msg: Option<Msg>) -> Element<'static, Msg> {
    button(
        row![
            icon(glyph, if msg.is_some() { color } else { MUTED }, 17),
            text(label).size(15)
        ]
        .align_y(iced::Center)
        .spacing(12),
    )
    .padding([9, 12])
    .width(Fill)
    .style(|_, status| subtle(false, status))
    .on_press_maybe(msg)
    .into()
}

impl Studio {
    fn brand_width(&self) -> u16 {
        if self.compact {
            160
        } else {
            198
        }
    }

    fn run_command(&self) -> (&'static str, Msg) {
        if self.sitl.active() {
            (self.sitl.stop_label(), Msg::Stop)
        } else if self.output.is_some() {
            (tr("停止导出", "Stop export"), Msg::Stop)
        } else if self.child.is_some() {
            (tr("停止仿真", "Stop sim"), Msg::Stop)
        } else if self.page == sitl::PAGE {
            (self.sitl.start_label(), Msg::Sitl(sitl::Action::Launch))
        } else {
            (tr("保存并启动", "Save & run"), Msg::Launch)
        }
    }

    pub fn toolbar(&self) -> Element<'static, Msg> {
        let brand = row![
            icon(Icon::Logo, TEAL, 29),
            text(if self.compact {
                "KestrelSim"
            } else {
                "KestrelSim Studio"
            })
            .size(19)
        ]
        .spacing(9)
        .align_y(iced::Center);
        let mut bar =
            row![container(brand).padding([0, 14]).width(self.brand_width())].align_y(iced::Center);
        for menu in [Menu::File, Menu::Simulation, Menu::View] {
            let open = self.menu == Some(menu);
            bar = bar.push(
                button(
                    row![text(menu.label()).size(15), icon(Icon::Down, MUTED, 13)]
                        .align_y(iced::Center)
                        .spacing(6),
                )
                .padding([8, 10])
                .width(menu.width())
                .style(move |_, s| subtle(open, s))
                .on_press(Msg::Menu((!open).then_some(menu))),
            );
        }
        let filename = self
            .project
            .path
            .file_name()
            .unwrap_or_default()
            .to_string_lossy()
            .to_string();
        if self.compact {
            bar = bar.push(horizontal_space());
        } else {
            bar = bar.push(
                text(filename)
                    .size(14)
                    .color(MUTED)
                    .width(Fill)
                    .wrapping(iced::widget::text::Wrapping::None),
            );
        }
        let (run, msg) = self.run_command();
        let stop = matches!(msg, Msg::Stop);
        let waiting = !stop && self.page == sitl::PAGE && self.sitl.needs_check();
        let tint = if stop {
            RED
        } else if waiting {
            MUTED
        } else {
            GREEN
        };
        let actions = row![
            button(
                row![
                    icon(Icon::Globe, TEAL, 17),
                    text(if crate::i18n::english() {
                        "中文"
                    } else {
                        "English"
                    })
                    .size(14)
                ]
                .spacing(6)
                .align_y(iced::Center)
            )
            .style(|_, s| subtle(false, s))
            .padding([8, 9])
            .on_press(Msg::Language),
            button(
                row![
                    icon(Icon::Save, BLUE, 17),
                    text(tr("保存", "Save")).size(14)
                ]
                .spacing(6)
                .align_y(iced::Center)
            )
            .style(|_, s| subtle(false, s))
            .padding([8, 9])
            .on_press(Msg::Save),
            button(
                row![
                    icon(
                        if stop { Icon::Stop } else { Icon::Start },
                        if waiting {
                            GREEN
                        } else {
                            iced::color!(0x101b22)
                        },
                        16
                    ),
                    text(run).size(15)
                ]
                .spacing(7)
                .align_y(iced::Center)
            )
            .padding([9, 13])
            .on_press(msg)
            .style(move |theme, s| {
                if waiting {
                    return subtle(true, s);
                }
                let mut style = button::primary(theme, s);
                style.text_color = iced::color!(0x101b22);
                style.background = Some(Background::Color(match s {
                    button::Status::Hovered => {
                        if stop {
                            iced::color!(0xffa49a)
                        } else {
                            iced::color!(0x7ceac1)
                        }
                    }
                    button::Status::Pressed => {
                        if stop {
                            iced::color!(0xeb786d)
                        } else {
                            iced::color!(0x3eba92)
                        }
                    }
                    _ => tint,
                }));
                style.border = iced::Border::default().rounded(6);
                style
            })
        ]
        .spacing(7)
        .align_y(iced::Center);
        bar = bar.push(actions).push(Space::with_width(14));
        container(bar.width(Fill))
            .height(60)
            .center_y(60)
            .style(|_: &Theme| container::Style::default().background(iced::color!(0x151f2e)))
            .into()
    }

    fn menu_items(&self, menu: Menu) -> Column<'static, Msg> {
        let page = |i| Some(Msg::Page(i));
        match menu {
            Menu::File => column![
                item(
                    tr("保存项目", "Save project"),
                    Icon::Save,
                    BLUE,
                    Some(Msg::Save)
                ),
                item(
                    tr("撤销全部修改", "Undo all changes"),
                    Icon::Undo,
                    GOLD,
                    (!self.project.edits.is_empty()).then_some(Msg::Undo)
                ),
                horizontal_rule(1),
                item(
                    tr("关闭工作台", "Close Studio"),
                    Icon::Close,
                    RED,
                    Some(Msg::Close)
                )
            ],
            Menu::Simulation => {
                let (run, msg) = self.run_command();
                let stop = matches!(msg, Msg::Stop);
                let mut items = column![
                    item(
                        tr("仿真设置", "Simulation settings"),
                        Icon::Controls,
                        BLUE,
                        page(1)
                    ),
                    item(
                        tr("起点与环境", "Home & environment"),
                        Icon::Globe,
                        TEAL,
                        page(2)
                    ),
                    item(
                        tr("天气与风场", "Weather & wind"),
                        Icon::Weather,
                        LILAC,
                        page(9)
                    ),
                    horizontal_rule(1),
                    item(
                        tr("PX4 联调", "PX4 SITL"),
                        Icon::Sim,
                        BLUE,
                        page(sitl::PAGE)
                    )
                ];
                if self.page == sitl::PAGE && self.sitl.can_check() {
                    items = items.push(item(
                        tr("检查环境", "Check setup"),
                        Icon::Check,
                        TEAL,
                        (self.child.is_none() && !self.listening)
                            .then_some(Msg::Sitl(sitl::Action::Check)),
                    ));
                }
                items.push(horizontal_rule(1)).push(item(
                    run,
                    if stop { Icon::Stop } else { Icon::Start },
                    if stop { RED } else { GREEN },
                    Some(msg),
                ))
            }
            Menu::View => column![
                item(tr("项目概览", "Overview"), Icon::Overview, BLUE, page(0)),
                item(tr("摄像机", "Camera"), Icon::Camera, LILAC, page(11)),
                item(tr("多机位导演", "Director"), Icon::Aircraft, TEAL, page(12)),
                item(
                    tr("飞行记录与回放", "Logs & replay"),
                    Icon::Replay,
                    GOLD,
                    page(10)
                ),
                horizontal_rule(1),
                item(
                    tr("切换至 English", "Switch to 中文"),
                    Icon::Globe,
                    TEAL,
                    Some(Msg::Language)
                )
            ],
        }
        .spacing(3)
        .padding(6)
    }

    pub fn with_menu<'a>(&self, center: Element<'a, Msg>) -> Element<'a, Msg> {
        // Keep the workspace mounted while a menu is open. The click shield
        // consumes outside clicks so controls behind a popup never fire.
        let mut layers = stack![center].width(Fill).height(Fill);
        if let Some(menu) = self.menu {
            let shield = mouse_area(Space::new(Fill, Fill))
                .on_press(Msg::Menu(None))
                .on_right_press(Msg::Menu(None))
                .on_scroll(|_| Msg::Menu(None));
            let popup = container(self.menu_items(menu))
                .width(264)
                .style(|_: &Theme| {
                    container::Style::default()
                        .background(iced::color!(0x1c293a))
                        .border(
                            iced::Border::default()
                                .width(1)
                                .color(iced::color!(0x384d63))
                                .rounded(8),
                        )
                        .shadow(iced::Shadow {
                            color: iced::Color {
                                a: 0.42,
                                ..Color::BLACK
                            },
                            offset: iced::Vector::new(0., 7.),
                            blur_radius: 18.,
                        })
                });
            layers = layers.push(opaque(shield)).push(row![
                Space::with_width(menu.left(self.brand_width())),
                opaque(popup)
            ]);
        }
        layers.into()
    }
}

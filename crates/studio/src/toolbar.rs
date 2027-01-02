use crate::horizontal_rule;
use crate::{i18n::tr, icons::*, sitl, Msg, Studio, BLUE, MUTED};
use iced::{
    widget::{
        button, column, container, horizontal_space, mouse_area, opaque, row, stack, text, Column,
        Space,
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
            165
        } else {
            195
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
            icon(Icon::Logo, TEAL, 26),
            text(if self.compact {
                "KestrelSim"
            } else {
                "KestrelSim Studio"
            })
            .size(16)
            .wrapping(iced::widget::text::Wrapping::None)
        ]
        .spacing(7)
        .align_y(iced::Center);
        let mut bar =
            row![container(brand).padding([0, 11]).width(self.brand_width())].align_y(iced::Center);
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
        ]
        .spacing(7)
        .align_y(iced::Center);
        let actions =
            if !stop && self.page == 10 && self.analysis.tab != crate::analysis::Tab::Flight {
                actions
            } else {
                actions.push(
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
                        .align_y(iced::Center),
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
                    }),
                )
            };
        bar = bar.push(actions).push(Space::with_width(14));
        container(bar.width(Fill))
            .height(60)
            .center_y(60)
            .style(|_: &Theme| container::Style::default().background(iced::color!(0x151f2e)))
            .into()
    }

    fn menu_items(&self, menu: Menu) -> Column<'static, Msg> {
        let page = |i: usize| {
            let (glyph, tint) = PAGES[i];
            item(crate::page_labels()[i], glyph, tint, Some(Msg::Page(i)))
        };
        match menu {
            Menu::File => column![
                item(
                    tr("打开项目…", "Open project…"),
                    Icon::Folder,
                    GOLD,
                    Some(Msg::Files(crate::files::Action::Browse))
                ),
                item(
                    tr("从磁盘重新载入", "Reload from disk"),
                    Icon::Orbit,
                    TEAL,
                    Some(Msg::Files(crate::files::Action::Open(
                        self.project.path.clone()
                    )))
                ),
                item(
                    tr("保存项目    Ctrl+S", "Save project    Ctrl+S"),
                    Icon::Save,
                    BLUE,
                    Some(Msg::Save)
                ),
                item(
                    tr("预览与导出 JSON", "Preview & export JSON"),
                    Icon::Layers,
                    LILAC,
                    Some(Msg::Files(crate::files::Action::Preview))
                ),
                horizontal_rule(1),
                item(
                    tr("撤销全部修改", "Undo all changes"),
                    Icon::Undo,
                    GOLD,
                    (self.project.dirty()).then_some(Msg::Files(crate::files::Action::Undo))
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
                    page(1),
                    page(2),
                    page(9),
                    item(
                        tr("本机环境检查", "Local environment"),
                        Icon::Chip,
                        TEAL,
                        Some(Msg::Files(crate::files::Action::Environment(false)))
                    ),
                    horizontal_rule(1),
                    page(sitl::PAGE)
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
                page(0),
                page(11),
                page(12),
                item(
                    crate::analysis::Tab::Csv.label(),
                    Icon::Graph,
                    TEAL,
                    Some(Msg::Analysis(crate::analysis::Action::Tab(
                        crate::analysis::Tab::Csv
                    )))
                ),
                item(
                    crate::page_labels()[10],
                    Icon::Replay,
                    GOLD,
                    Some(Msg::Analysis(crate::analysis::Action::Tab(
                        crate::analysis::Tab::Flight
                    )))
                ),
                item(
                    crate::analysis::Tab::Loop.label(),
                    Icon::Graph,
                    TEAL,
                    Some(Msg::Analysis(crate::analysis::Action::Tab(
                        crate::analysis::Tab::Loop
                    )))
                ),
                item(
                    crate::analysis::Tab::Report.label(),
                    Icon::Layers,
                    LILAC,
                    Some(Msg::Analysis(crate::analysis::Action::Tab(
                        crate::analysis::Tab::Report
                    )))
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

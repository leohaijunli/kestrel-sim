mod diagram;
mod project;
use iced::{
    widget::{
        button, checkbox, column, container, horizontal_rule, horizontal_space, image, pick_list,
        row, scrollable, text, text_input,
    },
    Color, Element, Font,
    Length::Fill,
    Size, Task, Theme,
};
use project::Project;
use std::{
    path::PathBuf,
    process::{Child, Command},
};
const BLUE: Color = iced::color!(0x52b5e8);
const MUTED: Color = iced::color!(0xabbccd);
const PAGES: [&str; 9] = [
    "项目概览",
    "仿真设置",
    "环境与地形",
    "机型与初始状态",
    "JSBSim 动力学",
    "传感器",
    "飞行控制",
    "MAVLink 通信",
    "飞行任务",
];
const TABS: [&str; 4] = ["模型配置", "控制映射", "初始化属性", "模型检查"];
#[derive(Debug, Clone)]
enum Msg {
    Page(usize),
    Tab(usize),
    Vehicle(usize),
    Edit(String, String),
    Save,
    Undo,
    Launch,
    Stop,
    Tick,
    Resolution(String),
    Samples(String),
    Shadows(bool),
    Headless(bool),
    Close,
    Discard,
}
struct Studio {
    project: Project,
    page: usize,
    tab: usize,
    vehicle: usize,
    status: String,
    child: Option<Child>,
    resolution: String,
    samples: String,
    shadows: bool,
    headless: bool,
    closing: bool,
}
fn main() -> iced::Result {
    let path = std::env::args_os()
        .nth(1)
        .or_else(|| std::env::var_os("KESTREL_SIM_CONFIG"))
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../config/kestrel_sim.json")
        });
    let project = Project::open(path).unwrap_or_else(|e| {
        eprintln!("{e}");
        std::process::exit(2)
    });
    let font = if cfg!(windows) {
        "Microsoft YaHei"
    } else if cfg!(target_os = "macos") {
        "PingFang SC"
    } else {
        "Noto Sans CJK SC"
    };
    iced::application("KestrelSim Studio", Studio::update, Studio::view)
        .default_font(Font::with_name(font))
        .window(iced::window::Settings {
            size: Size::new(1280., 800.),
            min_size: Some(Size::new(960., 600.)),
            exit_on_close_request: false,
            ..Default::default()
        })
        .theme(|_| {
            Theme::custom(
                "Graphite".into(),
                iced::theme::Palette {
                    background: iced::color!(0x10141b),
                    text: iced::color!(0xe7edf4),
                    primary: BLUE,
                    success: iced::color!(0x45c995),
                    danger: iced::color!(0xef6b68),
                },
            )
        })
        .subscription(|s| {
            let close = iced::window::close_requests().map(|_| Msg::Close);
            if s.child.is_some() {
                iced::Subscription::batch([
                    close,
                    iced::time::every(std::time::Duration::from_secs(1)).map(|_| Msg::Tick),
                ])
            } else {
                close
            }
        })
        .run_with(|| {
            (
                Studio {
                    project,
                    page: 3,
                    tab: 0,
                    vehicle: 0,
                    status: String::new(),
                    child: None,
                    resolution: "1280x720".into(),
                    samples: "4".into(),
                    shadows: true,
                    headless: false,
                    closing: false,
                },
                Task::none(),
            )
        })
}
impl Studio {
    fn launch(&mut self) -> Result<(), String> {
        if self.child.is_some() {
            return Err("仿真已在运行".into());
        }
        self.project.save()?;
        let name = if self.headless {
            "kestrel_headless"
        } else {
            "kestrel-sim"
        };
        let bin = std::env::current_exe()
            .map_err(|e| e.to_string())?
            .with_file_name(format!("{name}{}", std::env::consts::EXE_SUFFIX));
        let mut cmd = Command::new(&bin);
        cmd.stdin(std::process::Stdio::piped())
            .env("KESTREL_STUDIO_PIPE", "1")
            .env("KESTREL_SIM_CONFIG", &self.project.path)
            .env("KESTREL_RESOLUTION", &self.resolution)
            .env("KESTREL_MSAA", &self.samples)
            .env("KESTREL_SHADOWS", if self.shadows { "1" } else { "0" });
        if self.headless {
            cmd.arg("--realtime");
        }
        self.child = Some(cmd.spawn().map_err(|e| format!("{}  {e}", bin.display()))?);
        Ok(())
    }
    fn update(&mut self, msg: Msg) -> Task<Msg> {
        match msg {
            Msg::Close if !self.project.edits.is_empty() => self.closing = true,
            Msg::Close | Msg::Discard => return iced::exit(),
            Msg::Page(i) => {
                self.page = i;
                self.closing = false
            }
            Msg::Tab(i) => self.tab = i,
            Msg::Vehicle(i) => self.vehicle = i - 1,
            Msg::Edit(k, v) => {
                self.project.edits.insert(k, v);
                self.status.clear();
            }
            Msg::Undo => {
                self.project.edits.clear();
                self.closing = false;
                self.status.clear()
            }
            Msg::Save => {
                self.status = self.project.save().err().unwrap_or_default();
                self.closing = false
            }
            Msg::Stop => {
                if let Some(child) = self.child.as_mut() {
                    drop(child.stdin.take());
                    self.status = "正在停止仿真".into();
                }
            }
            Msg::Launch => self.status = self.launch().err().unwrap_or_default(),
            Msg::Tick => {
                if let Some(child) = &mut self.child {
                    match child.try_wait() {
                        Ok(Some(code)) => {
                            self.status = format!("仿真结束  {code}");
                            self.child = None
                        }
                        Err(e) => self.status = e.to_string(),
                        _ => {}
                    }
                }
            }
            Msg::Resolution(v) => self.resolution = v,
            Msg::Samples(v) => self.samples = v,
            Msg::Shadows(v) => self.shadows = v,
            Msg::Headless(v) => self.headless = v,
        }
        Task::none()
    }
    fn field(&self, label: &str, key: &str) -> Element<'static, Msg> {
        let v = self.project.value(key);
        let k = key.to_owned();
        let options = match key.rsplit('/').next().unwrap() {
            "visual_model" => vec!["iris", "tarot650"],
            "control" => vec!["quad_x", "fixed_wing"],
            "input_mode" => vec!["direct", "hil"],
            "hil_encoding" => vec!["", "unit", "signed", "centered"],
            "demo_mission" => vec!["", "sweep"],
            _ => vec![],
        };
        let input: Element<Msg> = if !options.is_empty() {
            pick_list(
                options.into_iter().map(str::to_owned).collect::<Vec<_>>(),
                Some(v),
                move |s| Msg::Edit(k.clone(), s),
            )
            .width(Fill)
            .into()
        } else if self
            .project
            .data
            .pointer(key)
            .is_some_and(|x| x.is_boolean())
        {
            checkbox("", v == "true")
                .on_toggle(move |b| Msg::Edit(k.clone(), b.to_string()))
                .into()
        } else {
            text_input("默认", &v)
                .on_input(move |s| Msg::Edit(k.clone(), s))
                .padding(8)
                .into()
        };
        row![text(label.to_owned()).width(175), input]
            .align_y(iced::Center)
            .into()
    }
    fn view(&self) -> Element<'_, Msg> {
        let p = &self.project;
        let dirty = !p.edits.is_empty();
        let file = p.path.file_name().unwrap().to_string_lossy().into_owned();
        let top = row![
            text("KestrelSim Studio").size(23),
            text(file).color(MUTED),
            horizontal_space(),
            button("撤销全部")
                .style(button::secondary)
                .on_press_maybe(dirty.then_some(Msg::Undo)),
            button("保存").style(button::secondary).on_press(Msg::Save),
            button(if self.child.is_some() {
                "停止仿真"
            } else {
                "保存并启动"
            })
            .on_press(if self.child.is_some() {
                Msg::Stop
            } else {
                Msg::Launch
            })
        ]
        .align_y(iced::Center)
        .spacing(16)
        .padding(14);
        let mut nav = column![].spacing(6).padding(14);
        for (i, name) in PAGES.iter().enumerate() {
            if i == 0 || i == 3 {
                nav = nav.push(
                    text(if i == 0 { "项目" } else { "飞行器" })
                        .color(MUTED)
                        .size(14),
                );
            }
            nav = nav.push(
                button(text(*name))
                    .width(Fill)
                    .padding(10)
                    .style(if self.page == i {
                        button::primary
                    } else {
                        button::text
                    })
                    .on_press(Msg::Page(i)),
            );
        }
        let prefix = format!("/vehicles/{}/", self.vehicle);
        let val = |k: &str| p.value(&format!("{prefix}{k}"));
        let count = p.data["vehicles"].as_array().unwrap().len();
        let mut body = column![text(PAGES[self.page]).size(27), horizontal_rule(1)]
            .spacing(14)
            .padding(22);
        let fields: &[(&str, &str)] = match self.page {
            0 => {
                body = body.push(text(p.path.display().to_string()).color(MUTED));
                for i in 0..count {
                    body = body.push(
                        button(text(format!(
                            "{}    {}    {}",
                            i + 1,
                            p.value(&format!("/vehicles/{i}/name")),
                            p.value(&format!("/vehicles/{i}/fdm/model"))
                        )))
                        .on_press(Msg::Vehicle(i + 1))
                        .style(button::secondary),
                    );
                }
                &[]
            }
            1 => {
                let hz = p
                    .value("/dt")
                    .parse::<f64>()
                    .ok()
                    .filter(|x| *x > 0.)
                    .map(|x| format!("{:.2} Hz", 1. / x))
                    .unwrap_or_default();
                body = body
                    .push(text("仿真时间").color(BLUE))
                    .push(self.field("时间步长  s", "/dt"))
                    .push(text(hz).color(MUTED))
                    .push(horizontal_rule(1))
                    .push(text("渲染设置   ·   本次启动").color(BLUE))
                    .push(checkbox("无头运行", self.headless).on_toggle(Msg::Headless));
                if !self.headless {
                    body = body
                        .push(row![
                            text("窗口分辨率").width(175),
                            pick_list(
                                ["1280x720", "1600x900", "1920x1080", "2560x1440"],
                                Some(self.resolution.as_str()),
                                |s| Msg::Resolution(s.into())
                            )
                        ])
                        .push(row![
                            text("MSAA").width(175),
                            pick_list(["1", "2", "4"], Some(self.samples.as_str()), |s| {
                                Msg::Samples(s.into())
                            })
                        ])
                        .push(checkbox("场景阴影", self.shadows).on_toggle(Msg::Shadows));
                }
                body = body
                    .push(horizontal_rule(1))
                    .push(text("数据记录").color(BLUE));
                &[("CSV 日志", "/log_csv"), ("UDP 快照", "/snapshot_udp")]
            }
            2 => &[
                ("纬度  °", "/home/lat_deg"),
                ("经度  °", "/home/lon_deg"),
                ("海拔  m", "/home/alt_msl"),
                ("北风分量  m/s", "/wind_ned_mps/0"),
                ("东风分量  m/s", "/wind_ned_mps/1"),
                ("下向风速  m/s", "/wind_ned_mps/2"),
            ],
            3 => {
                body = body
                    .push(
                        image(diagram::preview(val("visual_model") == "tarot650"))
                            .width(Fill)
                            .height(230),
                    )
                    .push(text("初始状态  ·  NED").color(BLUE));
                &[
                    ("名称", "name"),
                    ("外观模型", "visual_model"),
                    ("北向位置  m", "initial/pos_ned/0"),
                    ("东向位置  m", "initial/pos_ned/1"),
                    ("下向位置  m", "initial/pos_ned/2"),
                    ("航向  °", "initial/yaw_deg"),
                    ("俯仰  °", "initial/pitch_deg"),
                    ("横滚  °", "initial/roll_deg"),
                    ("初始空速  m/s", "initial/airspeed_mps"),
                    ("速度向量  JSON", "initial/vel_ned"),
                ]
            }
            4 => {
                let mut tabs = row![].spacing(4);
                for (i, t) in TABS.iter().enumerate() {
                    tabs = tabs.push(
                        button(text(*t).size(14))
                            .style(if self.tab == i {
                                button::primary
                            } else {
                                button::text
                            })
                            .on_press(Msg::Tab(i)),
                    )
                }
                body = body.push(tabs);
                match self.tab {
                    0 => &[
                        ("模型名称", "fdm/model"),
                        ("控制类型", "fdm/control"),
                        ("最小离地高度  m", "fdm/ground_clearance_m"),
                        ("启动发动机", "fdm/start_engines"),
                        ("JSBSim 根目录", "fdm/root_dir"),
                        ("飞机目录", "fdm/aircraft_path"),
                        ("发动机目录", "fdm/engine_path"),
                        ("系统目录", "fdm/systems_path"),
                    ],
                    1 => &[
                        ("HIL 编码", "hil_encoding"),
                        ("通道索引  JSON", "hil_channels"),
                    ],
                    2 => &[("属性表  JSON", "fdm/init_properties")],
                    _ => {
                        body = body.push(text(
                            "检查配置格式与参数范围。模型文件由 JSBSim 启动时加载。",
                        ));
                        &[]
                    }
                }
            }
            5 | 6 => {
                let group = if self.page == 5 {
                    "sensors"
                } else {
                    "autopilot"
                };
                let base = format!("{prefix}{group}");
                for (k, v) in p.data.pointer(&base).unwrap().as_object().unwrap() {
                    if let Some(map) = v.as_object() {
                        body = body.push(text(k).color(BLUE));
                        for sub in map.keys() {
                            body = body.push(self.field(sub, &format!("{base}/{k}/{sub}")));
                        }
                    } else {
                        body = body.push(self.field(k, &format!("{base}/{k}")));
                    }
                }
                &[]
            }
            7 => &[
                ("输入模式", "input_mode"),
                ("系统 ID", "sysid"),
                ("组件 ID", "compid"),
                ("UDP 监听", "udp_bind"),
                ("HIL TCP  JSON", "hil_tcp"),
                ("超时  s", "hil_failsafe_timeout_s"),
            ],
            _ => &[("演示任务", "demo_mission"), ("Rhai 脚本", "script_path")],
        };
        for (label, k) in fields {
            let key = if k.starts_with('/') {
                k.to_string()
            } else {
                format!("{prefix}{k}")
            };
            body = body.push(self.field(label, &key));
        }
        let mut info = column![text("当前飞行器").size(18)].spacing(16).padding(20);
        let names: Vec<_> = (0..count)
            .map(|i| format!("{:02}   {}", i + 1, p.value(&format!("/vehicles/{i}/name"))))
            .collect();
        let selected = names[self.vehicle].clone();
        if count == 1 {
            info = info.push(text(selected).size(20).color(BLUE));
        } else {
            let choices = names.clone();
            info = info.push(
                pick_list(names, Some(selected), move |name| {
                    let index = choices
                        .iter()
                        .position(|s| s == &name)
                        .expect("listed vehicle");
                    Msg::Vehicle(index + 1)
                })
                .width(Fill),
            );
        }
        let visual = match val("visual_model").as_str() {
            "tarot650" => "Tarot 650",
            _ => "Iris",
        };
        let layout = match val("fdm/control").as_str() {
            "quad_x" => "X 型四旋翼",
            _ => "固定翼",
        };
        let control = match val("input_mode").as_str() {
            "direct" => "内置飞控",
            _ => "外部飞控 (HIL)",
        };
        let detail = |label: &'static str, value: String| {
            row![
                text(label).size(14).color(MUTED).width(82),
                text(value).size(15).width(Fill).align_x(iced::Right)
            ]
            .align_y(iced::Center)
        };
        info = info.push(horizontal_rule(1)).push(
            column![
                detail("外观模型", visual.into()),
                detail("动力学", format!("JSBSim · {}", val("fdm/model"))),
                detail("机架构型", layout.into()),
                detail("控制方式", control.into()),
            ]
            .spacing(12),
        );
        if self.page == 4 {
            info = info.push(
                image(diagram::preview(val("visual_model") == "tarot650"))
                    .width(Fill)
                    .height(160),
            );
        }
        info = info
            .push(horizontal_rule(1))
            .push(text("配置检查").size(18))
            .push(match p.draft() {
                Ok(_) => text("●  参数校验通过")
                    .size(15)
                    .color(iced::color!(0x45c995)),
                Err(e) => text(e).color(iced::color!(0xffae68)),
            })
            .push(text(&self.status).color(MUTED));
        let panel = |_: &Theme| container::Style::default().background(iced::color!(0x181e27));
        let center = row![
            container(scrollable(nav))
                .width(195)
                .height(Fill)
                .style(panel),
            scrollable(body.width(Fill)).width(Fill),
            container(scrollable(info.width(Fill)))
                .width(270)
                .height(Fill)
                .style(panel)
        ]
        .height(Fill);
        let mut bottom = row![
            text(if dirty { "未保存" } else { "已保存" }),
            horizontal_space(),
            text("KestrelSim   /   JSBSim").color(MUTED)
        ]
        .padding(10)
        .spacing(12);
        if self.closing {
            bottom = bottom
                .push(button("取消").on_press(Msg::Page(self.page)))
                .push(
                    button("放弃更改并退出")
                        .style(button::danger)
                        .on_press(Msg::Discard),
                );
        }
        column![top, horizontal_rule(1), center, horizontal_rule(1), bottom].into()
    }
}

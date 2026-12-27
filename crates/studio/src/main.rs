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
    Compact(bool),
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
    compact: bool,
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
            let close = iced::Subscription::batch([
                iced::window::close_requests().map(|_| Msg::Close),
                iced::window::resize_events()
                    .map(|(_, size)| Msg::Compact(size.width < 1120. || size.height < 680.)),
            ]);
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
                    compact: false,
                },
                if std::env::var_os("KESTREL_STUDIO_AUTOSTART").as_deref()
                    == Some(std::ffi::OsStr::new("1"))
                {
                    Task::done(Msg::Launch)
                } else {
                    Task::none()
                },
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
            Msg::Compact(v) => self.compact = v,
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
            "demo_mission" => vec!["", "sweep", "orchard", "orchard100", "box60"],
            _ => vec![],
        };
        let input: Element<Msg> = if !options.is_empty() {
            let display = |raw: &str| match raw {
                "iris" => "Iris",
                "tarot650" => "Tarot 650",
                "quad_x" => "X 型四旋翼",
                "fixed_wing" => "固定翼",
                "direct" => "内置飞控  ·  Direct",
                "hil" => "外部飞控  ·  HIL",
                "sweep" => "起飞、盘旋、扫线、返航",
                "orchard" => "林缘低空巡航 · 12 m",
                "orchard100" => "林缘俯瞰 · 100 m",
                "box60" => "盘旋、矩形航线、降落 · 60 m",
                "" if key.ends_with("hil_encoding") => "自动匹配构型",
                "" => "无内置任务",
                "unit" => "Unit   [0, 1]",
                "signed" => "Signed",
                "centered" => "Centered",
                _ => "其他",
            };
            let labels = options.iter().map(|x| display(x)).collect::<Vec<_>>();
            let choices = labels.clone();
            pick_list(labels, Some(display(&v)), move |s| {
                Msg::Edit(
                    k.clone(),
                    options[choices.iter().position(|x| *x == s).unwrap()].into(),
                )
            })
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
            let hint = match key.rsplit('/').next().unwrap() {
                "script_path" => "未启用 · 输入 .rhai 文件路径",
                "snapshot_udp" | "log_csv" => "未启用",
                "hil_tcp" => r#"关闭 · 示例 {"bind":"127.0.0.1:4560"}"#,
                "hil_channels" => "按默认顺序 · 例如 [0,1,2,3]",
                "vel_ned" => "由初始空速与姿态计算",
                "root_dir" => "JSBSim 默认资源目录",
                "aircraft_path" => "自动 · aircraft/",
                "engine_path" => "自动 · engine/",
                "systems_path" => "自动 · systems/",
                "ground_clearance_m" => "使用构型默认值",
                _ => "默认",
            };
            text_input(hint, &v)
                .on_input(move |s| Msg::Edit(k.clone(), s))
                .padding(8)
                .into()
        };
        row![
            text(label.to_owned())
                .size(15)
                .color(MUTED)
                .width(if key.contains("/autopilot/") {
                    225
                } else {
                    175
                }),
            input
        ]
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
                body = body.push(
                    row![
                        text("编号").width(65),
                        text("实例名称").width(Fill),
                        text("外观模型").width(105),
                        text("动力学").width(90)
                    ]
                    .padding(8),
                );
                for i in 0..count {
                    let item = |k: &str| p.value(&format!("/vehicles/{i}/{k}"));
                    body = body.push(
                        button(row![
                            text(format!("{:02}", i + 1)).width(65),
                            text(item("name")).width(Fill),
                            text(if item("visual_model") == "iris" {
                                "Iris"
                            } else {
                                "Tarot 650"
                            })
                            .width(105),
                            text(item("fdm/model")).width(90)
                        ])
                        .width(Fill)
                        .padding(8)
                        .style(if i == self.vehicle {
                            button::primary
                        } else {
                            button::secondary
                        })
                        .on_press(Msg::Vehicle(i + 1)),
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
                    .push(
                        row![self.field("时间步长  s", "/dt"), text(hz).color(BLUE)]
                            .spacing(18)
                            .align_y(iced::Center),
                    )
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
                ("向北风速  m/s", "/wind_ned_mps/0"),
                ("向东风速  m/s", "/wind_ned_mps/1"),
                ("向下风速  m/s", "/wind_ned_mps/2"),
            ],
            3 => {
                body = body
                    .push(
                        image(diagram::preview(val("visual_model") == "tarot650"))
                            .width(Fill)
                            .height(if self.compact { 150 } else { 282 }),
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
            5 => {
                body = body.push(self.field("传感器误差模型", &format!("{prefix}sensors/enabled")));
                for (group, title) in [
                    ("imu_acc", "加速度计  ·  m/s²"),
                    ("imu_gyro", "陀螺仪  ·  rad/s"),
                    ("baro", "气压计  ·  Pa"),
                    ("mag", "磁力计"),
                    ("gps", "GPS"),
                ] {
                    let base = format!("{prefix}sensors/{group}");
                    body = body.push(horizontal_rule(1)).push(text(title).color(BLUE));
                    for key in p.data.pointer(&base).unwrap().as_object().unwrap().keys() {
                        let label = match key.as_str() {
                            "bias" => "偏置",
                            "scale" => "比例误差",
                            "noise_sigma" => "噪声标准差",
                            "drift_sigma_per_s" => "漂移标准差 / 秒",
                            "pos_sigma_m" => "水平位置  m",
                            "alt_sigma_m" => "高度  m",
                            "vel_sigma_mps" => "速度  m/s",
                            "drift_sigma_m_per_s" => "位置漂移  m/s",
                            "satellites" => "卫星数",
                            "cog_sigma_deg" => "航迹角  °",
                            "period_s" => "采样周期  s",
                            _ => key,
                        };
                        body = body.push(self.field(label, &format!("{base}/{key}")));
                    }
                }
                &[]
            }
            6 => {
                let fixed = val("fdm/control") == "fixed_wing";
                if val("input_mode") == "hil" {
                    body = body.push(
                        text("当前由外部飞控接管，以下内置参数在 Direct 模式生效。").color(MUTED),
                    );
                }
                let base = format!("{prefix}autopilot");
                let mut last = "";
                for key in p.data.pointer(&base).unwrap().as_object().unwrap().keys() {
                    let group = key.split('_').next().unwrap();
                    if (!fixed && group == "fw") || (fixed && matches!(group, "mc" | "mpc")) {
                        continue;
                    }
                    if group != last {
                        let title = match group {
                            "mc" => "多旋翼姿态与角速度",
                            "mpc" => "位置与速度控制",
                            "fw" => "固定翼控制",
                            "nav" => "导航",
                            _ => "通用参数",
                        };
                        body = body.push(text(title).color(BLUE));
                        last = group;
                    }
                    body = body.push(self.field(&key.to_uppercase(), &format!("{base}/{key}")));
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
            if *k == "hil_tcp" && val("input_mode") != "hil" {
                body = body.push(text("Direct 模式不使用 HIL 通道").color(MUTED));
                if val("hil_tcp").is_empty() {
                    break;
                }
            }
            if *k == "demo_mission" && val("input_mode") == "hil" {
                body = body.push(
                    text("HIL 模式由外部飞控执行任务。请在 Direct 模式配置内置任务。").color(MUTED),
                );
            }
            let heading = match *k {
                "/home/lat_deg" => "地理原点",
                "/wind_ned_mps/0" => "风速向量  ·  NED 正方向",
                "fdm/model" => "动力学模型",
                "fdm/root_dir" => "资源路径",
                "udp_bind" => "通信端点",
                _ => "",
            };
            if !heading.is_empty() {
                body = body.push(text(heading).color(BLUE));
            }
            let key = if k.starts_with('/') {
                k.to_string()
            } else {
                format!("{prefix}{k}")
            };
            body = body.push(self.field(label, &key));
        }
        let mut info = column![text("当前飞行器").size(18)]
            .spacing(16)
            .padding(if self.compact { 12 } else { 20 });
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
        if self.page == 1 {
            info = column![
                text("运行摘要").size(18),
                text(
                    p.value("/dt")
                        .parse::<f64>()
                        .ok()
                        .filter(|d| *d > 0.)
                        .map(|d| format!("{:.2} Hz", 1. / d))
                        .unwrap_or_else(|| "—".into())
                )
                .size(27)
                .color(BLUE),
                horizontal_rule(1),
                detail("飞行器数量", count.to_string()),
                detail(
                    "运行方式",
                    if self.headless { "无头" } else { "3D 窗口" }.into()
                ),
                detail(
                    "日志",
                    if p.value("/log_csv").is_empty() {
                        "关闭"
                    } else {
                        "启用"
                    }
                    .into()
                )
            ]
            .spacing(15)
            .padding(20);
        }
        if self.page == 4 && !self.compact {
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
                .width(if self.compact { 165 } else { 195 })
                .height(Fill)
                .style(panel),
            scrollable(body.width(Fill)).width(Fill),
            container(scrollable(info.width(Fill)))
                .width(if self.compact { 226 } else { 270 })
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

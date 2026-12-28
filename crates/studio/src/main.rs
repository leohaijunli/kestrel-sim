mod cad;
mod diagram;
mod project;
mod properties;
mod runs;
fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}
fn python() -> std::ffi::OsString {
    std::env::var_os("FLIGHT_SIM_PYTHON").unwrap_or_else(|| {
        if cfg!(windows) {
            "python".into()
        } else {
            "python3".into()
        }
    })
}
const LENSES: [&str; 11] = [
    "远距跟拍",
    "前侧迎拍",
    "侧向跟拍",
    "高位斜俯",
    "垂直俯视",
    "环绕拍摄",
    "自动切镜",
    "自定义跟拍",
    "固定机位 · 锁定飞机",
    "固定机位 · 固定朝向",
    "电影运镜 · 摇臂推拉",
];
fn lens(mode: &str) -> &'static str {
    kestrel_config::config::SHOTS
        .iter()
        .position(|s| *s == mode)
        .map(|i| LENSES[i])
        .unwrap_or("未知")
}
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
const PAGES: [&str; 13] = [
    "项目概览",
    "仿真设置",
    "环境与地形",
    "机型与初始状态",
    "JSBSim 动力学",
    "传感器",
    "飞行控制",
    "MAVLink 通信",
    "飞行任务",
    "天气与风场",
    "飞行记录与回放",
    "摄像机",
    "多机位导演",
];
const TABS: [&str; 4] = ["模型配置", "控制映射", "初始化属性", "模型检查"];
#[derive(Debug, Clone)]
enum Msg {
    Grid,
    Slot(usize),
    CutAt(String),
    ChooseCut(String, usize),
    AddCut,
    RemoveCut(usize),
    BoxCuts,
    CopyCamera,
    Search(String),
    Changed(bool),
    Catalog,
    Filter(String),
    Select(String),
    Number(String),
    Apply(bool),
    Run(String),
    Archive(bool),
    Clean(bool),
    Start(String),
    Duration(String),
    Play(bool),
    Fps(&'static str),
    Speed(&'static str),
    Unit(&'static str),
    Drop(PathBuf),
    Preset(usize),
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
    slot: usize,
    cut_at: String,
    search: String,
    changed: bool,
    props: Vec<properties::Property>,
    filter: String,
    selected: Option<String>,
    number: String,
    run: Option<String>,
    archive: bool,
    clean: bool,
    start: String,
    duration: String,
    fps: &'static str,
    speed: &'static str,
    unit: &'static str,
    model: std::cell::RefCell<Option<(PathBuf, Option<image::Handle>)>>,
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
                iced::event::listen_with(|event, _, _| match event {
                    iced::Event::Window(iced::window::Event::FileDropped(path)) => {
                        Some(Msg::Drop(path))
                    }
                    _ => None,
                }),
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
                    slot: 0,
                    cut_at: "0".into(),
                    search: String::new(),
                    changed: false,
                    props: vec![],
                    filter: String::new(),
                    selected: None,
                    number: String::new(),
                    page: std::env::var("KESTREL_STUDIO_PAGE")
                        .ok()
                        .and_then(|s| s.parse().ok())
                        .filter(|i: &usize| *i < PAGES.len())
                        .unwrap_or(3),
                    run: None,
                    archive: true,
                    clean: false,
                    start: "0".into(),
                    duration: String::new(),
                    fps: "24",
                    speed: "1",
                    unit: "mm",
                    model: Default::default(),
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
    fn launch(&mut self, replay: bool, video: bool, grid: bool) -> Result<(), String> {
        if self.child.is_some() {
            return Err("已有任务运行中".into());
        }
        let (_, cfg) = self.project.draft()?;
        let headless = self.headless && !replay;
        let name = if headless {
            "kestrel_headless"
        } else {
            "kestrel-sim"
        };
        let bin = std::env::current_exe()
            .map_err(|e| e.to_string())?
            .with_file_name(format!("{name}{}", std::env::consts::EXE_SUFFIX));
        let config = if replay {
            let id = self
                .run
                .clone()
                .or_else(|| runs::list(&self.project).into_iter().next())
                .ok_or("没有可回放记录")?;
            let path = runs::root(&self.project).join(id);
            if !path.join("flight.csv").is_file() {
                return Err("记录已移动".into());
            }
            if !self
                .start
                .parse::<f64>()
                .is_ok_and(|n| n.is_finite() && n >= 0.)
            {
                return Err("请输入非负开始时间".into());
            }
            path.join("config.json")
        } else {
            for v in &cfg.vehicles {
                if !v.cad_stl.is_empty()
                    && !self
                        .project
                        .path
                        .parent()
                        .unwrap()
                        .join(&v.cad_stl)
                        .is_file()
                {
                    return Err(format!("找不到 {}", v.cad_stl));
                }
            }
            self.project.save()?;
            if self.archive {
                self.run = None;
                runs::prepare(&self.project)?
            } else {
                self.project.path.clone()
            }
        };
        let csv = config.with_file_name("flight.csv");
        let mut cmd = if video {
            let mut c = Command::new(python());
            let out = config.with_file_name(format!("render-{}.mp4", runs::stamp()));
            c.arg(root().join("tools/native_video.py"))
                .arg(&out)
                .arg("--binary")
                .arg(&bin)
                .arg("--replay")
                .arg(&csv)
                .arg("--config")
                .arg(&config)
                .args([
                    "--start",
                    &self.start,
                    "--fps",
                    self.fps,
                    "--speed",
                    self.speed,
                ]);
            if !self.duration.is_empty() {
                c.arg("--seconds").arg(&self.duration);
            }
            c.stderr(std::fs::File::create(out.with_extension("log")).map_err(|e| e.to_string())?);
            c
        } else {
            Command::new(&bin)
        };
        cmd.stdin(std::process::Stdio::piped())
            .env("KESTREL_STUDIO_PIPE", "1")
            .env("KESTREL_SIM_CONFIG", config)
            .env_remove("KESTREL_REPLAY_CSV")
            .env_remove("KESTREL_FRAMES")
            .env_remove("KESTREL_SHOT")
            .env_remove("KESTREL_CAMERA_DISTANCE")
            .env(
                "KESTREL_CAMERA_JSON",
                serde_json::to_string(&cfg.camera).unwrap(),
            )
            .env(
                "KESTREL_DIRECTOR_JSON",
                serde_json::to_string(&cfg.director).unwrap(),
            )
            .env("KESTREL_GRID", if grid { "1" } else { "0" })
            .env("KESTREL_CLEAN", if self.clean { "1" } else { "0" })
            .env("KESTREL_RESOLUTION", &self.resolution)
            .env("KESTREL_MSAA", &self.samples)
            .env("KESTREL_SHADOWS", if self.shadows { "1" } else { "0" });
        if replay {
            cmd.env("KESTREL_REPLAY_CSV", csv)
                .env("KESTREL_START_SEC", &self.start);
        }
        if headless {
            cmd.arg("--realtime");
        }
        self.child = Some(cmd.spawn().map_err(|e| e.to_string())?);
        Ok(())
    }
    fn update(&mut self, msg: Msg) -> Task<Msg> {
        match msg {
            Msg::Grid => self.status = self.launch(true, false, true).err().unwrap_or_default(),
            Msg::Slot(i) => self.slot = i,
            Msg::CutAt(t) => self.cut_at = t,
            Msg::ChooseCut(t, i) => {
                self.slot = i;
                self.start = t.clone();
                self.cut_at = t;
            }
            Msg::CopyCamera => match self.project.draft() {
                Ok((_, cfg)) => {
                    let camera = serde_json::to_value(cfg.camera).unwrap();
                    for (k, v) in camera.as_object().unwrap() {
                        let s = if let Some(s) = v.as_str() {
                            s.into()
                        } else {
                            v.to_string()
                        };
                        self.project
                            .edits
                            .insert(format!("/director/cameras/{}/{k}", self.slot), s);
                    }
                    self.status.clear();
                }
                Err(e) => self.status = e,
            },
            Msg::AddCut | Msg::RemoveCut(_) | Msg::BoxCuts => {
                use kestrel_config::config::Cut;
                let key = "/director/cuts";
                if let Ok(mut cuts) = serde_json::from_str::<Vec<Cut>>(&self.project.value(key)) {
                    match msg {
                        Msg::AddCut => {
                            let Ok(t) = self.cut_at.parse::<f64>() else {
                                self.status = "请输入切镜秒数".into();
                                return Task::none();
                            };
                            if !t.is_finite() || t < 0. {
                                self.status = "切镜时间须为非负数".into();
                                return Task::none();
                            }
                            cuts.retain(|c| c.time_s != t);
                            cuts.push(Cut {
                                time_s: t,
                                slot: self.slot,
                            });
                            cuts.sort_by(|a, b| a.time_s.total_cmp(&b.time_s));
                        }
                        Msg::RemoveCut(i) if i > 0 && i < cuts.len() => {
                            cuts.remove(i);
                        }
                        Msg::BoxCuts => {
                            cuts = [
                                (0., 2),
                                (6., 1),
                                (20., 0),
                                (40., 3),
                                (65., 1),
                                (83., 0),
                                (100., 3),
                                (125., 1),
                                (155., 0),
                                (190., 2),
                            ]
                            .into_iter()
                            .map(|(time_s, slot)| Cut { time_s, slot })
                            .collect()
                        }
                        _ => {}
                    }
                    self.project
                        .edits
                        .insert(key.into(), serde_json::to_string(&cuts).unwrap());
                    self.project
                        .edits
                        .insert("/director/enabled".into(), "true".into());
                    self.status.clear();
                }
            }

            Msg::Run(v) => self.run = Some(v),
            Msg::Archive(v) => self.archive = v,
            Msg::Clean(v) => self.clean = v,
            Msg::Start(v) => self.start = v,
            Msg::Duration(v) => self.duration = v,
            Msg::Fps(v) => self.fps = v,
            Msg::Speed(v) => self.speed = v,
            Msg::Unit(v) => self.unit = v,
            Msg::Play(video) => {
                self.status = self.launch(true, video, false).err().unwrap_or_default()
            }
            Msg::Drop(src) => {
                if self.page == 3 {
                    match cad::import(&src, &self.project.path, self.unit) {
                        Ok(file) => {
                            self.project
                                .edits
                                .insert(format!("/vehicles/{}/cad_stl", self.vehicle), file);
                            self.status.clear();
                        }
                        Err(e) => self.status = e,
                    }
                }
            }
            Msg::Preset(i) => {
                self.props.clear();
                self.selected = None;
                let values = [
                    [20., 1013., 45., 0., 0., 8., 35., 0.],
                    [16., 1008., 75., 1., 0.2, 90., 12., 0.],
                    [11., 1005., 96., 0., 0.1, 85., 0.6, 0.],
                    [14., 998., 95., 2., 0.4, 98., 3., 18.],
                ][i];
                for (key, v) in [
                    "temperature_c",
                    "pressure_hpa",
                    "humidity_pct",
                    "gust_mps",
                    "turbulence_mps",
                    "cloud_pct",
                    "visibility_km",
                    "rain_mm_h",
                ]
                .iter()
                .zip(values)
                {
                    self.project
                        .edits
                        .insert(format!("/weather/{key}"), v.to_string());
                }
            }
            Msg::Close if !self.project.edits.is_empty() => self.closing = true,
            Msg::Close | Msg::Discard => return iced::exit(),
            Msg::Page(i) => {
                self.page = i;
                self.closing = false
            }
            Msg::Tab(i) => self.tab = i,
            Msg::Vehicle(i) => {
                self.vehicle = i - 1;
                self.props.clear();
                self.selected = None;
            }
            Msg::Search(q) => self.search = q,
            Msg::Changed(v) => self.changed = v,
            Msg::Catalog => {
                self.selected = None;
                self.props.clear();
                match properties::load(&self.project, self.vehicle) {
                    Ok(rows) => {
                        self.props = rows;
                        self.status.clear();
                    }
                    Err(e) => self.status = e,
                }
            }
            Msg::Filter(q) => {
                self.filter = q;
                self.selected = None;
            }
            Msg::Select(k) => {
                let path = format!("/vehicles/{}/fdm/init_properties", self.vehicle);
                self.number = serde_json::from_str::<serde_json::Value>(&self.project.value(&path))
                    .ok()
                    .and_then(|v| v[&k].as_f64())
                    .map(|v| v.to_string())
                    .unwrap_or_default();
                self.selected = Some(k);
            }
            Msg::Number(n) => self.number = n,
            Msg::Apply(set) => {
                if let Some(key) = &self.selected {
                    if self
                        .props
                        .iter()
                        .any(|p| p.name == *key && p.access.contains('W'))
                    {
                        self.status = properties::apply(
                            &mut self.project,
                            self.vehicle,
                            key,
                            set.then_some(self.number.as_str()),
                        )
                        .err()
                        .unwrap_or_default();
                        if !set {
                            self.number.clear();
                        }
                    }
                }
            }
            Msg::Edit(k, v) => {
                if k.contains("/fdm/") || k.starts_with("/weather/") || k.starts_with("/home/") {
                    self.props.clear();
                    self.selected = None;
                }
                self.project.edits.insert(k, v);
                self.status.clear();
            }
            Msg::Undo => {
                self.props.clear();
                self.selected = None;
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
            Msg::Launch => self.status = self.launch(false, false, false).err().unwrap_or_default(),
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
        for (title, pages) in [
            ("01   项目", &[0, 1, 10, 12][..]),
            ("02   仿真环境", &[2, 9, 11][..]),
            ("03   飞行器", &[3, 4, 5][..]),
            ("04   控制与任务", &[6, 7, 8][..]),
        ] {
            nav = nav
                .push(text(title).size(14).color(BLUE))
                .push(horizontal_rule(1));
            for &i in pages {
                nav = nav.push(
                    button(text(PAGES[i]).size(15))
                        .padding([7, 15])
                        .width(Fill)
                        .style(if self.page == i {
                            button::primary
                        } else {
                            button::text
                        })
                        .on_press(Msg::Page(i)),
                );
            }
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
                                [
                                    "1280x720",
                                    "1600x900",
                                    "1920x1080",
                                    "2560x1440",
                                    "3840x2160"
                                ],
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
            12 => {
                let i = self.slot;
                let base = format!("/director/cameras/{i}");
                let mode = p.value(&format!("{base}/mode"));
                let mut tabs = row![].spacing(8);
                for j in 0..4 {
                    tabs = tabs.push(
                        button(
                            text(format!(
                                "{:02}  {}",
                                j + 1,
                                p.value(&format!("/director/names/{j}"))
                            ))
                            .size(14),
                        )
                        .width(Fill)
                        .on_press(Msg::Slot(j))
                        .style(if j == i {
                            button::primary
                        } else {
                            button::secondary
                        }),
                    );
                }
                body = body
                    .push(self.field("按时间轴播放和导出", "/director/enabled"))
                    .push(
                        row![
                            button("四画面预览")
                                .on_press_maybe(self.child.is_none().then_some(Msg::Grid)),
                            button("选择记录 / 导出").on_press(Msg::Page(10)),
                            button("载入 Box60 切镜").on_press(Msg::BoxCuts)
                        ]
                        .spacing(10),
                    )
                    .push(horizontal_rule(1))
                    .push(tabs)
                    .push(self.field("机位名称", &format!("/director/names/{i}")))
                    .push(
                        row![
                            pick_list(LENSES.to_vec(), Some(lens(&mode)), move |label| {
                                let index = LENSES.iter().position(|name| *name == label).unwrap();
                                Msg::Edit(
                                    format!("/director/cameras/{i}/mode"),
                                    kestrel_config::config::SHOTS[index].into(),
                                )
                            })
                            .width(Fill),
                            button("从主镜头复制").on_press(Msg::CopyCamera)
                        ]
                        .spacing(8),
                    );
                let mut fields = vec![("垂直视场角  °", "fov_deg")];
                if mode == "fixed" {
                    body = body.push(self.field("自动变焦", &format!("{base}/auto_frame")));
                }
                if mode == "fixed" || mode == "locked" {
                    fields.extend([
                        ("向北  m", "north_m"),
                        ("向东  m", "east_m"),
                        ("高度  m", "height_m"),
                    ]);
                    if mode == "locked" {
                        fields.extend([("朝向  °", "heading_deg"), ("俯角  °", "pitch_deg")]);
                    }
                } else {
                    fields.push(("基准距离  m", "distance_m"));
                    if mode == "follow" || mode == "crane" {
                        fields.extend([("方位角  °", "azimuth_deg"), ("俯角  °", "elevation_deg")]);
                    }
                    if matches!(mode.as_str(), "orbit" | "auto" | "crane") {
                        fields.push((
                            if mode == "crane" {
                                "运镜周期  s"
                            } else {
                                "环绕周期  s"
                            },
                            "orbit_period_s",
                        ));
                    }
                }
                for (label, key) in fields {
                    body = body.push(self.field(label, &format!("{base}/{key}")));
                }
                body = body
                    .push(horizontal_rule(1))
                    .push(text("切镜时间轴    /    飞行时间").color(BLUE))
                    .push(
                        row![
                            text_input("秒", &self.cut_at)
                                .on_input(Msg::CutAt)
                                .padding(7),
                            button(text(format!("切至 CAM {:02}", i + 1))).on_press(Msg::AddCut)
                        ]
                        .align_y(iced::Center)
                        .spacing(12),
                    );
                if let Ok(cuts) = serde_json::from_str::<Vec<kestrel_config::config::Cut>>(
                    &p.value("/director/cuts"),
                ) {
                    for (index, c) in cuts.iter().enumerate() {
                        body = body.push(
                            row![
                                button(text(format!("{:08.3} s", c.time_s)))
                                    .on_press(Msg::ChooseCut(c.time_s.to_string(), c.slot)),
                                text(format!(
                                    "CAM {:02}    {}",
                                    c.slot + 1,
                                    p.value(&format!("/director/names/{}", c.slot))
                                ))
                                .width(Fill),
                                button("删除")
                                    .on_press_maybe((index > 0).then_some(Msg::RemoveCut(index)))
                            ]
                            .spacing(12)
                            .align_y(iced::Center),
                        );
                    }
                }
                &[]
            }
            9 => {
                let mut presets = row![].spacing(8);
                for (i, name) in ["晴朗", "阴天", "薄雾", "降雨"].iter().enumerate() {
                    presets = presets.push(button(*name).on_press(Msg::Preset(i)));
                }
                body = body
                    .push(presets)
                    .push(text("大气与风场   /   平均风速在环境与地形中配置").color(BLUE));
                &[
                    ("海平面气温  °C", "/weather/temperature_c"),
                    ("海平面气压  hPa", "/weather/pressure_hpa"),
                    ("相对湿度  %", "/weather/humidity_pct"),
                    ("北向阵风  m/s", "/weather/gust_mps"),
                    ("湍流强度  m/s", "/weather/turbulence_mps"),
                    ("随机种子", "/weather/seed"),
                    ("云量  %", "/weather/cloud_pct"),
                    ("能见度  km", "/weather/visibility_km"),
                    ("降雨  mm/h", "/weather/rain_mm_h"),
                    ("太阳方位  °", "/weather/sun_azimuth_deg"),
                    ("太阳高度  °", "/weather/sun_elevation_deg"),
                ]
            }
            10 => {
                let entries = runs::list(p);
                let chosen = self.run.clone().or_else(|| entries.first().cloned());
                let ready = chosen.is_some() && self.child.is_none();
                body = body
                    .push(
                        checkbox("每次启动时单独保存飞行记录", self.archive)
                            .on_toggle(Msg::Archive),
                    )
                    .push(
                        text(runs::root(p).display().to_string())
                            .color(MUTED)
                            .size(13),
                    )
                    .push(
                        pick_list(entries, chosen, Msg::Run)
                            .placeholder("启动一次仿真后选择记录")
                            .width(Fill),
                    )
                    .push(
                        row![
                            text(if p.value("/director/enabled") == "true" {
                                "导演时间轴"
                            } else {
                                lens(&p.value("/camera/mode"))
                            }),
                            button("设置摄像机").on_press(Msg::Page(11)),
                            button("导演").on_press(Msg::Page(12))
                        ]
                        .spacing(14)
                        .align_y(iced::Center),
                    )
                    .push(
                        row![
                            text("起始时间  s").width(128),
                            text_input("0", &self.start).on_input(Msg::Start)
                        ]
                        .align_y(iced::Center),
                    )
                    .push(checkbox("隐藏 HUD", self.clean).on_toggle(Msg::Clean))
                    .push(button("播放记录").on_press_maybe(ready.then_some(Msg::Play(false))))
                    .push(
                        text("空格暂停或继续     ← / → 跳转 5 秒     Home 回到起点")
                            .size(14)
                            .color(MUTED),
                    )
                    .push(horizontal_rule(1))
                    .push(text("原生视频   /   MP4").color(BLUE))
                    .push(
                        row![
                            text("仿真时长  s").width(128),
                            text_input("到末尾", &self.duration).on_input(Msg::Duration),
                            text("帧率"),
                            pick_list(["24", "25", "30", "60"], Some(self.fps), Msg::Fps),
                            text("倍速"),
                            pick_list(["1", "2", "4", "8"], Some(self.speed), Msg::Speed)
                        ]
                        .spacing(8)
                        .align_y(iced::Center),
                    )
                    .push(
                        button("导出到记录目录").on_press_maybe(ready.then_some(Msg::Play(true))),
                    );
                &[]
            }
            11 => {
                let mode = p.value("/camera/mode");
                body = body
                    .push(text("主镜头    /    仿真、回放与导出").color(BLUE))
                    .push(
                        pick_list(LENSES.to_vec(), Some(lens(&mode)), |name| {
                            let i = LENSES.iter().position(|v| *v == name).unwrap();
                            Msg::Edit(
                                "/camera/mode".into(),
                                kestrel_config::config::SHOTS[i].into(),
                            )
                        })
                        .padding(9)
                        .width(Fill),
                    )
                    .push(self.field("垂直视场角  °", "/camera/fov_deg"))
                    .push(horizontal_rule(1));
                if matches!(mode.as_str(), "fixed" | "locked") {
                    body = body
                        .push(text("固定机位    /    相对场景原点").color(BLUE))
                        .push(self.field("向北  m", "/camera/north_m"))
                        .push(self.field("向东  m", "/camera/east_m"))
                        .push(self.field("高度  m", "/camera/height_m"));
                    if mode == "locked" {
                        body = body
                            .push(self.field("朝向  °", "/camera/heading_deg"))
                            .push(self.field("俯角  °", "/camera/pitch_deg"))
                            .push(
                                text("朝向以正北为 0°，顺时针增加。负俯角为仰拍。")
                                    .size(14)
                                    .color(MUTED),
                            );
                    } else {
                        body=body.push(self.field("自动变焦","/camera/auto_frame"))
                            .push(text("镜头跟踪首架飞机。开启自动变焦后以约 3 m 高的范围取景，视场角为广角上限。").size(14).color(MUTED));
                    }
                } else {
                    body = body.push(self.field("基准距离  m", "/camera/distance_m"));
                    if mode == "follow" || mode == "crane" {
                        body = body
                            .push(self.field("方位角  °", "/camera/azimuth_deg"))
                            .push(self.field("俯角  °", "/camera/elevation_deg"))
                            .push(
                                text(if mode == "crane" {
                                    "以正南为 0°，向东为 +90°。俯角基准限制在 6° 至 73°。"
                                } else {
                                    "机尾为 0°，右侧为 +90°。"
                                })
                                .color(MUTED),
                            );
                    }
                    if matches!(mode.as_str(), "orbit" | "auto" | "crane") {
                        body = body.push(self.field(
                            if mode == "crane" {
                                "运镜周期  s"
                            } else {
                                "环绕周期  s"
                            },
                            "/camera/orbit_period_s",
                        ));
                    }
                    if mode == "auto" {
                        body = body.push(text("按飞行时间每 8 秒切换 F1 至 F6。").color(MUTED));
                    }
                }
                body = body.push(button("选择飞行记录与导出").on_press(Msg::Page(10)));
                &[]
            }
            3 => {
                let file = val("cad_stl");
                body = body.push(
                    row![
                        text("3D CAD   /   拖入 STL 导入或更新").color(BLUE),
                        horizontal_space(),
                        text("单位"),
                        pick_list(["mm", "cm", "m"], Some(self.unit), Msg::Unit)
                    ]
                    .spacing(8)
                    .align_y(iced::Center),
                );
                if !file.is_empty() {
                    let path = p.path.parent().unwrap().join(&file);
                    let mut cached = self.model.borrow_mut();
                    if cached.as_ref().is_none_or(|(key, _)| key != &path) {
                        *cached = Some((path.clone(), diagram::custom(&path)));
                    }
                    if let Some((_, Some(handle))) = cached.as_ref() {
                        body = body.push(image(handle.clone()).height(200).width(Fill));
                    } else {
                        body = body.push(text("无法读取外部模型，请重新拖入 STL"));
                    }
                    body = body.push(text(file).size(14).color(MUTED)).push(
                        button("恢复内置模型")
                            .on_press(Msg::Edit(format!("{prefix}cad_stl"), String::new())),
                    );
                } else {
                    body = body.push(
                        image(diagram::preview(val("visual_model") == "tarot650"))
                            .width(Fill)
                            .height(if self.compact { 150 } else { 282 }),
                    );
                }
                body = body.push(text("初始状态  ·  NED").color(BLUE));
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
                    2 => {
                        body = body.push(button("读取模型属性").on_press(Msg::Catalog));
                        if !self.props.is_empty() {
                            let query = self.filter.to_lowercase();
                            let names: Vec<_> = self
                                .props
                                .iter()
                                .filter(|p| p.name.to_lowercase().contains(&query))
                                .map(|p| p.name.clone())
                                .collect();
                            body = body
                                .push(
                                    text(format!("匹配 {} / {} 项", names.len(), self.props.len()))
                                        .color(BLUE),
                                )
                                .push(
                                    text_input("搜索属性路径", &self.filter)
                                        .on_input(Msg::Filter)
                                        .padding(8),
                                )
                                .push(
                                    pick_list(names, self.selected.clone(), Msg::Select)
                                        .placeholder("选择属性")
                                        .width(Fill),
                                );
                            if let Some(prop) = self
                                .props
                                .iter()
                                .find(|p| Some(&p.name) == self.selected.as_ref())
                            {
                                body = body.push(text(format!(
                                    "权限  {}     模型基准值  {}",
                                    prop.access,
                                    prop.value
                                        .map(|v| v.to_string())
                                        .unwrap_or_else(|| "—".into())
                                )));
                                if prop.access.contains('W') {
                                    body = body.push(
                                        row![
                                            text_input("初始化数值", &self.number)
                                                .on_input(Msg::Number)
                                                .padding(7),
                                            button("写入草稿").on_press(Msg::Apply(true)),
                                            button("移除覆盖").on_press(Msg::Apply(false))
                                        ]
                                        .align_y(iced::Center)
                                        .spacing(10),
                                    );
                                }
                            }
                        }
                        &[("属性表  JSON", "fdm/init_properties")]
                    }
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
                let defaults =
                    serde_json::to_value(kestrel_config::config::AutopilotConfig::default())
                        .unwrap();
                body = body.push(
                    row![
                        text_input("搜索飞控参数", &self.search)
                            .on_input(Msg::Search)
                            .padding(8),
                        checkbox("只看非默认值", self.changed).on_toggle(Msg::Changed)
                    ]
                    .spacing(12)
                    .align_y(iced::Center),
                );
                let mut last = "";
                for key in p.data.pointer(&base).unwrap().as_object().unwrap().keys() {
                    let path = format!("{base}/{key}");
                    let value = defaults[key].to_string();
                    let changed = p.value(&path) != value
                        && (defaults[key].as_f64().is_none()
                            || p.value(&path).parse::<f64>().ok() != defaults[key].as_f64());
                    if !key.contains(&self.search.to_lowercase()) || (self.changed && !changed) {
                        continue;
                    }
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
                    body = body.push(
                        row![
                            self.field(&key.to_uppercase(), &path),
                            button(text(format!("默认 {value}")).size(12))
                                .on_press_maybe(changed.then_some(Msg::Edit(path, value)))
                        ]
                        .spacing(8)
                        .align_y(iced::Center),
                    );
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
        if self.page == 12 {
            info=column![text("导演监看").size(18),text("G   四画面 / 单画面").color(BLUE),
                text("单击画面切换到该机位，Enter 恢复时间轴。").size(14).color(MUTED),
                horizontal_rule(1),text("剪辑").size(18),
                text("选择机位并输入飞行秒数。同一时间再次写入会替换原镜头。点击时间即可定位回放起点。").size(14).color(MUTED),
                text("载入 Box60 会替换切镜列表。保存前可撤销全部修改。").size(14).color(MUTED),
                text("启用时间轴后，回放和视频导出共用切镜表。").size(14).color(BLUE)].spacing(14).padding(18);
        }
        if self.page == 11 {
            info = column![
                text("运行时切换").size(18),
                text("不改变已保存配置").color(MUTED).size(14),
                horizontal_rule(1)
            ]
            .spacing(12)
            .padding(18);
            for (i, label) in LENSES.iter().enumerate() {
                info = info.push(row![
                    text(format!("F{}", if i == 10 { 12 } else { i + 1 }))
                        .width(44)
                        .color(BLUE),
                    text(*label).size(14)
                ]);
            }
        }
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

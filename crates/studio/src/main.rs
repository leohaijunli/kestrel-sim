#[macro_use]
mod i18n;
mod analysis;
mod cad;
mod diagram;
mod files;
mod icons;
mod layout;
mod monitor;
mod project;
mod properties;
mod review;
mod runs;
mod sitl;
mod snapshot;
mod status;
mod toolbar;
mod tuning;
mod wing;
mod workbench;
fn root() -> PathBuf {
    let dev = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    kestrel_config::paths::install_root_with_fallback(Some(&dev))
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
fn lenses() -> [&'static str; 11] {
    [
        crate::i18n::tr("远距跟拍", "Long chase"),
        crate::i18n::tr("前侧迎拍", "Front quarter"),
        crate::i18n::tr("侧向跟拍", "Side tracking"),
        crate::i18n::tr("高位斜俯", "High oblique"),
        crate::i18n::tr("垂直俯视", "Top down"),
        crate::i18n::tr("环绕拍摄", "Orbit"),
        crate::i18n::tr("自动切镜", "Auto cuts"),
        crate::i18n::tr("自定义跟拍", "Custom chase"),
        crate::i18n::tr("固定机位 · 锁定飞机", "Fixed · track aircraft"),
        crate::i18n::tr("固定机位 · 固定朝向", "Fixed · static view"),
        crate::i18n::tr("电影运镜 · 摇臂推拉", "Crane dolly"),
    ]
}
fn lens(mode: &str) -> &'static str {
    kestrel_config::config::SHOTS
        .iter()
        .position(|s| *s == mode)
        .map(|i| lenses()[i])
        .unwrap_or(crate::i18n::tr("未知", "Unknown"))
}
use iced::{
    widget::{
        button, checkbox, column, container, horizontal_space, image, pick_list, row, scrollable,
        text, text_input,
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
// Separators should be quieter than editable field borders and placeholder text.
fn horizontal_rule<'a>(height: u16) -> iced::widget::Rule<'a, Theme> {
    iced::widget::horizontal_rule(height).style(|theme| iced::widget::rule::Style {
        color: iced::color!(0x324356),
        ..iced::widget::rule::default(theme)
    })
}
fn page_labels() -> [&'static str; 16] {
    [
        crate::i18n::tr("项目概览", "Overview"),
        crate::i18n::tr("仿真设置", "Simulation"),
        crate::i18n::tr("初始位置与环境", "Home & environment"),
        crate::i18n::tr("CAD 与初始状态", "CAD & initial state"),
        crate::i18n::tr("JSBSim 动力学", "JSBSim dynamics"),
        crate::i18n::tr("传感器", "Sensors"),
        crate::i18n::tr("飞控参数", "Flight controller"),
        crate::i18n::tr("MAVLink 通信", "MAVLink link"),
        crate::i18n::tr("飞行任务", "Mission"),
        crate::i18n::tr("天气与风场", "Weather & wind"),
        crate::i18n::tr("飞行记录与回放", "Logs & replay"),
        crate::i18n::tr("摄像机", "Camera"),
        crate::i18n::tr("多机位导演", "Director"),
        crate::i18n::tr("MAVLink 初值", "MAVLink initial state"),
        crate::i18n::tr("物理参数工作台", "Physics workbench"),
        crate::i18n::tr("PX4 联调", "PX4 SITL"),
    ]
}
fn tab_labels() -> [&'static str; 4] {
    [
        crate::i18n::tr("模型配置", "Model"),
        crate::i18n::tr("控制映射", "Controls"),
        crate::i18n::tr("初始化属性", "Initial properties"),
        crate::i18n::tr("模型检查", "Model checks"),
    ]
}
#[derive(Debug, Clone)]
enum Msg {
    Menu(Option<toolbar::Menu>),
    Analysis(analysis::Action),
    Csv(monitor::Action),
    NavGroup(usize),
    Language,
    FieldHome,
    RestoreHome,
    Airframe(&'static str),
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
    End(String),
    Range(f64, f64),
    Refresh,
    Loaded(u64, Result<std::sync::Arc<review::Review>, String>),
    Play(bool),
    Fps(&'static str),
    Speed(&'static str),
    Browse,
    Physics(bool),
    PowerKit(usize),
    Section(usize),
    Projection(usize),
    Verify,
    Listen,
    Received(u64, Result<snapshot::Sample, String>),
    ImportState,
    Port(String),
    Global(bool),
    Group(&'static str),
    RestoreParam(String),
    Unit(&'static str),
    Drop(PathBuf),
    StartMonitor(PathBuf),
    Preset(usize),
    Page(usize),
    Tab(usize),
    Vehicle(usize),
    Edit(String, String),
    Save,
    Files(files::Action),
    Escape,
    Launch,
    LaunchWingSitl,
    Sitl(sitl::Action),
    Px4Build(String),
    QgcExecutable(String),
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
    dialog: Option<files::Dialog>,
    menu: Option<toolbar::Menu>,
    analysis: analysis::Panel,
    monitor: monitor::Monitor,
    nav_group: Option<usize>,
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
    end: String,
    review: Option<std::sync::Arc<review::Review>>,
    review_generation: u64,
    review_notice: Option<String>,
    fps: &'static str,
    speed: &'static str,
    unit: &'static str,
    model: std::cell::RefCell<Option<(PathBuf, usize, Option<diagram::Drawing>)>>,
    physics_section: usize,
    preview: std::cell::RefCell<Option<(String, iced::widget::image::Handle)>>,
    projection: usize,
    report: Option<properties::Report>,
    group: &'static str,
    port: String,
    global: bool,
    sample: Option<snapshot::Sample>,
    generation: u64,
    listening: bool,
    project: Project,
    page: usize,
    tab: usize,
    vehicle: usize,
    status: String,
    launch_error: Option<String>,
    child: Option<Child>,
    sitl: sitl::Panel,
    px4_build: String,
    qgc_executable: String,
    output: Option<PathBuf>,
    resolution: String,
    samples: String,
    shadows: bool,
    headless: bool,
    closing: bool,
    compact: bool,
}
fn main() -> iced::Result {
    i18n::init();
    let path = std::env::args_os()
        .nth(1)
        .or_else(|| std::env::var_os("KESTREL_SIM_CONFIG"))
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            let dev = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
            let user_default =
                kestrel_config::paths::user_data_dir(Some(&dev)).join("config/kestrel_sim.json");
            if user_default.is_file() {
                user_default
            } else {
                root().join("config/kestrel_sim.json")
            }
        });
    let project = Project::open(path).unwrap_or_else(|e| {
        eprintln!("{e}");
        std::process::exit(2)
    });
    let initial_page = if project.data.get("powered").is_some() {
        14
    } else {
        3
    };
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
            Theme::custom_with_fn(
                "Graphite".into(),
                iced::theme::Palette {
                    background: iced::color!(0x10141b),
                    text: iced::color!(0xe7edf4),
                    primary: BLUE,
                    success: iced::color!(0x45c995),
                    danger: iced::color!(0xef6b68),
                },
                |palette| {
                    use iced::theme::palette::{Extended, Pair};
                    let mut colors = Extended::generate(palette);
                    let surface = |color| Pair::new(color, palette.text);
                    colors.background.weak = surface(iced::color!(0x1c2b3e));
                    colors.background.strong = surface(iced::color!(0x8295ab));
                    colors.secondary.base = surface(iced::color!(0x253c53));
                    colors.secondary.strong = surface(iced::color!(0x34536f));
                    colors.primary.strong = Pair::new(iced::color!(0x56beef), palette.background);
                    colors
                },
            )
        })
        .subscription(|s| {
            let close = iced::Subscription::batch([
                iced::event::listen_with(|event, _, _| match event {
                    iced::Event::Keyboard(iced::keyboard::Event::KeyPressed {
                        key: iced::keyboard::Key::Named(iced::keyboard::key::Named::Escape),
                        ..
                    }) => Some(Msg::Escape),
                    iced::Event::Keyboard(iced::keyboard::Event::KeyPressed {
                        key: iced::keyboard::Key::Character(key),
                        modifiers,
                        ..
                    }) if modifiers.command() && key.eq_ignore_ascii_case("s") => Some(Msg::Save),
                    iced::Event::Window(iced::window::Event::Unfocused) => Some(Msg::Menu(None)),
                    iced::Event::Window(iced::window::Event::FileDropped(path)) => {
                        Some(Msg::Drop(path))
                    }
                    _ => None,
                }),
                iced::window::close_requests().map(|_| Msg::Close),
                iced::window::resize_events()
                    .map(|(_, size)| Msg::Compact(size.width < 1120. || size.height < 680.)),
            ]);
            let close = if s.page == 10 && s.analysis.tab == analysis::Tab::Csv && s.monitor.live {
                iced::Subscription::batch([
                    close,
                    iced::time::every(std::time::Duration::from_secs(1))
                        .map(|_| Msg::Csv(monitor::Action::Poll)),
                ])
            } else {
                close
            };
            if s.child.is_some() || s.sitl.active() {
                let period = if s.sitl.active() { 250 } else { 1000 };
                iced::Subscription::batch([
                    close,
                    iced::time::every(std::time::Duration::from_millis(period)).map(|_| Msg::Tick),
                ])
            } else {
                close
            }
        })
        .run_with(move || {
            (
                Studio::new(
                    project,
                    std::env::var("KESTREL_STUDIO_PAGE")
                        .ok()
                        .and_then(|s| s.parse().ok())
                        .filter(|i: &usize| *i < page_labels().len())
                        .unwrap_or(initial_page),
                ),
                if let Some(path) = std::env::var_os("KESTREL_STUDIO_CSV") {
                    Task::done(Msg::StartMonitor(PathBuf::from(path)))
                } else if std::env::var_os("KESTREL_STUDIO_AUTOSTART").as_deref()
                    == Some(std::ffi::OsStr::new("1"))
                {
                    Task::done(Msg::Launch)
                } else if std::env::var("KESTREL_STUDIO_PAGE").as_deref() == Ok("10") {
                    Task::done(Msg::Refresh)
                } else {
                    Task::none()
                },
            )
        })
}
impl Studio {
    fn new(project: Project, page: usize) -> Self {
        Studio {
            dialog: None,
            menu: None,
            analysis: Default::default(),
            monitor: Default::default(),
            nav_group: None,
            sitl: sitl::Panel::new(&project),
            project,
            slot: 0,
            cut_at: "0".into(),
            search: String::new(),
            changed: false,
            props: vec![],
            filter: String::new(),
            selected: None,
            number: String::new(),
            page,
            run: None,
            archive: true,
            clean: false,
            start: "0".into(),
            end: String::new(),
            review: None,
            review_generation: 0,
            review_notice: None,
            fps: "24",
            speed: "1",
            unit: "mm",
            model: Default::default(),
            physics_section: 0,
            preview: Default::default(),
            projection: 0,
            report: None,
            group: crate::i18n::tr("全部", "All"),
            port: "14551".into(),
            global: true,
            sample: None,
            generation: 0,
            listening: false,
            tab: 0,
            vehicle: 0,
            status: String::new(),
            launch_error: None,
            child: None,
            px4_build: std::env::var("PX4_BUILD").unwrap_or_default(),
            qgc_executable: std::env::var("QGC_EXECUTABLE").unwrap_or_default(),
            output: None,
            resolution: "1280x720".into(),
            samples: "4".into(),
            shadows: true,
            headless: false,
            closing: false,
            compact: false,
        }
    }
    fn invalidate(&mut self) {
        self.report = None;
        self.sample = None;
        self.generation += 1;
        self.listening = false;
    }
    fn refresh(&mut self) -> Task<Msg> {
        self.review_generation += 1;
        self.review = None;
        let entries = runs::list(&self.project);
        self.run = self
            .run
            .take()
            .filter(|id| entries.contains(id))
            .or_else(|| entries.into_iter().next());
        let Some(id) = &self.run else {
            self.review_notice = None;
            return Task::none();
        };
        let dir = runs::root(&self.project).join(id);
        let generation = self.review_generation;
        self.review_notice = Some(crate::i18n::tr("正在分析记录…", "Reading flight log…").into());
        Task::perform(
            async move { review::Review::load(&dir).map(std::sync::Arc::new) },
            move |r| Msg::Loaded(generation, r),
        )
    }
    fn launch(&mut self, replay: bool, video: bool, grid: bool) -> Result<(), String> {
        if self.child.is_some() || self.sitl.active() {
            return Err(crate::i18n::tr("已有任务运行中", "A task is already running").into());
        }
        let (_, cfg) = self.project.draft()?;
        let mut clip = None;
        let (config, wing) = if replay {
            let id = self
                .run
                .clone()
                .or_else(|| runs::list(&self.project).into_iter().next())
                .ok_or(crate::i18n::tr("没有可回放记录", "No flight to replay"))?;
            let path = runs::root(&self.project).join(id);
            if !path.join("flight.csv").is_file() {
                return Err(crate::i18n::tr("记录已移动", "Flight log moved").into());
            }
            let review = match &self.review {
                Some(r) => r.clone(),
                None => std::sync::Arc::new(review::Review::load(&path)?),
            };
            clip = Some(review.interval(&self.start, &self.end)?);
            // SITL archives can have a different airframe from the editor.
            (path.join("config.json"), review.powered)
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
                    return Err(tr_format!("找不到 {}", "Cannot find {}", v.cad_stl));
                }
            }
            self.project.save()?;
            let config = if self.archive {
                self.run = None;
                self.review = None;
                self.review_generation += 1;
                self.start = "0".into();
                self.end.clear();
                runs::prepare(&self.project)?
            } else {
                self.project.path.clone()
            };
            (config, self.project.data.get("powered").is_some())
        };
        if wing && (grid || video) {
            return Err(crate::i18n::tr(
                "动力试飞请使用原生轨迹导出脚本",
                "Use the native track export script for powered flights",
            )
            .into());
        }
        let headless = self.headless && !replay && !wing;
        let name = if headless {
            "kestrel_headless"
        } else {
            "kestrel-sim"
        };
        let bin = std::env::current_exe()
            .map_err(|e| e.to_string())?
            .with_file_name(format!("{name}{}", std::env::consts::EXE_SUFFIX));
        let mut csv = config.with_file_name("flight.csv");
        if wing && !replay {
            let folder = if self.archive {
                config.parent().unwrap().to_path_buf()
            } else {
                runs::root(&self.project).join("latest")
            };
            let result = Command::new(python())
                .arg(root().join("python/rail.py"))
                .arg("--config")
                .arg(&config)
                .arg("--out")
                .arg(&folder)
                .output()
                .map_err(|e| e.to_string())?;
            if !result.status.success() {
                return Err(String::from_utf8_lossy(&result.stderr)
                    .lines()
                    .last()
                    .unwrap_or(crate::i18n::tr("动力试飞失败", "Powered flight failed"))
                    .to_string());
            }
            csv = folder.join("flight.csv");
        }
        let mut output = None;
        let mut cmd = if video {
            let mut c = Command::new(python());
            let out = config.with_file_name(format!("render-{}.mp4", runs::stamp()));
            output = Some(out.clone());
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
            let (a, b) = clip.ok_or(crate::i18n::tr("缺少导出区间", "Select an export range"))?;
            c.arg("--seconds").arg(format!("{:.9}", b - a));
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
        cmd.env_remove("KESTREL_END_SEC").env_remove("KESTREL_RAIL");
        if wing {
            cmd.env("KESTREL_RAIL", "1")
                .env("KESTREL_REPLAY_CSV", &csv)
                .env_remove("KESTREL_START_SEC");
        }
        if let Some((_, b)) = clip {
            cmd.env("KESTREL_END_SEC", b.to_string())
                .env("KESTREL_REPLAY_CSV", csv)
                .env("KESTREL_START_SEC", &self.start);
        }
        if headless {
            cmd.arg("--realtime");
        }
        self.child = Some(cmd.spawn().map_err(|e| e.to_string())?);
        self.launch_error = None;
        self.output = output;
        Ok(())
    }
    fn update(&mut self, msg: Msg) -> Task<Msg> {
        if !matches!(
            &msg,
            Msg::Tick
                | Msg::Compact(_)
                | Msg::Received(..)
                | Msg::Loaded(..)
                | Msg::Csv(
                    monitor::Action::Loaded(..)
                        | monitor::Action::Poll
                        | monitor::Action::Gesture(_)
                )
                | Msg::Analysis(analysis::Action::Finished(_))
        ) {
            self.menu = None;
        }
        match msg {
            Msg::Escape | Msg::Close if self.installing() => {}
            Msg::Escape => self.dialog = None,
            Msg::Files(action) => return self.file_action(action),
            Msg::Save | Msg::Drop(_) if self.dialog.is_some() => {}
            Msg::Menu(menu) => self.menu = menu,
            Msg::Csv(a) => return self.monitor.update(a),
            Msg::Analysis(a) => return self.analysis_action(a),
            Msg::NavGroup(group) => self.nav_group = Some(group),
            Msg::Language => {
                let group = tuning::group_index(self.group);
                self.status = i18n::toggle()
                    .err()
                    .map(|e| e.to_string())
                    .unwrap_or_default();
                self.group = tuning::groups()[group];
            }
            Msg::Grid => self.status = self.launch(true, false, true).err().unwrap_or_default(),
            Msg::Slot(i) => self.slot = i,
            Msg::CutAt(t) => self.cut_at = t,
            Msg::ChooseCut(t, i) => {
                self.slot = i;
                self.end.clear();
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
                                self.status =
                                    crate::i18n::tr("请输入切镜秒数", "Enter cut time in seconds")
                                        .into();
                                return Task::none();
                            };
                            if !t.is_finite() || t < 0. {
                                self.status = crate::i18n::tr(
                                    "切镜时间须为非负数",
                                    "Cut time cannot be negative",
                                )
                                .into();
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

            Msg::Run(v) => {
                self.run = Some(v);
                self.start = "0".into();
                self.end.clear();
                return self.refresh();
            }
            Msg::Refresh => return self.refresh(),
            Msg::Loaded(generation, result) => {
                if self.review_generation == generation {
                    match result {
                        Ok(r) => {
                            self.review = Some(r);
                            self.review_notice = None;
                        }
                        Err(e) => {
                            self.review_notice =
                                Some(tr_format!("记录读取失败 · {e}", "Could not read log · {e}"))
                        }
                    }
                }
            }
            Msg::Range(a, b) => {
                self.start = a.to_string();
                self.end = b.to_string();
            }
            Msg::Archive(v) => self.archive = v,
            Msg::Clean(v) => self.clean = v,
            Msg::Start(v) => self.start = v,
            Msg::End(v) => self.end = v,
            Msg::Fps(v) => self.fps = v,
            Msg::Speed(v) => self.speed = v,
            Msg::Browse => match cad::choose(cad::FileKind::Stl) {
                Ok(Some(file)) => return self.update(Msg::Drop(file)),
                Ok(None) => {}
                Err(e) => self.status = e,
            },
            Msg::PowerKit(i) => {
                let (kv, d, ct, cq) = match i {
                    0 => ("420", "12", "0.071", "0.0044"),
                    1 => ("380", "13", "0.069", "0.0042"),
                    _ => ("340", "14", "0.068", "0.0041"),
                };
                for (key, val) in [
                    ("kv", kv),
                    ("diameter_in", d),
                    ("ct", ct),
                    ("cq", cq),
                    ("enabled", "true"),
                ] {
                    self.project.edits.insert(
                        format!("/vehicles/{}/fdm/physics/power/{key}", self.vehicle),
                        val.into(),
                    );
                }
                self.invalidate();
                self.props.clear();
                self.selected = None;
            }
            Msg::Section(i) => self.physics_section = i,
            Msg::Physics(enable) => {
                let path = format!("/vehicles/{}/fdm", self.vehicle);
                let model = self.project.value(&format!("{path}/model"));
                let data = kestrel_config::physics::Physics::preset(&model).filter(|_| enable);
                self.replace_physics(data);
            }
            Msg::Projection(i) => self.projection = i,
            Msg::Group(g) => self.group = g,
            Msg::RestoreParam(k) => {
                self.project.edits.remove(&k);
            }
            Msg::Verify => {
                self.report = None;
                match properties::check(&self.project, self.vehicle) {
                    Ok(r) => {
                        self.status.clear();
                        self.report = Some(r)
                    }
                    Err(e) => self.status = e,
                }
            }
            Msg::Port(s) => {
                self.invalidate();
                self.port = s;
                self.status.clear()
            }
            Msg::Global(v) => {
                self.invalidate();
                self.global = v;
                self.status.clear()
            }
            Msg::Listen => {
                let Ok(port) = self.port.parse::<u16>() else {
                    self.status =
                        crate::i18n::tr("请输入有效 UDP 端口", "Enter a valid UDP port").into();
                    return Task::none();
                };
                let cfg = match self.project.draft() {
                    Ok((_, c)) => c,
                    Err(e) => {
                        self.status = e;
                        return Task::none();
                    }
                };
                let v = &cfg.vehicles[self.vehicle];
                let (sys, comp, home, global) = (v.sysid, v.compid, cfg.home, self.global);
                self.invalidate();
                self.listening = true;
                self.status =
                    crate::i18n::tr("正在接收本机遥测…", "Receiving local telemetry…").into();
                let gen = self.generation;
                return Task::perform(
                    async move { snapshot::receive(port, sys, comp, home, global) },
                    move |r| Msg::Received(gen, r),
                );
            }
            Msg::Received(gen, r) => {
                if self.generation == gen {
                    self.listening = false;
                    match r {
                        Ok(s) => {
                            self.sample = Some(s);
                            self.status = crate::i18n::tr(
                                "已收到快照，等待确认",
                                "Snapshot received. Confirm to apply.",
                            )
                            .into()
                        }
                        Err(e) => self.status = e,
                    }
                }
            }
            Msg::ImportState => {
                if let Some(sample) = self.sample.take() {
                    sample.apply(&mut self.project, self.vehicle);
                    self.invalidate();
                    self.props.clear();
                    self.selected = None;
                    self.status = crate::i18n::tr(
                        "初值已写入草稿，保存后在下次启动生效",
                        "Initial state added to draft. Save and restart to apply.",
                    )
                    .into();
                }
            }
            Msg::Unit(v) => self.unit = v,
            Msg::Play(video) => {
                self.status = self.launch(true, video, false).err().unwrap_or_default()
            }
            Msg::StartMonitor(src) => {
                return self.start_csv(
                    src,
                    std::env::var("KESTREL_STUDIO_LIVE").as_deref() == Ok("1"),
                )
            }
            Msg::Drop(src) => {
                if src
                    .extension()
                    .is_some_and(|ext| ext.eq_ignore_ascii_case("csv"))
                {
                    return self.open_csv(src);
                }
                if self.page == 10 && self.analysis.tab == analysis::Tab::Csv {
                    return Task::none();
                }
                if src
                    .extension()
                    .is_some_and(|ext| ext.eq_ignore_ascii_case("json"))
                {
                    return self.file_action(files::Action::Open(src));
                }
                if self.page == 10 && self.analysis.tab != analysis::Tab::Flight {
                    return self
                        .analysis_action(analysis::Action::Path(src.to_string_lossy().into()));
                }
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
                self.invalidate();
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
            Msg::Close if self.dialog.is_some() => self.dialog = None,
            Msg::Close if self.project.dirty() => self.closing = true,
            Msg::Close | Msg::Discard => return iced::exit(),
            Msg::FieldHome | Msg::RestoreHome => {
                self.invalidate();
                self.props.clear();
                self.selected = None;
                self.group = crate::i18n::tr("全部", "All");
                self.project.edits.retain(|k, _| !k.starts_with("/home/"));
                if matches!(msg, Msg::FieldHome) {
                    self.project.field_home();
                    self.status = crate::i18n::tr(
                        "已选择 Saanich 试验场，保存后下次启动生效",
                        "Saanich selected. Save and restart to apply.",
                    )
                    .into();
                } else {
                    self.status =
                        crate::i18n::tr("已恢复项目保存的初始位置", "Restored saved Home").into();
                }
            }
            Msg::Page(i) => {
                self.nav_group = None;
                let changed = self.page != i || i == 10;
                self.page = i;
                self.closing = false;
                let refresh = if i == 10
                    && self.analysis.tab == analysis::Tab::Flight
                    && self.review.is_none()
                    && self.child.is_none()
                {
                    self.refresh()
                } else {
                    Task::none()
                };
                if changed {
                    let top = |id| {
                        scrollable::snap_to(
                            scrollable::Id::new(id),
                            scrollable::RelativeOffset::default(),
                        )
                    };
                    return Task::batch([refresh, top("settings"), top("summary")]);
                }
                return refresh;
            }
            Msg::Tab(i) => self.tab = i,
            Msg::Airframe(model) => {
                self.replace_physics(None);
                let (visual, hover) = match model {
                    "X500" => ("x500", "0.76956"),
                    "IronMan650" => ("ironman650", "0.68155"),
                    _ => ("iris", "0.413"),
                };
                let base = format!("/vehicles/{}/", self.vehicle);
                for (k, v) in [
                    ("visual_model", visual),
                    ("cad_stl", ""),
                    ("fdm/model", model),
                    ("fdm/control", "quad_x"),
                    ("fdm/ground_clearance_m", ""),
                    ("autopilot/mpc_thr_hover", hover),
                ] {
                    self.project
                        .edits
                        .insert(format!("{base}{k}"), v.to_owned());
                }
                self.invalidate();
                self.props.clear();
                self.selected = None;
                self.status = crate::i18n::tr(
                    "已切换机型草稿，请检查飞控参数与属性覆盖",
                    "Airframe changed. Check controller settings and overrides.",
                )
                .into();
            }
            Msg::Vehicle(i) => {
                if i == 0 || i > self.project.data["vehicles"].as_array().unwrap().len() {
                    return Task::none();
                }
                self.analysis.vehicle_changed();
                self.vehicle = i - 1;
                self.invalidate();
                self.group = crate::i18n::tr("全部", "All");
                self.status.clear();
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
                self.report = None;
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
                if k.contains("/fdm/")
                    || k.starts_with("/weather/")
                    || k.starts_with("/home/")
                    || k.contains("/initial/")
                    || k.ends_with("/sysid")
                    || k.ends_with("/compid")
                    || k == "/dt"
                {
                    self.invalidate();
                    self.group = crate::i18n::tr("全部", "All");
                    self.props.clear();
                    self.selected = None;
                }
                self.project.edits.insert(k, v);
                self.launch_error = None;
                self.status.clear();
            }
            Msg::Save => {
                self.status = self.project.save().err().unwrap_or_default();
                self.closing = false
            }
            Msg::Stop => {
                if self.sitl.active() {
                    return self.sitl_action(sitl::Action::Stop);
                }
                if let Some(child) = self.child.as_mut() {
                    drop(child.stdin.take());
                    self.status = crate::i18n::tr("正在停止仿真", "Stopping simulation").into();
                }
            }
            Msg::Launch => {
                self.launch_error = self.launch(false, false, false).err();
                self.status = self.launch_error.clone().unwrap_or_default();
            }
            Msg::Px4Build(path) => {
                self.sitl.invalidate();
                self.px4_build = path;
            }
            Msg::QgcExecutable(path) => {
                self.sitl.invalidate();
                self.qgc_executable = path;
            }
            Msg::Sitl(action) => return self.sitl_action(action),
            Msg::LaunchWingSitl => {
                return self.sitl_action(sitl::Action::Wing);
            }
            Msg::Tick => {
                if self.sitl.active() {
                    self.sitl_tick();
                    if self.page == 10 && !self.sitl.active() && self.review.is_none() {
                        return self.refresh();
                    }
                    return Task::none();
                }
                if let Some(child) = &mut self.child {
                    match child.try_wait() {
                        Ok(Some(code)) => {
                            self.status = match self.output.take() {
                                Some(path) if code.success() && path.is_file() => {
                                    tr_format!("已导出 {}", "Exported {}", path.display())
                                }
                                Some(path) => tr_format!(
                                    "导出未完成，详见 {}",
                                    "Export incomplete. See {}",
                                    path.with_extension("log").display()
                                ),
                                None => tr_format!("仿真结束  {code}", "Simulation ended  {code}"),
                            };
                            self.child = None;
                            if self.page == 10 && self.review.is_none() && code.success() {
                                return self.refresh();
                            }
                        }
                        Err(e) => self.status = e.to_string(),
                        Ok(None) => {
                            if let Some(path) = &self.output {
                                self.status = review::progress(&path.with_extension("log"))
                                    .unwrap_or_else(|| {
                                        crate::i18n::tr("正在准备场景…", "Preparing scene…").into()
                                    })
                            }
                        }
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
    fn home_editor(&self) -> Element<'static, Msg> {
        column![
            text(crate::i18n::tr("初始位置  ·  项目 Home", "Project Home")).color(BLUE),
            row![
                button(crate::i18n::tr("Saanich 试验场 · BC", "Saanich, BC")).on_press(Msg::FieldHome),
                button(crate::i18n::tr("恢复已保存位置", "Restore saved Home"))
                    .style(button::secondary)
                    .on_press(Msg::RestoreHome)
            ]
            .spacing(10),
            self.field(crate::i18n::tr("纬度  °  ·  北为正", "Latitude ° · N positive"), "/home/lat_deg"),
            self.field(crate::i18n::tr("经度  °  ·  东为正", "Longitude ° · E positive"), "/home/lon_deg"),
            self.field(crate::i18n::tr("地面海拔  m  ·  MSL", "Ground level · m MSL"), "/home/alt_msl"),
            text(
                crate::i18n::tr("全机共用的地理原点。机体偏移与滑轨高度相对该点计算。保存后请重新生成并上传任务。", "All aircraft offsets and rail heights use this origin. Save, regenerate and upload the mission.")
            )
            .size(14)
            .color(MUTED)
        ]
        .spacing(10)
        .into()
    }

    fn field(&self, label: &str, key: &str) -> Element<'static, Msg> {
        let v = self.project.value(key);
        let k = key.to_owned();
        let options = match key.rsplit('/').next().unwrap() {
            "visual_model" => vec!["iris", "tarot650", "ironman650", "x500"],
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
                "ironman650" => "Iron Man 650",
                "x500" => "Gazebo X500",
                "quad_x" => crate::i18n::tr("X 型四旋翼", "Quad X"),
                "fixed_wing" => crate::i18n::tr("固定翼", "Fixed wing"),
                "direct" => crate::i18n::tr("内置飞控  ·  Direct", "Built-in · Direct"),
                "hil" => crate::i18n::tr("外部飞控  ·  HIL", "External · HIL"),
                "sweep" => crate::i18n::tr("起飞、盘旋、扫线、返航", "Takeoff, orbit, sweep, RTL"),
                "orchard" => crate::i18n::tr("林缘低空巡航 · 12 m", "Forest edge · 12 m"),
                "orchard100" => crate::i18n::tr("林缘俯瞰 · 100 m", "Forest view · 100 m"),
                "box60" => {
                    crate::i18n::tr("盘旋、矩形航线、降落 · 60 m", "Orbit, box, land · 60 m")
                }
                "" if key.ends_with("hil_encoding") => {
                    crate::i18n::tr("自动匹配构型", "Match airframe")
                }
                "" => crate::i18n::tr("无内置任务", "No built-in mission"),
                "unit" => "Unit   [0, 1]",
                "signed" => "Signed",
                "centered" => "Centered",
                _ => crate::i18n::tr("其他", "Other"),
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
                "script_path" => {
                    crate::i18n::tr("未启用 · 输入 .rhai 文件路径", "Off · enter a .rhai path")
                }
                "snapshot_udp" | "log_csv" => crate::i18n::tr("未启用", "Off"),
                "hil_tcp" => crate::i18n::tr(
                    r#"关闭 · 示例 {"bind":"127.0.0.1:4560"}"#,
                    r#"Off · e.g. {"bind":"127.0.0.1:4560"}"#,
                ),
                "hil_channels" => crate::i18n::tr(
                    "按默认顺序 · 例如 [0,1,2,3]",
                    "Default order · e.g. [0,1,2,3]",
                ),
                "vel_ned" => crate::i18n::tr("由初始空速与姿态计算", "From airspeed and attitude"),
                "root_dir" => crate::i18n::tr("JSBSim 默认资源目录", "Default JSBSim assets"),
                "aircraft_path" => crate::i18n::tr("自动 · aircraft/", "Auto · aircraft/"),
                "engine_path" => crate::i18n::tr("自动 · engine/", "Auto · engine/"),
                "systems_path" => crate::i18n::tr("自动 · systems/", "Auto · systems/"),
                "ground_clearance_m" => crate::i18n::tr("使用构型默认值", "Airframe defaults"),
                _ => crate::i18n::tr("默认", "Default"),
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
                } else if key.starts_with("/weather/") || key.contains("/sensors/") {
                    if self.compact {
                        185
                    } else {
                        166
                    }
                } else {
                    175
                }),
            input
        ]
        .align_y(iced::Center)
        .into()
    }
    fn navigation(&self) -> Element<'static, Msg> {
        use crate::i18n::tr;
        use icons::{icon, Icon, GOLD, LILAC, TEAL};
        let entry = |i: usize| {
            let selected = self.page == i;
            let (glyph, color) = icons::PAGES[i];
            let nested = !matches!(i, 0 | 10 | sitl::PAGE);
            button(
                row![
                    icon(glyph, color, if nested { 16 } else { 18 }),
                    text(page_labels()[i])
                        .size(if nested { 14 } else { 15 })
                        .width(Fill)
                ]
                .align_y(iced::Center)
                .spacing(9),
            )
            .width(Fill)
            .padding(
                iced::Padding::from([if self.compact { 5 } else { 9 }, 8]).left(if nested {
                    if self.compact {
                        10
                    } else {
                        18
                    }
                } else {
                    8
                }),
            )
            .style(move |_, s| icons::tinted(selected, color, s))
            .on_press(Msg::Page(i))
        };
        let mut nav = column![
            text(tr("项目", "Project")).size(13).color(MUTED),
            entry(0),
            entry(sitl::PAGE),
            entry(10),
            horizontal_rule(1),
        ]
        .spacing(if self.compact { 3 } else { 6 })
        .padding(if self.compact { 8 } else { 14 });
        for (title, glyph, tint, pages) in [
            (
                tr("仿真与环境", "Simulation"),
                Icon::Globe,
                TEAL,
                &[1, 2, 9][..],
            ),
            (
                tr("飞行器", "Aircraft"),
                Icon::Aircraft,
                BLUE,
                &[3, 14, 4, 13, 5][..],
            ),
            (
                tr("控制与任务", "Flight control"),
                Icon::Controls,
                GOLD,
                &[6, 7, 8][..],
            ),
            (
                tr("画面与导出", "Visuals"),
                Icon::Layers,
                LILAC,
                &[11, 12][..],
            ),
        ] {
            // A page opened from a shortcut reveals its own group. Opening a
            // different group is a navigation-only action and keeps edits intact.
            let selected = pages.contains(&self.page);
            let open = self.nav_group.map_or(selected, |key| key == pages[0]);
            nav = nav.push(
                button(
                    row![
                        icon(glyph, tint, 17),
                        text(title).size(14).width(Fill).color(if selected || open {
                            tint
                        } else {
                            MUTED
                        }),
                        icon(if open { Icon::Down } else { Icon::Right }, MUTED, 13)
                    ]
                    .spacing(7)
                    .align_y(iced::Center),
                )
                .padding([if self.compact { 5 } else { 8 }, 4])
                .width(Fill)
                .style(|_, s| toolbar::subtle(false, s))
                .on_press(Msg::NavGroup(if open { 0 } else { pages[0] })),
            );
            if open {
                for &page in pages {
                    nav = nav.push(entry(page));
                }
            }
        }
        nav.into()
    }

    fn view(&self) -> Element<'_, Msg> {
        if let Some(d) = &self.dialog {
            return self.dialog_view(d);
        }
        let p = &self.project;
        let dirty = p.dirty();
        let invalid = p.draft().err();
        let top = self.toolbar();
        let nav = self.navigation();
        let prefix = format!("/vehicles/{}/", self.vehicle);
        let val = |k: &str| p.value(&format!("{prefix}{k}"));
        let count = p.data["vehicles"].as_array().unwrap().len();
        use icons::{heading, Icon, GOLD, LILAC, TEAL};
        let mut body = column![
            icons::title(
                self.page,
                if self.page == 14 && p.data.get("powered").is_some() {
                    crate::i18n::tr("固定翼气动参数工作台", "Fixed-wing aerodynamics")
                } else {
                    page_labels()[self.page]
                }
            ),
            horizontal_rule(1)
        ]
        .spacing(if self.compact && self.page == 10 {
            7
        } else {
            14
        })
        .padding(if self.compact && self.page == 10 {
            12
        } else {
            22
        });
        let offline = self.page == 10 && self.analysis.tab != analysis::Tab::Flight;
        if self.page == 10 {
            body = body.push(self.analysis.tabs(self.compact));
        }
        let fields: &[(&str, &str)] = match self.page {
            10 if self.analysis.tab == analysis::Tab::Csv => {
                body = body.push(self.monitor.view());
                &[]
            }
            10 if offline => {
                body = body.push(self.analysis.view(self.vehicle + 1));
                &[]
            }
            sitl::PAGE => {
                body = body.push(self.sitl_page());
                &[]
            }
            14 => {
                body = body.push(if p.data.get("powered").is_some() {
                    self.wing_editor()
                } else {
                    self.workbench(&prefix)
                });
                &[]
            }
            0 => {
                body = body
                    .push(self.overview_status(invalid.as_deref()))
                    .push(self.setup_links(&prefix))
                    .push(self.fleet_actions(count));
                body = body.push(
                    row![
                        text(crate::i18n::tr("编号", "ID")).width(65),
                        text(crate::i18n::tr("实例名称", "Instance")).width(Fill),
                        text(crate::i18n::tr("外观模型", "Visual")).width(105),
                        text(crate::i18n::tr("动力学", "Dynamics")).width(90)
                    ]
                    .padding(8),
                );
                for i in 0..count {
                    let item = |k: &str| p.value(&format!("/vehicles/{i}/{k}"));
                    body = body.push(
                        button(row![
                            text(format!("{:02}", i + 1)).width(65),
                            text(item("name")).width(Fill),
                            text(match item("visual_model").as_str() {
                                "ironman650" => "Iron Man 650",
                                "tarot650" => "Tarot 650",
                                "x500" => "Gazebo X500",
                                _ => "Iris",
                            })
                            .width(105),
                            text(item("fdm/model")).width(90)
                        ])
                        .width(Fill)
                        .padding(8)
                        .style(if i == self.vehicle {
                            button::secondary
                        } else {
                            button::text
                        })
                        .on_press(Msg::Vehicle(i + 1)),
                    );
                }
                body = body.push(text(p.path.display().to_string()).size(13).color(MUTED));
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
                    .push(heading(
                        crate::i18n::tr("仿真时间", "Simulation time"),
                        Icon::Clock,
                        TEAL,
                    ))
                    .push(
                        row![
                            self.field(crate::i18n::tr("时间步长  s", "Time step · s"), "/dt"),
                            text(hz).color(BLUE)
                        ]
                        .spacing(18)
                        .align_y(iced::Center),
                    )
                    .push(horizontal_rule(1))
                    .push(heading(
                        crate::i18n::tr("渲染设置   ·   本次启动", "Rendering · this session"),
                        Icon::Layers,
                        LILAC,
                    ))
                    .push(
                        checkbox(crate::i18n::tr("无头运行", "Headless"), self.headless)
                            .on_toggle(Msg::Headless),
                    );
                if !self.headless {
                    body = body
                        .push(row![
                            text(crate::i18n::tr("窗口分辨率", "Resolution")).width(175),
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
                        .push(
                            checkbox(crate::i18n::tr("场景阴影", "Shadows"), self.shadows)
                                .on_toggle(Msg::Shadows),
                        );
                }
                body = body.push(horizontal_rule(1)).push(heading(
                    crate::i18n::tr("数据记录", "Recording"),
                    Icon::Save,
                    GOLD,
                ));
                &[
                    (crate::i18n::tr("CSV 日志", "CSV log"), "/log_csv"),
                    (crate::i18n::tr("UDP 快照", "UDP snapshot"), "/snapshot_udp"),
                ]
            }
            2 => {
                body = body.push(self.home_editor()).push(horizontal_rule(1));
                &[
                    (
                        crate::i18n::tr("向北风速  m/s", "Wind north · m/s"),
                        "/wind_ned_mps/0",
                    ),
                    (
                        crate::i18n::tr("向东风速  m/s", "Wind east · m/s"),
                        "/wind_ned_mps/1",
                    ),
                    (
                        crate::i18n::tr("向下风速  m/s", "Wind down · m/s"),
                        "/wind_ned_mps/2",
                    ),
                ]
            }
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
                    .push(self.field(
                        crate::i18n::tr("按时间轴播放和导出", "Use timeline for replay and export"),
                        "/director/enabled",
                    ))
                    .push(
                        row![
                            button(crate::i18n::tr("四画面预览", "Quad view"))
                                .on_press_maybe(self.child.is_none().then_some(Msg::Grid)),
                            button(crate::i18n::tr("选择记录 / 导出", "Log / export")).on_press(
                                Msg::Analysis(analysis::Action::Tab(analysis::Tab::Flight))
                            ),
                            button(crate::i18n::tr("载入 Box60 切镜", "Box60 cuts"))
                                .on_press(Msg::BoxCuts)
                        ]
                        .spacing(10),
                    )
                    .push(horizontal_rule(1))
                    .push(tabs)
                    .push(self.field(
                        crate::i18n::tr("机位名称", "Camera name"),
                        &format!("/director/names/{i}"),
                    ))
                    .push(
                        row![
                            pick_list(lenses().to_vec(), Some(lens(&mode)), move |label| {
                                let index =
                                    lenses().iter().position(|name| *name == label).unwrap();
                                Msg::Edit(
                                    format!("/director/cameras/{i}/mode"),
                                    kestrel_config::config::SHOTS[index].into(),
                                )
                            })
                            .width(Fill),
                            button(crate::i18n::tr("从主镜头复制", "Copy main camera"))
                                .on_press(Msg::CopyCamera)
                        ]
                        .spacing(8),
                    );
                let mut fields = vec![(
                    crate::i18n::tr("垂直视场角  °", "Vertical FOV · °"),
                    "fov_deg",
                )];
                if mode == "fixed" {
                    body = body.push(self.field(
                        crate::i18n::tr("自动变焦", "Auto zoom"),
                        &format!("{base}/auto_frame"),
                    ));
                }
                if mode == "fixed" || mode == "locked" {
                    fields.extend([
                        (crate::i18n::tr("向北  m", "North · m"), "north_m"),
                        (crate::i18n::tr("向东  m", "East · m"), "east_m"),
                        (crate::i18n::tr("高度  m", "Height · m"), "height_m"),
                    ]);
                    if mode == "locked" {
                        fields.extend([
                            (crate::i18n::tr("朝向  °", "Heading · °"), "heading_deg"),
                            (crate::i18n::tr("俯角  °", "Depression · °"), "pitch_deg"),
                        ]);
                    }
                } else {
                    fields.push((crate::i18n::tr("基准距离  m", "Distance · m"), "distance_m"));
                    if mode == "follow" || mode == "crane" {
                        fields.extend([
                            (crate::i18n::tr("方位角  °", "Azimuth · °"), "azimuth_deg"),
                            (
                                crate::i18n::tr("俯角  °", "Depression · °"),
                                "elevation_deg",
                            ),
                        ]);
                    }
                    if matches!(mode.as_str(), "orbit" | "auto" | "crane") {
                        fields.push((
                            if mode == "crane" {
                                crate::i18n::tr("运镜周期  s", "Move period · s")
                            } else {
                                crate::i18n::tr("环绕周期  s", "Orbit period · s")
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
                    .push(
                        text(crate::i18n::tr(
                            "切镜时间轴    /    飞行时间",
                            "Cuts · flight time",
                        ))
                        .color(BLUE),
                    )
                    .push(
                        row![
                            text_input(crate::i18n::tr("秒", "s"), &self.cut_at)
                                .on_input(Msg::CutAt)
                                .padding(7),
                            button(text(tr_format!(
                                "切至 CAM {:02}",
                                "Cut to CAM {:02}",
                                i + 1
                            )))
                            .on_press(Msg::AddCut)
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
                                button(crate::i18n::tr("删除", "Remove"))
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
                body = body.push(self.weather_settings());
                &[]
            }
            10 => {
                let entries = runs::list(p);
                let ready = self.child.is_none() && !self.sitl.active();
                body = body.push(
                    row![
                        pick_list(entries, self.run.clone(), Msg::Run)
                            .placeholder(crate::i18n::tr("选择飞行记录", "Select a flight"))
                            .width(Fill),
                        button(crate::i18n::tr("刷新", "Refresh"))
                            .style(button::secondary)
                            .on_press_maybe(ready.then_some(Msg::Refresh)),
                        checkbox(crate::i18n::tr("自动归档", "Auto archive"), self.archive)
                            .on_toggle(Msg::Archive)
                    ]
                    .spacing(12)
                    .align_y(iced::Center),
                );
                if let Some(r) = &self.review {
                    let range = r.interval(&self.start, &self.end);
                    let (a, b) = range.clone().unwrap_or((0., r.end));
                    let valid = ready && range.is_ok();
                    let mut cues = row![button(crate::i18n::tr("整段", "Entire flight"))
                        .style(button::secondary)
                        .on_press(Msg::Range(0., r.end))]
                    .spacing(8);
                    if let Some((lift, down)) = r.airborne {
                        cues = cues
                            .push(
                                button(crate::i18n::tr("起飞", "Takeoff"))
                                    .style(button::secondary)
                                    .on_press(Msg::Range(
                                        (lift - 2.).max(0.),
                                        (lift + 12.).min(r.end),
                                    )),
                            )
                            .push(
                                button(crate::i18n::tr("空中段", "Airborne"))
                                    .style(button::secondary)
                                    .on_press(Msg::Range(lift, down)),
                            );
                    }
                    if let Some(t) = r.landing {
                        let stop = r
                            .airborne
                            .filter(|(_, d)| *d > t)
                            .map_or(r.end, |(_, d)| (d + 3.).min(r.end));
                        cues = cues.push(
                            button(crate::i18n::tr("降落", "Landing"))
                                .style(button::secondary)
                                .on_press(Msg::Range(t, stop)),
                        );
                    }
                    body = body
                        .push(
                            row![
                                button(crate::i18n::tr("交互曲线", "Inspect charts"))
                                    .style(button::secondary)
                                    .on_press_maybe(self.run.as_ref().map(|id| Msg::Drop(
                                        runs::root(p).join(id).join("flight.csv")
                                    ))),
                                text(crate::i18n::tr("相对高度   /   m", "Relative height · m"))
                                    .color(BLUE),
                                horizontal_space(),
                                text(tr_format!(
                                    "峰值 {:.1} m     全长 {:.3} s",
                                    "Peak {:.1} m     Duration {:.3} s",
                                    r.peak,
                                    r.end
                                ))
                                .size(14)
                                .color(MUTED)
                            ]
                            .align_y(iced::Center),
                        )
                        .push(
                            image(r.chart(a, b, false))
                                .width(Fill)
                                .height(100)
                                .content_fit(iced::ContentFit::Fill),
                        )
                        .push(row![
                            text("0 s").size(13).color(MUTED),
                            horizontal_space(),
                            text(format!("{:.1} s", r.end * 0.5)).size(13).color(MUTED),
                            horizontal_space(),
                            text(format!("{:.3} s", r.end)).size(13).color(MUTED)
                        ])
                        .push(cues)
                        .push(
                            text(crate::i18n::tr(
                                "回放快捷键    空格 暂停或继续    Home 返回起点    L 开关选段循环",
                                "Space · pause/resume     Home · start     L · loop selection",
                            ))
                            .size(13)
                            .color(MUTED),
                        )
                        .push(
                            row![
                                text(crate::i18n::tr("起点  s", "Start · s"))
                                    .color(iced::color!(0x4ce5b1))
                                    .width(70),
                                text_input("0", &self.start).width(96).on_input(Msg::Start),
                                iced::widget::slider(0.0..=r.end, a, move |v| Msg::Start(format!(
                                    "{:.3}",
                                    v.min((b - 0.001).max(0.))
                                )))
                                .step(0.001)
                            ]
                            .spacing(12)
                            .align_y(iced::Center),
                        )
                        .push(
                            row![
                                text(crate::i18n::tr("终点  s", "End · s"))
                                    .color(iced::color!(0xffb562))
                                    .width(70),
                                text_input(crate::i18n::tr("到末尾", "To end"), &self.end)
                                    .width(96)
                                    .on_input(Msg::End),
                                iced::widget::slider(0.0..=r.end, b, move |v| Msg::End(format!(
                                    "{:.3}",
                                    v.max(a + 0.001)
                                )))
                                .step(0.001)
                            ]
                            .spacing(12)
                            .align_y(iced::Center),
                        );
                    if let Err(e) = &range {
                        body = body.push(text(e.clone()).color(iced::color!(0xffae68)));
                    }
                    body = body
                        .push(horizontal_rule(1))
                        .push(
                            row![
                                text(if p.value("/director/enabled") == "true" {
                                    crate::i18n::tr("导演时间轴", "Director timeline")
                                } else {
                                    lens(&p.value("/camera/mode"))
                                })
                                .color(BLUE),
                                horizontal_space(),
                                button(crate::i18n::tr("设置摄像机", "Camera settings"))
                                    .style(button::secondary)
                                    .on_press(Msg::Page(11)),
                                button(crate::i18n::tr("导演", "Director"))
                                    .style(button::secondary)
                                    .on_press(Msg::Page(12))
                            ]
                            .spacing(10)
                            .align_y(iced::Center),
                        )
                        .push(
                            row![
                                button(crate::i18n::tr("预览片段", "Preview"))
                                    .on_press_maybe(valid.then_some(Msg::Play(false))),
                                checkbox(crate::i18n::tr("隐藏 HUD", "Hide HUD"), self.clean)
                                    .on_toggle(Msg::Clean)
                            ]
                            .spacing(18)
                            .align_y(iced::Center),
                        )
                        .push(horizontal_rule(1));
                    if r.powered {
                        body=body.push(text(crate::i18n::tr("固定翼预览：空格播放，R 轨侧，F 尾追，U 侧前。视频导出见 docs/fw-sitl.md。", "Wing preview · Space plays, R rail, F chase, U front quarter. Export instructions in docs/fw-sitl.md.")).size(14).color(MUTED));
                    } else {
                        body = body.push(
                            row![
                                text("MP4").color(BLUE),
                                text(crate::i18n::tr("帧率", "FPS")),
                                pick_list(["24", "25", "30", "60"], Some(self.fps), Msg::Fps),
                                text(crate::i18n::tr("倍速", "Speed")),
                                pick_list(["1", "2", "4", "8"], Some(self.speed), Msg::Speed)
                            ]
                            .spacing(12)
                            .align_y(iced::Center),
                        );
                        let fps = self.fps.parse::<f64>().unwrap();
                        let speed = self.speed.parse::<f64>().unwrap();
                        let frames = (((b - a) * 1e9).round() / 1e9 / (speed / fps)).ceil();
                        body = body.push(
                            row![
                                button(crate::i18n::tr("导出片段", "Export clip"))
                                    .on_press_maybe(valid.then_some(Msg::Play(true))),
                                text(if range.is_ok() {
                                    tr_format!(
                                        "预计 {:.2} s · {:.0} 帧",
                                        "Est. {:.2} s · {:.0} frames",
                                        frames / fps,
                                        frames
                                    )
                                } else {
                                    crate::i18n::tr("请检查时间范围", "Check time range").into()
                                })
                                .size(15)
                                .color(MUTED)
                            ]
                            .spacing(15)
                            .align_y(iced::Center),
                        );
                    }
                } else if let Some(notice) = &self.review_notice {
                    body = body.push(text(notice.clone()).color(MUTED));
                } else {
                    body = body.push(heading(crate::i18n::tr("暂无归档记录","No archived flights"),Icon::Replay,GOLD)).push(
                        text(crate::i18n::tr("开启自动归档，运行一次仿真后即可查看航迹、选取片段并导出视频。", "Enable auto archive and run a simulation to view tracks, select clips and export video."))
                            .color(MUTED),
                    );
                }
                body = body.push(
                    text(
                        self.run
                            .as_ref()
                            .map(|id| runs::root(p).join(id))
                            .unwrap_or_else(|| runs::root(p))
                            .display()
                            .to_string(),
                    )
                    .size(13)
                    .color(MUTED),
                );
                &[]
            }
            11 => {
                let mode = p.value("/camera/mode");
                body = body
                    .push(heading(
                        crate::i18n::tr(
                            "主镜头    /    仿真、回放与导出",
                            "Main camera · simulation, replay & export",
                        ),
                        Icon::Camera,
                        LILAC,
                    ))
                    .push(
                        pick_list(lenses().to_vec(), Some(lens(&mode)), |name| {
                            let i = lenses().iter().position(|v| *v == name).unwrap();
                            Msg::Edit(
                                "/camera/mode".into(),
                                kestrel_config::config::SHOTS[i].into(),
                            )
                        })
                        .padding(9)
                        .width(Fill),
                    )
                    .push(self.field(
                        crate::i18n::tr("垂直视场角  °", "Vertical FOV · °"),
                        "/camera/fov_deg",
                    ))
                    .push(horizontal_rule(1));
                if matches!(mode.as_str(), "fixed" | "locked") {
                    body = body
                        .push(
                            text(crate::i18n::tr(
                                "固定机位    /    相对场景原点",
                                "Fixed camera · relative to scene origin",
                            ))
                            .color(BLUE),
                        )
                        .push(
                            self.field(crate::i18n::tr("向北  m", "North · m"), "/camera/north_m"),
                        )
                        .push(self.field(crate::i18n::tr("向东  m", "East · m"), "/camera/east_m"))
                        .push(
                            self.field(
                                crate::i18n::tr("高度  m", "Height · m"),
                                "/camera/height_m",
                            ),
                        );
                    if mode == "locked" {
                        body = body
                            .push(self.field(crate::i18n::tr("朝向  °", "Heading · °"), "/camera/heading_deg"))
                            .push(self.field(crate::i18n::tr("俯角  °", "Depression · °"), "/camera/pitch_deg"))
                            .push(
                                text(crate::i18n::tr("朝向以正北为 0°，顺时针增加。负俯角为仰拍。", "Heading increases clockwise from north. Negative depression looks up."))
                                    .size(14)
                                    .color(MUTED),
                            );
                    } else {
                        body=body.push(self.field(crate::i18n::tr("自动变焦", "Auto zoom"),"/camera/auto_frame"))
                            .push(text(crate::i18n::tr("镜头跟踪首架飞机。开启自动变焦后以约 3 m 高的范围取景，视场角为广角上限。", "Tracks the first aircraft. Auto zoom frames about 3 m vertically. FOV limits the wide angle.")).size(14).color(MUTED));
                    }
                } else {
                    body = body.push(self.field(
                        crate::i18n::tr("基准距离  m", "Distance · m"),
                        "/camera/distance_m",
                    ));
                    if mode == "follow" || mode == "crane" {
                        body = body
                            .push(self.field(crate::i18n::tr("方位角  °", "Azimuth · °"), "/camera/azimuth_deg"))
                            .push(self.field(crate::i18n::tr("俯角  °", "Depression · °"), "/camera/elevation_deg"))
                            .push(
                                text(if mode == "crane" {
                                    crate::i18n::tr("以正南为 0°，向东为 +90°。俯角基准限制在 6° 至 73°。", "South is 0°, east +90°. Base depression range is 6° to 73°.")
                                } else {
                                    crate::i18n::tr("机尾为 0°，右侧为 +90°。", "Tail is 0°, right +90°.")
                                })
                                .color(MUTED),
                            );
                    }
                    if matches!(mode.as_str(), "orbit" | "auto" | "crane") {
                        body = body.push(self.field(
                            if mode == "crane" {
                                crate::i18n::tr("运镜周期  s", "Move period · s")
                            } else {
                                crate::i18n::tr("环绕周期  s", "Orbit period · s")
                            },
                            "/camera/orbit_period_s",
                        ));
                    }
                    if mode == "auto" {
                        body = body.push(
                            text(crate::i18n::tr(
                                "按飞行时间每 8 秒切换 F1 至 F6。",
                                "Cycle F1 to F6 every 8 s of flight.",
                            ))
                            .color(MUTED),
                        );
                    }
                }
                body = body.push(
                    button(crate::i18n::tr("选择飞行记录与导出", "Logs & export"))
                        .on_press(Msg::Analysis(analysis::Action::Tab(analysis::Tab::Flight))),
                );
                &[]
            }
            3 => {
                let file = val("cad_stl");
                let custom = ["root_dir", "aircraft_path", "engine_path", "systems_path"]
                    .iter()
                    .any(|k| !val(&format!("fdm/{k}")).is_empty());
                let mut models = row![heading(
                    crate::i18n::tr("多旋翼预设", "Multirotor presets"),
                    Icon::Sim,
                    TEAL
                )]
                .spacing(8)
                .align_y(iced::Center);
                for (key, name) in [
                    ("F450", "F450"),
                    ("IronMan650", "Iron Man 650"),
                    ("X500", "Gazebo X500"),
                ] {
                    models = models.push(
                        button(name)
                            .style(if val("fdm/model") == key {
                                button::primary
                            } else {
                                button::secondary
                            })
                            .on_press_maybe((!custom).then_some(Msg::Airframe(key))),
                    );
                }
                body = body.push(models.wrap()).push(
                    text(if custom {
                        crate::i18n::tr("有自定义模型路径，请先清空路径再选择预设。", "Clear the custom model path before choosing a preset.")
                    } else {
                        match val("fdm/model").as_str() {
                            "IronMan650" => crate::i18n::tr("估算参数 · 650 mm · 2.60 kg · 共用 Tarot 650 外观", "Estimated · 650 mm · 2.60 kg · Tarot 650 visual"),
                            "X500" => crate::i18n::tr("PX4 X500 · 2.064 kg · JSBSim 等效模型", "PX4 X500 · 2.064 kg · JSBSim equivalent"),
                            _ => crate::i18n::tr("切换预设会更换外观、动力学和悬停油门，清除外部 STL 引用。", "Presets replace the visual, dynamics and hover throttle and clear external STL references."),
                        }
                    })
                    .size(14)
                    .color(MUTED),
                );
                body = body.push(
                    row![
                        button(if file.is_empty() {
                            crate::i18n::tr("导入 STL", "Import STL")
                        } else {
                            crate::i18n::tr("更新 STL", "Update STL")
                        })
                        .on_press(Msg::Browse),
                        text(crate::i18n::tr("或拖入文件", "or drop file"))
                            .size(14)
                            .color(MUTED),
                        horizontal_space(),
                        text(crate::i18n::tr("源单位", "Units")),
                        pick_list(["mm", "cm", "m"], Some(self.unit), Msg::Unit)
                    ]
                    .spacing(10)
                    .align_y(iced::Center),
                );
                let mut views = row![].spacing(6);
                for (i, label) in [
                    crate::i18n::tr("轴测", "Iso"),
                    crate::i18n::tr("俯视", "Top"),
                    crate::i18n::tr("正视", "Front"),
                ]
                .iter()
                .enumerate()
                {
                    views = views.push(button(*label).on_press(Msg::Projection(i)).style(
                        if self.projection == i {
                            button::primary
                        } else {
                            button::secondary
                        },
                    ));
                }
                body = body.push(views);
                let path = if file.is_empty() {
                    let m = val("visual_model");
                    let file = if m == "ironman650" { "tarot650" } else { &m };
                    root().join(format!("assets/aircraft/{file}.stl"))
                } else {
                    p.path.parent().unwrap().join(&file)
                };
                let mut cached = self.model.borrow_mut();
                if cached
                    .as_ref()
                    .is_none_or(|(key, view, _)| key != &path || *view != self.projection)
                {
                    *cached = Some((
                        path.clone(),
                        self.projection,
                        diagram::inspect(&path, self.projection),
                    ));
                }
                if let Some((_, _, Some(d))) = cached.as_ref() {
                    let [x, y, z] = d.size.map(|m| m * 1000.);
                    body = body
                        .push(image(d.handle.clone()).width(Fill).height(if self.compact {
                            155
                        } else {
                            245
                        }))
                        .push(
                            row![
                                text(format!("X × Y × Z    {x:.1} × {y:.1} × {z:.1} mm"))
                                    .color(BLUE),
                                horizontal_space(),
                                text(tr_format!("{} 面", "{} faces", d.count))
                                    .size(14)
                                    .color(MUTED)
                            ]
                            .align_y(iced::Center),
                        );
                } else {
                    body = body.push(text(crate::i18n::tr(
                        "无法读取模型，请重新导入 STL",
                        "Cannot read model. Import the STL again.",
                    )));
                }
                if !file.is_empty() {
                    body = body.push(
                        row![
                            text(file).size(14).width(Fill),
                            button(crate::i18n::tr("恢复内置模型", "Restore built-in model"))
                                .on_press(Msg::Edit(format!("{prefix}cad_stl"), String::new()))
                        ]
                        .align_y(iced::Center),
                    );
                }
                body = body
                    .push(
                        text(crate::i18n::tr(
                            "网格仅用于外观。质量、重心与惯量由 JSBSim 模型提供。",
                            "Mesh is visual only. JSBSim supplies mass, CG and inertia.",
                        ))
                        .size(14)
                        .color(MUTED),
                    )
                    .push(horizontal_rule(1))
                    .push(
                        row![
                            text(crate::i18n::tr("MAVLink 初值", "MAVLink initial state"))
                                .color(BLUE),
                            horizontal_space(),
                            button(crate::i18n::tr("读取快照", "Snapshot")).on_press(Msg::Page(13))
                        ]
                        .align_y(iced::Center),
                    );
                body = body
                    .push(
                        button(crate::i18n::tr("设置初始位置  ·  Home", "Set project Home"))
                            .on_press(Msg::Page(2)),
                    )
                    .push(
                        text(crate::i18n::tr("初始状态  ·  NED", "Initial state · NED"))
                            .color(BLUE),
                    );
                &[
                    (crate::i18n::tr("名称", "Name"), "name"),
                    (crate::i18n::tr("外观模型", "Visual"), "visual_model"),
                    (
                        crate::i18n::tr("北向位置  m", "North · m"),
                        "initial/pos_ned/0",
                    ),
                    (
                        crate::i18n::tr("东向位置  m", "East · m"),
                        "initial/pos_ned/1",
                    ),
                    (
                        crate::i18n::tr("下向位置  m", "Down · m"),
                        "initial/pos_ned/2",
                    ),
                    (crate::i18n::tr("航向  °", "Heading · °"), "initial/yaw_deg"),
                    (crate::i18n::tr("俯仰  °", "Pitch · °"), "initial/pitch_deg"),
                    (crate::i18n::tr("横滚  °", "Roll · °"), "initial/roll_deg"),
                    (
                        crate::i18n::tr("初始空速  m/s", "Airspeed · m/s"),
                        "initial/airspeed_mps",
                    ),
                    (
                        crate::i18n::tr("速度向量  JSON", "Velocity · JSON"),
                        "initial/vel_ned",
                    ),
                ]
            }
            13 => {
                body = body
                    .push(
                        text(crate::i18n::tr("从 PX4 遥测流采集一次位置、速度和姿态，仅用于下次初始化。", "Capture PX4 position, velocity and attitude for the next start only."))
                            .size(15)
                            .color(MUTED),
                    )
                    .push(
                        row![
                            text(crate::i18n::tr("本机 UDP   127.0.0.1", "Local UDP   127.0.0.1")).width(186),
                            text_input(crate::i18n::tr("端口", "Port"), &self.port).width(90).on_input(Msg::Port),
                            text(format!("SYS {}   /   COMP {}", val("sysid"), val("compid")))
                                .size(14)
                                .color(BLUE)
                        ]
                        .spacing(10)
                        .align_y(iced::Center),
                    )
                    .push(
                        pick_list(
                            ["GLOBAL_POSITION_INT", "LOCAL_POSITION_NED"],
                            Some(if self.global {
                                "GLOBAL_POSITION_INT"
                            } else {
                                "LOCAL_POSITION_NED"
                            }),
                            |s| Msg::Global(s == "GLOBAL_POSITION_INT"),
                        )
                        .width(Fill),
                    )
                    .push(
                        text(if self.global {
                            crate::i18n::tr("使用海拔高度和项目 Home 换算北、东、下坐标。", "Convert MSL altitude and project Home to NED.")
                        } else {
                            crate::i18n::tr("用 EKF 原点或同步全球位置换算到项目 Home。", "Use EKF origin or synchronized global position relative to Home.")
                        })
                        .size(14)
                        .color(MUTED),
                    )
                    .push(
                        text(crate::i18n::tr("姿态来自 ATTITUDE。同源消息的时间差上限为 250 ms。", "ATTITUDE supplies orientation. Messages from the same source must be within 250 ms."))
                            .size(14)
                            .color(MUTED),
                    )
                    .push(
                        button(if self.listening {
                            crate::i18n::tr("接收中…", "Receiving…")
                        } else {
                            crate::i18n::tr("接收快照 · 6 秒", "Capture · 6 s")
                        })
                        .on_press_maybe(
                            (!self.listening && self.child.is_none() && !self.sitl.active())
                                .then_some(Msg::Listen),
                        ),
                    )
                    .push(horizontal_rule(1));
                if let Some(s) = &self.sample {
                    body = body.push(
                        text(tr_format!(
                            "传感器与 EKF 已就绪  ·  {}  ·  {} ms",
                            "Sensors and EKF ready · {} · {} ms",
                            s.reference,
                            s.skew
                        ))
                        .color(BLUE),
                    );
                    for (label, [x, y, z]) in [
                        ("N / E / D    m", s.pos),
                        ("Vn / Ve / Vd    m/s", s.vel),
                        (
                            crate::i18n::tr(
                                "横滚 / 俯仰 / 航向    °",
                                "Roll / pitch / heading · °",
                            ),
                            s.angles,
                        ),
                    ] {
                        body = body.push(row![
                            text(label).width(206),
                            text(format!("{x:.3}     {y:.3}     {z:.3}"))
                        ]);
                    }
                    body = body.push(
                        button(crate::i18n::tr(
                            "应用到当前飞行器草稿",
                            "Apply to aircraft draft",
                        ))
                        .on_press(Msg::ImportState),
                    );
                }
                body = body
                    .push(text(crate::i18n::tr("当前配置", "Current settings")).color(BLUE))
                    .push(text(tr_format!(
                        "位置 NED    {}    {}    {}  m",
                        "Position NED    {}    {}    {} m",
                        val("initial/pos_ned/0"),
                        val("initial/pos_ned/1"),
                        val("initial/pos_ned/2")
                    )))
                    .push(text(tr_format!(
                        "速度 NED    {} ",
                        "Velocity NED    {} ",
                        if val("initial/vel_ned").is_empty() {
                            crate::i18n::tr("由空速和姿态计算", "From airspeed and attitude").into()
                        } else {
                            val("initial/vel_ned")
                        }
                    )))
                    .push(text(tr_format!(
                        "横滚 / 俯仰 / 航向  °    {}",
                        "Roll / pitch / heading · °    {}",
                        ["initial/roll_deg", "initial/pitch_deg", "initial/yaw_deg"]
                            .map(|k| val(k)
                                .parse::<f64>()
                                .map(|x| format!("{x:.3}"))
                                .unwrap_or_else(|_| "—".into()))
                            .join("     ")
                    )))
                    .push(
                        button(crate::i18n::tr("查看初始状态", "View initial state"))
                            .on_press(Msg::Page(3)),
                    );
                &[]
            }
            4 => {
                let mut tabs = row![].spacing(4);
                for (i, t) in tab_labels().iter().enumerate() {
                    let (glyph, tint) = [
                        (Icon::Cube, BLUE),
                        (Icon::Controls, GOLD),
                        (Icon::Target, LILAC),
                        (Icon::Check, TEAL),
                    ][i];
                    tabs = tabs.push(icons::tab(t, Some(glyph), tint, self.tab == i, Msg::Tab(i)));
                }
                body = body.push(tabs.wrap());
                match self.tab {
                    0 => &[
                        (crate::i18n::tr("模型名称", "Model name"), "fdm/model"),
                        (crate::i18n::tr("控制类型", "Control type"), "fdm/control"),
                        (
                            crate::i18n::tr("最小离地高度  m", "Min clearance · m"),
                            "fdm/ground_clearance_m",
                        ),
                        (
                            crate::i18n::tr("启动发动机", "Start engine"),
                            "fdm/start_engines",
                        ),
                        (
                            crate::i18n::tr("JSBSim 根目录", "JSBSim root"),
                            "fdm/root_dir",
                        ),
                        (
                            crate::i18n::tr("飞机目录", "Aircraft path"),
                            "fdm/aircraft_path",
                        ),
                        (
                            crate::i18n::tr("发动机目录", "Engine path"),
                            "fdm/engine_path",
                        ),
                        (
                            crate::i18n::tr("系统目录", "Systems path"),
                            "fdm/systems_path",
                        ),
                    ],
                    1 => &[
                        (crate::i18n::tr("HIL 编码", "HIL encoding"), "hil_encoding"),
                        (
                            crate::i18n::tr("通道索引  JSON", "Channels · JSON"),
                            "hil_channels",
                        ),
                    ],
                    2 => {
                        body = body.push(
                            button(crate::i18n::tr("读取模型属性", "Read model properties"))
                                .on_press(Msg::Catalog),
                        );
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
                                    text(tr_format!(
                                        "匹配 {} / {} 项",
                                        "{} of {} matched",
                                        names.len(),
                                        self.props.len()
                                    ))
                                    .color(BLUE),
                                )
                                .push(
                                    text_input(
                                        crate::i18n::tr("搜索属性路径", "Search property path"),
                                        &self.filter,
                                    )
                                    .on_input(Msg::Filter)
                                    .padding(8),
                                )
                                .push(
                                    pick_list(names, self.selected.clone(), Msg::Select)
                                        .placeholder(crate::i18n::tr("选择属性", "Select property"))
                                        .width(Fill),
                                );
                            if let Some(prop) = self
                                .props
                                .iter()
                                .find(|p| Some(&p.name) == self.selected.as_ref())
                            {
                                body = body.push(text(tr_format!(
                                    "权限  {}     模型基准值  {}",
                                    "Access  {}     Baseline  {}",
                                    prop.access,
                                    prop.value
                                        .map(|v| v.to_string())
                                        .unwrap_or_else(|| "—".into())
                                )));
                                if prop.access.contains('W') {
                                    body = body.push(
                                        row![
                                            text_input(
                                                crate::i18n::tr("初始化数值", "Initial value"),
                                                &self.number
                                            )
                                            .on_input(Msg::Number)
                                            .padding(7),
                                            button(crate::i18n::tr("写入草稿", "Apply to draft"))
                                                .on_press(Msg::Apply(true)),
                                            button(crate::i18n::tr("移除覆盖", "Clear override"))
                                                .on_press(Msg::Apply(false))
                                        ]
                                        .align_y(iced::Center)
                                        .spacing(10),
                                    );
                                }
                            }
                        }
                        &[(
                            crate::i18n::tr("属性表  JSON", "Properties · JSON"),
                            "fdm/init_properties",
                        )]
                    }
                    _ => {
                        body = body
                            .push(
                                row![
                                    button(crate::i18n::tr("加载并检查模型", "Load & check")).on_press(Msg::Verify),
                                    text(format!("JSBSim   /   {}", val("fdm/model"))).color(BLUE)
                                ]
                                .spacing(14)
                                .align_y(iced::Center),
                            )
                            .push(
                                text(crate::i18n::tr("使用当前草稿初始化独立模型，核对属性权限及写入后的数值。", "Load a separate model from this draft to check access and read back values."))
                                    .size(14)
                                    .color(MUTED),
                            );
                        if let Some(report) = &self.report {
                            body = body
                                .push(
                                    text(tr_format!(
                                        "属性 {}    /    可写 {}    /    覆盖回读一致 {}",
                                        "Properties {}    /    Writable {}    /    Verified {}",
                                        report.count,
                                        report.writable,
                                        report.checked
                                    ))
                                    .color(BLUE),
                                )
                                .push(horizontal_rule(1))
                                .push(
                                    text(crate::i18n::tr(
                                        "JSBSim 初始状态回读",
                                        "JSBSim initial state",
                                    ))
                                    .size(18),
                                );
                            for (key, value) in &report.initial {
                                body = body
                                    .push(row![text(*key).width(190).color(MUTED), text(value)]);
                            }
                            body = body.push(horizontal_rule(1)).push(
                                text(crate::i18n::tr(
                                    "质量、重心与惯量   ·   SI 单位   ·   只读",
                                    "Mass, CG & inertia · SI · read-only",
                                ))
                                .size(18),
                            );
                            for (key, value) in &report.metrics {
                                body = body
                                    .push(row![text(*key).width(190).color(MUTED), text(value)]);
                            }
                            if report.issues.is_empty() {
                                body = body.push(
                                    text(crate::i18n::tr(
                                        "●  模型已加载，未发现覆盖项异常",
                                        "●  Model loaded. Overrides verified.",
                                    ))
                                    .color(iced::color!(0x45c995)),
                                )
                            }
                            for issue in &report.issues {
                                body = body.push(text(issue).color(iced::color!(0xffae68)));
                            }
                        }
                        &[]
                    }
                }
            }
            5 => {
                body = body.push(
                    row![
                        button(crate::i18n::tr("保守预设", "Conservative preset")).on_press(
                            Msg::Files(files::Action::Restore(files::Restore::Conservative))
                        ),
                        button(crate::i18n::tr("恢复传感器默认值", "Reset sensors"))
                            .on_press(Msg::Files(files::Action::Restore(files::Restore::Sensors)))
                    ]
                    .spacing(8),
                );
                body = body.push(self.sensor_settings(&prefix));
                &[]
            }
            6 => {
                let fixed = val("fdm/control") == "fixed_wing";
                if val("input_mode") == "hil" {
                    body = body.push(
                        text(crate::i18n::tr(
                            "当前由外部飞控接管，以下内置参数在 Direct 模式生效。",
                            "External control active. These settings apply only in Direct mode.",
                        ))
                        .color(MUTED),
                    );
                }
                let base = format!("{prefix}autopilot");
                let defaults =
                    serde_json::to_value(kestrel_config::config::AutopilotConfig::default())
                        .unwrap();
                body = body.push(
                    row![
                        text_input(
                            crate::i18n::tr("搜索飞控参数", "Search parameters"),
                            &self.search
                        )
                        .on_input(Msg::Search)
                        .padding(8),
                        checkbox(
                            crate::i18n::tr("只看非默认值", "Modified only"),
                            self.changed
                        )
                        .on_toggle(Msg::Changed),
                        button(crate::i18n::tr("恢复本组", "Reset group"))
                            .on_press(Msg::Files(files::Action::Restore(files::Restore::Controls)))
                    ]
                    .spacing(12)
                    .align_y(iced::Center),
                );
                let groups = if fixed {
                    vec![
                        crate::i18n::tr("全部", "All"),
                        crate::i18n::tr("固定翼", "Fixed wing"),
                        crate::i18n::tr("导航", "Navigation"),
                    ]
                } else {
                    vec![
                        crate::i18n::tr("全部", "All"),
                        crate::i18n::tr("位置与速度", "Position & speed"),
                        crate::i18n::tr("推力", "Thrust"),
                        crate::i18n::tr("起降", "Takeoff & landing"),
                        crate::i18n::tr("姿态与角速率", "Attitude & rates"),
                        crate::i18n::tr("导航", "Navigation"),
                    ]
                };
                let mut shown = 0;
                let mut rows = column![].spacing(10);
                let mut last = "";
                let query = self.search.trim().to_lowercase();
                let mut keys = p
                    .data
                    .pointer(&base)
                    .unwrap()
                    .as_object()
                    .unwrap()
                    .keys()
                    .collect::<Vec<_>>();
                keys.sort_by_key(|k| groups.iter().position(|g| *g == tuning::group(k)));
                for key in keys {
                    let group = tuning::group(key);
                    if !groups.contains(&group)
                        || (fixed && key == "nav_mc_alt_rad")
                        || (self.group != crate::i18n::tr("全部", "All") && group != self.group)
                    {
                        continue;
                    }
                    let caption = tuning::caption(key);
                    if !key.contains(&query) && !caption.to_lowercase().contains(&query) {
                        continue;
                    }
                    let path = format!("{base}/{key}");
                    let value = defaults[key].to_string();
                    let changed = p.value(&path) != value
                        && (defaults[key].as_f64().is_none()
                            || p.value(&path).parse::<f64>().ok() != defaults[key].as_f64());
                    if self.changed && !changed {
                        continue;
                    }
                    if last != group {
                        rows = rows.push(heading(group, Icon::Controls, GOLD));
                        last = group;
                    }
                    shown += 1;
                    let edited = p.edits.contains_key(&path);
                    let label = column![
                        text(caption).size(15),
                        text(key.to_uppercase())
                            .size(12)
                            .color(if changed { BLUE } else { MUTED })
                    ]
                    .width(if self.compact { 172 } else { 216 });
                    let field: Element<Msg> = if defaults[key].is_boolean() {
                        let k = path.clone();
                        checkbox("", p.value(&path) == "true")
                            .on_toggle(move |b| Msg::Edit(k.clone(), b.to_string()))
                            .width(Fill)
                            .into()
                    } else {
                        let k = path.clone();
                        text_input(crate::i18n::tr("数值", "Value"), &p.value(&path))
                            .padding(7)
                            .on_input(move |s| Msg::Edit(k.clone(), s))
                            .into()
                    };
                    rows = rows.push(
                        row![
                            label,
                            field,
                            button(text(tr_format!("默认 {value}", "Default {value}")).size(12))
                                .width(105)
                                .style(move |_, state| icons::tinted(changed, TEAL, state))
                                .on_press_maybe(changed.then_some(Msg::Edit(path.clone(), value))),
                            button(text(crate::i18n::tr("撤回", "Revert")).size(13))
                                .style(button::secondary)
                                .on_press_maybe(edited.then_some(Msg::RestoreParam(path)))
                        ]
                        .spacing(7)
                        .align_y(iced::Center),
                    );
                }
                body = body
                    .push(
                        row![
                            pick_list(groups, Some(self.group), Msg::Group).width(180),
                            text(tr_format!("显示 {shown} 项", "{shown} shown"))
                                .size(14)
                                .color(MUTED)
                        ]
                        .spacing(14)
                        .align_y(iced::Center),
                    )
                    .push(rows);
                &[]
            }
            7 => &[
                (crate::i18n::tr("输入模式", "Input mode"), "input_mode"),
                (crate::i18n::tr("系统 ID", "System ID"), "sysid"),
                (crate::i18n::tr("组件 ID", "Component ID"), "compid"),
                (crate::i18n::tr("UDP 监听", "UDP bind"), "udp_bind"),
                ("HIL TCP  JSON", "hil_tcp"),
                (
                    crate::i18n::tr("超时  s", "Timeout · s"),
                    "hil_failsafe_timeout_s",
                ),
            ],
            8 => {
                let external = val("input_mode") == "hil";
                let source = if external {
                    crate::i18n::tr("外部飞控负责执行任务。以下内置任务仅在 Direct 模式下生效。","External flight control runs the mission. The built-in mission below applies only in Direct mode.")
                } else {
                    crate::i18n::tr("内置飞控 · Direct", "Built-in controller · Direct")
                };
                body = body
                    .push(layout::panel(
                        crate::i18n::tr("任务控制方式", "Mission control"),
                        Icon::Controls,
                        GOLD,
                        column![
                            text(source).color(MUTED).size(15),
                            row![
                                layout::shortcut(7, crate::i18n::tr("切换输入模式", "Input mode")),
                                layout::shortcut(2, crate::i18n::tr("核对起点", "Review Home")),
                                layout::shortcut(
                                    if external { sitl::PAGE } else { 6 },
                                    if external {
                                        crate::i18n::tr("PX4 联调", "PX4 SITL")
                                    } else {
                                        crate::i18n::tr("飞控参数", "Flight controller")
                                    }
                                )
                            ]
                            .spacing(8)
                            .wrap()
                        ]
                        .spacing(12),
                    ))
                    .push(layout::panel(
                        crate::i18n::tr("内置任务", "Built-in mission"),
                        Icon::Route,
                        TEAL,
                        column![
                            self.field(
                                crate::i18n::tr("演示任务", "Demo mission"),
                                &format!("{prefix}demo_mission")
                            ),
                            self.field(
                                crate::i18n::tr("Rhai 脚本", "Rhai script"),
                                &format!("{prefix}script_path")
                            )
                        ]
                        .spacing(10),
                    ));
                &[]
            }
            _ => &[],
        };
        if self.page == 4
            && self.tab == 0
            && p.data.get("rail").is_none()
            && p.data.get("powered").is_none()
        {
            body = body.push(
                button(crate::i18n::tr(
                    "恢复 F450 动力学默认值",
                    "Reset F450 dynamics",
                ))
                .on_press(Msg::Files(files::Action::Restore(files::Restore::Dynamics))),
            );
        }
        if self.page == 4 && self.tab == 0 {
            let split = fields
                .iter()
                .position(|(_, k)| *k == "fdm/root_dir")
                .unwrap_or(fields.len());
            for (name, glyph, tint, params) in [
                (
                    crate::i18n::tr("动力学模型", "Dynamics model"),
                    Icon::Cube,
                    BLUE,
                    &fields[..split],
                ),
                (
                    crate::i18n::tr("资源路径", "Asset paths"),
                    Icon::Folder,
                    GOLD,
                    &fields[split..],
                ),
            ] {
                let mut group = iced::widget::Column::new().spacing(10);
                for (label, k) in params {
                    group = group.push(self.field(label, &format!("{prefix}{k}")));
                }
                body = body.push(layout::panel(name, glyph, tint, group));
            }
        } else {
            for (label, k) in fields {
                if *k == "hil_tcp" && val("input_mode") != "hil" {
                    body = body.push(
                        text(crate::i18n::tr(
                            "Direct 模式不使用 HIL 通道",
                            "Direct mode does not use HIL channels.",
                        ))
                        .color(MUTED),
                    );
                    if val("hil_tcp").is_empty() {
                        break;
                    }
                }
                let heading = match *k {
                    "/wind_ned_mps/0" => {
                        crate::i18n::tr("风速向量  ·  NED 正方向", "Wind vector · NED positive")
                    }
                    "udp_bind" => crate::i18n::tr("通信端点", "Endpoints"),
                    _ => "",
                };
                if !heading.is_empty() {
                    let (glyph, tint) = match *k {
                        "/wind_ned_mps/0" => (Icon::Weather, TEAL),
                        _ => (Icon::Link, GOLD),
                    };
                    body = body.push(icons::heading(heading, glyph, tint));
                }
                let key = if k.starts_with('/') {
                    k.to_string()
                } else {
                    format!("{prefix}{k}")
                };
                body = body.push(self.field(label, &key));
            }
        }
        let mut info = column![heading(
            crate::i18n::tr("当前飞行器", "Aircraft"),
            Icon::Aircraft,
            BLUE
        )]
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
        let visual = if p.data.get("powered").is_some() {
            crate::i18n::tr("电动滑翔机", "Motor glider")
        } else if !val("cad_stl").is_empty() {
            crate::i18n::tr("外部 STL", "External STL")
        } else {
            match val("visual_model").as_str() {
                "tarot650" => "Tarot 650",
                "ironman650" => "Iron Man 650",
                "x500" => "Gazebo X500",
                _ => "Iris",
            }
        };
        let layout = match val("fdm/control").as_str() {
            "quad_x" => crate::i18n::tr("X 型四旋翼", "Quad X"),
            _ => crate::i18n::tr("固定翼", "Fixed wing"),
        };
        let control = if p.data.get("powered").is_some() {
            crate::i18n::tr("试飞控制器", "Test controller")
        } else {
            match val("input_mode").as_str() {
                "direct" => crate::i18n::tr("内置飞控", "Built-in"),
                _ => crate::i18n::tr("外部飞控 (HIL)", "External (HIL)"),
            }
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
                detail(crate::i18n::tr("外观模型", "Visual"), visual.into()),
                detail(
                    crate::i18n::tr("动力学", "Dynamics"),
                    format!("JSBSim · {}", val("fdm/model"))
                ),
                detail(crate::i18n::tr("机架构型", "Airframe"), layout.into()),
                detail(crate::i18n::tr("控制方式", "Control"), control.into()),
            ]
            .spacing(12),
        );
        if self.page == 9 {
            info = self.weather_summary();
        } else if self.page == 10 {
            info = column![text(crate::i18n::tr("飞行摘要", "Flight summary")).size(19)]
                .padding(18)
                .spacing(12);
            if let Some(r) = &self.review {
                let range = r.interval(&self.start, &self.end);
                let (a, b) = range.clone().unwrap_or((0., r.end));
                info = info
                    .push(
                        text(tr_format!("主机 · {}", "Lead · {}", r.name))
                            .color(MUTED)
                            .size(14),
                    )
                    .push(image(r.chart(a, b, true)).width(Fill))
                    .push(
                        text(crate::i18n::tr(
                            "水平航迹    /    上北 · 右东",
                            "Track · N up, E right",
                        ))
                        .color(MUTED)
                        .size(13),
                    )
                    .push(horizontal_rule(1))
                    .push(detail(
                        crate::i18n::tr("水平航程", "Distance"),
                        format!("{:.1} m", r.distance),
                    ))
                    .push(detail(
                        crate::i18n::tr("最大地速", "Max speed"),
                        format!("{:.1} m/s", r.max_speed),
                    ))
                    .push(detail(
                        crate::i18n::tr("相对高度峰值", "Peak height"),
                        format!("{:.1} m", r.peak),
                    ))
                    .push(horizontal_rule(1))
                    .push(
                        text(crate::i18n::tr("选段时长", "Selection"))
                            .size(15)
                            .color(MUTED),
                    )
                    .push(
                        text(if range.is_ok() {
                            format!("{:.3} s", b - a)
                        } else {
                            "—".into()
                        })
                        .color(BLUE)
                        .size(26),
                    )
                    .push(
                        text(crate::i18n::tr(
                            "绿色为起点，橙色为终点。蓝线显示选中的航段。",
                            "Green marks start, orange marks end. Blue shows the selection.",
                        ))
                        .size(14)
                        .color(MUTED),
                    );
            }
        }
        if self.page == 12 {
            info=column![text(crate::i18n::tr("导演监看", "Director view")).size(18),text(crate::i18n::tr("G   四画面 / 单画面", "G   Quad / single")).color(BLUE),
                text(crate::i18n::tr("单击画面切换到该机位，Enter 恢复时间轴。", "Click to select a camera. Enter returns to the timeline.")).size(14).color(MUTED),
                horizontal_rule(1),text(crate::i18n::tr("剪辑", "Editing")).size(18),
                text(crate::i18n::tr("选择机位并输入飞行秒数。同一时间再次写入会替换原镜头。点击时间即可定位回放起点。", "Select a camera and enter flight seconds. Reusing a time replaces that cut. Click a time to set replay start.")).size(14).color(MUTED),
                text(crate::i18n::tr("载入 Box60 会替换切镜列表。保存前可撤销全部修改。", "Loading Box60 replaces all cuts. Undo before saving.")).size(14).color(MUTED),
                text(crate::i18n::tr("启用时间轴后，回放和视频导出共用切镜表。", "Timeline cuts apply to both replay and video export.")).size(14).color(BLUE)].spacing(14).padding(18);
        }
        if self.page == 11 {
            info = column![
                text(crate::i18n::tr("运行时切换", "Live controls")).size(18),
                text(crate::i18n::tr(
                    "不改变已保存配置",
                    "Saved settings unchanged"
                ))
                .color(MUTED)
                .size(14),
                horizontal_rule(1)
            ]
            .spacing(12)
            .padding(18);
            for (i, label) in lenses().iter().enumerate() {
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
                text(crate::i18n::tr("运行摘要", "Run summary")).size(18),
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
                detail(crate::i18n::tr("飞行器数量", "Aircraft"), count.to_string()),
                detail(
                    crate::i18n::tr("运行方式", "Mode"),
                    if self.headless {
                        crate::i18n::tr("无头", "Headless")
                    } else {
                        crate::i18n::tr("3D 窗口", "3D view")
                    }
                    .into()
                ),
                detail(
                    crate::i18n::tr("日志", "Log"),
                    if p.value("/log_csv").is_empty() {
                        crate::i18n::tr("关闭", "Off")
                    } else {
                        crate::i18n::tr("启用", "On")
                    }
                    .into()
                )
            ]
            .spacing(15)
            .padding(20);
        }
        if self.page == 14 {
            info = info
                .push(horizontal_rule(1))
                .push(if p.data.get("powered").is_some() {
                    self.wing_info()
                } else {
                    self.results(&prefix)
                });
        }
        if self.page == 5 {
            info = info
                .push(horizontal_rule(1))
                .push(heading(
                    crate::i18n::tr("传感器误差", "Sensor errors"),
                    Icon::Chip,
                    TEAL,
                ))
                .push(
                    text(if val("sensors/enabled") == "true" {
                        crate::i18n::tr(
                            "已启用。仿真将使用当前飞行器的误差参数。",
                            "Enabled for this aircraft.",
                        )
                    } else {
                        crate::i18n::tr(
                            "未启用。可先编辑参数，再勾选误差模型使其生效。",
                            "Off. Edit values, then enable the error model to apply them.",
                        )
                    })
                    .color(MUTED)
                    .size(14),
                );
        }
        if self.page == 4
            && p.data.get("powered").is_none()
            && !self.compact
            && val("cad_stl").is_empty()
        {
            info = info.push(
                image(diagram::preview(&val("visual_model")))
                    .width(Fill)
                    .height(160),
            );
        }
        if offline {
            info = if self.analysis.tab == analysis::Tab::Csv {
                self.monitor.summary()
            } else {
                self.analysis.summary()
            };
        } else if self.page == sitl::PAGE {
            info = self.sitl_sidebar();
        } else {
            if self.page != 0 || self.child.is_some() || self.sitl.active() {
                info = info
                    .push(horizontal_rule(1))
                    .push(text(crate::i18n::tr("配置检查", "Validation")).size(18))
                    .push(match invalid {
                        None => heading(
                            crate::i18n::tr("参数校验通过", "Valid settings"),
                            Icon::Check,
                            icons::GREEN,
                        ),
                        Some(e) => text(e).color(iced::color!(0xffae68)).into(),
                    });
            }
            if !self.status.is_empty()
                && !(self.page == 0 && self.launch_error.as_ref() == Some(&self.status))
            {
                info = info.push(text(&self.status).color(MUTED));
            }
        }
        let panel = |_: &Theme| container::Style::default().background(iced::color!(0x152030));
        let center = row![
            container(scrollable(nav))
                .width(if self.compact { 165 } else { 195 })
                .height(Fill)
                .style(panel),
            scrollable(body.width(Fill))
                .id(scrollable::Id::new("settings"))
                .width(Fill),
            container(scrollable(info.width(Fill)).id(scrollable::Id::new("summary")))
                .width(if self.compact { 226 } else { 270 })
                .height(Fill)
                .style(panel)
        ]
        .height(Fill);
        // The session sidebar replaces project messages on PX4. Keep the
        // result of the last save visible independently of session updates.
        let (glyph, tint, label) = if let Some(reason) = p.last_save_error() {
            (
                icons::Icon::Alert,
                icons::RED,
                tr_format!("上次保存失败 · {reason}", "Last save failed · {reason}"),
            )
        } else if dirty {
            (
                icons::Icon::Save,
                icons::GOLD,
                crate::i18n::tr("未保存", "Unsaved").into(),
            )
        } else {
            (
                icons::Icon::Check,
                icons::GREEN,
                crate::i18n::tr("已保存", "Saved").into(),
            )
        };
        let mut bottom = row![
            icons::icon(glyph, tint, 16),
            text(label)
                .size(14)
                .color(if dirty || p.last_save_error().is_some() {
                    tint
                } else {
                    MUTED
                })
                .width(Fill)
                .wrapping(iced::widget::text::Wrapping::None),
            text(
                p.path
                    .file_name()
                    .unwrap_or_default()
                    .to_string_lossy()
                    .into_owned()
            )
            .size(14)
            .color(MUTED)
            .wrapping(iced::widget::text::Wrapping::None)
        ]
        .padding([10, 14])
        .align_y(iced::Center)
        .spacing(8);
        if self.closing {
            bottom = bottom
                .push(button(crate::i18n::tr("取消", "Cancel")).on_press(Msg::Page(self.page)))
                .push(
                    button(crate::i18n::tr("放弃更改并退出", "Discard & exit"))
                        .style(button::danger)
                        .on_press(Msg::Discard),
                );
        }
        column![
            top,
            horizontal_rule(1),
            self.with_menu(center.into()),
            horizontal_rule(1),
            bottom
        ]
        .into()
    }
}

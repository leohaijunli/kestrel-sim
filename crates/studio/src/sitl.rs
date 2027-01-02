//! A Studio session owns either one launcher pipe or one passive UDP listener.
//! Process IDs in session.json are for display only.
mod display;
#[cfg(test)]
mod tests;

use super::{python, root, runs, Command, Msg, Project, Studio, Task};
use kestrel_sitl::{Issue, Probe, Snapshot};
use serde_json::{json, Value};
use std::{
    fs::{self, File},
    io::{self, Read, Seek, SeekFrom},
    path::{Path, PathBuf},
    process::Stdio,
    time::{Duration, Instant},
};

pub const PAGE: usize = 15;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Managed,
    ExternalQgc,
    Monitor,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Section {
    Connection,
    Mission,
    Diagnostics,
}

#[derive(Clone, Debug)]
pub enum Action {
    Model(bool),
    Connect(Mode),
    Port(String),
    Home(bool),
    Orbit(bool),
    Toggle(Section),
    Report,
    Check,
    Launch,
    Wing,
    Pause,
    Step,
    Resume,
    RestartQgc,
    Stop,
    Log(Option<&'static str>),
    Copy(bool),
}

pub struct Panel {
    mode: Mode,
    wing: bool,
    use_project_home: bool,
    continuous_orbit: bool,
    port: String,
    active: bool,
    doctor: bool,
    stopping: bool,
    monitor: Option<Probe>,
    dir: Option<PathBuf>,
    session: Value,
    snapshot: Option<Snapshot>,
    last_update: Instant,
    pause_requested: bool,
    stepping: Option<u64>,
    expanded: Option<Section>,
    log: Option<&'static str>,
    tail: String,
    error: Option<String>,
}

impl Panel {
    pub fn new(project: &Project) -> Self {
        let wing = project.data.get("powered").is_some();
        Self {
            mode: Mode::Managed,
            wing,
            use_project_home: wing,
            continuous_orbit: true,
            port: "14551".into(),
            active: false,
            doctor: false,
            stopping: false,
            monitor: None,
            dir: None,
            session: Value::Null,
            snapshot: None,
            last_update: Instant::now(),
            pause_requested: false,
            stepping: None,
            expanded: Some(Section::Connection),
            log: None,
            tail: String::new(),
            error: None,
        }
    }

    pub fn active(&self) -> bool {
        self.active
    }

    fn toggle_section(&mut self, section: Section) {
        self.expanded = (self.expanded != Some(section)).then_some(section);
    }

    pub fn can_check(&self) -> bool {
        !self.active && self.mode != Mode::Monitor
    }

    pub fn needs_check(&self) -> bool {
        !self.active
            && self.mode != Mode::Monitor
            && !(self.doctor
                && self.session["stage"] == "checked"
                && self.error.is_none()
                && !self.session["error"].is_string())
    }

    pub fn start_label(&self) -> &'static str {
        match self.mode {
            Mode::Monitor => crate::i18n::tr("开始只读监听", "Listen only"),
            Mode::Managed => crate::i18n::tr("保存并启动 PX4 + QGC", "Save & run PX4 + QGC"),
            Mode::ExternalQgc => crate::i18n::tr("保存并启动 PX4", "Save & run PX4"),
        }
    }

    pub fn stop_label(&self) -> &'static str {
        if self.doctor {
            crate::i18n::tr("取消检查", "Cancel check")
        } else if self.mode == Mode::Monitor {
            crate::i18n::tr("停止监听", "Stop listening")
        } else {
            crate::i18n::tr("停止联调", "Stop SITL")
        }
    }

    pub fn invalidate(&mut self) {
        if self.active {
            return;
        }
        self.dir = None;
        self.session = Value::Null;
        self.snapshot = None;
        self.doctor = false;
        self.stopping = false;
        self.pause_requested = false;
        self.stepping = None;
        self.log = None;
        self.tail.clear();
        self.error = None;
    }

    fn plan(&self) -> &'static str {
        if self.wing {
            "Kestrel-E.plan"
        } else {
            "X500-Box60.plan"
        }
    }

    fn stale(&self) -> bool {
        self.active
            && !self.doctor
            && !self.stopping
            && self.last_update.elapsed() > Duration::from_secs(2)
            && (self.snapshot.is_some()
                || self.session["stage"] == "running"
                || self.mode == Mode::Monitor)
    }

    fn log_name(&self) -> &'static str {
        if let Some(name) = self.log {
            return name;
        }
        if self.mode == Mode::Monitor {
            return "events.log";
        }
        if self.doctor {
            return "sitl.log";
        }
        if let Some(error) = self.session["error"].as_str() {
            if error.contains("sim.log") {
                return "sim.log";
            }
            if error.contains("px.log") {
                return "px.log";
            }
            return "sitl.log";
        }
        if self.stale() {
            return "sim.log";
        }
        if self.snapshot.is_none() {
            return "sitl.log";
        }
        match self.snapshot.as_ref().and_then(|s| s.issue) {
            Some(Issue::Hil | Issue::Actuator | Issue::Lockstep) => "sim.log",
            Some(Issue::GroundStation)
                if self.mode == Mode::Managed && self.session["qgc_error"].is_string() =>
            {
                "qgc.log"
            }
            Some(
                Issue::Prearm
                | Issue::Imu
                | Issue::Gps
                | Issue::Ekf
                | Issue::Origin
                | Issue::Heartbeat,
            ) => "px.log",
            _ => "events.log",
        }
    }

    fn read_log(&mut self) {
        if let Some(dir) = &self.dir {
            self.tail = tail(&dir.join(self.log_name())).unwrap_or_default();
        }
    }

    fn refresh(&mut self) {
        let Some(dir) = &self.dir else {
            return;
        };
        if self.mode != Mode::Monitor {
            if let Ok(meta) = fs::read(dir.join("session.json")) {
                if let Ok(value) = serde_json::from_slice(&meta) {
                    self.session = value;
                }
            }
            self.pause_requested = dir.join("pause").exists();
        }
        if !self.doctor {
            if let Ok(data) = fs::read(dir.join("diagnostics.json")) {
                if let Ok(s) = serde_json::from_slice::<Snapshot>(&data) {
                    if self
                        .snapshot
                        .as_ref()
                        .is_none_or(|last| last.serial != s.serial)
                    {
                        self.last_update = Instant::now();
                        if self
                            .stepping
                            .is_some_and(|tick| s.paused_tick.is_some_and(|t| t > tick))
                        {
                            self.stepping = None;
                        }
                        self.snapshot = Some(s);
                    }
                }
            }
        }
        self.read_log();
    }

    fn can_control(&self) -> bool {
        self.active
            && !self.stopping
            && self.mode != Mode::Monitor
            && !self.stale()
            && self.session["stage"] == "running"
            && self.snapshot.as_ref().is_some_and(Snapshot::hil_ready)
    }

    fn can_restart_qgc(&self) -> bool {
        self.mode == Mode::Managed
            && self.can_control()
            && self
                .snapshot
                .as_ref()
                .is_some_and(|s| s.qgc_restart_allowed)
    }

    fn control(&mut self, action: Action) -> Result<(), String> {
        if !self.active || self.mode == Mode::Monitor || self.doctor || self.stopping {
            return Err(crate::i18n::tr(
                "当前会话不支持调试操作",
                "Debugging unavailable for this session",
            )
            .into());
        }
        let dir = self
            .dir
            .as_ref()
            .ok_or(crate::i18n::tr("缺少运行目录", "Missing run folder"))?;
        let pause = dir.join("pause");
        let step = dir.join("step");
        let paused = self.snapshot.as_ref().and_then(|s| s.paused_tick);
        match action {
            Action::Pause if self.can_control() && !self.pause_requested => {
                File::create_new(pause).map_err(|e| e.to_string())?;
                self.pause_requested = true;
            }
            Action::Step
                if self.can_control()
                    && self.pause_requested
                    && self.stepping.is_none()
                    && paused.is_some() =>
            {
                File::create_new(step).map_err(|e| e.to_string())?;
                self.stepping = paused;
            }
            Action::Resume if self.pause_requested => {
                if let Err(e) = fs::remove_file(step) {
                    if e.kind() != io::ErrorKind::NotFound {
                        return Err(e.to_string());
                    }
                }
                fs::remove_file(pause).map_err(|e| e.to_string())?;
                self.pause_requested = false;
                self.stepping = None;
            }
            Action::RestartQgc if self.can_restart_qgc() => {
                File::create_new(dir.join("restart-qgc")).map_err(|e| e.to_string())?;
            }
            _ => {
                return Err(crate::i18n::tr(
                    "请等待状态确认。只有本次启动的 QGC 可在上锁时重启。",
                    "Wait for status. Only managed QGC can restart while disarmed.",
                )
                .into())
            }
        }
        Ok(())
    }
}

fn tail(path: &Path) -> io::Result<String> {
    let mut file = File::open(path)?;
    let len = file.metadata()?.len();
    file.seek(SeekFrom::Start(len.saturating_sub(8192)))?;
    let mut buf = Vec::new();
    file.take(8192).read_to_end(&mut buf)?;
    let text = String::from_utf8_lossy(&buf);
    let mut lines = text
        .lines()
        .rev()
        .filter(|s| !s.is_empty())
        .take(8)
        .collect::<Vec<_>>();
    lines.reverse();
    Ok(lines
        .join("\n")
        .replace("\x1b[0m", "")
        .replace("\x1b[32m", "")
        .replace("\x1b[31m", ""))
}

fn prepare(project: &Project, wing: bool, use_project_home: bool) -> Result<PathBuf, String> {
    if wing && project.data.get("powered").is_some() {
        return runs::prepare(project).map(|cfg| cfg.parent().unwrap().to_owned());
    }
    // The editor may have a Direct F450 or another unrelated project open.
    // Never turn it into a PX4 airframe or change the historical X500 site.
    let mut preset: Value =
        serde_json::from_str(include_str!("../../../config/powered.json")).unwrap();
    if use_project_home {
        preset["home"] = json!(project.draft()?.1.home);
    }
    let dir = runs::reserve(project)?;
    let (file, doc) = if wing {
        preset["log_csv"] = json!(dir.join("flight.csv"));
        ("config.json", preset)
    } else {
        ("home.json", json!({"home":preset["home"]}))
    };
    fs::write(dir.join(file), doc.to_string()).map_err(|e| e.to_string())?;
    Ok(dir)
}

impl Studio {
    fn start_sitl(&mut self, doctor: bool) -> Result<(), String> {
        if self.child.is_some() || self.sitl.active || self.listening {
            return Err(crate::i18n::tr(
                "请先结束正在运行的任务或快照监听",
                "Stop the current run or snapshot listener first",
            )
            .into());
        }
        let p = &mut self.sitl;
        p.invalidate();
        p.expanded = None;
        p.last_update = Instant::now();
        if p.mode == Mode::Monitor {
            let port = p.port.trim().parse::<u16>().map_err(|_| {
                crate::i18n::tr("请填写有效的转发端口", "Enter a valid forwarding port")
            })?;
            let dir = runs::reserve(&self.project)?;
            let probe = Probe::monitor(dir.clone(), if p.wing { 1 } else { 2 }, port)
                .map_err(|e| format!("UDP 127.0.0.1:{port} · {e}"))?;
            p.monitor = Some(probe);
            p.dir = Some(dir);
            p.active = true;
            return Ok(());
        }
        if !cfg!(any(target_os = "linux", windows)) {
            return Err(crate::i18n::tr(
                "PX4 联调需要 Linux 或 Windows + WSL2",
                "PX4 requires Linux or Windows with WSL2",
            )
            .into());
        }
        if self.px4_build.trim().is_empty() {
            return Err(crate::i18n::tr(
                "未填写 PX4 1.18 构建目录或源码目录",
                "Missing PX4 1.18 build or source directory",
            )
            .into());
        }
        if p.mode == Mode::Managed && self.qgc_executable.trim().is_empty() {
            return Err(crate::i18n::tr(
                "托管模式缺少 QGC 可执行文件路径",
                "Managed QGC needs an executable path",
            )
            .into());
        }
        if !doctor {
            self.project.save()?;
        }
        let dir = prepare(&self.project, p.wing, p.use_project_home)?;
        let log = File::create_new(dir.join("sitl.log")).map_err(|e| e.to_string())?;
        let exe = std::env::current_exe().map_err(|e| e.to_string())?;
        let profile = exe.parent().ok_or(crate::i18n::tr(
            "无法确定 Studio 所在目录",
            "Cannot locate Studio",
        ))?;
        let mut cmd = if cfg!(windows) {
            let mut wsl = Command::new("wsl.exe");
            let distro =
                std::env::var("KESTREL_WSL_DISTRO").unwrap_or_else(|_| "Ubuntu-24.04".into());
            wsl.args(["-d", &distro, "--cd"]).arg(root()).arg("--exec");
            if root().join("wsl/run.sh").is_file() {
                wsl.args(["bash", "wsl/run.sh"]);
            } else {
                wsl.args(["python3", "-u", "tools/kestrel.py"]);
            }
            wsl.arg("quickstart")
                .arg(if p.wing { "kestrel-e" } else { "x500" })
                .arg("--studio-run")
                .arg(&dir);
            if doctor {
                wsl.arg("--check");
            }
            #[cfg(windows)]
            {
                use std::os::windows::process::CommandExt;
                wsl.creation_flags(0x08000000); // CREATE_NO_WINDOW
            }
            wsl
        } else {
            let mut local = Command::new(python());
            local
                .arg("-u")
                .arg(root().join("tools/kestrel.py"))
                .arg(if doctor { "doctor" } else { "sitl" })
                .arg(if p.wing { "kestrel-e" } else { "x500" })
                .args(["--diagnostics", "--studio-pipe", "--debug-control", "--out"])
                .arg(&dir);
            if let Some(name @ ("debug" | "release")) = profile.file_name().and_then(|v| v.to_str())
            {
                local
                    .env("CARGO_TARGET_DIR", profile.parent().unwrap())
                    .args(["--profile", name]);
            } else if profile.join("kestrel_headless").is_file() {
                local.env("KESTREL_BIN_DIR", profile);
            }
            local.env("KESTREL_HOME", root());
            local
                .arg(if p.wing {
                    "--wing-project"
                } else {
                    "--home-from"
                })
                .arg(dir.join(if p.wing { "config.json" } else { "home.json" }));
            local
        };
        cmd.arg("--px4").arg(self.px4_build.trim());
        if p.mode == Mode::Managed {
            cmd.arg("--qgc").arg(self.qgc_executable.trim());
        } else {
            cmd.arg("--external-qgc");
        }
        if !p.wing {
            cmd.arg(if p.continuous_orbit {
                "--continuous-orbit"
            } else {
                "--no-continuous-orbit"
            });
        }
        p.dir = Some(dir);
        let child = cmd
            .stdin(Stdio::piped())
            .stderr(log.try_clone().map_err(|e| e.to_string())?)
            .stdout(log)
            .spawn()
            .map_err(|e| {
                tr_format!(
                    "启动 {:?} 失败 · {e}",
                    "Failed to start {:?} · {e}",
                    cmd.get_program()
                )
            })?;
        p.active = true;
        p.doctor = doctor;
        self.child = Some(child);
        if !doctor {
            self.review_generation += 1;
            self.review = None;
            self.run = None;
            self.start = "0".into();
            self.end.clear();
        }
        Ok(())
    }

    pub fn sitl_action(&mut self, action: Action) -> Task<Msg> {
        use Action::*;
        let p = &mut self.sitl;
        let result = match action {
            Toggle(section) => {
                p.toggle_section(section);
                return Task::none();
            }
            Model(wing) if !p.active => {
                p.invalidate();
                p.wing = wing;
                Ok(())
            }
            Connect(mode) if !p.active => {
                p.invalidate();
                p.mode = mode;
                Ok(())
            }
            Home(v) if !p.active => {
                p.invalidate();
                p.use_project_home = v;
                Ok(())
            }
            Orbit(enabled) if !p.active && !p.wing => {
                p.invalidate();
                p.continuous_orbit = enabled;
                Ok(())
            }
            Report => {
                if let Some(dir) = p.dir.clone() {
                    if self.analysis.busy {
                        return Task::none();
                    }
                    let go = self.analysis_action(crate::analysis::Action::Tab(
                        crate::analysis::Tab::Report,
                    ));
                    let _ = self
                        .analysis_action(crate::analysis::Action::Path(dir.display().to_string()));
                    if let Ok(bytes) = std::fs::read(dir.join("summary.json")) {
                        if let Ok(data) = serde_json::from_slice(&bytes) {
                            let output = crate::analysis::Output {
                                data,
                                dir: Some(dir),
                            };
                            self.analysis.output = Some(std::sync::Arc::new(output));
                            return go;
                        }
                    }
                    return Task::batch([
                        go,
                        self.analysis_action(crate::analysis::Action::Run(false)),
                    ]);
                }
                Ok(())
            }
            Port(port) if !p.active => {
                p.invalidate();
                p.port = port;
                Ok(())
            }
            Check | Launch | Wing => {
                self.page = PAGE;
                if matches!(action, Wing) && !p.active {
                    p.mode = Mode::Managed;
                    p.wing = true;
                }
                self.start_sitl(matches!(action, Check))
            }
            Stop if p.active => {
                if let Some(probe) = p.monitor.take() {
                    drop(probe);
                    p.active = false;
                    p.refresh();
                } else if let Some(child) = &mut self.child {
                    p.stopping = true;
                    if cfg!(windows) {
                        if let Some(dir) = &p.dir {
                            let _ = File::create_new(dir.join("studio-stop"));
                        }
                    }
                    drop(child.stdin.take());
                }
                Ok(())
            }
            Log(name) => {
                p.log = name;
                p.read_log();
                return Task::none();
            }
            Copy(plan) => {
                if let Some(dir) = &p.dir {
                    let path = if plan {
                        dir.join(p.plan())
                    } else {
                        dir.clone()
                    };
                    return iced::clipboard::write(path.display().to_string());
                }
                Ok(())
            }
            Pause | Step | Resume | RestartQgc => p.control(action),
            _ => Ok(()),
        };
        if result.is_err() && !self.sitl.active {
            self.sitl.expanded = Some(Section::Connection);
        }
        self.sitl.error = result.err();
        self.status = self.sitl.error.clone().unwrap_or_default();
        Task::none()
    }

    pub fn sitl_tick(&mut self) {
        let p = &mut self.sitl;
        if let Some(child) = &mut self.child {
            match child.try_wait() {
                Ok(Some(code)) => {
                    p.active = false;
                    if !code.success() && p.doctor {
                        p.expanded = Some(Section::Connection);
                    }
                    self.child = None;
                    if !code.success() && !(p.stopping && code.code() == Some(130)) {
                        p.error = Some(tr_format!(
                            "启动器退出 · {code}",
                            "Launcher exited · {code}"
                        ));
                    }
                    self.status = if p.error.is_some() {
                        crate::i18n::tr(
                            "PX4 联调失败 · 请查看联调页日志",
                            "PX4 failed. Check the SITL logs.",
                        )
                    } else if p.stopping {
                        crate::i18n::tr("已停止联调", "SITL stopped")
                    } else if p.doctor {
                        crate::i18n::tr("环境检查通过", "Environment ready")
                    } else {
                        crate::i18n::tr("PX4 联调完成", "SITL complete")
                    }
                    .into();
                }
                Err(e) => p.error = Some(e.to_string()),
                Ok(None) => (),
            }
        }
        p.refresh();
    }
}

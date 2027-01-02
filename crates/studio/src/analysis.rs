//! Studio front end for the existing offline analyses. Never start a flight here.
use crate::{
    i18n::tr,
    icons::{self, Icon, GOLD, GREEN, LILAC, RED, TEAL},
    layout, Msg, Studio, BLUE, MUTED,
};
use iced::{
    widget::{button, column, pick_list, row, text, text_input, Column},
    Element,
    Length::Fill,
    Task,
};
use serde_json::Value;
use std::{
    fs,
    path::{Path, PathBuf},
    process::Command,
    sync::Arc,
};

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Tab {
    #[default]
    Flight,
    Csv,
    Loop,
    Report,
}
impl Tab {
    pub fn label(self) -> &'static str {
        match self {
            Self::Csv => tr("CSV 监测", "CSV monitor"),
            Self::Flight => tr("归档回放", "Playback"),
            Self::Loop => tr("开环回放与对比", "Open-loop comparison"),
            Self::Report => tr("单飞报告", "Flight report"),
        }
    }
}

#[derive(Default, Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    #[default]
    Environment,
    Continuous,
    Segmented,
}
impl Mode {
    fn arg(self) -> &'static str {
        match self {
            Self::Environment => "environment",
            Self::Continuous => "continuous",
            Self::Segmented => "segmented",
        }
    }
    fn hint(self) -> &'static str {
        match self{
        Self::Environment=>tr("逐帧输入日志状态，对比比力和加速度。位置与姿态作为输入，不计误差。","Use logged states at every step. Compare forces and accelerations, excluding input states."),
        Self::Continuous=>tr("仅在起点载入状态，观察整个航段的累计偏差。","Initialize once to measure accumulated drift over the selected interval."),
        Self::Segmented=>tr("定期按日志重置状态。每段首帧不计入状态误差。","Reset from the log at each interval. Reset samples are excluded from state errors.")
    }
    }
}
impl std::fmt::Display for Mode {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::Environment => tr("日志状态驱动", "Logged state"),
            Self::Continuous => tr("连续开环", "Continuous"),
            Self::Segmented => tr("分段开环", "Segmented"),
        })
    }
}
#[derive(Debug, Clone)]
pub enum Action {
    Tab(Tab),
    Path(String),
    Browse,
    Mode(Mode),
    Project(bool),
    Start(String),
    End(String),
    Interval(String),
    Run(bool),
    Finished(Result<Arc<Output>, String>),
    Open,
    Copy,
}
#[derive(Debug)]
pub struct Output {
    pub data: Value,
    pub dir: Option<PathBuf>,
}
#[derive(Default)]
pub struct Panel {
    pub tab: Tab,
    pub path: String,
    archive: String,
    pub mode: Mode,
    project: bool,
    pub start: String,
    pub end: String,
    interval: String,
    pub busy: bool,
    error: Option<String>,
    pub output: Option<Arc<Output>>,
    loop_result: Option<Arc<Output>>,
    report_result: Option<Arc<Output>>,
}

fn python() -> Command {
    let mut cmd = Command::new(crate::python());
    cmd.env("PYTHONUTF8", "1");
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        cmd.creation_flags(0x08000000);
    }
    cmd
}
fn parse_bound(s: &str) -> Result<Option<f64>, String> {
    if s.trim().is_empty() {
        return Ok(None);
    }
    s.trim()
        .parse::<f64>()
        .ok()
        .filter(|v| v.is_finite() && *v >= 0.)
        .map(Some)
        .ok_or_else(|| tr("请输入非负的秒数", "Enter non-negative seconds").into())
}

impl Panel {
    pub fn vehicle_changed(&mut self) {
        if self.project {
            self.loop_result = None;
            if self.tab == Tab::Loop {
                self.reset();
            }
        }
    }
    fn select(&mut self, next: Tab) {
        if next == self.tab {
            return;
        }
        match self.tab {
            Tab::Loop => self.loop_result = self.output.take(),
            Tab::Report => self.report_result = self.output.take(),
            Tab::Flight | Tab::Csv => {}
        }
        self.tab = next;
        self.error = None;
        self.output = match next {
            Tab::Loop => self.loop_result.take(),
            Tab::Report => self.report_result.take(),
            Tab::Flight | Tab::Csv => None,
        };
    }
    fn input(&self) -> &str {
        if self.tab == Tab::Report {
            &self.archive
        } else {
            &self.path
        }
    }
    fn reset(&mut self) {
        self.error = None;
        self.output = None;
    }
    fn command(&self, inspect: bool, project: Option<(&Path, usize)>) -> Result<Command, String> {
        let path = Path::new(self.input().trim().trim_matches('"'));
        let mut cmd = python();
        cmd.arg("-B").arg(crate::root().join("tools/kestrel.py"));
        if self.tab == Tab::Report {
            if !path.is_dir() || self.input().trim().is_empty() {
                return Err(tr("请选择一个飞行记录目录", "Select a flight directory").into());
            }
            cmd.arg("report").arg(path);
        } else {
            if !path.is_file()
                || !path
                    .extension()
                    .is_some_and(|x| x.eq_ignore_ascii_case("ulg"))
            {
                return Err(tr("请选择 PX4 .ulg 日志文件", "Select a PX4 .ulg file").into());
            }
            cmd.arg("open-loop").arg(path);
            if inspect {
                cmd.arg("--inspect");
                return Ok(cmd);
            }
            cmd.args(["--mode", self.mode.arg()]);
            if let Some((config, n)) = project {
                cmd.arg("--config")
                    .arg(config)
                    .arg("--vehicle")
                    .arg(n.to_string());
            }
            let (a, b) = (parse_bound(&self.start)?, parse_bound(&self.end)?);
            if matches!((a,b),(Some(a),Some(b)) if a>=b) {
                return Err(tr("结束时间须晚于开始时间", "End must be after start").into());
            }
            for (name, val) in [("--start", a), ("--end", b)] {
                if let Some(v) = val {
                    cmd.arg(name).arg(v.to_string());
                }
            }
            if self.mode == Mode::Segmented {
                let t = parse_bound(&self.interval)?.unwrap_or(1.);
                if t <= 0. {
                    return Err(tr("重置周期须大于零", "Reset interval must be positive").into());
                }
                cmd.arg("--segment").arg(t.to_string());
            }
        }
        Ok(cmd)
    }

    fn run(&mut self, mut cmd: Command, inspect: bool, base: PathBuf) -> Task<Msg> {
        let (tx, rx) = iced::futures::channel::oneshot::channel();
        self.reset();
        self.busy = true;
        // A blocking Python process must not hold Iced's executor or UI thread.
        let job = std::thread::Builder::new()
            .name("flight-analysis".into())
            .spawn(move || {
                let _ = tx.send(execute(&mut cmd, inspect, &base).map(Arc::new));
            });
        if let Err(e) = job {
            self.busy = false;
            self.error = Some(e.to_string());
            return Task::none();
        }
        Task::perform(
            async move { rx.await.unwrap_or_else(|e| Err(e.to_string())) },
            |result| Msg::Analysis(Action::Finished(result)),
        )
    }
}

pub fn execute(cmd: &mut Command, inspect: bool, base: &Path) -> Result<Output, String> {
    fs::create_dir_all(base).map_err(|e| e.to_string())?;
    let work = tempfile::Builder::new()
        .prefix("analysis-")
        .tempdir_in(base)
        .map_err(|e| e.to_string())?;
    let result = cmd
        .arg("--native")
        .arg("--out")
        .arg(work.path())
        .output()
        .map_err(|e| format!("Python · {e}"))?;
    let file = work.path().join(if inspect {
        "inspection.json"
    } else {
        "summary.json"
    });
    let err = || {
        let note = String::from_utf8_lossy(&result.stderr);
        if note.contains("ModuleNotFoundError") || note.contains("No module named") {
            return tr("分析环境缺少依赖。请在 Studio 所用的 Python 中安装 python/requirements-fw-sitl.txt。","Install python/requirements-fw-sitl.txt in Studio's Python environment.").into();
        }
        let reason = note
            .lines()
            .rev()
            .take(2)
            .collect::<Vec<_>>()
            .into_iter()
            .rev()
            .collect::<Vec<_>>()
            .join("\n");
        if reason.is_empty() {
            format!("Python · {}", result.status)
        } else {
            reason
        }
    };
    let data: Value =
        serde_json::from_slice(&fs::read(file).map_err(|_| err())?).map_err(|e| e.to_string())?;
    // A completed debrief with failed evidence checks still has a useful report.
    let flagged = data["issues"].as_array().is_some_and(|v| !v.is_empty());
    if (!result.status.success() && !(flagged && result.status.code() == Some(1)))
        || (!inspect
            && !["aligned_50hz.csv", "replay.csv"]
                .iter()
                .any(|f| work.path().join(f).is_file()))
    {
        return Err(err());
    }
    Ok(Output {
        data,
        dir: (!inspect).then(|| work.keep()),
    })
}

impl Studio {
    pub fn analysis_action(&mut self, action: Action) -> Task<Msg> {
        use Action::*;
        let p = &mut self.analysis;
        if p.busy && !matches!(action, Finished(_) | Tab(_)) {
            return Task::none();
        }
        match action {
            Tab(tab) => {
                if p.busy && tab != p.tab {
                    return self.update(Msg::Page(10));
                }
                p.select(tab);
                return self.update(Msg::Page(10));
            }
            Finished(result) => {
                p.busy = false;
                match result {
                    Ok(output) => {
                        if let Some(a) = output.data["suggested_s"]
                            .as_array()
                            .filter(|a| output.dir.is_none() && a.len() == 2)
                        {
                            p.start = a[0].to_string();
                            p.end = a[1].to_string();
                        }
                        p.output = Some(output);
                    }
                    Err(e) => p.error = Some(e),
                }
            }
            Browse => match crate::cad::choose(if p.tab == self::Tab::Report {
                crate::cad::FileKind::Directory
            } else {
                crate::cad::FileKind::ULog
            }) {
                Ok(Some(path)) => return self.analysis_action(Path(path.to_string_lossy().into())),
                Ok(None) => (),
                Err(e) => p.error = Some(e),
            },
            Path(path) => {
                p.reset();
                if p.tab == self::Tab::Report {
                    p.archive = path;
                } else {
                    p.path = path;
                    p.start.clear();
                    p.end.clear();
                }
            }
            Mode(m) => {
                p.reset();
                p.mode = m;
            }
            Project(v) => {
                p.reset();
                p.project = v;
            }
            Start(v) => {
                p.reset();
                p.start = v;
            }
            End(v) => {
                p.reset();
                p.end = v;
            }
            Interval(v) => {
                p.reset();
                p.interval = v;
            }
            Run(inspect) => {
                let config = if !inspect && p.tab == self::Tab::Loop && p.project {
                    if self.project.dirty() || !self.project.matches_disk() {
                        p.reset();
                        p.error = Some(
                            tr(
                                "请先保存项目，若文件已在外部修改，请重新打开。",
                                "Save the project first. Reopen it if the file changed externally.",
                            )
                            .into(),
                        );
                        return Task::none();
                    }
                    Some((self.project.path.as_path(), self.vehicle + 1))
                } else {
                    None
                };
                match p.command(inspect, config) {
                    Ok(cmd) => {
                        return p.run(
                            cmd,
                            inspect,
                            crate::runs::root(&self.project).join("analysis"),
                        )
                    }
                    Err(e) => {
                        p.reset();
                        p.error = Some(e);
                    }
                }
            }
            Open | Copy => {
                if let Some(dir) = p.output.as_ref().and_then(|o| o.dir.as_ref()) {
                    let path = dir.join(if p.tab == self::Tab::Report {
                        "aligned_50hz.csv"
                    } else {
                        "replay.csv"
                    });
                    if matches!(action, Copy) {
                        return iced::clipboard::write(path.display().to_string());
                    }
                    return self.open_csv(path);
                }
            }
        }
        Task::none()
    }
}

impl Panel {
    pub fn tabs(&self, compact: bool) -> Element<'static, Msg> {
        let tab = |kind: Tab, glyph, tint| {
            icons::tab(
                if compact && crate::i18n::english() {
                    match kind {
                        Tab::Loop => "Open-loop",
                        Tab::Report => "Report",
                        Tab::Csv => "CSV",
                        Tab::Flight => "Playback",
                    }
                } else {
                    kind.label()
                },
                Some(glyph),
                tint,
                self.tab == kind,
                Msg::Analysis(Action::Tab(kind)),
            )
        };
        row![
            tab(Tab::Flight, Icon::Replay, GOLD),
            tab(Tab::Loop, Icon::Graph, TEAL),
            tab(Tab::Report, Icon::Layers, LILAC),
            tab(Tab::Csv, Icon::Graph, BLUE)
        ]
        .spacing(7)
        .wrap()
        .into()
    }

    pub fn view(&self, vehicle: usize) -> Element<'static, Msg> {
        let report = self.tab == Tab::Report;
        let action = |a| (!self.busy).then_some(Msg::Analysis(a));
        let hint = if report {
            tr(
                "含 ULog 和仿真真值的目录",
                "Run directory containing ULog and truth",
            )
        } else {
            tr("拖入或选择 PX4 .ulg 文件", "Drop or select a PX4 .ulg file")
        };
        let path = text_input(hint, self.input())
            .on_input_maybe((!self.busy).then_some(|s| Msg::Analysis(Action::Path(s))))
            .padding(8)
            .size(15);
        let mut content = column![layout::panel(
            if report {
                tr("飞行记录目录", "Flight directory")
            } else {
                tr("四旋翼飞行日志", "Quadrotor log")
            },
            Icon::Folder,
            GOLD,
            column![row![
                path,
                button(tr("浏览", "Browse"))
                    .style(button::secondary)
                    .on_press_maybe(action(Action::Browse))
            ]
            .align_y(iced::Center)
            .spacing(8)]
        )]
        .spacing(8);
        if report {
            content=content.push(text(tr("将 PX4 估计与仿真真值按 50 Hz 对齐，检查任务证据。报告写入独立目录，保留原始记录。","Align PX4 estimates with simulated truth at 50 Hz and check mission evidence. Results go to a new directory.")).size(15).color(MUTED));
        } else {
            let input = |label: &'static str,
                         hint: &'static str,
                         value: &str,
                         edit: fn(String) -> Action| {
                column![
                    text(label).size(14).color(MUTED),
                    text_input(hint, value)
                        .padding(7)
                        .size(15)
                        .on_input_maybe((!self.busy).then_some(move |s| Msg::Analysis(edit(s))))
                ]
                .spacing(6)
                .width(Fill)
            };
            let mut times = row![
                input(
                    tr("开始  s", "Start · s"),
                    tr("自动", "Auto"),
                    &self.start,
                    Action::Start
                ),
                input(
                    tr("结束  s", "End · s"),
                    tr("自动", "Auto"),
                    &self.end,
                    Action::End
                )
            ]
            .spacing(12);
            if self.mode == Mode::Segmented {
                times = times.push(input(
                    tr("重置周期  s", "Reset every · s"),
                    "1.0",
                    &self.interval,
                    Action::Interval,
                ));
            }
            let modes = [Mode::Environment, Mode::Continuous, Mode::Segmented];
            let models = [
                "X500".to_string(),
                tr_format!(
                    "已保存项目 · 飞行器 {vehicle}",
                    "Saved project · vehicle {vehicle}"
                ),
            ];
            let current = models[usize::from(self.project)].clone();
            let pick = |label: &'static str, element: Element<'static, Msg>| {
                column![text(label).size(14).color(MUTED), element]
                    .spacing(6)
                    .width(Fill)
            };
            let settings = column![
                row![
                    pick(
                        tr("模型", "Model"),
                        pick_list(models, Some(current), |s| Msg::Analysis(Action::Project(
                            s != "X500"
                        )))
                        .width(Fill)
                        .text_size(15)
                        .padding(7)
                        .into()
                    ),
                    pick(
                        tr("回放模式", "Replay mode"),
                        pick_list(modes, Some(self.mode), |m| Msg::Analysis(Action::Mode(m)))
                            .width(Fill)
                            .text_size(15)
                            .padding(7)
                            .into()
                    )
                ]
                .spacing(12),
                text(self.mode.hint()).color(MUTED).size(14),
                times
            ]
            .spacing(12);
            content = content.push(layout::panel(
                tr("回放设置", "Replay settings"),
                Icon::Controls,
                TEAL,
                settings,
            ));
        }
        let mut controls = row![].spacing(10).align_y(iced::Center);
        if !report {
            controls = controls.push(
                button(tr("检查航段", "Inspect log"))
                    .style(button::secondary)
                    .on_press_maybe(action(Action::Run(true))),
            );
        }
        let run = if report {
            tr("生成报告", "Build report")
        } else {
            tr("运行并对比", "Run comparison")
        };
        controls = controls.push(button(run).on_press_maybe(action(Action::Run(false))));
        if self.busy {
            controls = controls.push(text(tr("正在分析…", "Analyzing…")).color(TEAL));
        }
        if self.output.as_ref().is_some_and(|o| o.dir.is_some()) {
            controls = controls
                .push(
                    button(tr("查看曲线", "View charts"))
                        .style(button::success)
                        .on_press(Msg::Analysis(Action::Open)),
                )
                .push(
                    button(tr("复制 CSV 路径", "Copy CSV path"))
                        .style(button::secondary)
                        .on_press(Msg::Analysis(Action::Copy)),
                );
        }
        content = content.push(controls.wrap());
        if let Some(e) = &self.error {
            content = content.push(text(e.clone()).size(15).color(RED));
        }
        if let Some(o) = &self.output {
            let v = &o.data;
            if let Some(dir) = &o.dir {
                if let Some(issues) = v["issues"].as_array().filter(|a| !a.is_empty()) {
                    for issue in issues {
                        content = content.push(
                            text(issue.as_str().unwrap_or_default().to_owned())
                                .size(15)
                                .color(GOLD),
                        );
                    }
                }
                if let Some(notes) = v["notes"].as_array() {
                    for note in notes.iter().filter_map(Value::as_str) {
                        content = content.push(text(note.to_owned()).size(14).color(GOLD));
                    }
                }
                if let Some(metrics) = v["metrics"].as_object() {
                    content = content.push(crate::horizontal_rule(1)).push(icons::heading(
                        tr("详细指标", "Detailed metrics"),
                        Icon::Graph,
                        TEAL,
                    ));
                    if !report {
                        content = content.push(
                            text(tr(
                                "变量    ·    均值    /    RMSE    /    P95    /    最大值",
                                "Channel    ·    Mean    /    RMSE    /    P95    /    Max",
                            ))
                            .color(MUTED)
                            .size(14),
                        );
                    }
                    for (key, m) in metrics {
                        let num = |v: &Value| {
                            v.as_f64()
                                .map(|x| format!("{x:.4}"))
                                .unwrap_or_else(|| "—".into())
                        };
                        let value = if m.is_object() {
                            ["mean", "rms", "p95", "max_abs"]
                                .map(|k| num(&m[k]))
                                .join("   /   ")
                        } else {
                            num(m)
                        };
                        let unit = m["unit"].as_str().unwrap_or("");
                        content = content.push(
                            row![
                                text(format!("{key}  {unit}")).color(MUTED).size(14),
                                iced::widget::horizontal_space(),
                                text(value).size(14)
                            ]
                            .wrap(),
                        );
                    }
                }
                content = content.push(text(dir.display().to_string()).size(13).color(MUTED));
            } else {
                content = content.push(
                    text(tr(
                        "已填入建议航段，可修改后再运行。",
                        "Suggested times filled in. Adjust the interval before running if needed.",
                    ))
                    .color(TEAL)
                    .size(15),
                );
            }
        }
        content.into()
    }
    pub fn summary(&self) -> Column<'static, Msg> {
        let (glyph, tint) = if self.tab == Tab::Report {
            (Icon::Layers, LILAC)
        } else {
            (Icon::Graph, TEAL)
        };
        let mut side = column![icons::heading(self.tab.label(), glyph, tint)]
            .spacing(13)
            .padding(16);
        let Some(o) = &self.output else {
            return side.push(text(if self.tab==Tab::Loop{
                tr("选择四旋翼日志，检查空中航段，再对比模型与日志。时间从日志起点算起。","Select a quadrotor log and inspect its airborne interval. Times are relative to log start.")
            }else{
                tr("需要原始 ULog 和仿真真值，固定翼还需 metrics.json。","Requires the original ULog and simulator truth. For fixed-wing, also include metrics.json.")
            }).size(15).color(MUTED)).push(crate::horizontal_rule(1))
                .push(text(tr("离线分析，不启动飞控或仿真会话。","Offline analysis. No flight controller or live session is started.")).size(14).color(TEAL));
        };
        let v = &o.data;
        if let Some(name) = v["name"].as_str() {
            side = side.push(text(name.to_owned()).size(15));
        }
        if o.dir.is_none() {
            side = side.push(icons::heading(
                tr("可选航段 · 秒", "Airborne · s"),
                Icon::Clock,
                GOLD,
            ));
            if let Some(w) = v["windows_s"].as_array() {
                for span in w {
                    side = side.push(text(format!("{} – {}", span[0], span[1])).size(14));
                }
            }
            return side;
        }
        let metric =
            |s: Column<'static, Msg>, label: &'static str, value: &Value, unit: &'static str| {
                if let Some(x) = value.as_f64() {
                    s.push(
                        column![
                            text(label).color(MUTED).size(13),
                            text(format!("{x:.4} {unit}")).size(19).color(BLUE)
                        ]
                        .spacing(2),
                    )
                } else {
                    s
                }
            };
        if self.tab == Tab::Report {
            let issues = v["issues"].as_array();
            side = side.push(if issues.is_some_and(|i| i.is_empty()) {
                icons::heading(tr("记录检查通过", "Checks passed"), Icon::Check, GREEN)
            } else {
                icons::heading(tr("需复核", "Review needed"), Icon::Alert, GOLD)
            });
            for (key, label, unit) in [
                ("duration_s", tr("解锁时长", "Time armed"), "s"),
                ("xy_m", tr("水平位置 RMSE", "Horizontal RMSE"), "m"),
                ("z_m", tr("垂直位置 RMSE", "Vertical RMSE"), "m"),
                ("velocity_mps", tr("速度 RMSE", "Velocity RMSE"), "m/s"),
            ] {
                side = metric(side, label, &v["metrics"][key], unit);
            }
        } else {
            side = side
                .push(
                    text(format!(
                        "{} · {} {}",
                        v["model"].as_str().unwrap_or(""),
                        v["n"],
                        tr("步", "steps")
                    ))
                    .size(14),
                )
                .push(crate::horizontal_rule(1))
                .push(text(tr("三轴合成 RMSE", "Vector RMSE")).size(16));
            for (key, label, unit) in [
                ("position", tr("局部位置", "Position"), "m"),
                ("velocity", tr("地速", "Velocity"), "m/s"),
                ("rate", tr("角速度", "Angular rate"), "rad/s"),
                ("specific", tr("重心比力", "Specific force"), "m/s²"),
                ("angular", tr("角加速度", "Angular acceleration"), "rad/s²"),
                ("acceleration", tr("地速加速度", "Acceleration"), "m/s²"),
            ] {
                side = metric(side, label, &v["vector_rms"][key], unit);
            }
            side = side.push(
                text(tr(
                    "点击「查看曲线」切换通道和逐轴误差。",
                    "Select View charts for traces and per-axis errors.",
                ))
                .size(14)
                .color(MUTED),
            );
        }
        side
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> (tempfile::TempDir, Panel) {
        let folder = tempfile::tempdir().unwrap();
        let path = folder.path().join("test log.ULG");
        fs::write(&path, []).unwrap();
        (
            folder,
            Panel {
                tab: Tab::Loop,
                path: path.display().to_string(),
                ..Default::default()
            },
        )
    }

    fn args(p: &Panel, inspect: bool) -> Vec<String> {
        p.command(inspect, None)
            .unwrap()
            .get_args()
            .map(|s| s.to_string_lossy().into_owned())
            .collect()
    }

    #[test]
    fn inspect_never_runs_or_applies_a_model() {
        let (_dir, p) = sample();
        let a = args(&p, true);
        assert_eq!(&a[2..], ["open-loop", &p.path, "--inspect"]);
    }

    #[test]
    fn open_loop_keeps_log_path_and_cli_defaults() {
        let (_dir, mut p) = sample();
        assert_eq!(
            &args(&p, false)[2..],
            ["open-loop", &p.path, "--mode", "environment"]
        );
        p.mode = Mode::Segmented;
        p.start = "5".into();
        p.end = "6".into();
        assert_eq!(
            &args(&p, false)[5..],
            ["segmented", "--start", "5", "--end", "6", "--segment", "1"]
        );
        p.mode = Mode::Continuous;
        assert!(!args(&p, false).contains(&"--segment".to_string()));
    }

    #[test]
    fn invalid_ranges_do_not_spawn_workers() {
        let (_dir, mut p) = sample();
        p.start = "NaN".into();
        assert!(p.command(false, None).is_err());
        p.start = "10".into();
        p.end = "8".into();
        assert!(p.command(false, None).is_err());
        p.end = "15".into();
        p.mode = Mode::Segmented;
        p.interval = "0".into();
        assert!(p.command(false, None).is_err());
    }

    #[test]
    fn results_stay_with_their_own_tab() {
        let (_dir, mut p) = sample();
        p.output = Some(Arc::new(Output {
            data: serde_json::json!({"n":10}),
            dir: None,
        }));
        p.select(Tab::Report);
        assert!(p.output.is_none());
        p.select(Tab::Flight);
        assert!(p.output.is_none());
        p.select(Tab::Loop);
        assert_eq!(p.output.as_ref().unwrap().data["n"], 10);
        p.reset();
        p.select(Tab::Report);
        p.select(Tab::Loop);
        assert!(p.output.is_none());
    }

    #[test]
    fn reports_use_run_directories_only() {
        let (dir, mut p) = sample();
        p.tab = Tab::Report;
        p.archive = p.path.clone();
        assert!(p.command(false, None).is_err());
        p.archive = dir.path().display().to_string();
        assert_eq!(&args(&p, false)[2..], ["report", &p.archive]);
    }
}

//! Native CSV viewer for standalone logs, live streams and analysis results.
mod plot;
use super::*;
use crate::{
    i18n::tr,
    icons::{self, Icon, GOLD, LILAC, RED, TEAL},
};
use iced::widget::{column, image::Handle, Column};
use std::{
    collections::BTreeMap,
    fs::File,
    io::{Read, Seek, SeekFrom},
    path::Path,
    sync::{Arc, Mutex},
};
use tiny_skia::{Paint, PathBuilder, Pixmap, Stroke, Transform};
type Stream = Arc<Mutex<Reader>>;
#[derive(Debug, Clone)]
pub enum Action {
    Gesture(plot::Gesture),
    Path(String),
    Browse,
    Read,
    Follow(bool),
    Poll,
    Vehicle(String),
    Channel(usize, String),
    Loaded(Stream, Result<Option<Arc<Frame>>, String>),
}
#[derive(Default)]
pub struct Monitor {
    viewport: plot::Viewport,
    pub path: String,
    pub live: bool,
    stream: Stream,
    busy: bool,
    error: Option<String>,
    frame: Option<Arc<Frame>>,
    aircraft: String,
    channels: [String; 2],
}
#[derive(Debug, Default)]
pub struct Reader {
    offset: u64,
    anchor: Vec<u8>,
    header: Vec<String>,
    names: Vec<String>,
    channels: [String; 2],
    units: [String; 2],
    tracks: BTreeMap<String, Track>,
    skipped: u64,
}
#[derive(Default, Debug, Clone)]
struct Stats {
    high: Option<f64>,
    speed: Option<f64>,
    climb: Option<f64>,
    sink: Option<f64>,
    air: Option<f64>,
    armed: Option<f64>,
    modes: BTreeMap<String, u64>,
}
impl Stats {
    fn observe(&mut self, dt: f64, values: [Option<f64>; 5], mode: &str) {
        let [height, speed, down, ground, armed] = values;
        let peak = |key: &mut Option<f64>, value: Option<f64>| {
            if let Some(x) = value {
                *key = Some(key.unwrap_or(x).max(x))
            }
        };
        peak(&mut self.high, height);
        peak(&mut self.speed, speed);
        peak(&mut self.climb, down.map(|v| (-v).max(0.)));
        peak(&mut self.sink, down.map(|v| v.max(0.)));
        if let Some(flying) = ground.map(|v| v < 0.5).or_else(|| height.map(|v| v > 1.)) {
            *self.air.get_or_insert(0.) += if flying { dt } else { 0. };
        }
        if let Some(a) = armed {
            *self.armed.get_or_insert(0.) += if a >= 0.5 { dt } else { 0. };
        }
        if !mode.is_empty() {
            let key = if self.modes.len() >= 32 && !self.modes.contains_key(mode) {
                "…"
            } else {
                mode
            };
            *self.modes.entry(key.to_owned()).or_default() += 1;
        }
    }
}
#[derive(Debug, Default)]
struct Track {
    count: u64,
    first: f64,
    distance: f64,
    stats: Stats,
    mode: String,
    armed: String,
    points: Vec<Sample>,
    bounds: [Option<(f64, f64)>; 2],
}
#[derive(Clone, Copy, Debug)]
struct Sample {
    t: f64,
    pos: Option<(f64, f64)>,
    v: [Option<f64>; 3],
}
#[derive(Debug)]
pub struct Frame {
    names: Vec<String>,
    vehicle: String,
    columns: Vec<String>,
    channels: [String; 2],
    pair: Option<String>,
    count: u64,
    first: f64,
    last: Sample,
    distance: f64,
    stats: Stats,
    mode: String,
    armed: String,
    track: Option<Handle>,
    points: Vec<Sample>,
    units: [String; 2],
    cache: Mutex<[Option<plot::Cache>; 2]>,
    bounds: [Option<(f64, f64)>; 2],
    skipped: u64,
}
impl Track {
    fn add(&mut self, p: Sample, mode: &str, armed: &str, values: [Option<f64>; 5]) {
        if let Some(prev) = self.points.last() {
            if p.t < prev.t {
                *self = Self::default()
            } else if let (Some((x, y)), Some((u, v))) = (prev.pos, p.pos) {
                self.distance += (x - u).hypot(y - v)
            }
        }
        if self.count == 0 {
            self.first = p.t
        }
        self.stats
            .observe(self.points.last().map_or(0., |x| p.t - x.t), values, mode);
        self.count += 1;
        for (i, v) in p.v.iter().enumerate() {
            if let Some(v) = v {
                let range = self.bounds[if i == 2 { 0 } else { i }].get_or_insert((*v, *v));
                range.0 = range.0.min(*v);
                range.1 = range.1.max(*v);
            }
        }
        if self.mode != mode {
            self.mode = mode.to_owned()
        }
        if self.armed != armed {
            self.armed = armed.to_owned()
        }
        if self.points.len() >= 131072 {
            // Bound history in memory. Keep endpoints, exact statistics and recent detail.
            let mut i = 0;
            self.points.retain(|_| {
                i += 1;
                i % 2 == 1
            });
        }
        self.points.push(p);
    }
}
fn track_map(t: &Track) -> Option<Handle> {
    let (w, h) = (450, 350);
    let mut pix = Pixmap::new(w, h)?;
    pix.fill(tiny_skia::Color::from_rgba8(13, 21, 30, 255));
    let (w, h) = (w as f32, h as f32);
    let mut paint = Paint::default();
    paint.set_color_rgba8(41, 58, 74, 255);
    for i in 1..10 {
        pix.fill_rect(
            tiny_skia::Rect::from_xywh(w * i as f32 / 10., 0., 1., h)?,
            &paint,
            Transform::identity(),
            None,
        )
    }
    for i in 1..4 {
        pix.fill_rect(
            tiny_skia::Rect::from_xywh(0., h * i as f32 / 4., w, 1.)?,
            &paint,
            Transform::identity(),
            None,
        )
    }
    let (mut x0, mut x1, mut y0, mut y1);
    let mut positions = t.points.iter().filter_map(|p| p.pos);
    let (x, y) = positions.next()?;
    (x0, x1, y0, y1) = (x, x, y, y);
    for (x, y) in positions {
        x0 = x0.min(x);
        x1 = x1.max(x);
        y0 = y0.min(y);
        y1 = y1.max(y)
    }
    let scale = ((x1 - x0) / (w - 32.) as f64)
        .max((y1 - y0) / (h - 32.) as f64)
        .max(0.001);
    let (mx, my) = ((x0 + x1) / 2., (y0 + y1) / 2.);
    let (dx, dy) = (scale * (w - 32.) as f64 / 2., scale * (h - 32.) as f64 / 2.);
    (x0, x1, y0, y1) = (mx - dx, mx + dx, my - dy, my + dy);
    let color = [82, 220, 207];
    let mut path = PathBuilder::new();
    let mut line = false;
    let mut dot = None;
    for pt in &t.points {
        let point = pt.pos;
        let Some((x, y)) = point else {
            line = false;
            continue;
        };
        let u = 16. + ((x - x0) / (x1 - x0).max(1e-12)) as f32 * (w - 32.);
        let v = if y0 == y1 {
            h / 2.
        } else {
            h - 16. - ((y - y0) / (y1 - y0)) as f32 * (h - 32.)
        };
        if !u.is_finite() || !v.is_finite() {
            line = false;
            continue;
        }
        if line {
            path.line_to(u, v)
        } else {
            path.move_to(u, v)
        }
        line = true;
        dot = Some((u, v));
    }
    paint.set_color_rgba8(color[0], color[1], color[2], 255);
    if let Some(path) = path.finish() {
        pix.stroke_path(
            &path,
            &paint,
            &Stroke {
                width: 3.,
                ..Default::default()
            },
            Transform::identity(),
            None,
        )
    }
    if let Some((x, y)) = dot {
        paint.set_color_rgba8(255, 186, 95, 255);
        pix.fill_path(
            &PathBuilder::from_circle(x, y, 6.)?,
            &paint,
            tiny_skia::FillRule::Winding,
            Transform::identity(),
            None,
        );
    }
    Some(Handle::from_rgba(pix.width(), pix.height(), pix.take()))
}
const SPEED: &str = "ground_speed_mps";
fn tail(file: &mut File, end: u64, n: u64) -> Result<Vec<u8>, String> {
    let start = end.saturating_sub(n);
    file.seek(SeekFrom::Start(start))
        .map_err(|e| e.to_string())?;
    let mut buf = vec![0; (end - start) as usize];
    file.read_exact(&mut buf).map_err(|e| e.to_string())?;
    Ok(buf)
}
// An open-loop log can contain normalized motor inputs or raw PWM pulses.
// The header alone cannot distinguish the two. Read metadata once per load.
fn channel_units(path: &Path, channels: &[String; 2]) -> [String; 2] {
    let metadata = (path.file_name().and_then(|n| n.to_str()) == Some("replay.csv"))
        .then(|| File::open(path.with_file_name("summary.json")).ok())
        .flatten()
        .and_then(|file| {
            serde_json::from_reader::<_, serde_json::Value>(file.take(4 * 1024 * 1024)).ok()
        });
    std::array::from_fn(|i| {
        let key = channels[i].as_str();
        metadata
            .as_ref()
            .and_then(|m| m.get("units")?.get(key)?.as_str())
            .filter(|u| !u.is_empty() && u.len() <= 16 && !u.chars().any(char::is_control))
            .unwrap_or_else(|| unit(key))
            .to_owned()
    })
}
fn unit(key: &str) -> &'static str {
    match key {
        "model_latitude" | "model_longitude" => return "°",
        "model_rh" => return "%",
        "model_temperature" => return "°C",
        "armed" | "on_ground" | "reset" | "state_input" => return "bool",
        "segment" | "cl" | "cd" | "throttle" => return "1",
        _ if key.starts_with("input_command_") => return "1",
        _ => {}
    }
    if key.ends_with("_rps") || key.contains("_shaft_speed_") {
        return "rad/s";
    }
    if key.ends_with("_pressure") {
        return "Pa";
    }
    if key.ends_with("_density") || key == "model_rho_used" {
        return "kg/m³";
    }
    if key.contains("_force_")
        || key.contains("_thrust_")
        || key.contains("_drag_")
        || key.contains("_weight_")
    {
        return "N";
    }
    if key.contains("_moment_") || key.contains("_torque_") {
        return "N·m";
    }
    if key.contains("_gravity_") {
        return "m/s²";
    }
    if key.contains("_air_") {
        return "m/s";
    }
    if key.ends_with("_mps2") {
        return "m/s²";
    }
    if key.ends_with("_m") || key.contains("_position_") || key == "model_altitude" {
        "m"
    } else if key.ends_with("_mps")
        || key.contains("_velocity_")
        || key.contains("_wind_")
        || key == "model_airspeed"
    {
        "m/s"
    } else if key.ends_with("_deg") || key.contains("_attitude_") {
        "°"
    } else if key.contains("_rate_") {
        "rad/s"
    } else if key.contains("_specific_") || key.contains("_acceleration_") {
        "m/s²"
    } else if key.contains("_angular_") {
        "rad/s²"
    } else if key.ends_with("_n") && key.contains("thrust") {
        "N"
    } else {
        ""
    }
}
fn paired(key: &str) -> Option<String> {
    key.strip_prefix("log_")
        .map(|s| format!("model_{s}"))
        .or_else(|| key.strip_prefix("truth_").map(|s| format!("ekf_{s}")))
}
impl Reader {
    fn read(
        &mut self,
        path: &Path,
        live: bool,
        vehicle: &str,
        channels: &[String; 2],
    ) -> Result<Option<Arc<Frame>>, String> {
        let mut file = File::open(path).map_err(|e| e.to_string())?;
        let mut end = file.metadata().map_err(|e| e.to_string())?.len();
        if end < self.offset || tail(&mut file, self.offset, 128)? != self.anchor {
            *self = Self::default()
        }
        if live && end > self.offset {
            // Only consume records through the last completed line. Keep partial writes for next poll.
            let data = tail(&mut file, end, (end - self.offset).min(1024 * 1024))?;
            if let Some(i) = data.iter().rposition(|b| *b == b'\n') {
                end -= (data.len() - i - 1) as u64
            } else if data.len() == 1024 * 1024 {
                return Err(tr("CSV 行过长", "CSV row too long").into());
            } else {
                end = self.offset
            }
        }
        if end == self.offset {
            return if self.offset > 0 {
                Ok(None)
            } else {
                Err(tr("尚无完整的数据行", "Waiting for complete CSV rows").into())
            };
        }
        file.seek(SeekFrom::Start(self.offset))
            .map_err(|e| e.to_string())?;
        let mut csv = csv::ReaderBuilder::new()
            .has_headers(self.offset == 0)
            .flexible(true)
            .from_reader((&mut file).take(end - self.offset));
        if self.offset == 0 {
            self.header = csv
                .headers()
                .map_err(|e| e.to_string())?
                .iter()
                .map(|s| s.trim().to_owned())
                .collect();
            let h = &self.header;
            self.names = h
                .iter()
                .filter(|s| {
                    !matches!(
                        s.as_str(),
                        "time_s" | "elapsed_s" | "vehicle" | "mode" | "timestamp_us" | "sim_us"
                    )
                })
                .cloned()
                .collect();
            if h.iter().any(|s| s == "ve_mps")
                && h.iter().any(|s| s == "vn_mps")
                && !h.iter().any(|s| s == SPEED)
            {
                self.names.push(SPEED.into())
            }
            let pick = |keys: &[&str]| {
                keys.iter()
                    .find(|k| self.names.iter().any(|s| s == **k))
                    .map(|s| s.to_string())
            };
            self.channels[0] = pick(&[
                &channels[0],
                "alt_rel_m",
                "log_position_n",
                "truth_n_m",
                "pos_d_m",
            ])
            .or_else(|| self.names.first().cloned())
            .ok_or(tr("缺少测量列", "Missing measurement columns"))?;
            self.channels[1] = pick(&[&channels[1], SPEED, "error_position_n", "truth_d_m"])
                .or_else(|| self.names.get(1).cloned())
                .unwrap_or_else(|| self.channels[0].clone());
            self.units = channel_units(path, &self.channels);
        }
        let col = |name: &str| self.header.iter().position(|s| s == name);
        let time = col("time_s").or_else(|| col("elapsed_s")).ok_or(tr(
            "需要 time_s 或 elapsed_s 列",
            "A time_s or elapsed_s column is required",
        ))?;
        let fields = [col("alt_rel_m"), col("vd_mps"), col("on_ground")];
        let ids = [col("vehicle"), col("mode"), col("armed")];
        let east = col("pos_e_m")
            .or_else(|| col("log_position_e"))
            .or_else(|| col("truth_e_m"));
        let north = col("pos_n_m")
            .or_else(|| col("log_position_n"))
            .or_else(|| col("truth_n_m"));
        let (ve, vn) = (col("ve_mps"), col("vn_mps"));
        let pair = paired(&self.channels[0]).filter(|s| col(s).is_some());
        let keys = [
            col(&self.channels[0]),
            col(&self.channels[1]),
            pair.as_deref().and_then(col),
        ];
        let mut row = csv::StringRecord::new();
        while csv.read_record(&mut row).map_err(|e| e.to_string())? {
            let get = |k: Option<usize>| k.and_then(|k| row.get(k)).unwrap_or("").trim();
            let num = |k| get(k).parse::<f64>().ok().filter(|n| n.is_finite());
            let Some(t) = num(Some(time)) else {
                self.skipped += 1;
                continue;
            };
            let name = if ids[0].is_none() { "CSV" } else { get(ids[0]) };
            if name.is_empty()
                || row.len() != self.header.len()
                || (!self.tracks.contains_key(name) && self.tracks.len() >= 16)
            {
                self.skipped += 1;
                continue;
            }
            let values = std::array::from_fn(|i| {
                if i < 2 && self.channels[i] == SPEED && keys[i].is_none() {
                    num(ve).zip(num(vn)).map(|(e, n)| e.hypot(n))
                } else {
                    num(keys[i])
                }
            });
            if !self.tracks.contains_key(name) {
                self.tracks.insert(name.into(), Track::default());
            }
            self.tracks.get_mut(name).unwrap().add(
                Sample {
                    t,
                    pos: num(east).zip(num(north)),
                    v: values,
                },
                get(ids[1]),
                get(ids[2]),
                [
                    num(fields[0]),
                    num(ve).zip(num(vn)).map(|(e, n)| e.hypot(n)),
                    num(fields[1]),
                    num(fields[2]),
                    num(ids[2]),
                ],
            );
        }
        drop(csv);
        self.anchor = tail(&mut file, end, 128)?;
        self.offset = end;
        let (name, t) = self
            .tracks
            .get_key_value(vehicle)
            .or_else(|| self.tracks.first_key_value())
            .ok_or(tr("尚无有效时间样本", "No valid time samples yet"))?;
        Ok(Some(Arc::new(Frame {
            names: self.tracks.keys().cloned().collect(),
            vehicle: name.clone(),
            columns: self.names.clone(),
            channels: self.channels.clone(),
            pair,
            count: t.count,
            first: t.first,
            last: *t.points.last().unwrap(),
            distance: t.distance,
            stats: t.stats.clone(),
            mode: t.mode.clone(),
            armed: t.armed.clone(),
            track: track_map(t),
            points: t.points.clone(),
            cache: Default::default(),
            units: self.units.clone(),
            bounds: t.bounds,
            skipped: self.skipped,
        })))
    }
}

impl Monitor {
    fn load(&mut self, reset: bool) -> Task<Msg> {
        if reset {
            self.stream = Stream::default();
            self.frame = None;
            self.error = None;
        } else if self.busy {
            return Task::none();
        }
        let data = self.stream.clone();
        let id = data.clone();
        let (path, live, aircraft, keys) = (
            self.path.trim().trim_matches('"').to_owned(),
            self.live,
            self.aircraft.clone(),
            self.channels.clone(),
        );
        if path.is_empty() {
            self.live = false;
            return Task::none();
        }
        self.busy = true;
        let (tx, rx) = iced::futures::channel::oneshot::channel();
        let work = std::thread::Builder::new()
            .name("csv-read".into())
            .spawn(move || {
                let result = data
                    .lock()
                    .map_err(|e| e.to_string())
                    .and_then(|mut r| r.read(Path::new(&path), live, &aircraft, &keys));
                let _ = tx.send(result);
            });
        if let Err(e) = work {
            self.error = Some(e.to_string());
            self.busy = false;
            return Task::none();
        }
        Task::perform(
            async move { rx.await.unwrap_or_else(|e| Err(e.to_string())) },
            move |result| Msg::Csv(Action::Loaded(id.clone(), result)),
        )
    }
    pub fn update(&mut self, a: Action) -> Task<Msg> {
        match a {
            Action::Gesture(g) => {
                if let Some(f) = &self.frame {
                    self.viewport.apply(g, f);
                }
                return Task::none();
            }
            Action::Path(path) => {
                *self = Self {
                    path,
                    ..Default::default()
                };
                return Task::none();
            }
            Action::Browse => match cad::choose(cad::FileKind::Csv) {
                Ok(Some(p)) => {
                    *self = Self {
                        path: p.display().to_string(),
                        ..Default::default()
                    };
                }
                Ok(None) => return Task::none(),
                Err(e) => {
                    self.error = Some(e);
                    return Task::none();
                }
            },
            Action::Read => {}
            Action::Follow(on) => {
                self.live = on;
                if !on {
                    return Task::none();
                }
            }
            Action::Poll => return self.load(false),
            Action::Vehicle(v) => {
                self.viewport = Default::default();
                self.aircraft = v
            }
            Action::Channel(i, v) => self.channels[i] = v,
            Action::Loaded(stream, res) => {
                if Arc::ptr_eq(&stream, &self.stream) {
                    self.busy = false;
                    match res {
                        Ok(Some(f)) => {
                            self.error = None;
                            self.channels = f.channels.clone();
                            self.aircraft = f.vehicle.clone();
                            self.frame = Some(f);
                        }
                        Ok(None) => {}
                        Err(e) => {
                            self.error = Some(e);
                            self.frame = None;
                            self.stream = Stream::default();
                        }
                    }
                }
                return Task::none();
            }
        }
        self.load(true)
    }
    pub fn view(&self) -> Element<'static, Msg> {
        let mut body = column![row![
            text_input(
                tr("选择或拖入 CSV 文件", "Choose or drop a CSV file"),
                &self.path
            )
            .on_input(|s| Msg::Csv(Action::Path(s)))
            .on_submit(Msg::Csv(Action::Read))
            .padding(8),
            button(tr("浏览", "Browse")).on_press(Msg::Csv(Action::Browse)),
            button(tr("读取", "Read"))
                .style(button::primary)
                .on_press_maybe(
                    (!self.busy && !self.path.trim().is_empty()).then_some(Msg::Csv(Action::Read))
                )
        ]
        .spacing(8)
        .align_y(iced::Center)]
        .spacing(13);
        let mut bar = row![
            checkbox(tr("自动刷新 · 1 秒", "Auto-refresh · 1 s"), self.live).on_toggle_maybe(
                (!self.path.trim().is_empty()).then_some(|on| Msg::Csv(Action::Follow(on)))
            ),
            horizontal_space()
        ]
        .align_y(iced::Center)
        .spacing(8);
        if self.busy {
            bar = bar.push(text(tr("读取中…", "Reading…")).color(TEAL));
        }
        if let Some(f) = &self.frame {
            if f.names.len() > 1 {
                bar = bar.push(pick_list(f.names.clone(), Some(f.vehicle.clone()), |s| {
                    Msg::Csv(Action::Vehicle(s))
                }))
            }
        }
        body = body.push(bar);
        if let Some(e) = &self.error {
            body = body.push(text(e.clone()).color(RED))
        }
        if let Some(f) = &self.frame {
            body = body.push(self.viewport.controls(f));
            for k in 0..2 {
                body = body.push(self.viewport.panel(f.clone(), k))
            }
            let hint = if f.pair.is_some() {
                tr(
                    "滚轮缩放 · 左键拖动 · 右键复位 · Δ 为橙线减蓝线",
                    "Wheel zoom · Drag to pan · Right-click reset · Δ = orange − blue",
                )
            } else {
                tr(
                    "滚轮缩放 · 左键拖动 · 右键复位 · 悬停查看两图同一时刻的读数",
                    "Wheel zoom · Drag to pan · Right-click reset · Hover for both readings",
                )
            };
            body = body.push(text(hint).size(13).color(MUTED));
            if f.skipped > 0 {
                body = body.push(
                    text(tr_format!(
                        "已跳过 {} 条无效或超限记录",
                        "Skipped {} invalid or excess rows",
                        f.skipped
                    ))
                    .color(GOLD),
                )
            }
        } else if self.error.is_none() && !self.busy {
            body=body.push(horizontal_rule(1)).push(icons::heading(tr("独立 CSV 监测","Standalone CSV monitor"),Icon::Graph,TEAL))
                .push(text(tr("读取 flight.csv 或分析曲线，无需归档配置。持续记录时可开启自动刷新。","Open flight.csv or analysis data without an archive. Enable auto-refresh for a growing log.")).size(15).color(MUTED));
        }
        body.into()
    }
    pub fn summary(&self) -> Column<'static, Msg> {
        let mut side = column![icons::heading(
            tr("当前采样", "Latest sample"),
            Icon::Graph,
            TEAL
        )]
        .spacing(13)
        .padding(16);
        let Some(f) = &self.frame else {
            return side.push(text(tr("等待 CSV 数据", "Waiting for CSV data")).color(MUTED));
        };
        let title = if f.vehicle != "CSV" {
            f.vehicle.clone()
        } else if f.columns.iter().any(|c| c == "log_position_n") {
            tr("开环对比", "Open-loop").into()
        } else if f.columns.iter().any(|c| c == "truth_n_m") {
            tr("真值与估计", "Truth vs EKF").into()
        } else {
            "CSV".into()
        };
        side = side
            .push(text(title).size(21).color(BLUE))
            .push(text(format!("{:.3} s", f.last.t)).color(TEAL));
        side = side.push(
            text(tr_format!("{} 条记录", "{} samples", f.count))
                .size(14)
                .color(MUTED),
        );
        if !f.mode.is_empty() {
            side = side.push(text(f.mode.clone()).color(GOLD))
        }
        if !f.armed.is_empty() {
            side = side.push(text(tr_format!("解锁标记  {}", "Armed  {}", f.armed)))
        }
        if let Some(img) = &f.track {
            side = side
                .push(horizontal_rule(1))
                .push(icons::heading(
                    tr("地面轨迹 · 北向上", "Track · north up"),
                    Icon::Route,
                    LILAC,
                ))
                .push(image(img.clone()).width(Fill))
                .push(text(tr_format!(
                    "水平航程  {:.1} m",
                    "Distance  {:.1} m",
                    f.distance
                )));
            if let Some((e, n)) = f.last.pos {
                side = side.push(
                    text(format!("N  {n:.2} m    E  {e:.2} m"))
                        .size(14)
                        .color(MUTED),
                )
            }
        }
        let stats = &f.stats;
        side = side.push(horizontal_rule(1)).push(icons::heading(
            tr("航段统计", "Flight statistics"),
            Icon::Gauge,
            GOLD,
        ));
        for (label, val, unit) in [
            (tr("时长", "Duration"), Some(f.last.t - f.first), "s"),
            (tr("空中", "Airborne"), stats.air, "s"),
            (tr("解锁", "Armed"), stats.armed, "s"),
            (tr("最高高度", "Max altitude"), stats.high, "m"),
            (tr("最大地速", "Max speed"), stats.speed, "m/s"),
            (tr("最大爬升", "Max climb"), stats.climb, "m/s"),
            (tr("最大下降", "Max sink"), stats.sink, "m/s"),
        ] {
            if let Some(x) = val {
                side = side.push(row![
                    text(label).size(14).color(MUTED),
                    horizontal_space(),
                    text(format!("{x:.2} {unit}")).size(14)
                ])
            }
        }
        if !stats.modes.is_empty() {
            side = side.push(horizontal_rule(1)).push(icons::heading(
                tr("模式采样占比", "Mode samples"),
                Icon::Layers,
                LILAC,
            ));
            for (name, n) in &stats.modes {
                side = side.push(row![
                    text(name.clone()).size(14),
                    horizontal_space(),
                    text(format!("{:.1}%", *n as f64 * 100. / f.count as f64))
                        .size(14)
                        .color(TEAL)
                ]);
            }
        }
        side
    }
}
impl Studio {
    pub fn open_csv(&mut self, path: PathBuf) -> Task<Msg> {
        self.start_csv(path, false)
    }
    pub fn start_csv(&mut self, path: PathBuf, live: bool) -> Task<Msg> {
        if self.analysis.busy {
            self.dialog = Some(files::Dialog::Error(
                tr("请等待分析完成", "Wait for analysis to finish").into(),
            ));
            return Task::none();
        }
        self.monitor = Monitor {
            path: path.display().to_string(),
            live,
            ..Default::default()
        };
        let page = self.analysis_action(analysis::Action::Tab(analysis::Tab::Csv));
        Task::batch([page, self.monitor.update(Action::Read)])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;
    const HEADER: &str = "time_s,vehicle,pos_n_m,pos_e_m,alt_rel_m,vn_mps,ve_mps,mode,armed\n";
    #[test]
    fn live_handles_partial_replaced_and_truncated_files() {
        let mut file = tempfile::NamedTempFile::new().unwrap();
        write!(file, "{HEADER}0,A,0,0,7,3,4,WAIT,0\n1,A,3,").unwrap();
        let mut r = Reader::default();
        let keys = Default::default();
        let f = r.read(file.path(), true, "", &keys).unwrap().unwrap();
        assert_eq!(f.count, 1);
        assert_eq!(f.last.v[1], Some(5.));
        assert!(r.read(file.path(), true, "", &keys).unwrap().is_none());
        writeln!(file, "4,8,0,2,FLY,1").unwrap();
        let f = r.read(file.path(), true, "", &keys).unwrap().unwrap();
        assert_eq!((f.distance, f.count), (5., 2));
        assert_eq!(f.mode, "FLY");
        assert_eq!(f.stats.armed, Some(1.));
        assert_eq!(f.stats.high, Some(8.));
        assert_eq!(f.stats.speed, Some(5.));
        assert_eq!(f.stats.modes["FLY"], 1);
        std::fs::write(file.path(), format!("{HEADER}0,B,0,0,1,0,1,PREP,0\n")).unwrap();
        let b = r.read(file.path(), true, "", &keys).unwrap().unwrap();
        assert_eq!((b.vehicle.as_str(), b.count), ("B", 1));
        std::fs::write(file.path(), format!("{HEADER}0,C,0,0,1,0,1,PREP,0\n")).unwrap();
        assert_eq!(
            r.read(file.path(), true, "", &keys)
                .unwrap()
                .unwrap()
                .vehicle,
            "C"
        );
    }
    #[test]
    fn standalone_csv_has_separate_vehicles_and_handles_bad_rows() {
        let mut file = tempfile::NamedTempFile::new().unwrap();
        write!(
            file,
            "{HEADER}0,A,0,0,9,1,0,HOVER,1\nNaN,B,1,2,3,1,0,FLY,1\n1,B,1,2,10,1,0,FLY,1"
        )
        .unwrap();
        let f = Reader::default()
            .read(file.path(), false, "B", &Default::default())
            .unwrap()
            .unwrap();
        assert_eq!(f.names, ["A", "B"]);
        assert_eq!((f.count, f.skipped, f.last.v[0]), (1, 1, Some(10.)));
        assert!(f.track.is_some());
        assert!(f.bounds.iter().all(Option::is_some));
    }
    #[test]
    fn replay_units_follow_input_source_and_fall_back_for_standalone_csv() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("replay.csv");
        let raw = ["log_raw_1".into(), "model_temperature".into()];
        assert_eq!(channel_units(&path, &raw), ["", "°C"]);
        for u in ["µs", "1"] {
            let meta = serde_json::json!({"units":{"log_raw_1":u}});
            std::fs::write(dir.path().join("summary.json"), meta.to_string()).unwrap();
            assert_eq!(channel_units(&path, &raw), [u, "°C"]);
            assert_eq!(
                channel_units(&dir.path().join("other.csv"), &raw),
                ["", "°C"]
            );
        }
        assert_eq!(unit("model_rh"), "%");
        assert_eq!(unit("model_longitude"), "°");
        assert_eq!(unit("rail_accel_mps2"), "m/s²");
        assert_eq!(unit("model_rate_r"), "rad/s");
    }
    #[test]
    fn native_analysis_pairs_and_no_stale_result() {
        for (time, a, b) in [
            ("time_s", "log_position_n", "model_position_n"),
            ("elapsed_s", "truth_n_m", "ekf_n_m"),
        ] {
            let mut file = tempfile::NamedTempFile::new().unwrap();
            writeln!(file, "{time},{a},{b}\n0,7,8\n1,8,9").unwrap();
            let frame = Reader::default()
                .read(file.path(), false, "", &Default::default())
                .unwrap()
                .unwrap();
            assert_eq!(frame.pair.as_deref(), Some(b));
            assert_eq!(frame.last.v[2], Some(9.));
            let mut m = Monitor::default();
            let stream = m.stream.clone();
            let _ = m.update(Action::Path("new.csv".into()));
            let _ = m.update(Action::Loaded(stream, Ok(Some(frame))));
            assert!(m.frame.is_none());
        }
    }
}

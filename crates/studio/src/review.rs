//! Read the primary aircraft track once per archive. All aircraft constrain
//! the playable interval, just as in the native replay reader.
use iced::widget::image::Handle;
use kestrel_config::config::SimConfig;
use std::path::Path;
use tiny_skia::{Paint, PathBuilder, Pixmap, Stroke, Transform};

#[derive(Debug, Clone, Copy)]
struct Point {
    t: f64,
    x: f64,
    y: f64,
    h: f64,
    speed: f64,
    ground: bool,
}

#[derive(Debug)]
pub struct Review {
    pub name: String,
    pub powered: bool,
    pub end: f64,
    pub distance: f64,
    pub peak: f64,
    pub max_speed: f64,
    pub airborne: Option<(f64, f64)>,
    pub landing: Option<f64>,
    points: Vec<Point>,
    charts: std::sync::Mutex<[Option<(f64, f64, Handle)>; 2]>,
}
impl Review {
    pub fn load(dir: &Path) -> Result<Self, String> {
        let config = std::fs::read_to_string(dir.join("config.json")).map_err(|e| e.to_string())?;
        let cfg = SimConfig::from_json(&config)?;
        let names: Vec<_> = cfg.vehicles.iter().map(|v| v.name.as_str()).collect();
        let reader = csv::Reader::from_path(dir.join("flight.csv")).map_err(|e| e.to_string())?;
        let mut review = Self::read(reader, &names)?;
        review.powered = serde_json::from_str::<serde_json::Value>(&config)
            .map_err(|e| e.to_string())?
            .get("powered")
            .is_some();
        Ok(review)
    }
    fn read(mut reader: csv::Reader<impl std::io::Read>, names: &[&str]) -> Result<Self, String> {
        let header = reader.headers().map_err(|e| e.to_string())?;
        let index = |k: &str| {
            header
                .iter()
                .position(|s| s == k)
                .ok_or_else(|| tr_format!("缺少列 {k}", "Missing column {k}"))
        };
        let (time, name, alt, east, north, vn, ve, ground, mode) = (
            index("time_s")?,
            index("vehicle")?,
            index("alt_rel_m")?,
            index("pos_e_m")?,
            index("pos_n_m")?,
            index("vn_mps")?,
            index("ve_mps")?,
            index("on_ground")?,
            index("mode")?,
        );
        let mut ends = vec![-1.; names.len()];
        let mut points = vec![];
        let mut landing = None;
        for (i, row) in reader.records().enumerate() {
            let row = row.map_err(|e| e.to_string())?;
            let num = |k: usize| {
                row[k]
                    .parse::<f64>()
                    .ok()
                    .filter(|x| x.is_finite())
                    .ok_or_else(|| tr_format!("第 {} 行数值无效", "Invalid value on row {}", i + 2))
            };
            let id = names
                .iter()
                .position(|n| *n == &row[name])
                .ok_or(crate::i18n::tr(
                    "飞行器与归档配置不符",
                    "Aircraft differs from archive",
                ))?;
            let t = num(time)?;
            if t < 0. || t <= ends[id] {
                return Err(tr_format!(
                    "第 {} 行时间异常",
                    "Invalid time on row {}",
                    i + 2
                ));
            }
            ends[id] = t;
            if id != 0 {
                continue;
            }
            if landing.is_none() && matches!(&row[mode], "LAND" | "APPROACH") {
                landing = Some(t)
            }
            points.push(Point {
                t,
                x: num(east)?,
                y: num(north)?,
                h: num(alt)?,
                speed: num(vn)?.hypot(num(ve)?),
                // Kestrel-E's contact flag describes the belly, not the rail.
                ground: &row[ground] == "1" || matches!(&row[mode], "LOCKED" | "RAIL"),
            });
        }
        let end = ends.into_iter().fold(f64::INFINITY, f64::min);
        points.retain(|p| p.t <= end);
        if end <= 0. || points.len() < 2 {
            return Err(crate::i18n::tr(
                "没有足够的共同飞行记录",
                "Insufficient shared flight data",
            )
            .into());
        }
        let distance = points
            .windows(2)
            .map(|s| (s[0].x - s[1].x).hypot(s[0].y - s[1].y))
            .sum();
        let peak = points.iter().map(|p| p.h).fold(f64::NEG_INFINITY, f64::max);
        let max_speed = points.iter().map(|p| p.speed).fold(0., f64::max);
        // Ignore short initial bounces and select the longest continuous flight.
        let mut airborne = None;
        for leg in points.split(|p| p.ground).filter(|s| !s.is_empty()) {
            let a = leg[0].t;
            let b = points
                .get(points.partition_point(|p| p.t <= leg.last().unwrap().t))
                .map_or(end, |p| p.t);
            if b - a >= 1. && airborne.is_none_or(|(l, r)| b - a > r - l) {
                airborne = Some((a, b))
            }
        }
        Ok(Self {
            name: names[0].to_string(),
            powered: false,
            end,
            distance,
            peak,
            max_speed,
            points,
            charts: Default::default(),
            airborne,
            landing: landing.filter(|t| *t < end),
        })
    }
    pub fn interval(&self, a: &str, b: &str) -> Result<(f64, f64), String> {
        let a = a
            .parse::<f64>()
            .map_err(|_| crate::i18n::tr("请输入起点秒数", "Enter start time in seconds"))?;
        let b = if b.is_empty() {
            self.end
        } else {
            b.parse::<f64>()
                .map_err(|_| crate::i18n::tr("请输入终点秒数", "Enter end time in seconds"))?
        };
        if !(0. <= a && a < b && b <= self.end) {
            return Err(tr_format!(
                "起点须早于终点，范围 0 – {:.3} s",
                "Start must precede end within 0 – {:.3} s",
                self.end
            ));
        }
        Ok((a, b))
    }
    pub fn chart(&self, a: f64, b: f64, plan: bool) -> Handle {
        let mut charts = self.charts.lock().unwrap();
        let cached = &mut charts[usize::from(plan)];
        if let Some((x, y, handle)) = cached.as_ref() {
            if (*x, *y) == (a, b) {
                return handle.clone();
            }
        }
        let (w, h) = if plan { (420, 340) } else { (1200, 190) };
        let mut pix = Pixmap::new(w, h).unwrap();
        pix.fill(tiny_skia::Color::from_rgba8(13, 21, 30, 255));
        let (w, h) = (w as f32, h as f32);
        let mut p = Paint::default();
        p.set_color_rgba8(42, 60, 76, 255);
        for i in 1..10 {
            pix.fill_rect(
                tiny_skia::Rect::from_xywh(i as f32 * w / 10., 0., 1., h).unwrap(),
                &p,
                Transform::identity(),
                None,
            );
        }
        for i in 1..5 {
            pix.fill_rect(
                tiny_skia::Rect::from_xywh(0., i as f32 * h / 5., w, 1.).unwrap(),
                &p,
                Transform::identity(),
                None,
            );
        }
        let mut min = [f64::INFINITY, f64::INFINITY, 0.];
        let mut max = [f64::NEG_INFINITY, f64::NEG_INFINITY, 0.];
        for pt in &self.points {
            for (i, v) in [pt.x, pt.y, pt.h].into_iter().enumerate() {
                min[i] = min[i].min(v);
                max[i] = max[i].max(v)
            }
        }
        let scale = ((w - 36.) as f64 / (max[0] - min[0]).max(1.))
            .min((h - 36.) as f64 / (max[1] - min[1]).max(1.));
        let x = |t: f64| 8. + (t / self.end) as f32 * (w - 16.);
        let project = |pt: &Point| {
            if plan {
                (
                    w * 0.5 + ((pt.x - (max[0] + min[0]) * 0.5) * scale) as f32,
                    h * 0.5 - ((pt.y - (max[1] + min[1]) * 0.5) * scale) as f32,
                )
            } else {
                (
                    x(pt.t),
                    h - 14. - ((pt.h - min[2]) / (max[2] - min[2]).max(1.)) as f32 * (h - 28.),
                )
            }
        };
        if !plan {
            p.set_color_rgba8(35, 155, 205, 28);
            if let Some(rect) = tiny_skia::Rect::from_xywh(x(a), 0., x(b) - x(a), h) {
                pix.fill_rect(rect, &p, Transform::identity(), None);
            }
        }
        let first = self
            .points
            .partition_point(|pt| pt.t < a)
            .min(self.points.len() - 1);
        let last = self
            .points
            .partition_point(|pt| pt.t < b)
            .min(self.points.len() - 1);
        for (track, rgba) in [
            (&self.points[..], [78, 101, 120, 255]),
            (&self.points[first..=last], [88, 199, 245, 255]),
        ] {
            let mut path = PathBuilder::new();
            let (u, v) = project(&track[0]);
            path.move_to(u, v);
            let mut prev = (u, v);
            for pt in &track[1..] {
                let q = project(pt);
                if (q.0 - prev.0).abs() + (q.1 - prev.1).abs() >= 0.6 {
                    path.line_to(q.0, q.1);
                    prev = q;
                }
            }
            if let Some(path) = path.finish() {
                p.set_color_rgba8(rgba[0], rgba[1], rgba[2], rgba[3]);
                pix.stroke_path(
                    &path,
                    &p,
                    &Stroke {
                        width: 4.,
                        ..Default::default()
                    },
                    Transform::identity(),
                    None,
                );
            }
        }
        for (i, c) in [(last, [255, 181, 98]), (first, [76, 229, 177])] {
            let (u, v) = project(&self.points[i]);
            p.set_color_rgba8(c[0], c[1], c[2], 255);
            if let Some(dot) = PathBuilder::from_circle(u, v, if i == last { 10. } else { 7. }) {
                pix.fill_path(
                    &dot,
                    &p,
                    tiny_skia::FillRule::Winding,
                    Transform::identity(),
                    None,
                )
            }
        }
        let handle = Handle::from_rgba(pix.width(), pix.height(), pix.take());
        *cached = Some((a, b, handle.clone()));
        handle
    }
}
/// Read a bounded tail even for long exports. Native frame messages are
/// emitted only after the PNG has been written.
pub fn progress(path: &Path) -> Option<String> {
    use std::io::{Read, Seek, SeekFrom};
    let mut file = std::fs::File::open(path).ok()?;
    let size = file.metadata().ok()?.len();
    file.seek(SeekFrom::Start(size.saturating_sub(8192))).ok()?;
    let mut buf = Vec::new();
    file.take(8192).read_to_end(&mut buf).ok()?;
    let data = String::from_utf8_lossy(&buf);
    data.lines().rev().find_map(|line| {
        let (n, total) = line
            .strip_prefix("native frame ")?
            .split_once(" at tick ")?
            .0
            .split_once('/')?;
        let (n, total) = (n.parse::<u64>().ok()?, total.parse::<u64>().ok()?);
        if total == 0 || n > total {
            return None;
        }
        Some(if n == total {
            crate::i18n::tr("正在编码 MP4…", "Encoding MP4…").into()
        } else {
            tr_format!(
                "渲染中  {n} / {total} 帧  ·  {:.1}%",
                "Rendering  {n} / {total} frames  ·  {:.1}%",
                100. * n as f64 / total as f64
            )
        })
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    fn read(rows: &str, names: &[&str]) -> Result<Review, String> {
        let data = format!(
            "time_s,vehicle,alt_rel_m,pos_e_m,pos_n_m,vn_mps,ve_mps,on_ground,mode\n{rows}"
        );
        Review::read(csv::Reader::from_reader(data.as_bytes()), names)
    }
    #[test]
    fn export_progress_reads_last_complete_line() {
        let dir = tempfile::tempdir().unwrap();
        let log = dir.path().join("capture.log");
        std::fs::write(
            &log,
            "native frame 7/10 at tick 1234\nother text\nnative frame 8/",
        )
        .unwrap();
        assert!(progress(&log).unwrap().contains("70.0%"));
        std::fs::write(&log, "native frame 10/10 at tick 1235").unwrap();
        assert!(progress(&log).unwrap().contains("MP4"));
    }
    const SAMPLE: &str =
        "0,a,0,0,0,0,0,1,AUTO\n1,a,2,0,0,0,0,0,AUTO\n3,a,60,3,4,3,4,0,LAND\n5,a,0,3,4,0,0,1,LAND\n";
    #[test]
    fn flight_metrics_and_windows() {
        let r = read(SAMPLE, &["a"]).unwrap();
        assert_eq!((r.peak, r.distance, r.max_speed), (60., 5., 5.));
        assert_eq!(r.airborne, Some((1., 5.)));
        assert_eq!(r.landing, Some(3.));
        assert_eq!(r.interval("1", "").unwrap(), (1., 5.));
        for (a, b) in [("-1", ""), ("2", "2"), ("3", "2"), ("NaN", "4"), ("0", "6")] {
            assert!(r.interval(a, b).is_err());
        }
        r.chart(1., 4., false);
        r.chart(1., 4., true);
    }
    #[test]
    fn shared_log_end_and_bad_samples() {
        let r = read(&format!("{SAMPLE}2,b,0,0,0,0,0,1,AUTO\n"), &["a", "b"]).unwrap();
        assert_eq!(r.end, 2.);
        assert_eq!(r.peak, 2.);
        assert!(r.landing.is_none());
        assert!(read(SAMPLE, &["a", "b"]).is_err());
        assert!(read(&SAMPLE.replace("60", "NaN"), &["a"]).is_err());
        assert!(read(&SAMPLE.replace("3,a", "1,a"), &["a"]).is_err());
    }
}

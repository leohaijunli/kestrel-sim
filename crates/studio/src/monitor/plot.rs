//! Shared time viewport for both plots. Pixels are derived from data, never scaled screenshots.
use super::*;
use iced::advanced::{image::Renderer as _, text::Renderer as _, Renderer as _};
use iced::widget::column;
use iced::{
    advanced::{
        image as raster, layout, mouse, renderer, text as label, widget::Tree, Clipboard, Layout,
        Shell, Widget,
    },
    alignment::{Horizontal, Vertical},
    event, Event, Length, Pixels, Point, Rectangle, Renderer,
};

#[derive(Debug, Clone, Copy)]
pub enum Gesture {
    Zoom(f64, f64),
    Start(usize, f64),
    Move(usize, f64),
    Leave(usize),
    Release,
    Reset,
}
#[derive(Default, Debug, Clone, Copy)]
pub struct Viewport {
    range: Option<(f64, f64)>,
    cursor: Option<(usize, f64)>,
    drag: Option<(usize, f64, f64)>,
}
fn clamp_window(full: (f64, f64), start: f64, d: f64) -> (f64, f64) {
    let span = full.1 - full.0;
    let d = d.clamp(0.000001f64.min(span), span);
    let a = start.clamp(full.0, (full.1 - d).max(full.0));
    (a, a + d)
}
impl Viewport {
    fn full(f: &Frame) -> (f64, f64) {
        (f.first, f.last.t.max(f.first + 0.001))
    }
    fn limits(&self, f: &Frame) -> (f64, f64) {
        let full = Self::full(f);
        self.range
            .map(|(a, b)| clamp_window(full, a, b - a))
            .unwrap_or(full)
    }
    pub fn apply(&mut self, g: Gesture, f: &Frame) {
        let (a, b) = self.limits(f);
        let full = Self::full(f);
        match g {
            Gesture::Reset => *self = Self::default(),
            Gesture::Zoom(x, factor) => {
                let dt = (full.1 - full.0) / (f.points.len().saturating_sub(1).max(1) as f64);
                let span = ((b - a) * factor).max(3. * dt);
                self.range = (span < full.1 - full.0)
                    .then(|| clamp_window(full, a + x * (b - a - span), span));
                self.drag = None;
            }
            Gesture::Start(k, x) => {
                self.cursor = Some((k, x));
                self.drag = Some((k, x, a))
            }
            Gesture::Move(k, x) => {
                if let Some((owner, from, origin)) = self.drag {
                    if owner != k {
                        return;
                    }
                    if self.range.is_some() {
                        self.range = Some(clamp_window(full, origin + (from - x) * (b - a), b - a))
                    }
                }
                self.cursor = Some((k, x.clamp(0., 1.)));
            }
            Gesture::Leave(k) => {
                if self.cursor.is_some_and(|(owner, _)| owner == k) {
                    self.cursor = None
                }
            }
            Gesture::Release => self.drag = None,
        }
    }
    fn sample(&self, f: &Frame) -> Option<Sample> {
        let (a, b) = self.limits(f);
        let t = a + self.cursor?.1 * (b - a);
        let i = f.points.partition_point(|p| p.t < t);
        let p = f.points.get(i);
        let q = i.checked_sub(1).and_then(|j| f.points.get(j));
        [p, q]
            .into_iter()
            .flatten()
            .filter(|p| p.t >= a && p.t <= b)
            .min_by(|p, q| (p.t - t).abs().total_cmp(&(q.t - t).abs()))
            .copied()
    }
    fn reading(&self, f: &Frame) -> Option<Sample> {
        if self.cursor.is_some() {
            self.sample(f)
        } else {
            Some(f.last)
        }
    }
    pub fn controls(&self, f: &Frame) -> Element<'static, Msg> {
        let action = |g| Msg::Csv(Action::Gesture(g));
        let (a, b) = self.limits(f);
        let factor = (Self::full(f).1 - f.first) / (b - a);
        let label = if let Some(p) = self.sample(f) {
            format!("t = {:.4} s", p.t)
        } else {
            format!("{a:.3} – {b:.3} s")
        };
        row![
            text(label)
                .size(14)
                .color(if self.cursor.is_some() { GOLD } else { MUTED }),
            horizontal_space(),
            text(format!("{factor:.1}×")).size(14).color(MUTED),
            button(" − ")
                .on_press_maybe(self.range.map(|_| action(Gesture::Zoom(0.5, 1.6))))
                .style(button::secondary),
            button(" + ")
                .on_press(action(Gesture::Zoom(0.5, 0.625)))
                .style(button::secondary),
            button(tr("复位", "Reset"))
                .on_press(action(Gesture::Reset))
                .style(button::secondary),
        ]
        .align_y(iced::Center)
        .spacing(7)
        .into()
    }
    pub fn panel(&self, f: Arc<Frame>, k: usize) -> Element<'static, Msg> {
        let tint = if k == 0 { BLUE } else { TEAL };
        let values = self.reading(&f).map_or([None; 3], |p| p.v);
        let key = f.channels[k].as_str();
        let unit = f.units[k].as_str();
        let (label, suffix) = match unit {
            "1" => (tr("无量纲", "Unitless"), ""),
            "bool" => ("0 / 1", ""),
            _ => (unit, unit),
        };
        let digits = match key {
            "model_latitude" | "model_longitude" => 7,
            "segment" => 0,
            _ if unit == "bool" => 0,
            _ => 4,
        };
        let formatted = |n| {
            format!("{} {suffix}", number(n, digits))
                .trim_end()
                .to_owned()
        };
        let val = |j: usize| values[j].map(formatted).unwrap_or_else(|| "—".into());
        let title = row![
            icons::icon(Icon::Graph, tint, 17),
            pick_list(f.columns.clone(), Some(f.channels[k].clone()), move |s| {
                Msg::Csv(Action::Channel(k, s))
            })
            .text_size(14)
            .width(202),
            text(label.to_owned()).size(14).color(MUTED),
            horizontal_space(),
            text(if self.cursor.is_some() {
                tr("光标", "Cursor")
            } else {
                tr("最新", "Last")
            })
            .size(13)
            .color(MUTED),
            text(val(k)).color(tint).size(16)
        ]
        .align_y(iced::Center)
        .spacing(8);
        if f.bounds[k].is_none() {
            return column![
                title,
                text(tr(
                    "此列没有有效数值，请选择其他列。",
                    "No finite values. Select another channel."
                ))
                .color(GOLD)
            ]
            .into();
        }
        let mut block = column![].spacing(4);
        if k == 0 {
            if let Some(other) = &f.pair {
                let delta = values[0]
                    .zip(values[2])
                    .map(|(u, v)| {
                        let d = if unit == "°" {
                            (v - u + 180.).rem_euclid(360.) - 180.
                        } else {
                            v - u
                        };
                        format!("Δ  {}", formatted(d))
                    })
                    .unwrap_or_else(|| "Δ  —".into());
                let second = row![
                    text(other.clone()).color(GOLD).size(14),
                    text(val(2)).color(GOLD).size(15),
                    horizontal_space(),
                    text(delta).size(14).color(MUTED)
                ]
                .spacing(10);
                block = block.push(title).push(second);
            } else {
                block = block.push(title)
            }
        } else {
            block = block.push(title)
        }
        let graph: Element<'static, Msg> = Element::new(Plot {
            data: f,
            k,
            view: *self,
        });
        block.push(graph).into()
    }
}
fn number(v: f64, dec: usize) -> String {
    if v.abs() >= 1e6 || (v != 0. && v.abs() < 0.5 * 10f64.powi(-(dec as i32))) {
        return format!("{v:.2e}");
    }
    format!("{:.*}", dec, if v == 0. { 0. } else { v })
}
#[derive(Debug, Clone, Copy)]
struct Axis {
    lo: f64,
    hi: f64,
    step: f64,
}
impl Axis {
    fn new(lo: f64, hi: f64, div: f64, fit: bool) -> Self {
        let span = hi - lo;
        let pad = if span <= 0. {
            (lo.abs() * 0.01).max(0.001)
        } else if fit {
            span * 0.055
        } else {
            0.
        };
        let lo = lo - pad;
        let hi = hi + pad;
        let target = (hi - lo) / div;
        let base = 10f64.powf(target.log10().floor());
        let step = base
            * [1., 2., 2.5, 5., 10.]
                .into_iter()
                .find(|m| base * m >= target)
                .unwrap_or(10.);
        Self { lo, hi, step }
    }
    fn fraction(self, v: f64) -> f32 {
        ((v - self.lo) / (self.hi - self.lo)) as f32
    }
    fn ticks(self) -> impl Iterator<Item = (f32, String)> {
        let a = (self.lo / self.step - 1e-9).ceil();
        let mut dec = 0;
        while dec < 9 && (self.step * 10f64.powi(dec)).fract().abs() > 1e-7 {
            dec += 1
        }
        (0..16)
            .map(move |i| (a + i as f64) * self.step)
            .take_while(move |v| *v <= self.hi + self.step * 1e-8)
            .map(move |v| (self.fraction(v), number(v, dec as usize)))
    }
}

#[derive(Debug, Clone)]
pub struct Cache {
    window: (f64, f64),
    axis: Axis,
    image: Handle,
}
fn traces(f: &Frame, k: usize, window: (f64, f64)) -> Cache {
    let mut lock = f.cache.lock().unwrap();
    if let Some(c) = &lock[k] {
        if c.window == window {
            return c.clone();
        }
    }
    let (a, b) = window;
    let i = f.points.partition_point(|p| p.t < a).saturating_sub(1);
    let j = (f.points.partition_point(|p| p.t <= b) + 1).min(f.points.len());
    let points = &f.points[i..j];
    let keys = if k == 0 { &[0usize, 2][..] } else { &[1][..] };
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for p in points {
        for &idx in keys {
            if let Some(y) = p.v[idx] {
                lo = lo.min(y);
                hi = hi.max(y)
            }
        }
    }
    if !lo.is_finite() {
        (lo, hi) = f.bounds[k].unwrap_or((0., 1.))
    }
    let axis = Axis::new(lo, hi, 4., true);
    let mut pix = Pixmap::new(1400, 260).unwrap();
    for &idx in keys {
        let mut path = PathBuilder::new();
        let mut connected = false;
        let mut last = None;
        for p in points {
            let Some(v) = p.v[idx] else {
                connected = false;
                continue;
            };
            let x = ((p.t - a) / (b - a)) as f32 * 1400.;
            let y = (1. - axis.fraction(v)) * 260.;
            if !x.is_finite() || !y.is_finite() {
                connected = false;
                continue;
            }
            if connected {
                path.line_to(x, y)
            } else {
                path.move_to(x, y)
            }
            last = Some((x, y));
            connected = true;
        }
        let mut paint = Paint::default();
        let c = [[82, 186, 240], [94, 221, 188], [255, 186, 95]][idx];
        paint.set_color_rgba8(c[0], c[1], c[2], 255);
        if let Some(path) = path.finish() {
            pix.stroke_path(
                &path,
                &paint,
                &Stroke {
                    width: 3.3,
                    ..Default::default()
                },
                Transform::identity(),
                None,
            )
        }
        if let Some((x, y)) = last.filter(|(x, _)| *x <= 1400.) {
            if let Some(dot) = PathBuilder::from_circle(x.min(1395.), y, 5.) {
                pix.fill_path(
                    &dot,
                    &paint,
                    tiny_skia::FillRule::Winding,
                    Transform::identity(),
                    None,
                );
            }
        }
    }
    // Iced expects straight RGBA. Tiny-skia's translucent edge pixels are premultiplied.
    let mut pixels = pix.take();
    for p in pixels.chunks_exact_mut(4) {
        let a = p[3] as u16;
        if a > 0 && a < 255 {
            for v in &mut p[..3] {
                *v = ((*v as u16 * 255) / a).min(255) as u8;
            }
        }
    }
    let cache = Cache {
        window,
        axis,
        image: Handle::from_rgba(1400, 260, pixels),
    };
    lock[k] = Some(cache.clone());
    cache
}

struct Plot {
    data: Arc<Frame>,
    k: usize,
    view: Viewport,
}
fn area(b: Rectangle) -> Rectangle {
    Rectangle {
        x: b.x + 70.,
        y: b.y + 10.,
        width: (b.width - 102.).max(1.),
        height: b.height - 36.,
    }
}
fn fill(r: &mut Renderer, bounds: Rectangle, c: Color) {
    r.fill_quad(
        renderer::Quad {
            bounds,
            ..Default::default()
        },
        c,
    )
}
fn caption(r: &mut Renderer, s: String, pos: Point, align: Horizontal, clip: Rectangle, c: Color) {
    r.fill_text(
        label::Text {
            content: s,
            bounds: Size::new(100., 18.),
            font: r.default_font(),
            size: Pixels(12.),
            line_height: label::LineHeight::Relative(1.0),
            horizontal_alignment: align,
            vertical_alignment: Vertical::Center,
            shaping: label::Shaping::Advanced,
            wrapping: label::Wrapping::None,
        },
        pos,
        c,
        clip,
    )
}
impl Widget<Msg, Theme, Renderer> for Plot {
    fn size(&self) -> Size<Length> {
        Size::new(Fill, Length::Fixed(151.))
    }
    fn layout(&self, _: &mut Tree, _: &Renderer, limits: &layout::Limits) -> layout::Node {
        layout::Node::new(limits.resolve(Fill, 151., Size::ZERO))
    }
    fn mouse_interaction(
        &self,
        _: &Tree,
        layout: Layout<'_>,
        cursor: mouse::Cursor,
        _: &Rectangle,
        _: &Renderer,
    ) -> mouse::Interaction {
        if self.view.drag.is_some() {
            mouse::Interaction::Grabbing
        } else if cursor.is_over(area(layout.bounds())) {
            mouse::Interaction::Crosshair
        } else {
            mouse::Interaction::None
        }
    }
    fn on_event(
        &mut self,
        _: &mut Tree,
        event: Event,
        layout: Layout<'_>,
        cursor: mouse::Cursor,
        _: &Renderer,
        _: &mut dyn Clipboard,
        shell: &mut Shell<'_, Msg>,
        viewport: &Rectangle,
    ) -> event::Status {
        use event::Status::*;
        let b = area(layout.bounds());
        let over = cursor.is_over(b) && cursor.is_over(*viewport);
        let owner = self.view.drag.is_some_and(|(k, _, _)| k == self.k);
        let x = cursor
            .position()
            .map_or(0.5, |p| ((p.x - b.x) / b.width) as f64);
        let send = |shell: &mut Shell<'_, Msg>, g| shell.publish(Msg::Csv(Action::Gesture(g)));
        let Event::Mouse(e) = event else {
            return Ignored;
        };
        let g = match e {
            mouse::Event::ButtonPressed(mouse::Button::Right) if over => Gesture::Reset,
            mouse::Event::ButtonPressed(mouse::Button::Left) if over => Gesture::Start(self.k, x),
            mouse::Event::ButtonReleased(mouse::Button::Left) if owner => Gesture::Release,
            mouse::Event::CursorLeft if owner => Gesture::Release,
            mouse::Event::CursorMoved { .. } if over || owner => Gesture::Move(self.k, x),
            mouse::Event::CursorMoved { .. } | mouse::Event::CursorLeft
                if self.view.cursor.is_some_and(|(k, _)| k == self.k) =>
            {
                send(shell, Gesture::Leave(self.k));
                return Ignored;
            }
            mouse::Event::WheelScrolled { delta } if over => {
                let steps = match delta {
                    mouse::ScrollDelta::Lines { y, .. } => y,
                    mouse::ScrollDelta::Pixels { y, .. } => y / 60.,
                };
                if steps == 0. {
                    return Ignored;
                }
                send(shell, Gesture::Move(self.k, x));
                Gesture::Zoom(x, 1.4f64.powf(-f64::from(steps.clamp(-4., 4.))))
            }
            _ => return Ignored,
        };
        send(shell, g);
        Captured
    }
    fn draw(
        &self,
        _: &Tree,
        r: &mut Renderer,
        _: &Theme,
        _: &renderer::Style,
        layout: Layout<'_>,
        _: mouse::Cursor,
        viewport: &Rectangle,
    ) {
        let outer = layout.bounds();
        let Some(clip) = outer.intersection(viewport) else {
            return;
        };
        let b = area(outer);
        let range = self.view.limits(&self.data);
        let cached = traces(&self.data, self.k, range);
        let x_axis = Axis::new(
            range.0,
            range.1,
            (b.width / 93.).floor().clamp(2., 9.) as f64,
            false,
        );
        fill(r, b, iced::color!(0x0d151e));
        let grid = iced::color!(0x253647);
        for (f, txt) in x_axis.ticks() {
            let x = b.x + f * b.width;
            fill(r, Rectangle { x, width: 1., ..b }, grid);
            caption(
                r,
                format!("{txt} s"),
                Point::new(x, b.y + b.height + 14.),
                Horizontal::Center,
                clip,
                MUTED,
            );
        }
        for (f, txt) in cached.axis.ticks() {
            let y = b.y + (1. - f) * b.height;
            fill(r, Rectangle { y, height: 1., ..b }, grid);
            caption(
                r,
                txt,
                Point::new(b.x - 8., y),
                Horizontal::Right,
                clip,
                MUTED,
            );
        }
        r.draw_image(raster::Image::new(cached.image), b);
        if let Some(sample) = self.view.sample(&self.data) {
            let x = b.x + b.width * x_axis.fraction(sample.t);
            fill(r, Rectangle { x, width: 1., ..b }, iced::color!(0xb8d5e6));
            for i in if self.k == 0 {
                &[0usize, 2][..]
            } else {
                &[1][..]
            } {
                if let Some(v) = sample.v[*i] {
                    let y = b.y + b.height * (1. - cached.axis.fraction(v));
                    fill(
                        r,
                        Rectangle {
                            x: x - 4.,
                            y: y - 4.,
                            width: 8.,
                            height: 8.,
                        },
                        [BLUE, TEAL, GOLD][*i],
                    );
                }
            }
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn cursor_zoom_preserves_anchor_and_both_ends_are_clamped() {
        let mut file = tempfile::NamedTempFile::new().unwrap();
        use std::io::Write;
        writeln!(file, "time_s,alt_rel_m,airspeed_mps").unwrap();
        for i in 0..=100 {
            writeln!(file, "{i},{i},1").unwrap();
        }
        let f = Reader::default()
            .read(file.path(), false, "", &Default::default())
            .unwrap()
            .unwrap();
        let mut v = Viewport::default();
        v.apply(Gesture::Move(0, 0.25), &f);
        v.apply(Gesture::Zoom(0.25, 0.5), &f);
        assert_eq!(v.limits(&f), (12.5, 62.5));
        assert_eq!(v.sample(&f).unwrap().t, 25.);
        v.apply(Gesture::Start(1, 0.5), &f);
        v.apply(Gesture::Move(1, 3.), &f);
        assert_eq!(v.limits(&f), (0., 50.));
        v.apply(Gesture::Move(1, -3.), &f);
        assert_eq!(v.limits(&f), (50., 100.));
        v.apply(Gesture::Release, &f);
        v.apply(Gesture::Reset, &f);
        assert_eq!(v.limits(&f), (0., 100.));
    }
    #[test]
    fn empty_zoom_window_never_reports_the_last_sample_as_a_cursor_value() {
        let mut file = tempfile::NamedTempFile::new().unwrap();
        use std::io::Write;
        writeln!(file, "time_s,alt_rel_m\n0,3\n1,5\n100,7").unwrap();
        let f = Reader::default()
            .read(file.path(), false, "", &Default::default())
            .unwrap()
            .unwrap();
        let mut v = Viewport {
            range: Some((25., 50.)),
            ..Default::default()
        };
        assert_eq!(v.reading(&f).unwrap().t, 100.);
        v.apply(Gesture::Move(0, 0.5), &f);
        assert!(v.reading(&f).is_none());
    }
    #[test]
    fn labels_distinguish_tiny_ranges_and_flat_signals() {
        for (lo, hi) in [
            (0., 0.),
            (0.000034, 0.000035),
            (-15., 150.),
            (180.01, 180.015),
        ] {
            let ticks = Axis::new(lo, hi, 5., true).ticks().collect::<Vec<_>>();
            assert!(ticks.len() >= 2);
            assert!(ticks
                .windows(2)
                .all(|w| w[0].1 != w[1].1 && w[0].0 < w[1].0));
        }
        assert_eq!(number(-0., 3), "0.000");
    }
}

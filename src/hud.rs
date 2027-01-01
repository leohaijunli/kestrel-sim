//! Chase-view HUD with heading tape, grouped flight data and attitude indicator.
use bevy::prelude::*;
use bevy_egui::{egui, EguiContexts};
use egui::{Align2, Color32, FontId, Pos2, Rect, Stroke, StrokeKind, Vec2};

use kestrel_sim::main_types::SimResource;
use kestrel_sim::math::quat_to_euler;

mod minimap;
pub use minimap::FlightMap;

#[derive(Resource, Default)]
pub struct TrailEnabled(pub bool);
#[derive(Resource, Default)]
pub struct TrailTracker(std::collections::VecDeque<Vec3>);

pub fn record_track(
    mut track: ResMut<TrailTracker>,
    aircraft: Query<(&crate::aircraft::AircraftMarker, &Transform)>,
) {
    let Some((_, tf)) = aircraft.iter().find(|(m, _)| m.index == 0) else {
        return;
    };
    if track
        .0
        .back()
        .is_none_or(|prev| prev.distance(tf.translation) > 0.45)
    {
        track.0.push_back(tf.translation);
        if track.0.len() > 650 {
            track.0.pop_front();
        }
    }
}

const C_TEXT: Color32 = Color32::from_rgb(231, 237, 244);
const C_DIM: Color32 = Color32::from_rgb(168, 198, 214);
const C_GOLD: Color32 = Color32::from_rgb(246, 198, 84);
const C_WHITE: Color32 = Color32::from_rgb(245, 248, 250);
const C_BAND: Color32 = Color32::from_rgba_premultiplied(13, 17, 23, 210);
const C_BAND_EDGE: Color32 = Color32::from_rgba_premultiplied(32, 42, 54, 110);
const C_SKY: Color32 = Color32::from_rgb(47, 106, 155);
const C_GROUND: Color32 = Color32::from_rgb(128, 94, 56);

/// Rotate a world-space screen offset (u right, v down) by the aircraft roll.
/// Rolling right rotates the visible world counter-clockwise.
fn roll_point(center: Pos2, u: f32, v: f32, roll: f32) -> Pos2 {
    let (s, c) = roll.sin_cos();
    Pos2::new(center.x + u * c + v * s, center.y - u * s + v * c)
}

/// Draw the central circular attitude indicator.
fn draw_attitude(
    painter: &egui::Painter,
    center: Pos2,
    r: f32,
    roll: f32,
    pitch: f32,
    heading_deg: f32,
) {
    let bezel = r * 0.18;
    // Dark bezel behind the sphere.
    painter.circle_filled(
        center,
        r + bezel,
        Color32::from_rgba_premultiplied(12, 15, 20, 175),
    );

    // Sky fills the whole sphere first.
    painter.circle_filled(center, r, C_SKY);

    // Pitch mapping: positive pitch (nose up) pushes the horizon down.
    let px_per_deg = r / 32.0;
    let pitch_deg = (pitch.to_degrees() as f32).clamp(-89.0, 89.0);
    let v_h = pitch_deg * px_per_deg; // horizon offset (screen down +)

    // Ground = part of the sphere below the horizon. Build the circular segment
    // as a convex polygon in the unrotated frame, then roll it with the world.
    if v_h <= -r {
        painter.circle_filled(center, r, C_GROUND);
    } else if v_h < r {
        let s = (v_h / r).clamp(-1.0, 1.0);
        let t1 = s.asin();
        let t2 = std::f32::consts::PI - t1;
        let mut pts: Vec<Pos2> = Vec::with_capacity(40);
        let steps = 36;
        for i in 0..=steps {
            let t = t1 + (t2 - t1) * (i as f32 / steps as f32);
            let (st, ct) = t.sin_cos();
            pts.push(roll_point(center, r * ct, r * st, roll));
        }
        painter.add(egui::Shape::convex_polygon(pts, C_GROUND, Stroke::NONE));
    }

    // Horizon line across the visible chord.
    if v_h.abs() < r {
        let half = (r * r - v_h * v_h).max(0.0).sqrt() - 1.0;
        if half > 2.0 {
            let p1 = roll_point(center, -half, v_h, roll);
            let p2 = roll_point(center, half, v_h, roll);
            painter.line_segment([p1, p2], Stroke::new((r * 0.018).max(1.5), C_WHITE));
        }
    }

    // Five-degree intervals and symmetric ten-degree labels.
    for k in -18i32..=18 {
        let v = (pitch_deg - (k * 5) as f32) * px_per_deg;
        if k == 0 || v.abs() > r * 0.74 {
            continue;
        }
        let major = k % 2 == 0;
        for side in [-1., 1.] {
            let point = |x: f32, y: f32| roll_point(center, side * r * x, v + y, roll);
            let edge = if major { 0.28 } else { 0.14 };
            let line = Stroke::new(if major { 1.6 } else { 1. }, Color32::WHITE);
            if k < 0 {
                let half = (edge + 0.065) * 0.5;
                for (a, b) in [(0.065, half - 0.015), (half + 0.015, edge)] {
                    painter.line_segment([point(a, 0.), point(b, 0.)], line);
                }
            } else {
                painter.line_segment([point(0.065, 0.), point(edge, 0.)], line);
            }
            if major {
                painter.line_segment([point(edge, 0.), point(edge, 4. * k.signum() as f32)], line);
                painter.text(
                    point(0.47, 0.),
                    Align2::CENTER_CENTER,
                    format!("{:+}", k * 5),
                    FontId::monospace((r * 0.125).max(9.)),
                    Color32::WHITE,
                );
            }
        }
    }

    // Roll scale on the bezel (fixed) and roll pointer (moving with aircraft).
    let roll_ticks: [f32; 11] = [
        -60.0, -45.0, -30.0, -20.0, -10.0, 0.0, 10.0, 20.0, 30.0, 45.0, 60.0,
    ];
    let scale_r = r + bezel + 9.;
    let arc = (0..=64)
        .map(|i| {
            let a = (-79.0 + 158.0 * i as f32 / 64.).to_radians();
            center + Vec2::new(a.sin(), -a.cos()) * scale_r
        })
        .collect();
    painter.add(egui::Shape::line(
        arc,
        Stroke::new(19., Color32::from_rgba_unmultiplied(10, 19, 29, 220)),
    ));
    // Signed NED attitude: positive roll lowers the right wing.
    for (angle, label) in [(-73_f32, "L-"), (73., "R+")] {
        let (s, c) = angle.to_radians().sin_cos();
        painter.text(
            center + Vec2::new(s, -c) * scale_r,
            Align2::CENTER_CENTER,
            label,
            FontId::monospace((r * 0.136).clamp(10., 15.)),
            C_GOLD,
        );
    }
    for a_deg in roll_ticks {
        let a = a_deg.to_radians();
        let (sa, ca) = a.sin_cos();
        painter.text(
            center + Vec2::new(sa, -ca) * scale_r,
            Align2::CENTER_CENTER,
            if a_deg == 0. {
                "0°".to_string()
            } else {
                format!("{:.0}", a_deg.abs())
            },
            FontId::monospace((r * 0.136).clamp(10., 15.)),
            C_WHITE,
        );
        let long = a_deg.abs() == 0.0 || a_deg.abs() == 30.0 || a_deg.abs() == 60.0;
        let inner = r + bezel * 0.20;
        let outer = r + bezel * if long { 0.95 } else { 0.65 };
        let p1 = Pos2::new(center.x + sa * inner, center.y - ca * inner);
        let p2 = Pos2::new(center.x + sa * outer, center.y - ca * outer);
        painter.line_segment(
            [p1, p2],
            Stroke::new(
                if long { 2.0 } else { 1.4 },
                Color32::from_rgba_unmultiplied(235, 242, 248, 230),
            ),
        );
    }
    let roll_deg = roll.to_degrees();
    let a = roll_deg.to_radians();
    let (sa, ca) = a.sin_cos();
    let base_r = r - bezel * 0.86;
    let tip_r = r - 1.0;
    let half_base = bezel * 0.38;
    let tip = Pos2::new(center.x + sa * tip_r, center.y - ca * tip_r);
    let b1 = Pos2::new(
        center.x + sa * base_r - ca * half_base,
        center.y - ca * base_r - sa * half_base,
    );
    let b2 = Pos2::new(
        center.x + sa * base_r + ca * half_base,
        center.y - ca * base_r + sa * half_base,
    );
    painter.add(egui::Shape::convex_polygon(
        vec![tip, b1, b2],
        C_GOLD,
        Stroke::new(1.0, Color32::from_rgba_unmultiplied(0, 0, 0, 180)),
    ));

    // Sphere rim.
    painter.circle_stroke(
        center,
        r,
        Stroke::new(
            (r * 0.022).max(2.0),
            Color32::from_rgba_unmultiplied(235, 242, 250, 235),
        ),
    );

    // Fixed aircraft symbol: two wings + centre dot (with dark outline).
    let wing_in = r * 0.13;
    let wing_out = r * 0.31;
    let wing_y = center.y + r * 0.02;
    let outline = Stroke::new(
        (r * 0.065).max(5.0),
        Color32::from_rgba_unmultiplied(0, 0, 0, 150),
    );
    let white = Stroke::new((r * 0.036).max(2.5), C_WHITE);
    for stroke in [outline, white] {
        painter.line_segment(
            [
                Pos2::new(center.x - wing_out, wing_y),
                Pos2::new(center.x - wing_in, wing_y),
            ],
            stroke,
        );
        painter.line_segment(
            [
                Pos2::new(center.x + wing_in, wing_y),
                Pos2::new(center.x + wing_out, wing_y),
            ],
            stroke,
        );
    }
    painter.circle_filled(
        center + Vec2::new(0.0, r * 0.02),
        r * 0.075,
        Color32::from_rgba_unmultiplied(0, 0, 0, 170),
    );
    painter.circle_filled(center + Vec2::new(0.0, r * 0.02), r * 0.05, C_GOLD);

    let _ = heading_deg; // heading is shown on the tape
}

fn panel(painter: &egui::Painter, rect: Rect, radius: f32) {
    painter.rect(
        rect,
        radius,
        C_BAND,
        Stroke::new(1.0, C_BAND_EDGE),
        StrokeKind::Inside,
    );
}

/// Responsive HUD scale from the current client size: matches the 1280x720
/// design size and shrinks/grows with the window's limiting dimension.
fn hud_scale(w: f32, h: f32) -> f32 {
    (h / 720.0).min(w / 1280.0).clamp(0.6, 1.8)
}

fn flight_map_tab(screen: Rect, scale: f32) -> Rect {
    Rect::from_min_size(
        Pos2::new(screen.left() + 12. * scale, screen.bottom() - 27. * scale),
        Vec2::new(126., 24.) * scale,
    )
}

/// The map button owns mouse presses over its hit area, including at high DPI.
pub fn flight_map_hit(window: &Window) -> bool {
    window.cursor_position().is_some_and(|pos| {
        let (w, h) = (window.width(), window.height());
        let screen = Rect::from_min_size(Pos2::ZERO, Vec2::new(w, h));
        flight_map_tab(screen, hud_scale(w, h)).contains(Pos2::new(pos.x, pos.y))
    })
}

/// Top-right close button rect, shared by painting and hit testing.
fn close_button_rect(rect: Rect, s: f32) -> Rect {
    let top_h = 32.0 * s;
    let w = 30.0 * s;
    let h = 20.0 * s;
    let margin = 8.0 * s;
    Rect::from_min_size(
        Pos2::new(rect.right() - margin - w, rect.top() + (top_h - h) * 0.5),
        Vec2::new(w, h),
    )
}

fn draw_close_button(painter: &egui::Painter, r: Rect, s: f32, hovered: bool) {
    let bg = if hovered {
        Color32::from_rgb(188, 58, 58)
    } else {
        Color32::from_rgba_premultiplied(62, 26, 28, 220)
    };
    let edge = if hovered {
        Color32::from_rgb(255, 214, 214)
    } else {
        Color32::from_rgb(190, 104, 104)
    };
    painter.rect(r, 4.0 * s, bg, Stroke::new(1.0, edge), StrokeKind::Inside);
    painter.text(
        r.center(),
        Align2::CENTER_CENTER,
        "X",
        FontId::monospace(14.0 * s),
        C_TEXT,
    );
}

/// Draw the complete HUD onto the egui foreground layer.
fn draw_hud_inner(
    painter: &egui::Painter,
    rect: Rect,
    snap: Option<kestrel_sim::main_types::VehicleSnapshot>,
    trail_on: bool,
    close_hover: bool,
) {
    let w = rect.width();
    let h = rect.height();
    // Adaptive: fit the design size as well as the window's limiting side so
    // the top bar, side panels and attitude sphere reflow without clipping.
    let s = hud_scale(w, h);

    // ----- Derived flight data -----
    let (roll, pitch, yaw) = snap
        .map(|s| {
            let (r, p, y) = quat_to_euler(s.quat);
            (r as f32, p as f32, y as f32)
        })
        .unwrap_or((0.0, 0.0, 0.0));
    let pos_ned = snap.map(|s| s.pos_ned).unwrap_or([0.0; 3]);
    let vel_ned = snap.map(|s| s.vel_ned).unwrap_or([0.0; 3]);

    let t_sec = snap.map(|s| s.t_sec).unwrap_or(0.0);
    let speed_h = (vel_ned[0] * vel_ned[0] + vel_ned[1] * vel_ned[1]).sqrt();
    let vs = -vel_ned[2];
    let alt = -pos_ned[2];
    let hdg = yaw.to_degrees().rem_euclid(360.0);
    // Round to whole degrees first, then wrap so 359.6 displays as 0 (never 360).
    let hdg_deg = ((hdg + 0.5).floor() as i32).rem_euclid(360);
    let thr_pct = snap.map_or(0.0, |v| v.throttle * 100.0);

    // ----- Translucent neutral bands -----
    let top_h = 32.0 * s;
    let top_bar = Rect::from_min_size(rect.min, Vec2::new(w, top_h));
    painter.rect_filled(top_bar, 0.0, C_BAND);
    painter.line_segment(
        [
            Pos2::new(rect.left(), top_bar.bottom()),
            Pos2::new(rect.right(), top_bar.bottom()),
        ],
        Stroke::new(1.0, C_BAND_EDGE),
    );

    let bot_h = 30.0 * s;
    let bot_bar = Rect::from_min_max(Pos2::new(rect.left(), rect.bottom() - bot_h), rect.max);
    painter.rect_filled(bot_bar, 0.0, C_BAND);
    painter.line_segment(
        [
            Pos2::new(rect.left(), bot_bar.top()),
            Pos2::new(rect.right(), bot_bar.top()),
        ],
        Stroke::new(1.0, C_BAND_EDGE),
    );

    // ----- Top bar: autopilot mode + arming state, trail switch, close button -----
    let (top_text, top_color) = match snap {
        Some(s) => {
            let source = if s.has_autopilot {
                s.mode
            } else {
                "HIL  |  EXTERNAL"
            };
            let armed = if s.armed { "ARMED" } else { "DISARMED" };
            let contact = if s.on_ground { "  |  GROUND" } else { "" };
            (
                format!("{source}  |  {armed}{contact}"),
                if s.armed { C_TEXT } else { C_GOLD },
            )
        }
        None => ("NO SIM".to_string(), C_DIM),
    };
    painter.text(
        Pos2::new(18. * s, top_bar.center().y),
        Align2::LEFT_CENTER,
        "KestrelSim    /    01",
        FontId::proportional(17. * s),
        C_WHITE,
    );
    let close_rect = close_button_rect(rect, s);
    let track_font = 15.0 * s;
    let track_x = close_rect.left() - 12.0 * s;
    let track_w = 8.0 * track_font * 0.62;
    let cluster_left = track_x - track_w;
    let avail_half = (cluster_left - 10.0 * s - rect.center().x).max(40.0);
    let mode_chars = top_text.chars().count() as f32;
    let mode_size = (18.0 * s).min(2.0 * avail_half / (mode_chars.max(1.0) * 0.62));
    painter.text(
        Pos2::new(rect.center().x, top_bar.center().y),
        Align2::CENTER_CENTER,
        top_text,
        FontId::monospace(mode_size),
        top_color,
    );
    painter.text(
        Pos2::new(track_x, top_bar.center().y),
        Align2::RIGHT_CENTER,
        if trail_on { "TRACK ON" } else { "TRACK OFF" },
        FontId::monospace(track_font),
        if trail_on { C_TEXT } else { C_DIM },
    );
    draw_close_button(painter, close_rect, s, close_hover);

    // ----- Attitude instrument: bottom-right corner -----
    // Parked in the bottom-right corner so the opaque sphere never covers the
    // aircraft (which the camera keeps at screen centre). Its bounding box
    // leaves room between the side panels (top) and the bottom strip.
    let r = 97.0 * s;
    let bezel = r * 0.18;
    let center = Pos2::new(
        rect.right() - 24.0 * s - (r + bezel),
        bot_bar.top() - 16.0 * s - (r + bezel),
    );
    draw_attitude(painter, center, r, roll, pitch, hdg);

    // Group the measurements used to assess a climb in a single glance.
    let metrics = Rect::from_min_size(
        Pos2::new(rect.left() + 16.0 * s, bot_bar.top() - 98.0 * s),
        Vec2::new(450.0 * s, 82.0 * s),
    );
    panel(painter, metrics, 6.0 * s);
    for (i, (label, value, unit)) in [
        ("GS", format!("{speed_h:.1}"), "m/s"),
        ("ALT REL", format!("{alt:.1}"), "m"),
        ("V/S", format!("{vs:+.1}"), "m/s"),
        ("THR", format!("{thr_pct:.0}"), "%"),
    ]
    .into_iter()
    .enumerate()
    {
        let x = metrics.left() + metrics.width() * (i as f32 + 0.5) / 4.0;
        for (y, content, size, color) in [
            (15.0, label, 13.0, C_DIM),
            (41.0, value.as_str(), 24.0, C_TEXT),
            (67.0, unit, 13.0, C_DIM),
        ] {
            painter.text(
                Pos2::new(x, metrics.top() + y * s),
                Align2::CENTER_CENTER,
                content,
                FontId::monospace(size * s),
                color,
            );
        }
    }

    let tape = Rect::from_center_size(
        Pos2::new(rect.center().x, top_bar.bottom() + 26.0 * s),
        Vec2::new(412.0 * s, 36.0 * s),
    );
    panel(painter, tape, 5.0 * s);
    let accent = Color32::from_rgb(82, 181, 232);
    for offset in -30..=30 {
        let degree = (hdg.floor() as i32 + offset).rem_euclid(360);
        if degree % 5 != 0 {
            continue;
        }
        let x = tape.center().x + (offset as f32 - hdg.fract()) * 6.0 * s;
        if (x - tape.center().x).abs() < 43.0 * s {
            continue;
        }
        painter.line_segment(
            [
                Pos2::new(x, tape.bottom() - 7.0 * s),
                Pos2::new(x, tape.bottom()),
            ],
            Stroke::new(1.0, C_DIM),
        );
        if degree % 15 == 0 {
            painter.text(
                Pos2::new(x, tape.center().y),
                Align2::CENTER_CENTER,
                format!("{degree:03}"),
                FontId::monospace(14.0 * s),
                C_DIM,
            );
        }
    }
    painter.text(
        tape.center(),
        Align2::CENTER_CENTER,
        format!("{hdg_deg:03}°"),
        FontId::monospace(20.0 * s),
        accent,
    );

    // ----- Bottom strip: N / E / T -----
    let bottom_text = format!(
        "N: {:7.1} m     E: {:7.1} m     T: {:6.1} s",
        pos_ned[0], pos_ned[1], t_sec
    );
    painter.text(
        Pos2::new(rect.center().x, bot_bar.center().y),
        Align2::CENTER_CENTER,
        bottom_text,
        FontId::monospace(15.5 * s),
        Color32::from_rgb(171, 188, 205),
    );
}

/// Egui pass: draw the HUD from the latest simulation snapshot.
pub fn draw_hud(
    desk: Res<crate::director::Desk>,
    weather: Res<crate::Atmosphere>,
    mut contexts: EguiContexts,
    state: Res<crate::Presentation>,
    res: Option<Res<SimResource>>,
    trail: Res<TrailEnabled>,
    track: Res<TrailTracker>,
    cameras: Query<(&Camera, &GlobalTransform), With<crate::OrbitCamera>>,
    inset: Query<&Visibility, With<crate::Inset>>,
    mut exit: MessageWriter<AppExit>,
    mut flight_map: ResMut<FlightMap>,
    replay: Option<Res<crate::replay::Replay>>,
) {
    let Ok(ctx) = contexts.ctx_mut() else {
        return;
    };
    let screen = ctx.content_rect();
    let s = hud_scale(screen.width(), screen.height());
    let snap = res.and_then(|r| r.snapshots.lock().unwrap().first().copied());
    if weather.0.rain_mm_h > 0. {
        let painter = ctx.layer_painter(egui::LayerId::background());
        let t = snap.map_or(0., |s| s.t_sec) as f32;
        for i in 0..(weather.0.rain_mm_h.sqrt() * 105.) as u32 {
            let rand = |n: u32| (i.wrapping_mul(n).rotate_left(9) as f32) / (u32::MAX as f32);
            let speed = 0.85 + rand(317349713);
            let x = (rand(174679913) - t * 0.09 * speed).rem_euclid(1.);
            let y = (rand(267490171) + t * speed).fract();
            let start = screen.min + Vec2::new(x * screen.width(), y * screen.height());
            painter.line_segment(
                [start, start + Vec2::new(-1.4, 10.) * speed * s],
                Stroke::new(0.9 * s, Color32::from_rgba_unmultiplied(210, 230, 250, 64)),
            );
        }
    }
    if desk.grid {
        let painter = ctx.layer_painter(egui::LayerId::new(
            egui::Order::Foreground,
            egui::Id::new("desk"),
        ));
        let size = screen.size() * 0.5;
        for i in 0..4 {
            let origin = screen.min + Vec2::new((i % 2) as f32 * size.x, (i / 2) as f32 * size.y);
            let rect = Rect::from_min_size(origin, size);
            let active = desk.active == i;
            let color = if active {
                Color32::from_rgb(70, 225, 169)
            } else {
                Color32::from_rgb(107, 190, 251)
            };
            painter.rect_stroke(
                rect,
                0.,
                Stroke::new(if active { 3. } else { 1. }, color),
                StrokeKind::Inside,
            );
            let badge = Rect::from_min_size(origin + Vec2::splat(12.), Vec2::new(190., 27.));
            painter.rect_filled(badge, 4., Color32::from_black_alpha(198));
            painter.text(
                badge.left_center() + Vec2::new(8., 0.),
                Align2::LEFT_CENTER,
                format!(
                    "CAM {:02}  {}  {:06.2}s",
                    i + 1,
                    if active { "PGM" } else { "   " },
                    desk.time
                ),
                FontId::monospace(14.),
                color,
            );
        }
        return;
    }
    if state.clean {
        return;
    }
    flight_map.apply_seek(replay.as_deref().map_or(0, |r| r.seek_revision));
    let mut close_clicked = false;
    egui::Area::new(egui::Id::new("kestrel_hud"))
        .fixed_pos(screen.min)
        .order(egui::Order::Foreground)
        .interactable(true)
        .show(ctx, |ui| {
            let (_id, rect) = ui.allocate_space(screen.size());
            let close_rect = close_button_rect(rect, s);
            let resp = ui.interact(
                close_rect,
                egui::Id::new("hud_close_button"),
                egui::Sense::click(),
            );
            let close_hover = resp.hovered();
            close_clicked = resp.clicked();
            if close_hover {
                ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
            }
            let _ = resp.on_hover_text("Close (Esc)");
            let painter = ui.painter_at(rect);
            if trail.0 {
                if let Ok((camera, tf)) = cameras.single() {
                    let mut prev = None;
                    for (i, pt) in track.0.iter().enumerate() {
                        let point = camera
                            .world_to_viewport(tf, *pt)
                            .ok()
                            .map(|p| Pos2::new(p.x, p.y))
                            .filter(|p| p.distance(screen.center()) > screen.height() * 0.24);
                        if let (Some(a), Some(b)) = (prev, point) {
                            if b.distance(a) < screen.width() * 0.20 {
                                let alpha = (185. * (i + 1) as f32 / track.0.len() as f32) as u8;
                                painter.line_segment(
                                    [a, b],
                                    Stroke::new(
                                        2. * s,
                                        Color32::from_rgba_unmultiplied(90, 218, 255, alpha),
                                    ),
                                );
                            }
                        }
                        prev = point;
                    }
                }
            }
            if inset.single().is_ok_and(|v| *v == Visibility::Visible) {
                painter.text(
                    Pos2::new(17., 73.),
                    Align2::LEFT_BOTTOM,
                    "NADIR  /  V",
                    FontId::monospace(13.),
                    C_TEXT,
                );
            }
            draw_hud_inner(&painter, rect, snap, trail.0, close_hover);
            minimap::draw(ui, rect, s, snap, &mut flight_map);
        });
    if close_clicked {
        info!("HUD close button clicked: exiting");
        exit.write(AppExit::Success);
    }
}

/// Toggle the flight-path trail on/off with the `T` key.
pub fn toggle_trail(keys: Res<ButtonInput<KeyCode>>, mut trail: ResMut<TrailEnabled>) {
    if keys.just_pressed(KeyCode::KeyT) {
        trail.0 = !trail.0;
        info!("flight-path trail: {}", if trail.0 { "ON" } else { "OFF" });
    }
}

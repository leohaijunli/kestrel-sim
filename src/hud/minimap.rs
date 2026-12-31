//! North-up track and relative-altitude history for the primary vehicle.
use super::{panel, C_BAND_EDGE, C_DIM, C_TEXT};
use bevy::prelude::ResMut;
use bevy_egui::egui::{self, Align2, Color32, FontId, Pos2, Rect, Stroke, Vec2};
use kestrel_sim::{main_types::VehicleSnapshot, math::quat_to_euler};
use std::collections::VecDeque;

const ACCENT: Color32 = Color32::from_rgb(88, 224, 209);
const GRID: Color32 = Color32::from_rgba_premultiplied(43, 68, 84, 110);
const SAMPLE_INTERVAL: f64 = 0.2;
const MAX_POINTS: usize = 4500;

#[derive(Clone, Copy)]
struct Sample {
    time: f64,
    north: f32,
    east: f32,
    altitude: f32,
}

#[derive(bevy::prelude::Resource, Default)]
pub struct FlightMap {
    open: bool,
    history: VecDeque<Sample>,
    last_time: Option<f64>,
    seek_revision: u64,
}

impl FlightMap {
    pub(super) fn apply_seek(&mut self, revision: u64) {
        if self.seek_revision != revision {
            self.history.clear();
            self.seek_revision = revision;
        }
    }

    fn observe(&mut self, snap: VehicleSnapshot) -> Option<Sample> {
        let point = Sample {
            time: snap.t_sec,
            north: snap.pos_ned[0] as f32,
            east: snap.pos_ned[1] as f32,
            altitude: -snap.pos_ned[2] as f32,
        };
        if !point.time.is_finite()
            || ![point.north, point.east, point.altitude]
                .iter()
                .all(|v| v.is_finite())
        {
            return None;
        }
        // Replay seeks, wraps and new runs must not connect unrelated positions.
        if self.last_time.is_some_and(|previous| point.time < previous) {
            self.history.clear();
        }
        self.last_time = Some(point.time);
        if self
            .history
            .back()
            .is_none_or(|last| point.time - last.time >= SAMPLE_INTERVAL - 1e-8)
        {
            if self.history.len() == MAX_POINTS {
                self.history.pop_front();
            }
            self.history.push_back(point);
        }
        Some(point)
    }
}

pub(super) fn draw(
    ui: &mut egui::Ui,
    screen: Rect,
    scale: f32,
    snap: Option<VehicleSnapshot>,
    map: &mut ResMut<FlightMap>,
) {
    let current = snap.and_then(|s| map.observe(s));
    let bottom = screen.bottom() - 30. * scale;
    let tab = super::flight_map_tab(screen, scale);
    let response = ui.interact(
        tab,
        egui::Id::new("flight_map_toggle"),
        egui::Sense::click(),
    );
    if response.clicked() {
        map.open = !map.open;
    }
    let hovered = response.hovered();
    response.on_hover_text(if map.open {
        "Hide flight map"
    } else {
        "Show flight map and altitude history"
    });
    let painter = ui.painter_at(screen);
    painter.rect_filled(
        tab,
        4. * scale,
        if hovered || map.open {
            Color32::from_rgb(24, 57, 70)
        } else {
            Color32::from_rgb(21, 35, 47)
        },
    );
    painter.text(
        tab.center(),
        Align2::CENTER_CENTER,
        if map.open {
            "MAP  -  HIDE"
        } else {
            "MAP  +  SHOW"
        },
        FontId::monospace(13. * scale),
        if map.open { ACCENT } else { C_TEXT },
    );
    if !map.open {
        return;
    }

    // Fit between the lower-left data block and the lower-right attitude dial.
    let left = screen.left() + 480. * scale;
    let right = screen.right() - 278. * scale;
    let size = Vec2::new((right - left).min(490. * scale), 196. * scale);
    let card = Rect::from_min_size(
        Pos2::new((left + right - size.x) * 0.5, bottom - size.y - 10. * scale),
        size,
    );
    panel(&painter, card, 7. * scale);
    let Some(current) = current else {
        painter.text(
            card.center(),
            Align2::CENTER_CENTER,
            "Waiting for flight data",
            FontId::proportional(14. * scale),
            C_DIM,
        );
        return;
    };
    let font = FontId::monospace(13. * scale);
    let small = FontId::monospace(11. * scale);
    let label = |x, y, text: &str, color| {
        painter.text(Pos2::new(x, y), Align2::LEFT_TOP, text, font.clone(), color);
    };
    let pad = 12. * scale;
    let separator = card.left() + card.width() * 0.50;
    let cap = card.top() + pad;
    label(card.left() + pad, cap, "GROUND TRACK", C_TEXT);
    label(separator + pad, cap, "ALTITUDE  /  REL", C_TEXT);
    painter.line_segment(
        [
            Pos2::new(separator, cap),
            Pos2::new(separator, card.bottom() - pad),
        ],
        Stroke::new(1., C_BAND_EDGE),
    );

    let map_rect = Rect::from_min_max(
        Pos2::new(card.left() + pad, cap + 24. * scale),
        Pos2::new(separator - pad, card.bottom() - pad),
    );
    let plot_rect = Rect::from_min_max(
        Pos2::new(separator + pad, cap + 46. * scale),
        Pos2::new(card.right() - pad, card.bottom() - 26. * scale),
    );
    let samples = || map.history.iter().copied().chain(std::iter::once(current));
    let (mut n0, mut n1, mut e0, mut e1, mut h0, mut h1) =
        (0_f32, 0_f32, 0_f32, 0_f32, 0_f32, 10_f32);
    for p in samples() {
        n0 = n0.min(p.north);
        n1 = n1.max(p.north);
        e0 = e0.min(p.east);
        e1 = e1.max(p.east);
        h0 = h0.min(p.altitude);
        h1 = h1.max(p.altitude);
    }
    let pixels_per_m = ((map_rect.width() - 24. * scale) / (e1 - e0).max(30.))
        .min((map_rect.height() - 24. * scale) / (n1 - n0).max(30.));
    let project = |n, e| {
        map_rect.center() + Vec2::new(e - (e0 + e1) * 0.5, (n0 + n1) * 0.5 - n) * pixels_per_m
    };
    let map_ink = painter.with_clip_rect(map_rect);
    map_ink.rect_filled(map_rect, 3., Color32::from_rgb(13, 27, 39));
    let raw_step = 25. * scale / pixels_per_m;
    let unit = 10_f32.powf(raw_step.log10().floor());
    let step = [1., 2., 5., 10.]
        .into_iter()
        .find(|k| unit * k >= raw_step)
        .unwrap_or(10.)
        * unit;
    let grid_origin = project(0., 0.);
    let grid_step = step * pixels_per_m;
    for (start, edge, origin, vertical) in [
        (map_rect.left(), map_rect.right(), grid_origin.x, true),
        (map_rect.top(), map_rect.bottom(), grid_origin.y, false),
    ] {
        let mut pos = start + (origin - start).rem_euclid(grid_step);
        while pos < edge {
            let line = if vertical {
                [
                    Pos2::new(pos, map_rect.top()),
                    Pos2::new(pos, map_rect.bottom()),
                ]
            } else {
                [
                    Pos2::new(map_rect.left(), pos),
                    Pos2::new(map_rect.right(), pos),
                ]
            };
            map_ink.line_segment(line, Stroke::new(1., GRID));
            pos += grid_step;
        }
    }
    map_ink.add(egui::Shape::line(
        samples().map(|p| project(p.north, p.east)).collect(),
        Stroke::new(1.8 * scale, ACCENT),
    ));
    map_ink.circle_stroke(grid_origin, 3.5 * scale, Stroke::new(1.3, C_DIM));
    let point = project(current.north, current.east);
    let yaw = snap.map_or(0., |s| quat_to_euler(s.quat).2 as f32);
    let yaw = if yaw.is_finite() { yaw } else { 0. };
    let direction = Vec2::new(yaw.sin(), -yaw.cos()) * scale;
    let side = Vec2::new(-direction.y, direction.x);
    map_ink.add(egui::Shape::convex_polygon(
        vec![
            point + direction * 8.,
            point - direction * 5. + side * 4.,
            point - direction * 5. - side * 4.,
        ],
        C_TEXT,
        Stroke::new(1., Color32::BLACK),
    ));
    map_ink.text(
        map_rect.left_top() + Vec2::splat(5. * scale),
        Align2::LEFT_TOP,
        "N ↑",
        small.clone(),
        C_DIM,
    );
    map_ink.text(
        map_rect.right_bottom() - Vec2::splat(4. * scale),
        Align2::RIGHT_BOTTOM,
        format!("{step:.0} m / grid"),
        small.clone(),
        C_DIM,
    );

    label(
        plot_rect.left(),
        cap + 23. * scale,
        &format!("{:.1} m", current.altitude),
        ACCENT,
    );
    painter.rect_filled(plot_rect, 3., Color32::from_rgb(13, 27, 39));
    let first = map.history.front().map_or(current.time, |p| p.time);
    let time_span = (current.time - first).max(1.);
    let t0 = current.time - time_span;
    let altitude_padding = (h1 - h0) * 0.06;
    let low = h0 - altitude_padding;
    let high = h1 + altitude_padding;
    for fraction in [0., 0.5, 1.] {
        let y = egui::lerp(plot_rect.y_range(), fraction);
        painter.line_segment(
            [
                Pos2::new(plot_rect.left(), y),
                Pos2::new(plot_rect.right(), y),
            ],
            Stroke::new(1., GRID),
        );
    }
    for (pos, align, altitude) in [
        (
            plot_rect.left_top() + Vec2::splat(4. * scale),
            Align2::LEFT_TOP,
            high,
        ),
        (
            plot_rect.left_bottom() + Vec2::new(4., -4.) * scale,
            Align2::LEFT_BOTTOM,
            low,
        ),
    ] {
        painter.text(pos, align, format!("{altitude:.1} m"), small.clone(), C_DIM);
    }
    let altitude_point = |p: Sample| {
        Pos2::new(
            plot_rect.left() + ((p.time - t0) / time_span) as f32 * plot_rect.width(),
            plot_rect.bottom() - (p.altitude - low) / (high - low) * plot_rect.height(),
        )
    };
    let plot_ink = painter.with_clip_rect(plot_rect);
    plot_ink.add(egui::Shape::line(
        samples().map(altitude_point).collect(),
        Stroke::new(1.8 * scale, ACCENT),
    ));
    plot_ink.circle_filled(altitude_point(current), 2.8 * scale, ACCENT);
    for (x, align, text) in [
        (
            plot_rect.left(),
            Align2::LEFT_TOP,
            format!("-{time_span:.0} s"),
        ),
        (plot_rect.right(), Align2::RIGHT_TOP, "NOW".into()),
    ] {
        painter.text(
            Pos2::new(x, plot_rect.bottom() + 4. * scale),
            align,
            text,
            small.clone(),
            C_DIM,
        );
    }
}

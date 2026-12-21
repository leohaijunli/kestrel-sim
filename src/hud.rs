//! Professional flight HUD (X-Plane / glass-cockpit style) drawn with egui.
//!
//! Layout: central circular attitude indicator (sky/ground, pitch ladder, roll
//! scale, aircraft symbol), speed/V-S/throttle panel on the left, altitude and
//! heading panel on the right, autopilot mode + arming status bar on top and a
//! position/time strip at the bottom. Colours follow the standard glass cockpit
//! palette: green-white digits, translucent neutral dark-grey bands, blue sky /
//! brown ground.
//!
//! The 3D flight-path trail is bevy-rendered (not egui); its spawn/toggle/age
//! systems live here as well.

use bevy::asset::RenderAssetUsages;
use bevy::camera::visibility::RenderLayers;
use bevy::light::NotShadowCaster;
use bevy::prelude::*;
use bevy::render::mesh::PrimitiveTopology;
use bevy_egui::{egui, EguiContexts};
use egui::{Align2, Color32, FontId, Pos2, Rect, Stroke, StrokeKind, Vec2};

use kestrel_sim::main_types::SimResource;
use kestrel_sim::math::quat_to_euler;

/// Faceted octahedral "diamond" used for the flight-path beads and (squashed)
/// for their ground projections. Non-indexed so `compute_normals` keeps crisp
/// per-face normals: the lit facets give each bead a solid 3D read.
fn diamond_mesh(half_w: f32, half_h: f32) -> Mesh {
    let top = [0.0, half_h, 0.0];
    let bottom = [0.0, -half_h, 0.0];
    let px = [half_w, 0.0, 0.0];
    let nx = [-half_w, 0.0, 0.0];
    let pz = [0.0, 0.0, half_w];
    let nz = [0.0, 0.0, -half_w];
    let tris = [
        [top, pz, px],
        [top, px, nz],
        [top, nz, nx],
        [top, nx, pz],
        [bottom, px, pz],
        [bottom, nz, px],
        [bottom, nx, nz],
        [bottom, pz, nx],
    ];
    let mut positions = Vec::with_capacity(24);
    for t in tris {
        positions.extend_from_slice(&t);
    }
    let mut mesh = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default());
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.compute_normals(); // non-indexed -> flat face normals
    mesh
}

/// Toggle for the 3D flight-path trail (key `T`).
#[derive(Resource, Default)]
pub struct TrailEnabled(pub bool);

/// Heightmap handle used to project the trail onto the real terrain.
#[derive(Resource)]
pub struct TrailGround {
    pub height: Handle<Image>,
}

/// Marks every entity belonging to one trail point (airborne bead, ground
/// projection, optional drop post) with the point's monotonic sequence number.
#[derive(Component)]
pub struct TrailSeq(pub u64);

/// Airborne bead, re-materialised as it ages from head to tail.
#[derive(Component)]
pub struct TrailMarker {
    pub seq: u64,
    pub band: u8,
}

/// Render layer carrying every trail entity (beads, ground projections,
/// drop posts). Only the main orbit camera listens on this layer (see
/// `main.rs`), so the aircraft nose camera — which stays on layer 0 — never
/// sees the artificial flight-path track or its ground projection.
pub const TRAIL_RENDER_LAYER: usize = 1;

/// Spacing between trail markers and the retained trail length (metres).
const TRAIL_SPACING_M: f32 = 0.5;
const MAX_TRAIL_POINTS: usize = 1500;
/// Age bands counted from the newest point: bright head (~7 m), amber mid
/// (~300 m), dim orange tail.
const TRAIL_HEAD_POINTS: u64 = 14;
const TRAIL_MID_POINTS: u64 = 600;
/// One vertical drop post every N points (6 x 0.5 m = 3 m spacing).
const TRAIL_POST_EVERY: u64 = 6;
/// Marker size per age band (head, mid, tail).
const TRAIL_BAND_SCALE: [Vec3; 3] = [
    Vec3::new(1.0, 1.0, 1.0),
    Vec3::new(0.82, 0.88, 0.82),
    Vec3::new(0.66, 0.75, 0.66),
];

/// Remembers the last trail point so markers are spawned by distance rather
/// than once per rendered frame (frame-rate independent), plus the next
/// sequence number used for ageing.
#[derive(Resource, Default)]
pub struct TrailTracker {
    last: Option<Vec3>,
    next_seq: u64,
}

/// Shared meshes/materials for every trail entity.
#[derive(Resource)]
pub struct TrailVisuals {
    diamond: Handle<Mesh>,
    marker_mats: [Handle<StandardMaterial>; 3],
    post_mesh: Handle<Mesh>,
    post_mat: Handle<StandardMaterial>,
    ground_mat: Handle<StandardMaterial>,
}

/// Create the shared trail visuals once at startup.
pub fn setup_hud(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    // Lit, emissive beads: sun-lit facets vary in brightness across the
    // octahedron, which is the main "solid 3D" cue. Three age bands keep the
    // head hot white-gold, the middle amber and the oldest tail dim orange.
    let marker_mats = [
        materials.add(StandardMaterial {
            base_color: Color::srgb(1.0, 0.95, 0.78),
            emissive: LinearRgba::rgb(1.6, 1.15, 0.45),
            perceptual_roughness: 0.32,
            ..default()
        }),
        materials.add(StandardMaterial {
            base_color: Color::srgb(1.0, 0.72, 0.22),
            emissive: LinearRgba::rgb(0.95, 0.48, 0.07),
            perceptual_roughness: 0.38,
            ..default()
        }),
        materials.add(StandardMaterial {
            base_color: Color::srgb(0.86, 0.38, 0.14),
            emissive: LinearRgba::rgb(0.38, 0.13, 0.025),
            perceptual_roughness: 0.45,
            ..default()
        }),
    ];
    commands.insert_resource(TrailVisuals {
        diamond: meshes.add(diamond_mesh(0.17, 0.275)),
        marker_mats,
        post_mesh: meshes.add(Cuboid::new(1.0, 1.0, 1.0)),
        // Thin translucent amber columns dropping from the path to the ground.
        post_mat: materials.add(StandardMaterial {
            base_color: Color::srgba(1.0, 0.68, 0.22, 0.55),
            emissive: LinearRgba::rgb(0.7, 0.4, 0.08),
            unlit: true,
            alpha_mode: AlphaMode::Blend,
            ..default()
        }),
        // Dark flat diamonds projected on the terrain: a fake "shadow track"
        // that shows where the flight path sits relative to the ground.
        ground_mat: materials.add(StandardMaterial {
            base_color: Color::srgba(0.02, 0.025, 0.035, 0.62),
            unlit: true,
            alpha_mode: AlphaMode::Blend,
            ..default()
        }),
    });
}

// ---------------------------------------------------------------------------
// HUD palette and geometry helpers (all sizes in egui points).
// ---------------------------------------------------------------------------

const C_TEXT: Color32 = Color32::from_rgb(150, 242, 180);
const C_DIM: Color32 = Color32::from_rgb(168, 198, 214);
const C_GOLD: Color32 = Color32::from_rgb(246, 198, 84);
const C_WHITE: Color32 = Color32::from_rgb(245, 248, 250);
const C_BAND: Color32 = Color32::from_rgba_premultiplied(18, 22, 28, 158);
const C_BAND_EDGE: Color32 = Color32::from_rgba_premultiplied(255, 255, 255, 22);
const C_SKY: Color32 = Color32::from_rgb(56, 143, 230);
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
    let bezel = 10.0_f32.min(r * 0.12);
    // Dark bezel behind the sphere.
    painter.circle_filled(center, r + bezel, Color32::from_rgba_premultiplied(12, 15, 20, 175));

    // Sky fills the whole sphere first.
    painter.circle_filled(center, r, C_SKY);

    // Pitch mapping: positive pitch (nose up) pushes the horizon down.
    let px_per_deg = r / 50.0;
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
        painter.add(egui::Shape::convex_polygon(
            pts,
            C_GROUND,
            Stroke::NONE,
        ));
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

    // Pitch ladder: ±10° … ±50°.
    let tick_font = FontId::monospace((r * 0.095).max(9.0));
    for k in [-5, -4, -3, -2, -1, 1, 2, 3, 4, 5] {
        let deg = k as f32 * 10.0;
        let v = (pitch_deg - deg) * px_per_deg;
        if v.abs() >= r - 2.0 {
            continue;
        }
        let chord = (r * r - v * v).max(0.0).sqrt() - 3.0;
        let half_w = (r * 0.25).min(chord);
        let gap = r * 0.07;
        if half_w <= gap + 2.0 {
            continue;
        }
        let stroke = Stroke::new(
            (r * 0.016).max(1.2),
            Color32::from_rgba_unmultiplied(255, 255, 255, 225),
        );
        for (u1, u2) in [(-half_w, -gap), (gap, half_w)] {
            painter.line_segment(
                [
                    roll_point(center, u1, v, roll),
                    roll_point(center, u2, v, roll),
                ],
                stroke,
            );
        }
        let label_u = (half_w + r * 0.10).min(chord - 6.0);
        if label_u > half_w + 1.0 && deg.abs() <= 30.0 {
            let p = roll_point(center, label_u, v, roll);
            painter.text(
                p,
                Align2::LEFT_CENTER,
                format!("{}", deg.abs() as i32),
                tick_font.clone(),
                Color32::from_rgba_unmultiplied(255, 255, 255, 205),
            );
        }
    }

    // Roll scale on the bezel (fixed) and roll pointer (moving with aircraft).
    let roll_ticks: [f32; 11] = [-60.0, -45.0, -30.0, -20.0, -10.0, 0.0, 10.0, 20.0, 30.0, 45.0, 60.0];
    for a_deg in roll_ticks {
        let a = a_deg.to_radians();
        let (sa, ca) = a.sin_cos();
        let long = a_deg.abs() == 0.0 || a_deg.abs() == 30.0 || a_deg.abs() == 60.0;
        let inner = r + bezel * 0.20;
        let outer = r + bezel * if long { 0.95 } else { 0.65 };
        let p1 = Pos2::new(center.x + sa * inner, center.y - ca * inner);
        let p2 = Pos2::new(center.x + sa * outer, center.y - ca * outer);
        painter.line_segment(
            [p1, p2],
            Stroke::new(if long { 2.0 } else { 1.4 }, Color32::from_rgba_unmultiplied(235, 242, 248, 230)),
        );
    }
    let roll_deg = (roll.to_degrees() as f32).clamp(-60.0, 60.0);
    let a = roll_deg.to_radians();
    let (sa, ca) = a.sin_cos();
    let base_r = r + bezel * 0.92;
    let tip_r = r + bezel * 0.25;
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
        Stroke::new((r * 0.022).max(2.0), Color32::from_rgba_unmultiplied(235, 242, 250, 235)),
    );

    // Fixed aircraft symbol: two wings + centre dot (with dark outline).
    let wing_in = r * 0.13;
    let wing_out = r * 0.48;
    let wing_y = center.y + r * 0.02;
    let outline = Stroke::new((r * 0.065).max(5.0), Color32::from_rgba_unmultiplied(0, 0, 0, 150));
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
    painter.circle_filled(center + Vec2::new(0.0, r * 0.02), r * 0.075, Color32::from_rgba_unmultiplied(0, 0, 0, 170));
    painter.circle_filled(center + Vec2::new(0.0, r * 0.02), r * 0.05, C_GOLD);

    let _ = heading_deg; // heading is shown on the right panel
}

/// One labelled readout row inside a side panel.
fn draw_row(
    painter: &egui::Painter,
    label_pos: Pos2,
    value_pos: Pos2,
    label: &str,
    value: &str,
    value_color: Color32,
    s: f32,
) {
    painter.text(
        label_pos,
        Align2::LEFT_CENTER,
        label,
        FontId::monospace(12.0 * s),
        C_DIM,
    );
    painter.text(
        value_pos,
        Align2::RIGHT_CENTER,
        value,
        FontId::monospace(19.0 * s),
        value_color,
    );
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
    painter.rect(
        r,
        4.0 * s,
        bg,
        Stroke::new(1.0, edge),
        StrokeKind::Inside,
    );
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
    let motors = snap.map(|s| s.motors).unwrap_or([0.0; 4]);
    let t_sec = snap.map(|s| s.t_sec).unwrap_or(0.0);
    let speed_h = (vel_ned[0] * vel_ned[0] + vel_ned[1] * vel_ned[1]).sqrt();
    let vs = -vel_ned[2];
    let alt = -pos_ned[2];
    let hdg = yaw.to_degrees().rem_euclid(360.0);
    // Round to whole degrees first, then wrap so 359.6 displays as 0 (never 360).
    let hdg_deg = ((hdg + 0.5).floor() as i32).rem_euclid(360);
    let thr_pct = (motors.iter().sum::<f32>() / 4.0) * 100.0;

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
    let bot_bar = Rect::from_min_max(
        Pos2::new(rect.left(), rect.bottom() - bot_h),
        rect.max,
    );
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
        Some(s) if s.has_autopilot => {
            let armed = if s.armed { "ARMED" } else { "DISARMED" };
            (
                format!("KESTREL  {}  |  {}", s.mode, armed),
                if s.armed { C_TEXT } else { C_GOLD },
            )
        }
        Some(_) => ("KESTREL  HIL  |  EXTERNAL".to_string(), C_DIM),
        None => ("KESTREL  NO SIM".to_string(), C_DIM),
    };
    let close_rect = close_button_rect(rect, s);
    let track_font = 15.0 * s;
    let track_x = close_rect.left() - 12.0 * s;
    let track_w = 8.0 * track_font * 0.62;
    let cluster_left = track_x - track_w;
    let avail_half = (cluster_left - 10.0 * s - rect.center().x).max(40.0);
    let mode_chars = top_text.chars().count() as f32;
    let mode_size =
        (18.0 * s).min(2.0 * avail_half / (mode_chars.max(1.0) * 0.62));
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
        C_GOLD,
    );
    draw_close_button(painter, close_rect, s, close_hover);

    // ----- Attitude instrument: bottom-right corner -----
    // Parked in the bottom-right corner so the opaque sphere never covers the
    // aircraft (which the camera keeps at screen centre). Its bounding box
    // leaves room between the side panels (top) and the bottom strip.
    let r = (h * 0.135).clamp(56.0, 150.0);
    let bezel = 10.0_f32.min(r * 0.12);
    let center = Pos2::new(
        rect.right() - 18.0 * s - (r + bezel),
        bot_bar.top() - 16.0 * s - (r + bezel),
    );
    draw_attitude(painter, center, r, roll, pitch, hdg);

    // Numeric pitch / roll readout directly above the attitude sphere.
    let readout_y = center.y - r - bezel - 12.0 * s;
    let readout_font = FontId::monospace(13.0 * s);
    painter.text(
        Pos2::new(center.x - 6.0 * s, readout_y),
        Align2::RIGHT_CENTER,
        format!("PITCH {:+.1} deg", pitch.to_degrees()),
        readout_font.clone(),
        C_TEXT,
    );
    painter.text(
        Pos2::new(center.x + 6.0 * s, readout_y),
        Align2::LEFT_CENTER,
        format!("ROLL {:+.1} deg", roll.to_degrees()),
        readout_font,
        C_TEXT,
    );

    // ----- Side panels: speed / V-S / throttle, altitude / heading -----
    let panel_w = 178.0 * s;
    let panel_h = 138.0 * s;
    let margin = 14.0 * s;
    let panel_top = rect.top() + top_h + 16.0 * s;
    let left_rect = Rect::from_min_size(
        Pos2::new(rect.left() + margin, panel_top),
        Vec2::new(panel_w, panel_h),
    );
    let right_rect = Rect::from_min_size(
        Pos2::new(rect.right() - margin - panel_w, panel_top),
        Vec2::new(panel_w, panel_h),
    );
    panel(painter, left_rect, 8.0 * s);
    panel(painter, right_rect, 8.0 * s);

    let pad = 12.0 * s;
    let row_h = panel_h / 3.0;
    let left_label_x = left_rect.left() + pad;
    let left_value_x = left_rect.right() - pad;
    for (i, (label, value)) in [
        ("SPD", format!("{:5.1} m/s", speed_h)),
        ("V/S", format!("{:+5.1} m/s", vs)),
        ("THR", format!("{:4.0} %", thr_pct)),
    ]
    .into_iter()
    .enumerate()
    {
        let y = left_rect.top() + row_h * (i as f32 + 0.5);
        draw_row(
            painter,
            Pos2::new(left_label_x, y),
            Pos2::new(left_value_x, y),
            label,
            &value,
            C_TEXT,
            s,
        );
    }

    let right_label_x = right_rect.left() + pad;
    let right_value_x = right_rect.right() - pad;
    for (i, (label, value)) in [
        ("ALT", format!("{:5.1} m", alt)),
        ("HDG", format!("{:3} deg", hdg_deg)),
    ]
    .into_iter()
    .enumerate()
    {
        let y = right_rect.top() + panel_h * (0.30 + 0.40 * i as f32);
        draw_row(
            painter,
            Pos2::new(right_label_x, y),
            Pos2::new(right_value_x, y),
            label,
            &value,
            C_TEXT,
            s,
        );
    }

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
        Color32::from_rgb(190, 222, 212),
    );
}

/// Egui pass: draw the HUD from the latest simulation snapshot.
pub fn draw_hud(
    mut contexts: EguiContexts,
    res: Option<Res<SimResource>>,
    trail: Res<TrailEnabled>,
    mut exit: MessageWriter<AppExit>,
) {
    let Ok(ctx) = contexts.ctx_mut() else {
        return;
    };
    let screen = ctx.content_rect();
    let s = hud_scale(screen.width(), screen.height());
    let snap = res.and_then(|r| r.snapshots.lock().unwrap().first().copied());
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
            draw_hud_inner(&painter, rect, snap, trail.0, close_hover);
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

/// Age the trail: drop points older than the retained window and re-grade the
/// airborne beads into the head / mid / tail material and size bands.
pub fn age_trail(
    mut commands: Commands,
    tracker: Res<TrailTracker>,
    entities: Query<(Entity, &TrailSeq)>,
    mut markers: Query<(
        &mut TrailMarker,
        &mut MeshMaterial3d<StandardMaterial>,
        &mut Transform,
    )>,
    visuals: Option<Res<TrailVisuals>>,
) {
    let max_seq = tracker.next_seq;
    if max_seq == 0 {
        return;
    }
    let cutoff = max_seq.saturating_sub(MAX_TRAIL_POINTS as u64);
    if cutoff > 0 {
        for (entity, seq) in &entities {
            if seq.0 < cutoff {
                commands.entity(entity).despawn();
            }
        }
    }
    let Some(visuals) = visuals else {
        return;
    };
    for (mut marker, mut material, mut transform) in &mut markers {
        let age = max_seq.saturating_sub(marker.seq + 1);
        let band = if age < TRAIL_HEAD_POINTS {
            0
        } else if age < TRAIL_MID_POINTS {
            1
        } else {
            2
        } as u8;
        if marker.band != band {
            marker.band = band;
            material.0 = visuals.marker_mats[band as usize].clone();
            transform.scale = TRAIL_BAND_SCALE[band as usize];
        }
    }
}

/// Append the current aircraft position to the trail. Each point spawns three
/// depth cues: a lit airborne diamond, a dark flat diamond on the terrain
/// right below it, and (every few points) a vertical drop post joining both.
/// None of them cast real shadows - the ground diamonds are the deliberate
/// shadow-like projection, and `NotShadowCaster` keeps the sun shadow map of
/// the terrain clean.
pub fn append_trail_point(
    trail_enabled: Res<TrailEnabled>,
    res: Option<Res<SimResource>>,
    mut tracker: ResMut<TrailTracker>,
    visuals: Option<Res<TrailVisuals>>,
    ground: Option<Res<TrailGround>>,
    spec: Option<Res<crate::terrain::TerrainSpec>>,
    images: Res<Assets<Image>>,
    mut commands: Commands,
) {
    if !trail_enabled.0 {
        return;
    }
    let (Some(res), Some(visuals)) = (res, visuals) else {
        return;
    };
    let Some(snap) = res.snapshots.lock().unwrap().first().copied() else {
        return;
    };
    let pos = kestrel_sim::main_types::ned_to_world(snap.pos_ned);
    if let Some(last) = tracker.last {
        if last.distance(pos) < TRAIL_SPACING_M {
            return;
        }
    }
    tracker.last = Some(pos);
    let seq = tracker.next_seq;
    tracker.next_seq += 1;

    // Terrain height directly below this point (pad flattening included).
    let ground_y = ground
        .as_ref()
        .and_then(|g| images.get(&g.height))
        .map(|img| crate::terrain::ground_height_at(
            img,
            spec.as_deref().unwrap_or(&crate::terrain::TerrainSpec::default()),
            pos.x,
            pos.z,
        ))
        .unwrap_or(0.0);

    // 1. Airborne bead: starts in the hot head band (age_trail re-grades it).
    commands.spawn((
        Mesh3d(visuals.diamond.clone()),
        MeshMaterial3d(visuals.marker_mats[0].clone()),
        Transform::from_translation(pos).with_scale(TRAIL_BAND_SCALE[0]),
        RenderLayers::layer(TRAIL_RENDER_LAYER),
        NotShadowCaster,
        TrailSeq(seq),
        TrailMarker { seq, band: 0 },
    ));

    // 2. Ground projection: squashed diamond just above the terrain.
    commands.spawn((
        Mesh3d(visuals.diamond.clone()),
        MeshMaterial3d(visuals.ground_mat.clone()),
        Transform::from_translation(Vec3::new(pos.x, ground_y + 0.07, pos.z))
            .with_scale(Vec3::new(1.25, 0.07, 1.25)),
        RenderLayers::layer(TRAIL_RENDER_LAYER),
        NotShadowCaster,
        TrailSeq(seq),
    ));

    // 3. Vertical drop post every 3 m: ties the airborne path to its ground
    //    track so altitude and parallax read immediately as 3D.
    if seq % TRAIL_POST_EVERY == 0 {
        let height = pos.y - ground_y;
        if height > 0.4 {
            commands.spawn((
                Mesh3d(visuals.post_mesh.clone()),
                MeshMaterial3d(visuals.post_mat.clone()),
                Transform::from_translation(Vec3::new(pos.x, ground_y + height * 0.5, pos.z))
                    .with_scale(Vec3::new(0.05, height, 0.05)),
                RenderLayers::layer(TRAIL_RENDER_LAYER),
                NotShadowCaster,
                TrailSeq(seq),
            ));
        }
    }
}

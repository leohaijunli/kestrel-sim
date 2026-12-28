//! Time-based external cameras, shared by playback and capture.
use super::VehicleSnapshot;
use bevy::prelude::*;
use kestrel_sim::config::{CameraConfig, SHOTS};

#[derive(Resource)]
pub struct Settings(pub CameraConfig);

pub const KEYS: [KeyCode; 10] = [
    KeyCode::F1,
    KeyCode::F2,
    KeyCode::F3,
    KeyCode::F4,
    KeyCode::F5,
    KeyCode::F6,
    KeyCode::F7,
    KeyCode::F8,
    KeyCode::F9,
    KeyCode::F10,
];

pub fn pose(
    cfg: &CameraConfig,
    mode: &str,
    s: &VehicleSnapshot,
    focus: Vec3,
    distance: f32,
) -> Transform {
    let t = s.t_sec;
    let mode = if mode == "auto" {
        SHOTS[(t / 8.).floor() as usize % 6]
    } else {
        mode
    };
    if mode == "fixed" || mode == "locked" {
        let pos = Vec3::new(cfg.east_m, cfg.height_m, -cfg.north_m);
        let (a, b) = (cfg.heading_deg.to_radians(), cfg.pitch_deg.to_radians());
        let lens = Vec3::new(a.sin() * b.cos(), -b.sin(), -a.cos() * b.cos());
        let dir = if mode == "fixed" {
            (focus - pos).try_normalize().unwrap_or(lens)
        } else {
            lens
        };
        return Transform::from_translation(pos).looking_to(
            dir,
            if dir.y.abs() > 0.99999 {
                Vec3::NEG_Z
            } else {
                Vec3::Y
            },
        );
    }
    if mode == "top" {
        return Transform::from_translation(focus + Vec3::Y * (distance * 2.4).min(6000.))
            .looking_at(focus, Vec3::NEG_Z);
    }
    let (az, el, scale): (f32, f32, f32) = match mode {
        "front" => (150., 12., 0.86),
        "side" => (-90., 6., 0.9),
        "high" => (-43., 42., 1.65),
        "orbit" => (
            (t % cfg.orbit_period_s as f64) as f32 * 360. / cfg.orbit_period_s,
            19.,
            1.15,
        ),
        "follow" => (cfg.azimuth_deg, cfg.elevation_deg, 1.),
        _ => (14., 8., 1.),
    };
    let heading = kestrel_sim::math::quat_to_euler(s.quat).2 as f32;
    let a = az.to_radians() - if mode == "orbit" { 0. } else { heading };
    let b = el.to_radians();
    let dir = Vec3::new(a.sin() * b.cos(), b.sin(), a.cos() * b.cos());
    Transform::from_translation(focus + dir * (distance * scale).clamp(1.3, 6000.))
        .looking_at(focus, Vec3::Y)
}

/// Frame roughly three vertical metres at the subject. Limit telephoto zoom
/// to avoid tiny angular noise filling the screen during distant fly-bys.
pub fn vertical_fov(lens: &CameraConfig, mode: &str, range: f32) -> f32 {
    let wide = lens.fov_deg.to_radians();
    if lens.auto_frame && mode == "fixed" {
        (2. * 1.5_f32.atan2(range.max(0.01))).clamp(1.25_f32.to_radians(), wide)
    } else {
        wide
    }
}
#[test]
fn telephoto_is_limited_to_tracking_and_does_not_change_wide_limit() {
    let lens = CameraConfig {
        auto_frame: true,
        ..Default::default()
    };
    let f = |mode, d| vertical_fov(&lens, mode, d).to_degrees();
    assert!((f("fixed", 60.) - 2.864).abs() < 0.01);
    assert!((f("fixed", 1.) - 34.).abs() < 0.01);
    assert!((f("locked", 60.) - 34.).abs() < 0.01);
    assert!((f("fixed", 1000.) - 1.25).abs() < 0.01);
}

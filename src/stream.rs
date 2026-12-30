//! One bounded asynchronous imagery request, disk cache, and one resident patch.
use crate::{
    field::Ground,
    survey::{Boundary, Display},
};
use bevy::prelude::*;
use std::{
    thread::JoinHandle,
    time::{Duration, Instant},
};

#[derive(Default)]
pub struct Loader {
    pending: Option<(IVec2, JoinHandle<Option<Image>>)>,
    failed: Option<(IVec2, Instant)>,
}

fn target(p: Vec2, static_inset: bool, loaded: Option<IVec2>) -> Option<IVec2> {
    if !p.is_finite() || p.abs().max_element() >= 1500. {
        return None;
    }
    if static_inset && (p - Vec2::new(600., 90.)).abs().max_element() < 290. {
        return None;
    }
    if loaded.is_some_and(|v| (p - v.as_vec2()).abs().max_element() < 128.) {
        return None;
    }
    Some((p / 200.).round().as_ivec2() * 200)
}

fn fetch(p: IVec2) -> Option<Image> {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
    let file = root.join(format!("assets/_cache/saanich19_{}_{}.jpg", p.x, p.y));
    if !file.is_file() {
        let python = std::env::var_os("FLIGHT_SIM_PYTHON").unwrap_or_else(|| {
            if cfg!(windows) {
                "python".into()
            } else {
                "python3".into()
            }
        });
        let status = std::process::Command::new(python)
            .arg(root.join("tools/stream_patch.py"))
            .args([p.x.to_string(), p.y.to_string()])
            .status()
            .ok()?;
        if !status.success() {
            return None;
        }
    }
    let rgb = image::open(file).ok()?.into_rgba8();
    if rgb.dimensions() != (2048, 2048) {
        return None;
    }
    Some(crate::field::repeat_image(rgb, true))
}

pub fn update(
    mut state: ResMut<Display>,
    mut job: Local<Loader>,
    camera: Query<&Transform, With<crate::OrbitCamera>>,
    walls: Query<&Boundary>,
    ground: Query<&MeshMaterial3d<Ground>>,
    mut mats: ResMut<Assets<Ground>>,
    mut images: ResMut<Assets<Image>>,
) {
    let (Ok(cam), Ok(mat)) = (camera.single(), ground.single()) else {
        return;
    };
    if walls.is_empty() {
        return;
    }
    let Some(m) = mats.get(&mat.0) else { return };
    let p = cam.translation.xz();
    let next = target(p, m.extension.orbit.is_some(), state.patch);
    if let Some((_, handle)) = &job.pending {
        if !handle.is_finished() {
            return;
        }
        let (key, handle) = job.pending.take().unwrap();
        let result = handle.join().ok().flatten();
        if !state.online || next != Some(key) {
            state.status = "idle";
            return;
        }
        if let Some(img) = result {
            let ext = &mut mats.get_mut(&mat.0).unwrap().extension;
            ext.streamed = Some(images.add(img));
            ext.patch_center = key.as_vec2();
            state.patch = Some(key);
            state.status = "ready";
            job.failed = None;
            eprintln!("Saanich Z19 resident {key}");
        } else {
            job.failed = Some((key, Instant::now()));
            state.status = "fallback";
        }
        return;
    }
    if !state.online {
        return;
    }
    if p.abs().max_element() >= 1500. {
        state.status = "outside site";
        return;
    }
    if let Some(key) = next {
        if job
            .failed
            .is_some_and(|(k, t)| k == key && t.elapsed() < Duration::from_secs(60))
        {
            return;
        }
        state.status = "loading";
        job.pending = Some((key, std::thread::spawn(move || fetch(key))));
    } else if state.status != "ready" {
        state.status = "idle";
    }
}

#[test]
fn bounded_grid_has_overlap() {
    assert_eq!(target(Vec2::new(600., 90.), true, None), None);
    assert_eq!(
        target(Vec2::new(928., 25.), true, None),
        Some(IVec2::new(1000, 0))
    );
    assert_eq!(
        target(Vec2::new(925., 25.), true, Some(IVec2::new(800, 0))),
        None
    );
    assert_eq!(
        target(Vec2::new(1450., 0.), true, None),
        Some(IVec2::new(1400, 0))
    );
    assert_eq!(target(Vec2::new(1500., 0.), true, None), None);
}

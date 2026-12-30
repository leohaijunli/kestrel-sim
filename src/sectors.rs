//! Stream surveyed 600 m sectors outside the 3 km base map.
use crate::{
    horizon::Horizon,
    survey::{Boundary, Display, Survey},
    tiles,
};
use bevy::{
    asset::RenderAssetUsages,
    prelude::*,
    render::mesh::{Indices, PrimitiveTopology},
};
use std::{
    collections::HashMap,
    thread::JoinHandle,
    time::{Duration, Instant},
};

#[derive(serde::Deserialize)]
struct Sector {
    center: [i32; 2],
    elevation: Vec<f32>,
    #[serde(flatten)]
    survey: Survey,
}
type Payload = (Survey, Mesh, Image);
#[derive(Resource, Default)]
pub struct Manager {
    active: HashMap<IVec2, Vec<Entity>>,
    pending: Option<(IVec2, JoinHandle<Option<Payload>>)>,
    failed: HashMap<IVec2, Instant>,
    pub waiting: bool,
}

fn nearby(p: Vec2) -> Vec<IVec2> {
    if !p.is_finite() || p.abs().max_element() > 4500. {
        return vec![];
    }
    let mut keys = Vec::new();
    let c = (p / 600.).round().as_ivec2() * 600;
    for x in [-600, 0, 600] {
        for z in [-600, 0, 600] {
            let key = c + IVec2::new(x, z);
            if (1800..=4200).contains(&key.abs().max_element())
                && (key.as_vec2() - p).abs().max_element() <= 740.
            {
                keys.push(key);
            }
        }
    }
    keys.sort_by_key(|k| (k.as_vec2() - p).length_squared() as i32);
    keys
}

fn surface(key: IVec2, y: &[f32]) -> Mesh {
    let mut pts = Vec::new();
    let mut uv = Vec::new();
    let mut idx = Vec::<u32>::new();
    for j in 0..=150u32 {
        for i in 0..=150u32 {
            let k = j * 151 + i;
            pts.push([
                (key.x - 300 + i as i32 * 4) as f32,
                y[k as usize],
                (key.y - 300 + j as i32 * 4) as f32,
            ]);
            uv.push([(i as f32 + 0.05) / 150.1, (j as f32 + 0.05) / 150.1]);
            if i < 150 && j < 150 {
                idx.extend([k, k + 151, k + 1, k + 1, k + 151, k + 152]);
            }
        }
    }
    // Vertical skirts close the step down to the coarse horizon DEM.
    for (start, step) in [(0, 1), (22650, 1), (0, 151), (150, 151)] {
        for i in 0..150 {
            let a = start + i * step;
            let b = a + step;
            let k = pts.len() as u32;
            for n in [a, b] {
                let mut v = pts[n as usize];
                for dy in [0., -80.] {
                    v[1] += dy;
                    pts.push(v);
                    uv.push(uv[n as usize]);
                }
            }
            idx.extend([k, k + 1, k + 2, k + 2, k + 1, k + 3]);
        }
    }
    let mut mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    );
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, pts);
    mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, uv);
    mesh.insert_indices(Indices::U32(idx));
    mesh.compute_normals();
    mesh
}

fn load(key: IVec2) -> Option<Payload> {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
    let dir = root.join(format!("assets/_cache/sector1/{}_{}", key.x, key.y));
    let high = dir.join("rgb19.jpg");
    let upgrade = std::env::var("KESTREL_SECTOR_Z19").as_deref() == Ok("1");
    if !dir.is_dir() || (upgrade && !high.is_file()) {
        eprintln!("sector fetch {key}");
        let python = std::env::var_os("FLIGHT_SIM_PYTHON").unwrap_or_else(|| {
            if cfg!(windows) {
                "python".into()
            } else {
                "python3".into()
            }
        });
        let result = std::process::Command::new(python)
            .arg(root.join("tools/stream_sector.py"))
            .args([key.x.to_string(), key.y.to_string()])
            .status();
        if !result.is_ok_and(|s| s.success()) && !dir.is_dir() {
            return None;
        }
    } else {
        eprintln!("sector cache {key}");
    }
    let s: Sector = serde_json::from_slice(&std::fs::read(dir.join("survey.json")).ok()?).ok()?;
    if s.center != key.to_array()
        || s.elevation.len() != 151 * 151
        || s.survey.lat_deg != 48.55614
        || s.survey.lon_deg != -123.38194
    {
        return None;
    }
    let photo = |p, n| {
        image::open(p)
            .ok()
            .filter(|im| im.width() == n && im.height() == n)
    };
    let img = photo(high, 4096)
        .or_else(|| photo(dir.join("rgb.jpg"), 2048))?
        .into_rgba8();
    eprintln!("sector imagery {key} {} px", img.width());
    Some((
        s.survey,
        surface(key, &s.elevation),
        crate::field::repeat_image(img, true),
    ))
}

pub fn update(
    mut commands: Commands,
    mut job: ResMut<Manager>,
    mut display: ResMut<Display>,
    cameras: Query<&Transform, With<crate::OrbitCamera>>,
    walls: Query<&Boundary>,
    trees: Query<&tiles::Tree>,
    assets: Res<AssetServer>,
    mut meshes: ResMut<Assets<Mesh>>,
    finishes: Res<crate::survey::Finishes>,
    mut images: ResMut<Assets<Image>>,
    mut horizons: ResMut<Assets<Horizon>>,
    mut grounds: ResMut<Assets<crate::field::Ground>>,
) {
    job.waiting = false;
    let Ok(cam) = cameras.single() else { return };
    if walls.is_empty() || horizons.is_empty() {
        return;
    }
    let keys = nearby(cam.translation.xz());
    let mut changed = false;
    if display.online {
        job.active.retain(|k, ids| {
            if keys.contains(k) {
                return true;
            }
            for &id in ids.iter() {
                if let Ok(tree) = trees.get(id) {
                    for &child in &tree.active {
                        commands.entity(child).despawn();
                    }
                }
                commands.entity(id).despawn();
            }
            changed = true;
            false
        });
    }
    if job.pending.as_ref().is_some_and(|(_, h)| h.is_finished()) {
        let (key, h) = job.pending.take().unwrap();
        if display.online && keys.contains(&key) {
            if let Some((s, mesh, image)) = h.join().ok().flatten() {
                let mut ids = s.houses(&mut commands, &mut meshes, &finishes);
                eprintln!(
                    "sector resident {key} trees={} building_batches={}",
                    s.trees.len(),
                    ids.len()
                );
                let mut stands = Vec::new();
                tiles::extend(&mut stands, &s);
                ids.extend(tiles::plant(
                    stands,
                    &mut commands,
                    &assets,
                    &mut meshes,
                    None,
                ));
                let mat = horizons.add(Horizon {
                    base: StandardMaterial {
                        double_sided: true,
                        cull_mode: None,
                        perceptual_roughness: 0.95,
                        ..default()
                    },
                    extension: crate::horizon::Relief::sector(images.add(image), key.as_vec2()),
                });
                ids.push(
                    commands
                        .spawn((
                            Mesh3d(meshes.add(mesh)),
                            MeshMaterial3d(mat),
                            bevy::light::NotShadowCaster,
                        ))
                        .id(),
                );
                job.active.insert(key, ids);
                changed = true;
            } else {
                eprintln!("sector fallback {key}");
                job.failed.insert(key, Instant::now());
            }
        }
    }
    if changed {
        let mut mask = [Vec4::ZERO; 9];
        for (v, k) in mask.iter_mut().zip(job.active.keys()) {
            *v = k.as_vec2().extend(1.).extend(0.);
        }
        for (_, m) in horizons.iter_mut() {
            m.extension.sectors = mask;
        }
        for (_, m) in grounds.iter_mut() {
            m.extension.sectors = mask;
        }
        display.sectors = job.active.len();
    }
    if !display.online {
        return;
    }
    // A slow software renderer can take more than a minute per image. Retrying
    // an unavailable sector on every capture would block the same tick forever.
    let capturing = std::env::var_os("KESTREL_FRAMES").is_some();
    job.failed.retain(|key, t| {
        (capturing && keys.contains(key)) || t.elapsed() < Duration::from_secs(60)
    });
    if job.pending.is_none() {
        if let Some(&key) = keys
            .iter()
            .find(|k| !job.active.contains_key(k) && !job.failed.contains_key(k))
        {
            eprintln!("sector request {key}");
            job.pending = Some((key, std::thread::spawn(move || load(key))));
        }
    }
    job.waiting = changed || job.pending.is_some();
    if !keys.is_empty() {
        display.status = if job.pending.is_some() {
            "loading"
        } else if keys.iter().any(|k| job.failed.contains_key(k)) {
            "partial"
        } else {
            "ready"
        };
    }
}
#[test]
fn sector_window() {
    assert!(nearby(Vec2::ZERO).is_empty());
    assert!(nearby(Vec2::new(600., -1200.)).contains(&IVec2::new(600, -1800)));
    assert_eq!(nearby(Vec2::new(520., -1790.))[0], IVec2::new(600, -1800));
    assert!(nearby(Vec2::new(4600., 0.)).is_empty());
    for x in (0..4500).step_by(75) {
        let keys = nearby(Vec2::splat(x as f32));
        assert!(keys.len() <= 9 && keys.iter().all(|k| k.abs().max_element() >= 1800));
    }
}

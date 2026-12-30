//! Standalone field for python/rail.py. Local X east, Y up, Z south.
use super::{AircraftMarker, OrbitCamera, SimResource};
use bevy::{
    asset::RenderAssetUsages,
    prelude::*,
    render::mesh::{Indices, PrimitiveTopology},
};

pub fn enabled() -> bool {
    std::env::var("KESTREL_RAIL").as_deref() == Ok("1")
}

#[derive(Resource, serde::Deserialize)]
pub struct Stand {
    length_m: f32,
    elevation_deg: f32,
    cg_height_m: f32,
    release_s: f64,
}
impl Stand {
    fn slope(&self) -> Quat {
        Quat::from_rotation_z(self.elevation_deg.to_radians())
    }
    fn point(&self, s: f32, y: f32, z: f32) -> Vec3 {
        Vec3::Y * self.cg_height_m + self.slope() * Vec3::new(s, y, z)
    }
}
#[derive(Component)]
pub struct Cart;

// Elliptical sections taper towards the leading and trailing edges.
// Coordinates in the aircraft's FLU frame.
fn foil(a: f32, b: f32, span: f32, chord: f32, sweep: f32, rise: f32) -> Mesh {
    let mut p = Vec::new();
    let mut idx = Vec::new();
    for u in [a, b] {
        let width = chord * (1. - 0.42 * u);
        for j in 0..24 {
            let t = j as f32 * std::f32::consts::TAU / 24.;
            let x = t.cos();
            p.push([
                0.5 * width * x - sweep * u,
                span * u,
                rise * u + width * (0.063 * t.sin() * (1. + 0.32 * x) + 0.015 * (1. - x * x)),
            ]);
        }
    }
    for j in 0..24u32 {
        let k = (j + 1) % 24;
        idx.extend([j, j + 24, k, k, j + 24, k + 24]);
    }
    for j in 1..23 {
        idx.extend([0, j, j + 1, 24, 25 + j, 24 + j]);
    }
    if span < 0. {
        idx.reverse();
    }
    let mut m = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    );
    m.insert_attribute(Mesh::ATTRIBUTE_POSITION, p);
    m.insert_indices(Indices::U32(idx));
    m.compute_normals();
    m
}

pub fn spawn(
    cmd: &mut Commands,
    meshes: &mut Assets<Mesh>,
    mats: &mut Assets<StandardMaterial>,
    path: &std::path::Path,
) -> Entity {
    let json: serde_json::Value = serde_json::from_slice(&std::fs::read(path).unwrap()).unwrap();
    let r: Stand = serde_json::from_value(json["rail"].clone()).expect("rail setup");
    let plane = cmd
        .spawn((
            AircraftMarker { index: 0 },
            Transform::default(),
            Visibility::default(),
        ))
        .id();
    let colors = [
        0xf6f7ee_u32,
        0xf65110,
        0x182534,
        0x9baab1,
        0x28405a,
        0xffb014,
        0x334f63,
    ]
    .map(|c| {
        mats.add(StandardMaterial {
            base_color: Color::srgb_u8((c >> 16) as u8, (c >> 8) as u8, c as u8),
            metallic: if c == 0x9baab1 { 0.72 } else { 0.03 },
            perceptual_roughness: if c == 0x182534 { 0.19 } else { 0.42 },
            ..default()
        })
    });
    let unit = meshes.add(Cuboid::default());
    let oval = meshes.add(Sphere::new(1.).mesh().uv(36, 18));
    let mut part = |parent: Option<Entity>,
                    mesh: Handle<Mesh>,
                    i: usize,
                    pos: Vec3,
                    scale: Vec3,
                    rot: Quat| {
        let mut ent = cmd.spawn((
            Mesh3d(mesh),
            MeshMaterial3d(colors[i].clone()),
            Transform {
                translation: pos,
                rotation: rot,
                scale,
            },
        ));
        if let Some(root) = parent {
            ent.insert(ChildOf(root));
        }
    };
    let p = Some(plane);
    let v = Vec3::new;
    let q = Quat::IDENTITY;
    for (center, size, color) in [
        (v(0.08, 0., 0.), v(0.435, 0.068, 0.083), 0),
        (v(0.225, 0., 0.052), v(0.175, 0.056, 0.054), 2),
        (v(0.463, 0., 0.), v(0.057, 0.035, 0.041), 1),
        (v(-0.419, 0., 0.013), v(0.4, 0.026, 0.026), 4),
        (v(-0.743, 0., 0.118), v(0.091, 0.013, 0.168), 0),
        (v(-0.77, 0., 0.246), v(0.064, 0.014, 0.046), 1),
    ] {
        part(
            p,
            oval.clone(),
            color,
            center,
            size,
            if center.z > 0.1 {
                Quat::from_rotation_y(-0.28)
            } else {
                q
            },
        );
    }
    for side in [-1., 1.] {
        for (a, b, color) in [
            (0., 0.61, 0),
            (0.61, 0.65, 4),
            (0.65, 0.71, 1),
            (0.71, 0.87, 0),
            (0.87, 1., 1),
        ] {
            part(
                p,
                meshes.add(foil(a, b, side * 1.2192, 0.219, 0.073, 0.069)),
                color,
                v(0.012, 0., 0.057),
                Vec3::ONE,
                q,
            );
        }
        part(
            p,
            meshes.add(foil(0., 1., side * 0.293, 0.123, 0.035, 0.003)),
            0,
            v(-0.731, 0., 0.046),
            Vec3::ONE,
            q,
        );
        part(
            p,
            unit.clone(),
            1,
            v(-0.727, side * 0.015, 0.15),
            v(0.15, 0.003, 0.023),
            Quat::from_rotation_y(-0.24),
        );
    }
    let l = r.length_m;
    for side in [-1., 1.] {
        let z = side * 0.145;
        for (dy, w, h, color) in [
            (-0.29, 0.06, 0.105, 4),
            (-0.22, 0.041, 0.035, 3),
            (-0.275, 0.062, 0.019, 5),
        ] {
            part(
                None,
                unit.clone(),
                color,
                r.point(l / 2., dy, z),
                v(l + 0.8, h, w),
                r.slope(),
            );
        }
        for j in 0..=4 {
            let at = l * j as f32 / 4.;
            let top = r.point(at, -0.34, z);
            let base = v(top.x, 0.032, side * 0.49);
            let delta = top - base;
            part(
                None,
                unit.clone(),
                3,
                (base + top) / 2.,
                v(0.064, delta.length(), 0.064),
                Quat::from_rotation_arc(Vec3::Y, delta.normalize()),
            );
            part(None, unit.clone(), 2, base, v(0.33, 0.06, 0.22), q);
            part(None, unit.clone(), 1, top, v(0.18, 0.094, 0.098), r.slope());
            if side > 0. {
                part(
                    None,
                    unit.clone(),
                    4,
                    v(top.x, 0.065, 0.),
                    v(0.076, 0.066, 1.12),
                    q,
                );
                part(
                    None,
                    unit.clone(),
                    3,
                    r.point(at, -0.326, 0.),
                    v(0.065, 0.05, 0.35),
                    r.slope(),
                );
            }
        }
    }
    // Markers lie outside the 250 x 60 m mown strip.
    for side in [-1., 1.] {
        for j in 0..=10 {
            let x = 25. * j as f32;
            let z = 80. + 31. * side;
            part(None, unit.clone(), 1, v(x, 0.28, z), v(0.32, 0.55, 0.32), q);
            part(
                None,
                unit.clone(),
                0,
                v(x, 0.34, z),
                v(0.325, 0.14, 0.325),
                q,
            );
        }
    }
    let cart = cmd
        .spawn((
            Cart,
            Transform::from_translation(r.point(0., 0., 0.)).with_rotation(r.slope()),
            Visibility::default(),
        ))
        .id();
    cmd.spawn((
        ChildOf(cart),
        Mesh3d(unit.clone()),
        MeshMaterial3d(colors[1].clone()),
        Transform::from_xyz(0., -0.172, 0.).with_scale(v(0.44, 0.057, 0.38)),
    ));
    for x in [-0.13, 0.13] {
        cmd.spawn((
            ChildOf(cart),
            Mesh3d(unit.clone()),
            MeshMaterial3d(colors[2].clone()),
            Transform::from_xyz(x, -0.111, 0.).with_scale(v(0.068, 0.067, 0.18)),
        ));
    }
    cmd.insert_resource(r);
    plane
}

pub fn track(
    stand: Option<Res<Stand>>,
    res: Option<Res<SimResource>>,
    aircraft: Query<&Transform, (With<AircraftMarker>, Without<Cart>, Without<OrbitCamera>)>,
    mut carts: Query<&mut Transform, (With<Cart>, Without<OrbitCamera>)>,
    mut cameras: Query<(&mut Transform, &mut Projection), With<OrbitCamera>>,
    keys: Res<ButtonInput<KeyCode>>,
    mut choice: Local<usize>,
) {
    let (Some(r), Some(sim), Ok(body), Ok((mut camera, mut proj))) =
        (stand, res, aircraft.single(), cameras.single_mut())
    else {
        return;
    };
    let p = body.translation;
    let sample = sim.snapshots.lock().unwrap()[0];
    let t = sample.t_sec;
    if let Ok(mut cart) = carts.single_mut() {
        cart.translation = r.point(
            if sample.mode == "GLIDE" {
                r.length_m
            } else {
                (p.x / r.elevation_deg.to_radians().cos()).clamp(0., r.length_m)
            },
            0.,
            0.,
        );
    }
    for (i, key) in [
        KeyCode::KeyJ,
        KeyCode::KeyK,
        KeyCode::KeyB,
        KeyCode::KeyG,
        KeyCode::KeyH,
        KeyCode::KeyU,
        KeyCode::KeyO,
        KeyCode::KeyI,
    ]
    .iter()
    .enumerate()
    {
        if keys.just_pressed(*key) {
            *choice = i;
        }
    }
    let s = t - r.release_s;
    let view = if std::env::var("KESTREL_RAIL_CAMERA").as_deref() == Ok("exit") {
        7
    } else if *choice == 0 {
        if s < -0.55 {
            1
        } else if s < 0. {
            2
        } else if sample.mode == "RAIL" {
            3
        } else if s < 1.25 {
            4
        } else if s < 2.0 {
            5
        } else if s < 2.65 {
            6
        } else {
            4
        }
    } else {
        *choice
    };
    let v = Vec3::new;
    let (eye, target, fov) = match view {
        1 => (
            v(-5.1, 3.35, 5.1),
            r.point(r.length_m * 0.39, -0.27, 0.),
            0.54,
        ),
        2 => (v(2.85, 1.95, -2.45), p, 0.53),
        3 => (v(3.6, 1.52, 5.55), p, 0.39),
        4 => (p + v(-4.25, 1.32, 2.35), p + v(0.38, 0., 0.), 0.51),
        5 => (p + v(2.75, 0.55, -4.4), p, 0.45),
        7 => {
            let tip = r.point(r.length_m, 0., 0.);
            (tip + v(-1.42, 0.63, 4.95), tip - v(0., 0.12, 0.), 0.37)
        }
        _ => (v(-86., 116., 173.), v(107., 0., 72.), 0.76),
    };
    camera.translation = eye;
    camera.look_at(target, Vec3::Y);
    if let Projection::Perspective(p) = proj.as_mut() {
        p.fov = fov;
    }
}

// The Esri mosaic is optional and is excluded from source distributions.
fn fallback_pixels() -> image::RgbaImage {
    let source = image::load_from_memory(include_bytes!("../assets/terrain/sentinel/4_4.jpg"))
        .expect("central Sentinel tile");
    source.crop_imm(158, 158, 300, 300).to_rgba8()
}
pub fn fallback() -> Image {
    Image::from_dynamic(
        image::DynamicImage::ImageRgba8(fallback_pixels()),
        true,
        RenderAssetUsages::default(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn stand_matches_flight_direction_and_height() {
        let cfg: serde_json::Value =
            serde_json::from_str(include_str!("../config/rail.json")).unwrap();
        let r: Stand = serde_json::from_value(cfg["rail"].clone()).unwrap();
        let mut tf = Transform::default();
        crate::aircraft::sync_aircraft_transform(
            [0., 0., -r.cg_height_m as f64],
            kestrel_sim::math::quat_from_euler(
                0.,
                (r.elevation_deg as f64).to_radians(),
                std::f64::consts::FRAC_PI_2,
            ),
            &mut tf,
        );
        assert!(tf.translation.distance(r.point(0., 0., 0.)) < 1e-5);
        assert!((tf.rotation * Vec3::X).distance(r.slope() * Vec3::X) < 1e-5);
        assert!((r.point(r.length_m, 0., 0.).distance(tf.translation) - r.length_m).abs() < 1e-5);
    }
    #[test]
    fn recovery_lane_clear_of_catalogued_tree_roots() {
        let tiles: serde_json::Value =
            serde_json::from_str(include_str!("../assets/tiles/tileset.json")).unwrap();
        for tile in tiles["root"]["children"].as_array().unwrap() {
            let t = &tile["transform"];
            let east = t[12].as_f64().unwrap();
            let south = -t[13].as_f64().unwrap();
            assert!((east - 125.).abs() > 139. || (south - 80.).abs() > 44.);
            assert!(east.abs() > 28. || south.abs() > 10.);
        }
        assert_eq!(fallback_pixels().dimensions(), (300, 300));
    }
}

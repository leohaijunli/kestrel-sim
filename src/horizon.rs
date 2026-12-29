//! Saanich only. Local AEQD grid in metres, Copernicus GLO-30 resampled at 60 m.
use bevy::{
    asset::RenderAssetUsages,
    prelude::*,
    render::mesh::{Indices, PrimitiveTopology},
};

const HALF: i32 = 450;
const INNER: i32 = 25;
const STEP: i32 = 60;

fn grid() -> Vec<i32> {
    (-HALF..=HALF)
        .filter(|x| x.abs() <= 145 || x % 2 == 0)
        .collect()
}

fn heights() -> image::ImageBuffer<image::Luma<u16>, Vec<u16>> {
    image::load_from_memory(include_bytes!("../assets/terrain/farm_horizon.png"))
        .expect("bundled farm DEM")
        .into_luma16()
}

pub fn spawn(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    local: &Image,
    pad: f32,
) {
    let dem = heights();
    let axis = grid();
    let n = axis.len() as u32;
    let mut points = Vec::new();
    let mut colors = Vec::new();
    let mut indices = Vec::new();
    for (j, &z) in axis.iter().enumerate() {
        for (i, &x) in axis.iter().enumerate() {
            let r = x.abs().max(z.abs());
            let m = dem.get_pixel((x + HALF) as u32, (z + HALF) as u32)[0] as f32 * 0.1;
            let mut h = m - pad;
            if r == INNER {
                let k = ((1500 + z * STEP) * 3001 + 1500 + x * STEP) as usize;
                h = crate::terrain::sample_height_m(local, k) - pad;
            }
            let f = crate::scenery::noise(x as f32 * 0.21, z as f32 * 0.21);
            let woods = Vec3::new(0.045, 0.091, 0.068) * (0.67 + 0.64 * f);
            let pasture = Vec3::new(0.17, 0.204, 0.097) * (0.78 + 0.38 * f);
            let land = woods.lerp(pasture, ((80. - m) / 80.).clamp(0., 1.) * f);
            let rgb = Vec3::new(0.046, 0.116, 0.157).lerp(land, (m / 3.).min(1.));
            colors.push(rgb.extend(1.).to_array());
            points.push([(x * STEP) as f32, h, (z * STEP) as f32]);
            if i + 1 == axis.len()
                || j + 1 == axis.len()
                || ((-INNER..INNER).contains(&x) && (-INNER..INNER).contains(&z))
            {
                continue;
            }
            let k = j as u32 * n + i as u32;
            indices.extend([k, k + n, k + 1, k + 1, k + n, k + n + 1]);
        }
    }
    // A vertical skirt bridges the different sampling densities at the seam.
    for edge in 0..4 {
        let start = points.len() as u32;
        for t in -1500i32..=1500 {
            let (x, z) = match edge {
                0 => (t, -1500),
                1 => (1500, t),
                2 => (-t, 1500),
                _ => (-1500, -t),
            };
            let h = crate::terrain::sample_height_m(local, ((1500 + z) * 3001 + 1500 + x) as usize)
                - pad;
            let k = points.len() as u32;
            for y in [h + 0.3, h - 80.] {
                points.push([x as f32, y, z as f32]);
                colors.push([0.075, 0.12, 0.072, 1.]);
            }
            if k > start {
                indices.extend([k - 2, k - 1, k, k, k - 1, k + 1]);
            }
        }
    }
    let mut mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    );
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, points);
    mesh.insert_attribute(Mesh::ATTRIBUTE_COLOR, colors);
    mesh.insert_indices(Indices::U32(indices));
    mesh.compute_normals();
    commands.spawn((
        Mesh3d(meshes.add(mesh)),
        MeshMaterial3d(materials.add(StandardMaterial {
            cull_mode: None,
            double_sided: true,
            perceptual_roughness: 1.,
            ..default()
        })),
        bevy::light::NotShadowCaster,
        bevy::light::NotShadowReceiver,
    ));
}

#[test]
fn farm_grid_matches_local_and_dem_extents() {
    let a = grid();
    assert_eq!(heights().dimensions(), (901, 901));
    assert_eq!((a[0] * STEP, a[a.len() - 1] * STEP), (-27000, 27000));
    assert!(a.contains(&INNER) && a.contains(&-INNER));
    assert_eq!(INNER * STEP, 1500);
}

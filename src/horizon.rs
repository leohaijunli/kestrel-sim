//! Saanich AEQD coordinates, metres east and south, with north-up Sentinel RGB.
use bevy::{
    asset::RenderAssetUsages,
    prelude::*,
    render::mesh::{Indices, PrimitiveTopology},
};

const HALF: i32 = 450;
const INNER: i32 = 25;
const STEP: i32 = 60;
const RADIUS: i32 = INNER * STEP;
const OUTER: i32 = INNER + 1;
const EXTENT: f32 = (HALF * STEP * 2) as f32;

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

fn uv([x, _, z]: [f32; 3]) -> [f32; 2] {
    [x / EXTENT + 0.5, z / EXTENT + 0.5]
}

pub fn satellite() -> Image {
    let mut rgb = image::load_from_memory(include_bytes!("../assets/terrain/farm_satellite.jpg"))
        .expect("bundled farm satellite")
        .to_rgba8();
    // Approximate mean sRGB differences in the farm's 1.06–1.5 km overlap.
    // Lift dark TCI values, rolling off the correction toward white.
    let lift = [46., 48., 48.].map(|bias| -> [u8; 256] {
        std::array::from_fn(|i| {
            let v = i as f32;
            (v + bias * ((255. - v) / 166.).min(1.)).round() as u8
        })
    });
    for px in rgb.pixels_mut() {
        for c in 0..3 {
            px[c] = lift[c][px[c] as usize];
        }
    }
    let mut img = crate::field::repeat_image(rgb, true);
    if let bevy::image::ImageSampler::Descriptor(d) = &mut img.sampler {
        d.address_mode_u = bevy::image::ImageAddressMode::ClampToEdge;
        d.address_mode_v = bevy::image::ImageAddressMode::ClampToEdge;
    }
    img
}

// Walk clockwise from NW. Each edge uses the same corner coordinates.
fn side(edge: usize, t: i32, r: i32) -> (i32, i32) {
    match edge {
        0 => (t, -r),
        1 => (r, t),
        2 => (-t, r),
        _ => (-r, -t),
    }
}

// Join the two polylines by advancing whichever next vertex comes first
// along its edge. Each inner and outer segment belongs to exactly one face.
fn stitch(inner: &[(i32, u32)], outer: &[(i32, u32)], indices: &mut Vec<u32>) {
    let (mut a, mut b) = (0, 0);
    while a + 1 < inner.len() || b + 1 < outer.len() {
        let (i, j) = (inner[a].1, outer[b].1);
        if b + 1 == outer.len()
            || (a + 1 < inner.len() && inner[a + 1].0 * OUTER <= outer[b + 1].0 * INNER)
        {
            a += 1;
            indices.extend([i, inner[a].1, j]);
        } else {
            b += 1;
            indices.extend([i, outer[b].1, j]);
        }
    }
}

pub fn build(local: &Image, pad: f32) -> Mesh {
    let dem = heights();
    let axis = grid();
    let n = axis.len() as u32;
    let mut points = Vec::new();
    let mut indices = Vec::new();
    for (j, &z) in axis.iter().enumerate() {
        for (i, &x) in axis.iter().enumerate() {
            let m = dem.get_pixel((x + HALF) as u32, (z + HALF) as u32)[0] as f32 * 0.1;
            points.push([(x * STEP) as f32, m - pad, (z * STEP) as f32]);
            if i + 1 == axis.len()
                || j + 1 == axis.len()
                || ((-OUTER..OUTER).contains(&x) && (-OUTER..OUTER).contains(&z))
            {
                continue;
            }
            let k = j as u32 * n + i as u32;
            indices.extend([k, k + n, k + 1, k + 1, k + n, k + n + 1]);
        }
    }
    // Reuse the exact LiDAR decimation pattern, including its short end cells.
    let samples = crate::terrain::mesh_axis(local.width());
    for edge in 0..4 {
        let inner: Vec<_> = samples
            .iter()
            .map(|&s| {
                let t = s as i32 - RADIUS;
                let (x, z) = side(edge, t, RADIUS);
                let idx = ((z + RADIUS) * local.width() as i32 + x + RADIUS) as usize;
                let k = points.len() as u32;
                points.push([
                    x as f32,
                    crate::terrain::sample_height_m(local, idx) - pad,
                    z as f32,
                ]);
                (t, k)
            })
            .collect();
        let outer: Vec<_> = (-OUTER..=OUTER)
            .map(|t| {
                let (x, z) = side(edge, t, OUTER);
                let k = axis.binary_search(&z).unwrap() as u32 * n
                    + axis.binary_search(&x).unwrap() as u32;
                (t * STEP, k)
            })
            .collect();
        stitch(&inner, &outer, &mut indices);
    }
    let mut mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    );
    mesh.insert_attribute(
        Mesh::ATTRIBUTE_UV_0,
        points.iter().copied().map(uv).collect::<Vec<_>>(),
    );
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, points);
    mesh.insert_indices(Indices::U32(indices));
    mesh.compute_normals();
    mesh
}

#[test]
fn farm_grid_matches_local_and_dem_extents() {
    let a = grid();
    assert_eq!(heights().dimensions(), (901, 901));
    assert_eq!((a[0] * STEP, a[a.len() - 1] * STEP), (-27000, 27000));
    assert_eq!(RADIUS, 1500);
    assert_eq!(uv([-27000., 0., -27000.]), [0., 0.]);
    assert_eq!(uv([27000., 0., 27000.]), [1., 1.]);
    assert_eq!(uv([0., 10., 0.]), [0.5, 0.5]);
}

#[test]
fn transition_is_watertight_on_all_four_edges() {
    use std::collections::HashMap;
    let samples = crate::terrain::mesh_axis(3001);
    let mut faces = Vec::new();
    let inner: Vec<_> = samples
        .iter()
        .enumerate()
        .map(|(i, &s)| (s as i32 - RADIUS, i as u32))
        .collect();
    let outer: Vec<_> = (-OUTER..=OUTER)
        .enumerate()
        .map(|(i, t)| (t * STEP, (samples.len() + i) as u32))
        .collect();
    stitch(&inner, &outer, &mut faces);
    assert_eq!(faces.len(), 3 * (inner.len() + outer.len() - 2));
    let mut edges = HashMap::new();
    for triangle in faces.chunks_exact(3) {
        for i in 0..3 {
            let a = triangle[i];
            let b = triangle[(i + 1) % 3];
            *edges.entry((a.min(b), a.max(b))).or_insert(0) += 1;
        }
    }
    for line in [&inner, &outer] {
        for s in line.windows(2) {
            assert_eq!(edges.remove(&(s[0].1, s[1].1)), Some(1));
        }
    }
    assert_eq!(edges.remove(&(inner[0].1, outer[0].1)), Some(1));
    assert_eq!(
        edges.remove(&(inner.last().unwrap().1, outer.last().unwrap().1)),
        Some(1)
    );
    assert!(edges.values().all(|&n| n == 2));
    for edge in 0..4 {
        let points: Vec<_> = inner
            .iter()
            .map(|&(t, _)| side(edge, t, RADIUS))
            .chain(outer.iter().map(|&(t, _)| side(edge, t, OUTER * STEP)))
            .collect();
        for triangle in faces.chunks_exact(3) {
            let (ax, az) = points[triangle[0] as usize];
            let (bx, bz) = points[triangle[1] as usize];
            let (cx, cz) = points[triangle[2] as usize];
            assert!((bz - az) * (cx - ax) - (bx - ax) * (cz - az) > 0);
        }
    }
}

#[test]
fn satellite_texture_has_a_complete_square_mip_source() {
    let jpg = include_bytes!("../assets/terrain/farm_satellite.jpg");
    let dims = image::ImageReader::new(std::io::Cursor::new(jpg))
        .with_guessed_format()
        .unwrap()
        .into_dimensions()
        .unwrap();
    assert_eq!(dims, (4096, 4096));
}

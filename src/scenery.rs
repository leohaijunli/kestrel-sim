//! Procedural backdrop beyond the sampled terrain.

use bevy::{
    asset::RenderAssetUsages,
    prelude::*,
    render::render_resource::{
        Extent3d, TextureDimension, TextureFormat, TextureViewDescriptor, TextureViewDimension,
    },
};

fn noise(x: f32, y: f32) -> f32 {
    let hash = |i: i32, j: i32| {
        let v = (i as u32).wrapping_mul(1597334677) ^ (j as u32).wrapping_mul(3812015801);
        let h = (v ^ (v >> 16)).wrapping_mul(2246822519);
        (h ^ (h >> 13)) as f32 / u32::MAX as f32
    };
    let smooth = |t: f32| t * t * (3. - 2. * t);
    let (i, j) = (x.floor() as i32, y.floor() as i32);
    let (a, b) = (smooth(x - i as f32), smooth(y - j as f32));
    let row = |k| hash(i, k) * (1. - a) + hash(i + 1, k) * a;
    row(j) * (1. - b) + row(j + 1) * b
}
fn sky(d: Vec3) -> Vec3 {
    let h = d.y;
    if h < -0.04 {
        return Vec3::new(0.34, 0.39, 0.31);
    }
    let warm = (d.dot(Vec3::new(-0.68, 0.32, -0.66)).max(0.)).powi(6);
    let mut rgb =
        Vec3::new(1.0, 0.96, 0.91).lerp(Vec3::new(0.21, 0.48, 0.77), 1. - (-h.max(0.) * 4.7).exp());
    rgb += Vec3::new(0.26, 0.17, 0.08) * warm;
    if h > 0.045 {
        let p = d.xz() * (1.32 / h);
        let mut cloud = 0.;
        for (scale, weight) in [(1., 0.53), (2.2, 0.26), (4.5, 0.13), (10., 0.08)] {
            cloud += weight * noise(p.x * scale, p.y * scale * 1.8);
        }
        rgb = rgb.lerp(
            Vec3::splat(1.),
            ((cloud - 0.57) * 1.85).clamp(0., 0.85) * ((h - 0.045) * 9.).min(1.),
        );
    }
    // Layered distant silhouettes outside the local terrain patch.
    if h < 0.15 {
        for n in 0..4 {
            let k = n as f32;
            let mut height = 0.012 + (3. - k) * 0.018;
            for (f, w) in [
                (5., 0.054),
                (15., 0.023),
                (42., 0.011),
                (125., 0.004),
                (300., 0.004),
                (800., 0.0025),
            ] {
                height += (noise(d.x * f + 19. * k, d.z * f) - 0.5) * w;
            }
            let grain = noise(d.x * 78. + h * 22., d.z * 78. - h * 13.);
            let tint = Vec3::new(0.76, 0.80, 0.83) - Vec3::new(0.086, 0.063, 0.05) * k
                + Vec3::splat((height - h).max(0.) * 0.65 + (grain - 0.5) * 0.048);
            rgb = rgb.lerp(tint, ((height - h) * 360. + 0.5).clamp(0., 1.));
        }
    }
    rgb
}
pub fn daylight(size: u32) -> Image {
    let mut pixels = Vec::with_capacity((size * size * 24) as usize);
    for face in 0..6 {
        for y in 0..size {
            for x in 0..size {
                let uv = |i: u32| 2. * (i as f32 + 0.5) / size as f32 - 1.;
                let (u, v) = (uv(x), uv(y));
                let dir = match face {
                    0 => [1., -v, -u],
                    1 => [-1., -v, u],
                    2 => [u, 1., v],
                    3 => [u, -1., -v],
                    4 => [u, -v, 1.],
                    _ => [-u, -v, -1.],
                };
                let c = sky(Vec3::from_array(dir).normalize()) * 255.;
                pixels.extend([c.x as u8, c.y as u8, c.z as u8, 255]);
            }
        }
    }
    let mut img = Image::new(
        Extent3d {
            width: size,
            height: size,
            depth_or_array_layers: 6,
        },
        TextureDimension::D2,
        pixels,
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::RENDER_WORLD,
    );
    img.texture_view_descriptor = Some(TextureViewDescriptor {
        dimension: Some(TextureViewDimension::Cube),
        ..default()
    });
    img
}

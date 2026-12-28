//! Cached orthographic previews of the two bundled binary STL meshes.
//! A small CPU depth buffer keeps Studio independent of Bevy and GPU drivers.
use iced::widget::image::Handle;
use std::sync::OnceLock;
const W: usize = 800;
const H: usize = 460;

pub fn preview(tarot: bool) -> Handle {
    static CACHE: [OnceLock<Handle>; 2] = [OnceLock::new(), OnceLock::new()];
    CACHE[tarot as usize]
        .get_or_init(|| {
            let bytes: &[u8] = if tarot {
                include_bytes!("../../../assets/aircraft/tarot650.stl")
            } else {
                include_bytes!("../../../assets/aircraft/iris.stl")
            };
            Handle::from_rgba(
                W as u32,
                H as u32,
                render(bytes, if tarot { 880. } else { 1190. }),
            )
        })
        .clone()
}

fn render(bytes: &[u8], scale: f32) -> Vec<u8> {
    let mut rgba = vec![0; W * H * 4];
    let mut depth = vec![f32::NEG_INFINITY; W * H];
    for tri in bytes[84..].chunks_exact(50) {
        let f = |i: usize| f32::from_le_bytes(tri[i * 4..i * 4 + 4].try_into().unwrap());
        let project = |i| {
            let (x, y, z) = (f(i), f(i + 1), f(i + 2));
            let d = 0.4 * x - 0.9165 * y;
            [
                400. + scale * (0.9165 * x + 0.4 * y),
                230. + scale * (0.48 * d - 0.877 * z),
                0.877 * d + 0.48 * z,
            ]
        };
        let [a, b, c] = [project(3), project(6), project(9)];
        let det = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
        if det.abs() < 1e-6 {
            continue;
        }
        let bounds = |i: usize, max| {
            (a[i].min(b[i]).min(c[i]) as usize)..(a[i].max(b[i]).max(c[i]).ceil() as usize).min(max)
        };
        let lum = (105. + 95. * (0.35 * f(0) - 0.45 * f(1) + 0.82 * f(2))).clamp(38., 210.) as u8;
        for y in bounds(1, H) {
            for x in bounds(0, W) {
                let dx = x as f32 + 0.5 - a[0];
                let dy = y as f32 + 0.5 - a[1];
                let u = (dx * (c[1] - a[1]) - dy * (c[0] - a[0])) / det;
                let v = ((b[0] - a[0]) * dy - (b[1] - a[1]) * dx) / det;
                if u < 0. || v < 0. || u + v > 1. {
                    continue;
                }
                let z = a[2] + u * (b[2] - a[2]) + v * (c[2] - a[2]);
                let i = y * W + x;
                if z > depth[i] {
                    depth[i] = z;
                    rgba[i * 4..i * 4 + 4].copy_from_slice(&[lum, lum + 12, lum + 23, 255]);
                }
            }
        }
    }
    rgba
}
#[test]
fn both_previews_have_visible_geometry() {
    for bytes in [
        include_bytes!("../../../assets/aircraft/tarot650.stl").as_slice(),
        include_bytes!("../../../assets/aircraft/iris.stl").as_slice(),
    ] {
        let pixels = render(bytes, 880.);
        assert!(pixels.chunks_exact(4).filter(|p| p[3] > 0).count() > 5000);
    }
}

pub fn custom(path: &std::path::Path) -> Option<Handle> {
    let b = std::fs::read(path).ok()?;
    if b.len() < 134
        || b.len() > 100_000_000
        || b.len() != 84 + 50 * u32::from_le_bytes(b[80..84].try_into().ok()?) as usize
    {
        return None;
    }
    let radius = b[84..]
        .chunks_exact(50)
        .flat_map(|f| f[12..48].chunks_exact(4))
        .map(|v| f32::from_le_bytes(v.try_into().unwrap()).abs())
        .fold(0.001, f32::max);
    Some(Handle::from_rgba(
        W as u32,
        H as u32,
        render(&b, 165. / radius),
    ))
}

//! Cached orthographic previews of the bundled binary STL meshes.
//! A small CPU depth buffer keeps Studio independent of Bevy and GPU drivers.
use iced::widget::image::Handle;
use std::sync::OnceLock;
const W: usize = 800;
const H: usize = 460;

pub fn preview(model: &str) -> Handle {
    static CACHE: [OnceLock<Handle>; 3] = [const { OnceLock::new() }; 3];
    let tarot = matches!(model, "tarot650" | "ironman650");
    CACHE[if model == "x500" { 2 } else { tarot as usize }]
        .get_or_init(|| {
            let bytes: &[u8] = if model == "x500" {
                include_bytes!("../../../assets/aircraft/x500.stl")
            } else if tarot {
                include_bytes!("../../../assets/aircraft/tarot650.stl")
            } else {
                include_bytes!("../../../assets/aircraft/iris.stl")
            };
            Handle::from_rgba(
                W as u32,
                H as u32,
                render(bytes, if tarot { 880. } else { 1190. }, [0.; 3], 0),
            )
        })
        .clone()
}

fn render(bytes: &[u8], scale: f32, center: [f32; 3], view: usize) -> Vec<u8> {
    let mut rgba = vec![0; W * H * 4];
    let mut depth = vec![f32::NEG_INFINITY; W * H];
    for tri in bytes[84..].chunks_exact(50) {
        let f = |i: usize| f32::from_le_bytes(tri[i * 4..i * 4 + 4].try_into().unwrap());
        let project = |i| {
            let (x, y, z) = (f(i) - center[0], f(i + 1) - center[1], f(i + 2) - center[2]);
            if view == 1 {
                return [400. + scale * x, 230. - scale * y, z];
            }
            if view == 2 {
                return [400. + scale * x, 230. - scale * z, -y];
            }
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
        include_bytes!("../../../assets/aircraft/x500.stl").as_slice(),
        include_bytes!("../../../assets/aircraft/tarot650.stl").as_slice(),
        include_bytes!("../../../assets/aircraft/iris.stl").as_slice(),
    ] {
        let pixels = render(bytes, 880., [0.; 3], 0);
        assert!(pixels.chunks_exact(4).filter(|p| p[3] > 0).count() > 5000);
    }
}

pub struct Drawing {
    pub handle: Handle,
    pub size: [f32; 3],
    pub count: usize,
}
pub fn inspect(path: &std::path::Path, view: usize) -> Option<Drawing> {
    if std::fs::metadata(path).ok()?.len() > 100_000_000 {
        return None;
    }
    let b = std::fs::read(path).ok()?;
    if b.len() < 134 || b.len() != 84 + 50 * u32::from_le_bytes(b[80..84].try_into().ok()?) as usize
    {
        return None;
    }
    let mut lo = [f32::INFINITY; 3];
    let mut hi = [f32::NEG_INFINITY; 3];
    for f in b[84..].chunks_exact(50) {
        for v in f[12..48].chunks_exact(12) {
            for i in 0..3 {
                let x = f32::from_le_bytes(v[i * 4..i * 4 + 4].try_into().ok()?);
                if !x.is_finite() || x.abs() > 1000. {
                    return None;
                }
                lo[i] = lo[i].min(x);
                hi[i] = hi[i].max(x);
            }
        }
    }
    let size = std::array::from_fn(|i| hi[i] - lo[i]);
    let center = std::array::from_fn(|i| (lo[i] + hi[i]) * 0.5);
    let [x, y, z] = size;
    let (w, h) = match view {
        1 => (x, y),
        2 => (x, z),
        _ => (
            0.917 * x + 0.4 * y,
            0.48 * (0.4 * x + 0.917 * y) + 0.878 * z,
        ),
    };
    let scale = (744. / w.max(1e-6)).min(405. / h.max(1e-6));
    Some(Drawing {
        handle: Handle::from_rgba(W as u32, H as u32, render(&b, scale, center, view)),
        size,
        count: (b.len() - 84) / 50,
    })
}
#[test]
fn inspect_all_projections() {
    let path = crate::root().join("assets/aircraft/tarot650.stl");
    for i in 0..3 {
        let drawing = inspect(&path, i).unwrap();
        assert!(drawing.count > 1000 && drawing.size.iter().all(|v| *v > 0.));
    }
}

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

/// Overlay FRD component locations on a FLU STL using the same projection
/// and datum as render(). Keep the marks legible even behind the airframe.
pub fn assembly(
    path: &std::path::Path,
    view: usize,
    p: &kestrel_config::physics::Physics,
    selected: usize,
) -> Option<Handle> {
    use tiny_skia::*;
    if std::fs::metadata(path).ok()?.len() > 100_000_000 {
        return None;
    }
    let bytes = std::fs::read(path).ok()?;
    if bytes.len() < 134
        || bytes.len() != 84 + 50 * u32::from_le_bytes(bytes[80..84].try_into().ok()?) as usize
    {
        return None;
    }
    let a = p.assemble().ok()?;
    let mut span = 0.245f64;
    for pos in p
        .motors
        .iter()
        .map(|m| m.pos)
        .chain(p.loads.iter().filter(|l| l.mass > 0.).map(|l| l.pos))
        .chain([a.cg])
    {
        span = span.max(pos[0].hypot(pos[1])).max(pos[2].abs() * 1.4);
    }
    let scale = (if view == 1 { 190. } else { 235. } / span) as f32;
    let project = |[x, y, z]: [f64; 3]| {
        let (x, y, z) = (x as f32, -y as f32, -z as f32);
        let (u, v) = match view {
            1 => (x, -y),
            2 => (x, -z),
            _ => (
                0.9165 * x + 0.4 * y,
                0.48 * (0.4 * x - 0.9165 * y) - 0.877 * z,
            ),
        };
        (400. + scale * u, 230. + scale * v)
    };
    let mut map = Pixmap::new(W as u32, H as u32)?;
    map.fill(Color::from_rgba8(17, 28, 40, 255));
    let line = |map: &mut Pixmap, u: (f32, f32), v: (f32, f32), rgb: [u8; 3], width: f32| {
        let mut paint = Paint::default();
        paint.set_color_rgba8(rgb[0], rgb[1], rgb[2], 255);
        let mut b = PathBuilder::new();
        b.move_to(u.0, u.1);
        b.line_to(v.0, v.1);
        if let Some(path) = b.finish() {
            map.stroke_path(
                &path,
                &paint,
                &Stroke {
                    width,
                    ..Default::default()
                },
                Transform::identity(),
                None,
            );
        }
    };
    let ring = |map: &mut Pixmap, (x, y): (f32, f32), r: f32, c: [u8; 3], fill: bool| {
        let mut paint = Paint::default();
        paint.set_color_rgba8(c[0], c[1], c[2], 255);
        if let Some(path) = PathBuilder::from_circle(x, y, r) {
            if fill {
                map.fill_path(
                    &path,
                    &paint,
                    FillRule::Winding,
                    Transform::identity(),
                    None,
                )
            } else {
                map.stroke_path(
                    &path,
                    &paint,
                    &Stroke {
                        width: 2.5,
                        ..Default::default()
                    },
                    Transform::identity(),
                    None,
                )
            }
        }
    };
    for i in -12..=12 {
        let d = i as f64 * 0.05;
        let c = if i == 0 { [54, 78, 99] } else { [29, 46, 62] };
        for (u, v) in [([d, -0.6, 0.], [d, 0.6, 0.]), ([-0.6, d, 0.], [0.6, d, 0.])] {
            line(&mut map, project(u), project(v), c, 1.);
        }
    }
    for (dst, src) in map
        .data_mut()
        .chunks_exact_mut(4)
        .zip(render(&bytes, scale, [0.; 3], view).chunks_exact(4))
    {
        if src[3] > 0 {
            dst.copy_from_slice(src)
        }
    }
    let cyan = [83, 211, 255];
    let amber = [255, 186, 76];
    let green = [65, 229, 170];
    let cg = project(a.cg);
    for (j, axis) in a.axes.iter().enumerate() {
        let tip = |s: f64| project(std::array::from_fn(|i| a.cg[i] + axis[i] * s * span * 0.49));
        line(
            &mut map,
            tip(-1.),
            tip(1.),
            [[247, 103, 112], green, [107, 144, 255]][j],
            3.,
        );
    }
    for (i, m) in p.motors.iter().enumerate() {
        let pt = project(m.pos);
        let c = if m.ccw { cyan } else { [189, 151, 255] };
        let tip = project([m.pos[0], m.pos[1], m.pos[2] - 0.085]);
        if view != 1 {
            line(&mut map, pt, tip, c, 3.);
            for x in [-7., 7.] {
                line(&mut map, tip, (tip.0 + x, tip.1 + 9.), c, 3.);
            }
        }
        ring(&mut map, pt, 16., [12, 28, 43], true);
        ring(&mut map, pt, 16., c, false);
        if selected == i + 1 {
            ring(&mut map, pt, 22., [255; 3], false)
        }
        let glyph = [
            [2, 6, 2, 2, 7],
            [7, 1, 7, 4, 7],
            [7, 1, 7, 1, 7],
            [5, 5, 7, 1, 1],
        ][i];
        for (r, bits) in glyph.iter().enumerate() {
            for k in 0..3 {
                if bits & (4 >> k) != 0 {
                    let x = pt.0 + (k as f32 - 1.) * 4.;
                    let y = pt.1 + (r as f32 - 2.) * 4.;
                    line(&mut map, (x - 2., y), (x + 2., y), c, 4.);
                }
            }
        }
    }
    for l in &p.loads {
        if l.mass > 0. {
            let pt = project(l.pos);
            line(&mut map, cg, pt, amber, 2.);
            ring(&mut map, pt, 9., amber, true);
            ring(&mut map, pt, 5., [31, 34, 43], true);
        }
    }
    ring(&mut map, cg, 12., [12, 30, 42], true);
    ring(&mut map, cg, 12., green, false);
    ring(&mut map, cg, 5., green, true);
    Some(Handle::from_rgba(W as u32, H as u32, map.take()))
}

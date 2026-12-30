//! Saanich NRCan canopy peaks and Microsoft building footprints in local metres.
use bevy::prelude::*;
use serde::Deserialize;
use std::collections::BTreeMap;

#[derive(Deserialize)]
pub struct Survey {
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub trees: Vec<[f32; 4]>, // east, north, terrain relative to pad, height
    buildings: Vec<House>,
    coverage: Vec<Vec<[f32; 2]>>,
}

#[derive(Deserialize)]
struct House {
    ring: Vec<[f32; 2]>, // east, south
    triangles: Vec<usize>,
    height: f32,
    base: f32,
}

// Shared across the static survey and every streamed cell.
#[derive(Resource)]
pub struct Finishes([Handle<StandardMaterial>; 5]);

impl FromWorld for Finishes {
    fn from_world(world: &mut World) -> Self {
        let mut material = |maps: Option<(&[u8], &[u8])>, roughness| {
            let mut m = StandardMaterial {
                double_sided: true,
                cull_mode: None,
                perceptual_roughness: roughness,
                ..default()
            };
            if let Some((color, normal)) = maps {
                let mut images = world.resource_mut::<Assets<Image>>();
                let mut texture = |data: &[u8], srgb| {
                    let mut rgba = image::load_from_memory(data)
                        .expect("bundled masonry")
                        .into_rgba8();
                    if srgb {
                        // Leave hue to the individual surveyed building, retain scanned variation.
                        for px in rgba.pixels_mut() {
                            let l = (px[0] as f32 * 0.3 + px[1] as f32 * 0.6 + px[2] as f32 * 0.1)
                                * 1.27;
                            for c in 0..3 {
                                px[c] = (l * 0.86 + px[c] as f32 * 0.14) as u8;
                            }
                        }
                    }
                    images.add(crate::field::repeat_image(rgba, srgb))
                };
                m.base_color_texture = Some(texture(color, true));
                m.normal_map_texture = Some(texture(normal, false));
            }
            world.resource_mut::<Assets<StandardMaterial>>().add(m)
        };
        macro_rules! pair {
            ($a:literal) => {
                Some((
                    include_bytes!(concat!("../assets/architecture/", $a, "_Diffuse.jpg"))
                        .as_slice(),
                    include_bytes!(concat!("../assets/architecture/", $a, "_nor_gl.jpg"))
                        .as_slice(),
                ))
            };
        }
        Self([
            material(None, 0.52),
            material(pair!("brick_wall_005"), 0.85),
            material(pair!("painted_brick"), 0.78),
            material(pair!("grey_roof_tiles"), 0.76),
            material(pair!("clay_roof_tiles"), 0.72),
        ])
    }
}

#[derive(Default)]
struct Batch {
    pos: Vec<[f32; 3]>,
    rgb: Vec<[f32; 4]>,
    uv: Vec<[f32; 2]>,
}
impl Batch {
    fn triangle(&mut self, a: Vec3, b: Vec3, c: Vec3, tint: Vec3) {
        if (b - a).cross(c - a).length_squared() < 1e-9 {
            return;
        }
        self.pos.extend([a.to_array(), b.to_array(), c.to_array()]);
        self.rgb.extend([tint.extend(1.).to_array(); 3]);
    }
    fn roof(&mut self, a: Vec3, b: Vec3, c: Vec3, tint: Vec3) {
        if (b - a).cross(c - a).y < 0. {
            self.triangle(a, c, b, tint)
        } else {
            self.triangle(a, b, c, tint)
        }
    }
    fn wall(&mut self, a: Vec3, b: Vec3, height: f32, color: Vec3) {
        let up = Vec3::Y * height;
        self.triangle(a, b, b + up, color);
        self.triangle(a, b + up, a + up, color);
    }
    fn map_from(&mut self, start: usize, origin: Vec3, u: Vec3, v: Vec3, scale: f32) {
        self.uv.extend(self.pos[start..].iter().map(|p| {
            let d = Vec3::from(*p) - origin;
            [d.dot(u) / scale, d.dot(v) / scale]
        }));
    }
    fn mesh(self) -> Mesh {
        let mut mesh = Mesh::new(
            bevy::render::render_resource::PrimitiveTopology::TriangleList,
            bevy::asset::RenderAssetUsages::RENDER_WORLD,
        );
        mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, self.pos);
        mesh.insert_attribute(Mesh::ATTRIBUTE_COLOR, self.rgb);
        mesh.compute_flat_normals();
        if !self.uv.is_empty() {
            mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, self.uv);
            if mesh.generate_tangents().is_err() {
                warn!("Invalid architectural UVs");
            }
        }
        mesh
    }
}

impl House {
    fn emit(&self, parts: &mut [Batch; 5]) {
        let top = self.base + self.height;
        let mut v: Vec<_> = self
            .ring
            .iter()
            .map(|&[x, z]| Vec3::new(x, top, z))
            .collect();
        if v.len() < 3 {
            return;
        }
        let tint = (v[0].x * 0.83 + v[0].z * 0.21).sin();
        let facade = if tint < -0.55 { 1 } else { 2 };
        let tile = if tint > 0.83 { 4 } else { 3 };
        let wall = if facade == 1 {
            Vec3::new(1., 0.61, 0.45)
        } else {
            Vec3::new(0.89, 0.85, 0.76) * (0.89 + 0.1 * tint)
        };
        let roof = if tint > 0.83 {
            Vec3::new(1.0, 0.48, 0.28)
        } else {
            Vec3::new(0.47, 0.49, 0.52) * (1. + 0.38 * tint)
        };
        let sign = (0..v.len())
            .map(|i| v[i].cross(v[(i + 1) % v.len()]).y)
            .sum::<f32>()
            .signum();
        for i in 0..v.len() {
            let a = v[i];
            let c = v[(i + 1) % v.len()];
            let edge = c - a;
            let normal = edge.cross(Vec3::Y).normalize_or_zero() * sign;
            let depth = self.height + 3.;
            let (l, r) = if sign > 0. { (a, c) } else { (c, a) };
            let dir = (r - l).normalize_or_zero();
            let face = &mut parts[facade];
            let start = face.pos.len();
            face.wall(l - Vec3::Y * depth, r - Vec3::Y * depth, depth, wall);
            face.map_from(start, l, dir, Vec3::NEG_Y, 3.8);
            let b = &mut parts[0];
            b.wall(
                l + normal * 0.08 - Vec3::Y * 0.24,
                r + normal * 0.08 - Vec3::Y * 0.24,
                0.25,
                roof * 0.62,
            );
            let n = (edge.length() / 3.5) as usize;
            let levels = ((self.height / 2.9).round() as usize).clamp(1, 4);
            let story = self.height / levels as f32;
            for floor in 0..levels {
                for k in 0..n {
                    let mid = l + (r - l) * ((k as f32 + 0.5) / n as f32) + normal * 0.064
                        - Vec3::Y * (self.height - story * floor as f32);
                    let door = floor == 0 && i == 0 && k == n / 2;
                    let sill = if door { 0.02 } else { story * 0.29 };
                    let h = (story * 0.78 - sill).min(if door { 2.5 } else { 1.55 });
                    let center = mid + Vec3::Y * sill;
                    let half = dir * if door { 0.6 } else { 0.82 };
                    let trim = Vec3::new(0.68, 0.65, 0.56);
                    b.wall(center - half, center + half, h, trim);
                    let inset = center + normal * 0.024 + Vec3::Y * 0.09;
                    let glass = if door {
                        Vec3::new(0.10, 0.06, 0.04)
                    } else {
                        Vec3::new(0.042, 0.083, 0.115) * (0.75 + 0.35 * (mid.x + mid.z).sin())
                    };
                    b.wall(
                        inset - half + dir * 0.1,
                        inset + half - dir * 0.1,
                        h - 0.18,
                        glass,
                    );
                    let bar = inset + normal * 0.02;
                    if !door {
                        b.wall(bar - dir * 0.035, bar + dir * 0.035, h - 0.18, trim);
                        b.wall(
                            center - half + normal * 0.11,
                            center + half + normal * 0.11,
                            0.11,
                            trim,
                        );
                    }
                }
            }
        }
        let first = parts[tile].pos.len();
        let mut axis = Vec3::X;
        // Ridge along the longer pair of edges of a convex, four-sided outline.
        if v.len() == 4
            && (0..4).all(|i| (v[(i + 1) % 4] - v[i]).cross(v[(i + 2) % 4] - v[i]).y * sign > 0.)
        {
            if v[0].distance(v[1]) > v[1].distance(v[2]) {
                v.rotate_left(1)
            }
            let rise = (v[0].distance(v[1]) * 0.16).min(2.);
            let p = (v[0] + v[1]) * 0.5 + Vec3::Y * rise;
            let q = (v[2] + v[3]) * 0.5 + Vec3::Y * rise;
            axis = (q - p).normalize_or_zero();
            for (i, j, k, l) in [(0, 1, p, q), (2, 3, q, p)] {
                let face = &mut parts[0];
                face.triangle(v[i], v[j], k, wall);
                let b = &mut parts[tile];
                b.roof(k, v[j], v[(j + 1) % 4], roof);
                b.roof(k, v[(j + 1) % 4], l, roof);
            }
        } else {
            for tri in self.triangles.chunks_exact(3) {
                parts[tile].roof(v[tri[0]], v[tri[1]], v[tri[2]], roof);
            }
        }
        parts[tile].map_from(first, v[0], axis, axis.cross(Vec3::Y), 4.2);
    }
}

impl Survey {
    pub fn spawn(
        &self,
        commands: &mut Commands,
        meshes: &mut Assets<Mesh>,
        materials: &mut Assets<StandardMaterial>,
    ) {
        self.boundaries(commands, meshes, materials);
    }
    pub fn houses(
        &self,
        commands: &mut Commands,
        meshes: &mut Assets<Mesh>,
        finishes: &Finishes,
    ) -> Vec<Entity> {
        let mut ids = Vec::new();
        let mut cells = BTreeMap::<(i32, i32), [Batch; 5]>::new();
        for h in &self.buildings {
            let [x, z] = h.ring[0];
            h.emit(
                cells
                    .entry(((x / 128.).floor() as i32, (z / 128.).floor() as i32))
                    .or_default(),
            );
        }
        for parts in cells.into_values() {
            for (b, mat) in parts.into_iter().zip(&finishes.0) {
                if !b.pos.is_empty() {
                    ids.push(
                        commands
                            .spawn((Mesh3d(meshes.add(b.mesh())), MeshMaterial3d(mat.clone())))
                            .id(),
                    );
                }
            }
        }
        ids
    }
}

// Distant geometry uses the same alpha-masked Poly Haven leaf material as
// the middle LOD. Crossed sprays share a trunk, not extra ground positions.
pub fn crown(variant: usize) -> Mesh {
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut uv = Vec::new();
    let mut colors = Vec::new();
    let fir = variant < 2;
    // Opaque texel inside the packed twig/leaf, used for the central stem.
    let bark = if fir {
        [184. / 384., 152. / 384.]
    } else {
        [344. / 384., 344. / 384.]
    };
    let mut quad = |base: Vec3, up: Vec3, width: Vec3, normal: Vec3, stem: bool, shade: f32| {
        for (u, v) in [(0., 0.), (1., 0.), (1., 1.), (0., 0.), (1., 1.), (0., 1.)] {
            positions.push((base + width * (u - 0.5) + up * (1. - v)).to_array());
            normals.push(normal.to_array());
            uv.push(if stem { bark } else { [u, v] });
            colors.push(if stem {
                [0.64, 0.37, 0.32, 1.]
            } else {
                [shade, shade, shade, 1.]
            });
        }
    };
    for axis in [Vec3::X, Vec3::Z] {
        quad(Vec3::ZERO, Vec3::Y * 0.79, axis * 0.026, Vec3::Y, true, 1.);
    }
    let count = if fir { 83 } else { 55 };
    for i in 0..count {
        let f = (i as f32 + 0.5) / count as f32;
        let phase = i as f32 * 2.39996 + variant as f32;
        let (s, c) = phase.sin_cos();
        let radial = Vec3::new(s, 0., c);
        let side = Vec3::new(c, 0., -s);
        let taper = if fir {
            (1. - f).powf(0.54)
        } else {
            (1. - (f * 1.8 - 0.8).powi(2)).max(0.).sqrt()
        };
        let size = (0.17 + 0.17 * taper) * (1. + 0.1 * (phase * 2.3).cos());
        let y = if fir {
            0.22 + f * 0.68
        } else {
            0.24 + f * 0.55
        };
        let origin = Vec3::Y * y - radial * 0.045;
        let rise = if fir { 0.3 + 0.46 * f } else { 0.51 + 0.64 * f };
        let spread = (radial * taper + Vec3::Y * rise).normalize() * size;
        let n = (radial * 0.68 + Vec3::Y * (0.2 + f)).normalize();
        let shade = 0.57 + f * 0.62;
        quad(origin, spread, side * size, n, false, shade);
        quad(
            origin,
            spread,
            side.cross(spread).normalize() * size * 0.87,
            n,
            false,
            shade,
        );
    }
    let mut mesh = Mesh::new(
        bevy::render::render_resource::PrimitiveTopology::TriangleList,
        bevy::asset::RenderAssetUsages::RENDER_WORLD,
    );
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
    mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, uv);
    mesh.insert_attribute(Mesh::ATTRIBUTE_COLOR, colors);
    mesh
}
#[test]
fn validate_survey() {
    let s: Survey = serde_json::from_str(include_str!("../assets/tiles/saanich.json")).unwrap();
    let mut seen = std::collections::HashSet::new();
    for [x, n, z, h] in s.trees {
        assert!((600.0..1400.).contains(&x.hypot(n)) && z.is_finite() && h >= 4.);
        assert!(seen.insert((x as i32, n as i32)));
    }
    for house in s.buildings {
        assert!(house.triangles.iter().all(|&i| i < house.ring.len()));
        let mut parts: [Batch; 5] = default();
        house.emit(&mut parts);
        for b in &parts[1..] {
            assert_eq!(b.pos.len(), b.uv.len());
            assert!(b
                .uv
                .iter()
                .flatten()
                .chain(b.pos.iter().flatten())
                .all(|x| x.is_finite()));
        }
        assert!(parts[1..].iter().any(|b| !b.pos.is_empty()));
    }
}

#[derive(Component)]
pub struct Boundary;

#[derive(Resource)]
pub struct Display {
    pub sectors: usize,
    pub visible: bool,
    pub online: bool,
    pub patch: Option<IVec2>,
    pub status: &'static str,
}
impl Default for Display {
    fn default() -> Self {
        Self {
            visible: std::env::var("KESTREL_BOUNDS").as_deref() == Ok("1"),
            online: std::env::var("KESTREL_STREAM").as_deref() == Ok("1"),
            sectors: 0,
            patch: None,
            status: "idle",
        }
    }
}

fn square(x: f32, z: f32, r: f32) -> Vec<[f32; 2]> {
    vec![
        [x - r, z - r],
        [x + r, z - r],
        [x + r, z + r],
        [x - r, z + r],
        [x - r, z - r],
    ]
}

fn fence(lines: &[Vec<[f32; 2]>], color: Vec3, height: f32) -> Mesh {
    let mut b = Batch::default();
    let point = |p: [f32; 2]| Vec3::new(p[0], -24., p[1]);
    for line in lines {
        let mut remaining = 0.;
        for pair in line.windows(2) {
            let a = point(pair[0]);
            let c = point(pair[1]);
            let len = a.distance(c);
            if len < 0.01 {
                continue;
            }
            let start = b.rgb.len();
            b.wall(a, c, height + 24., color);
            for v in &mut b.rgb[start..] {
                v[3] = 0.084;
            }
            let mut y = 0.;
            while y <= height {
                let up = Vec3::Y * (24. + y);
                b.wall(a + up, c + up, if y == height { 1.1 } else { 0.28 }, color);
                y += 20.;
            }
            let axis = (c - a) / len;
            while remaining < len {
                let from = a + axis * remaining;
                b.wall(from, from + axis * 0.35, height + 24., color);
                remaining += 40.;
            }
            remaining -= len;
        }
    }
    b.mesh()
}

#[derive(Component)]
pub struct Moving;
impl Survey {
    fn boundaries(
        &self,
        commands: &mut Commands,
        meshes: &mut Assets<Mesh>,
        materials: &mut Assets<StandardMaterial>,
    ) {
        let circle: Vec<_> = (0..=160)
            .map(|i| {
                let t = i as f32 * std::f32::consts::TAU / 160.;
                [600. * t.cos(), 600. * t.sin()]
            })
            .collect();
        let mat = materials.add(StandardMaterial {
            unlit: true,
            double_sided: true,
            cull_mode: None,
            alpha_mode: AlphaMode::Blend,
            ..default()
        });
        let mut spawn = |mesh: Mesh| {
            commands
                .spawn((
                    Mesh3d(meshes.add(mesh)),
                    MeshMaterial3d(mat.clone()),
                    Visibility::Hidden,
                    bevy::light::NotShadowCaster,
                    bevy::light::NotShadowReceiver,
                    Boundary,
                ))
                .id()
        };
        spawn(fence(&self.coverage, Vec3::new(0.02, 0.95, 1.), 140.));
        spawn(fence(&[circle], Vec3::new(1., 0.40, 0.035), 80.));
        if crate::rail::enabled()
            && std::env::var_os("KESTREL_NO_ORBIT_INSET").is_none()
            && std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("assets/terrain/saanich_orbit.jpg")
                .is_file()
        {
            spawn(fence(
                &[square(600., 90., 400.)],
                Vec3::new(0.32, 0.96, 0.09),
                100.,
            ));
        }
        let id = spawn(fence(
            &[square(0., 0., 200.)],
            Vec3::new(0.32, 0.96, 0.09),
            100.,
        ));
        commands.entity(id).insert(Moving);
    }
}

pub fn toggle(
    keys: Res<ButtonInput<KeyCode>>,
    mut state: ResMut<Display>,
    mut q: Query<(&mut Visibility, &mut Transform, Has<Moving>), With<Boundary>>,
) {
    if keys.just_pressed(KeyCode::KeyM) {
        state.visible = !state.visible;
    }
    if keys.just_pressed(KeyCode::KeyN) {
        state.online = !state.online;
    }
    for (mut vis, mut tf, moving) in &mut q {
        let show = state.visible && (!moving || state.patch.is_some());
        let target = if show {
            Visibility::Visible
        } else {
            Visibility::Hidden
        };
        if *vis != target {
            *vis = target;
        }
        if let Some(p) = state.patch.filter(|_| moving) {
            tf.translation = Vec3::new(p.x as f32, 0., p.y as f32);
        }
    }
}

pub fn legend(mut ctx: bevy_egui::EguiContexts, state: Res<Display>, q: Query<&Boundary>) {
    use bevy_egui::egui;
    if !state.visible || q.is_empty() {
        return;
    }
    let Ok(ctx) = ctx.ctx_mut() else { return };
    egui::Area::new(egui::Id::new("coverage_key"))
        .anchor(egui::Align2::LEFT_BOTTOM, [18., -20.])
        .show(ctx, |ui| {
            egui::Frame::new()
                .fill(egui::Color32::from_black_alpha(200))
                .inner_margin(12.)
                .corner_radius(6)
                .show(ui, |ui| {
                    ui.strong("SURVEY LIMITS     [M]");
                    ui.label(format!("600 m sectors   {}", state.sectors));
                    for (c, t) in [
                        ([255, 169, 61], "Original trees   600 m"),
                        ([55, 235, 253], "Base LiDAR   1.4 km"),
                        ([156, 247, 86], "Z19 imagery"),
                    ] {
                        ui.colored_label(egui::Color32::from_rgb(c[0], c[1], c[2]), t);
                    }
                    ui.label(format!(
                        "Stream [N]   {}",
                        if state.online { state.status } else { "off" }
                    ));
                });
        });
}

#[test]
fn architectural_materials_have_tangents_for_both_windings() {
    let mut house = House {
        ring: vec![[0., 0.], [8., 0.], [8., 12.], [0., 12.]],
        triangles: vec![],
        height: 6.,
        base: 1.,
    };
    for _ in 0..2 {
        let mut parts: [Batch; 5] = default();
        house.emit(&mut parts);
        assert!(parts[0].pos.len() > 4 * 6);
        let mut count = 0;
        for batch in parts.into_iter().skip(1).filter(|b| !b.pos.is_empty()) {
            let mesh = batch.mesh();
            assert!(mesh.contains_attribute(Mesh::ATTRIBUTE_TANGENT));
            count += 1;
        }
        assert_eq!(count, 2);
        house.ring.reverse();
    }
}

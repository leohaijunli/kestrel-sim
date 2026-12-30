use bevy::{
    pbr::{ExtendedMaterial, MaterialExtension},
    prelude::*,
    render::render_resource::AsBindGroup,
    shader::ShaderRef,
};
pub type Ground = ExtendedMaterial<StandardMaterial, Grass>;
#[derive(Asset, AsBindGroup, Reflect, Debug, Clone)]
pub struct Grass {
    #[texture(100)]
    #[sampler(101)]
    pub texture: Handle<Image>,
    #[texture(102)]
    #[sampler(103)]
    pub cover: Handle<Image>,
    #[texture(104)]
    meadow: Option<Handle<Image>>,
    #[texture(105)]
    meadow_detail: Option<Handle<Image>>,
    #[texture(106)]
    soil: Option<Handle<Image>>,
    #[texture(107)]
    soil_detail: Option<Handle<Image>>,
    #[texture(108)]
    pub satellite: Option<Handle<Image>>,
    #[uniform(109)]
    pub satellite_tint: Vec4,
    #[uniform(110)]
    pub recovery: f32,
    #[texture(111)]
    pub orbit: Option<Handle<Image>>,
    #[texture(112)]
    pub streamed: Option<Handle<Image>>,
    #[uniform(113)]
    pub patch_center: Vec2,
    #[uniform(114)]
    pub sectors: [Vec4;9],
}
impl MaterialExtension for Grass {
    fn fragment_shader() -> ShaderRef {
        "field/ground.wesl".into()
    }
}

// The farm survey is specific to the bundled Saanich patch.
pub fn populate(
    cover: &mut Cover,
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    assets: &AssetServer,
    elevation: impl Fn(f32, f32) -> f32,
) {
    scans(cover, commands, assets, &elevation);
    let mut seed = 431u32;
    let mut rand = || {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        (seed >> 8) as f32 / 16777216.
    };
    let cube = meshes.add(Cuboid::default());
    let palette = [
        0xddd7c2, 0x8c493b, 0x445060, 0xbec8c8, 0x2b3943, 0xf1ebd9, 0x677c79,
    ]
    .map(|c: u32| {
        materials.add(StandardMaterial {
            base_color: Color::srgb_u8((c >> 16) as u8, (c >> 8) as u8, c as u8),
            perceptual_roughness: 0.8,
            ..default()
        })
    });
    // Centre east/south, width, length, eaves, yaw, siding, roof.
    for (x, z, w, l, h, yaw, wall, roof) in [
        (-360., -266., 10., 27., 3.4, 0.09, 1, 3),
        (-364., -216., 14., 11., 3.6, 0.07, 0, 2),
        (-357., -220., 7., 11., 3.2, 0.07, 0, 2),
        (-330., -325., 14., 10., 3.2, 0., 0, 3),
        (-372., -330., 9., 13., 2.9, 0.21, 1, 6),
        (-347., -395., 15., 19., 6.2, 0.34, 0, 2),
        (-426., -440., 13., 14., 3.4, 0.22, 0, 3),
    ] {
        let q = Quat::from_rotation_y(yaw);
        let origin = Vec3::new(x, elevation(x, z), z);
        let pitch = 0.32_f32;
        let mut gables = Mesh::new(
            bevy::render::render_resource::PrimitiveTopology::TriangleList,
            bevy::asset::RenderAssetUsages::RENDER_WORLD,
        );
        let mut ends = Vec::new();
        for side in [-1., 1.] {
            ends.extend([
                [-side * w * 0.5, h, side * l * 0.5],
                [side * w * 0.5, h, side * l * 0.5],
                [0., h + w * 0.5 * pitch.tan(), side * l * 0.5],
            ]);
        }
        gables.insert_attribute(Mesh::ATTRIBUTE_POSITION, ends);
        gables.compute_normals();
        commands.spawn((
            Mesh3d(meshes.add(gables)),
            MeshMaterial3d(palette[wall].clone()),
            Transform::from_translation(origin).with_rotation(q),
        ));
        let mut part = |offset: Vec3, size: Vec3, angle: f32, i: usize| {
            commands.spawn((
                Mesh3d(cube.clone()),
                MeshMaterial3d(palette[i].clone()),
                Transform {
                    translation: origin + q * offset,
                    rotation: q * Quat::from_rotation_z(angle),
                    scale: size,
                },
            ));
        };
        part(Vec3::Y * (h * 0.5 - 0.5), Vec3::new(w, h + 1., l), 0., wall);

        for side in [-1., 1.] {
            part(
                Vec3::new(side * w * 0.25, h + w * 0.25 * pitch.tan(), 0.),
                Vec3::new((w * 0.5 + 0.52) / pitch.cos(), 0.19, l + 0.85),
                -side * pitch,
                roof,
            );
            // Gutters, corner downpipes and window mullions.
            part(
                Vec3::new(side * (w * 0.5 + 0.21), h - 0.17, 0.),
                Vec3::new(0.14, 0.13, l + 0.75),
                0.,
                2,
            );
            for end in [-1., 1.] {
                part(
                    Vec3::new(side * (w * 0.5 + 0.08), h * 0.49, end * (l * 0.5 - 0.18)),
                    Vec3::new(0.10, h, 0.10),
                    0.,
                    2,
                );
            }
            let count = (l / 3.) as usize;
            for j in 0..count {
                let p = Vec3::new(
                    side * w * 0.5,
                    h * 0.58,
                    l * ((j as f32 + 0.5) / count as f32 - 0.5),
                );
                part(p, Vec3::new(0.13, 1.42, 1.64), 0., 5);
                part(
                    p + Vec3::X * side * 0.12,
                    Vec3::new(0.04, 1.24, 0.06),
                    0.,
                    5,
                );
                part(
                    p + Vec3::X * side * 0.12 - Vec3::Y * 0.70,
                    Vec3::new(0.18, 0.07, 1.76),
                    0.,
                    5,
                );
                part(
                    p + Vec3::X * side * 0.07,
                    Vec3::new(0.08, 1.21, 1.42),
                    0.,
                    4,
                );
            }
            part(
                Vec3::new(0., 1.4, side * l * 0.5),
                Vec3::new(w * 0.36, 2.8, 0.16),
                0.,
                4,
            );
        }
    }
    // Keep the detailed meadow layer local. Split long strips into cells so
    // frustum culling and distance fades work independently for each lens.
    let grass = materials.add(StandardMaterial {
        cull_mode: None,
        perceptual_roughness: 1.,
        ..default()
    });
    for (x, z, w, d, n) in [
        (-26., -18., 52., 36., 18000),
        (-222., -197., 250., 6., 19000),
        (-165., -190., 200., 50., 23000),
        (-16., -140., 53., 130., 13000),
        (-390., -202., 143., 8., 8000),
        (-373., -290., 6., 64., 4500),
    ] {
        type Cell = (Vec<[f32; 3]>, Vec<[f32; 4]>);
        let mut cells = std::collections::BTreeMap::<(i32, i32), Cell>::new();
        for _ in 0..n {
            let a: f32 = x + w * rand();
            let b = z + d * rand();
            if a.hypot(b) < 6. {
                continue;
            }
            let cell = ((a / 24.).floor() as i32, (b / 24.).floor() as i32);
            let (pos, color) = cells.entry(cell).or_default();
            let y = elevation(a, b) - 0.03;
            let height = (0.1 + 0.28 * rand()) * if d < 10. { 1.5 } else { 0.7 };
            let tint = 0.55 + rand() * 0.7;
            for _ in 0..4 {
                let (s, c) = (rand() * std::f32::consts::TAU).sin_cos();
                let p = Vec3::new(a + 0.23 * s, y, b + 0.23 * c);
                let width = Vec3::new(c, 0., -s) * 0.027;
                pos.extend(
                    [
                        p - width,
                        p + width,
                        p + Vec3::new(0.13 * s, height, 0.13 * c),
                    ]
                    .map(|v| v.to_array()),
                );
                color.extend([
                    [0.037, 0.052, 0.012, 1.],
                    [0.054, 0.073, 0.016, 1.],
                    [0.28 * tint, 0.35 * tint, 0.093 * tint, 1.],
                ]);
            }
        }
        for (pos, color) in cells.into_values() {
            let mut mesh = Mesh::new(
                bevy::render::render_resource::PrimitiveTopology::TriangleList,
                bevy::asset::RenderAssetUsages::RENDER_WORLD,
            );
            mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, vec![[0., 1., 0.]; pos.len()]);
            mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, pos);
            mesh.insert_attribute(Mesh::ATTRIBUTE_COLOR, color);
            commands.spawn((
                Mesh3d(meshes.add(mesh)),
                MeshMaterial3d(grass.clone()),
                bevy::light::NotShadowCaster,
                bevy::camera::visibility::VisibilityRange {
                    start_margin: 0.0..0.0,
                    end_margin: 65.0..105.0,
                    use_aabb: true,
                },
            ));
        }
    }
}

// Build the turf pyramid once per load. Repeated UVs must be continuous
// across tile boundaries for hardware derivatives to select a stable LOD.
impl Grass {
    pub fn new(images: &mut Assets<Image>, cover: Cover) -> Self {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("assets/megascans");
        let mut load = |name: &str, srgb| {
            let pixels = image::open(root.join(name)).ok()?.into_rgba8();
            if pixels.dimensions() != (2048, 2048) {
                return None;
            }
            Some(images.add(repeat_image(pixels, srgb)))
        };
        let [meadow, meadow_detail, soil, soil_detail] =
            if cover.farm && std::env::var_os("KESTREL_NO_MEGASCANS").is_none() {
                [
                    load("meadow.png", true),
                    load("meadow_detail.png", false),
                    load("soil.png", true),
                    load("soil_detail.png", false),
                ]
            } else {
                [None, None, None, None]
            };
        Self {
            orbit: (cover.farm
                && crate::rail::enabled()
                && std::env::var_os("KESTREL_NO_ORBIT_INSET").is_none())
            .then(|| image::open(root.with_file_name("terrain").join("saanich_orbit.jpg")).ok())
            .flatten()
            .filter(|im| (im.width(), im.height()) == (4096, 4096))
            .map(|im| images.add(repeat_image(im.into_rgba8(), true))),
            satellite: None,
            streamed: None,
            patch_center: Vec2::ZERO,
            sectors:[Vec4::ZERO;9],
            satellite_tint: Vec4::ONE,
            recovery: 0.,
            texture: images.add(turf()),
            cover: images.add(cover.image()),
            meadow,
            meadow_detail,
            soil,
            soil_detail,
        }
    }
}

fn turf() -> Image {
    let pixels = image::load_from_memory(include_bytes!("../assets/field/grass.jpg"))
        .expect("bundled turf")
        .into_rgba8();
    repeat_image(pixels, true)
}
pub(super) fn repeat_image(pixels: image::RgbaImage, srgb: bool) -> Image {
    use bevy::image::{ImageAddressMode, ImageSampler, ImageSamplerDescriptor};
    use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
    // Prepare the complete image before creating the ground material so its
    // bind group never captures the default clamped single-level sampler.
    let n = pixels.width();
    assert!(n.is_power_of_two() && n == pixels.height());
    let mut img = Image::new(
        Extent3d {
            width: n,
            height: n,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        pixels.into_raw(),
        if srgb {
            TextureFormat::Rgba8UnormSrgb
        } else {
            TextureFormat::Rgba8Unorm
        },
        bevy::asset::RenderAssetUsages::RENDER_WORLD,
    );
    mip_chain(img.data.as_mut().unwrap(), n as usize);
    img.texture_descriptor.mip_level_count = n.ilog2() + 1;
    img.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
        address_mode_u: ImageAddressMode::Repeat,
        address_mode_v: ImageAddressMode::Repeat,
        anisotropy_clamp: 4,
        ..ImageSamplerDescriptor::linear()
    });
    img
}
fn mip_chain(data: &mut Vec<u8>, mut n: usize) {
    let mut start = 0;
    while n > 1 {
        let next = data.len();
        for y in (0..n).step_by(2) {
            for x in (0..n).step_by(2) {
                let i = start + 4 * (y * n + x);
                for c in 0..4 {
                    let a = i + c;
                    let b = a + n * 4;
                    data.push(
                        ((data[a] as u16
                            + data[a + 4] as u16
                            + data[b] as u16
                            + data[b + 4] as u16
                            + 2)
                            / 4) as u8,
                    );
                }
            }
        }
        start = next;
        n /= 2;
    }
}
#[test]
fn mip_levels_are_contiguous() {
    let mut data: Vec<u8> = (0..16).flat_map(|i| [i * 4, 0, 0, 255]).collect();
    mip_chain(&mut data, 4);
    assert_eq!(data.len(), 84);
    assert_eq!(&data[80..], &[30, 0, 0, 255]);
}

// Local root occlusion. R stores a smooth footprint, G identifies the
// surveyed farm. Both must remain zero on other maps.
#[derive(Default)]
pub struct Cover {
    pub farm: bool,
    pixels: Vec<u8>,
}
impl Cover {
    const SIDE: usize = 2048;
    pub fn stamp(&mut self, pos: Vec2, radius: f32) {
        if !self.farm || !pos.is_finite() || !(0.0..=10.).contains(&radius) || radius == 0. {
            return;
        }
        let side = Self::SIDE;
        let centre = pos * 2. + Vec2::splat(side as f32 * 0.5);
        let r = radius * 2.;
        if self.pixels.is_empty() {
            self.pixels = vec![0; side * side * 2];
        }
        for y in (centre.y - r).floor() as usize..((centre.y + r).ceil() as usize).min(side) {
            for x in (centre.x - r).floor() as usize..((centre.x + r).ceil() as usize).min(side) {
                let d =
                    Vec2::new(x as f32 + 0.5, y as f32 + 0.5).distance_squared(centre) / (r * r);
                let weight = (1. - d).max(0.).powi(2);
                let i = 2 * (y * side + x);
                self.pixels[i] = self.pixels[i].max((weight * 255.) as u8);
            }
        }
    }
    pub fn image(mut self) -> Image {
        use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
        let side = if self.pixels.is_empty() {
            self.pixels = vec![0, 0];
            1
        } else {
            Self::SIDE as u32
        };
        if self.farm {
            for v in self.pixels.iter_mut().skip(1).step_by(2) {
                *v = 255;
            }
        }
        Image::new(
            Extent3d {
                width: side,
                height: side,
                depth_or_array_layers: 1,
            },
            TextureDimension::D2,
            self.pixels,
            TextureFormat::Rg8Unorm,
            bevy::asset::RenderAssetUsages::RENDER_WORLD,
        )
    }
}
#[test]
fn cover_does_not_bleed_or_accumulate() {
    let mut c = Cover::default();
    c.stamp(Vec2::ZERO, 3.);
    assert!(c.pixels.is_empty());
    c.farm = true;
    c.stamp(Vec2::splat(0.25), 2.);
    c.stamp(Vec2::splat(0.25), 2.);
    let centre = 2 * (Cover::SIDE / 2 * Cover::SIDE + Cover::SIDE / 2);
    assert_eq!(c.pixels[centre], 255);
    assert_eq!(c.pixels[centre + 8], 0);
    assert!(c.pixels[centre + 4] < 255 && c.pixels[centre + 4] > 0);
    c.stamp(Vec2::new(-512., 511.), 6.);
    assert_eq!(c.pixels[0], 0);
}

fn placement_rng() -> impl FnMut() -> f32 {
    let mut seed = 7421u32;
    move || {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        (seed >> 8) as f32 / 16777216.
    }
}

// Coordinates in the surveyed field (east, south). Keep placement independent
// of the procedural foliage seed, so toggling the scans leaves other props fixed.
fn scans(
    cover: &mut Cover,
    commands: &mut Commands,
    assets: &AssetServer,
    height: &impl Fn(f32, f32) -> f32,
) {
    if std::env::var_os("KESTREL_NO_MEGASCANS").is_some() {
        return;
    }
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("assets");
    let mut random = placement_rng();
    let moss = "megascans/moss/scene.gltf";
    if root.join(moss).is_file() {
        let scene = assets.load(GltfAssetLabel::Scene(0).from_asset(moss));
        for (x, z, scale) in [
            (-4.8, 1.4, 0.58),
            (4.7, 2.3, 0.59),
            (-3.8, -4.7, 0.61),
            (2.1, -5.6, 0.57),
            (8.2, -4.2, 0.81),
            (-10., -8., 0.94),
            (-7.4, 7.3, 0.82),
            (3., 9., 0.96),
            (0., -14., 0.92),
        ] {
            // Bury the scan skirt. Only the uneven top of the ~10 cm mesh
            // should protrude through the flat pad, with a soft contact shadow.
            cover.stamp(Vec2::new(x, z), scale * 5.2);
            commands.spawn((
                WorldAssetRoot(scene.clone()),
                Transform::from_xyz(x, height(x, z) - 0.085, z)
                    .with_rotation(Quat::from_rotation_y(random() * std::f32::consts::TAU))
                    .with_scale(Vec3::new(scale, 1., scale)),
            ));
        }
    }
    let grass = "megascans/grass/scene.gltf";
    if !root.join(grass).is_file() {
        return;
    }
    let variants = [0, 3, 6, 1, 4, 7].map(|i| crate::vegetation::Plant::load(assets, grass, i));
    // Taper the cut grass near the pad. Use cheaper meshes for distant stands.
    for (cx, cz, w, d, n) in [
        (0., 0., 21., 18., 235),
        (0., -0.5, 10., 9., 100),
        (-149., -198., 138., 2., 94),
        (-5., -56., 25., 58., 90),
    ] {
        for _ in 0..n {
            let x = cx + (random() - 0.5) * w;
            let z = cz + (random() - 0.5) * d;
            let r = x.hypot(z);
            if r < 1.65 {
                continue;
            }
            let lod = if r > 9. { 3 } else { 0 };
            let size = (0.66 + random() * 0.64) * ((r - 1.) / 3.).clamp(0.38, 1.);
            cover.stamp(Vec2::new(x, z), 0.72 * size);
            let variant = lod + (random() * 3.) as usize;
            variants[variant].place(
                commands,
                Transform::from_xyz(x, height(x, z) - 0.009, z)
                    .with_rotation(Quat::from_rotation_y(random() * std::f32::consts::TAU))
                    .with_scale(Vec3::splat(size)),
                1.,
            );
        }
    }
}

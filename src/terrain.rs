//! Terrain: build a heightfield mesh from the Copernicus GLO-30 DEM plus an
//! Esri World Imagery aerial mosaic. See THIRD_PARTY_LICENSES.md - the albedo
//! is generated locally by `tools/fetch_scene.py` and is not committed.

use bevy::asset::RenderAssetUsages;
use bevy::prelude::*;
use bevy::render::mesh::{Indices, PrimitiveTopology};
use bevy::render::render_resource::TextureFormat;

/// Terrain scale + landing-pad definition for one site, read from
/// `assets/terrain/terrain_meta.json` at startup (see `tools/fetch_scene.py`).
/// The defaults keep the historical Saanich behaviour when no meta file exists.
#[derive(Clone, Resource)]
pub struct TerrainSpec {
    /// World scale: the patch maps to this many metres.
    pub patch_m: f32,
    /// Site elevation (landing pad) in metres MSL.
    pub pad_height: f32,
    /// Flattened landing pad radius (metres).
    pub pad_radius: f32,
}

impl Default for TerrainSpec {
    fn default() -> Self {
        Self {
            patch_m: 3000.0,
            pad_height: 19.1,
            pad_radius: 60.0,
        }
    }
}

impl TerrainSpec {
    /// Load from `assets/terrain/terrain_meta.json`; missing/invalid meta falls
    /// back to [`TerrainSpec::default`] and logs a warning.
    pub fn from_meta() -> Self {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("assets/terrain/terrain_meta.json");
        match std::fs::read_to_string(&path) {
            Ok(text) => match serde_json::from_str::<serde_json::Value>(&text) {
                Ok(v) => {
                    let f = |k: &str| v.get(k).and_then(|x| x.as_f64()).map(|x| x as f32);
                    let pad = f("pad_height_m").or_else(|| {
                        v.get("site")
                            .and_then(|s| s.get("pad_height_m"))
                            .and_then(|x| x.as_f64())
                            .map(|x| x as f32)
                    });
                    Self {
                        patch_m: f("patch_m").unwrap_or(3000.0),
                        pad_height: pad.unwrap_or(19.1),
                        pad_radius: f("pad_radius_m").unwrap_or(60.0),
                    }
                }
                Err(e) => {
                    warn!("terrain_meta.json invalid ({e}); using defaults");
                    Self::default()
                }
            },
            Err(e) => {
                warn!("no terrain_meta.json ({e}); using default Saanich terrain");
                Self::default()
            }
        }
    }
}

/// The world origin (0,0,0) is the landing pad surface, so terrain heights are
/// shifted down by the pad elevation. Heights above are metres MSL.
/// The shift equals `TerrainSpec::pad_height` (see `TerrainSpec::from_meta`).

/// Load the terrain heightmap via the asset server (asynchronously loaded).
pub fn load_heightmap(assets: &AssetServer) -> Handle<Image> {
    let meta =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("assets/terrain/terrain_meta.json");
    let lidar = std::fs::read(meta)
        .ok()
        .and_then(|bytes| serde_json::from_slice::<serde_json::Value>(&bytes).ok())
        .is_some_and(|v| v["surface"]["file"] == "terrain_surface.png");
    if lidar && std::env::var_os("KESTREL_BASE_DEM").is_none() {
        assets.load("terrain/terrain_surface.png")
    } else {
        assets.load("terrain/terrain_height.png")
    }
}

/// Load the satellite albedo via the asset server.
/// KESTREL_ALBEDO overrides the file name, e.g. KESTREL_ALBEDO=terrain_albedo_custom.png.
pub fn load_albedo(assets: &AssetServer) -> Handle<Image> {
    let name = std::env::var("KESTREL_ALBEDO")
        .or_else(|_| std::env::var("GZ_ALBEDO"))
        .unwrap_or_else(|_| "terrain_albedo.png".into());
    assets.load(format!("terrain/{name}"))
}

/// Load the terrain normal map via the asset server. Generated alongside the
/// albedo by `tools/fetch_scene.py`; adds surface micro-detail (rock/foliage
/// relief) that the base-colour-only material was missing.
pub fn load_normal_map(assets: &AssetServer) -> Handle<Image> {
    let name = std::env::var("KESTREL_NORMAL").unwrap_or_else(|_| "terrain_normal.png".into());
    assets.load(format!("terrain/{name}"))
}

/// Build a terrain mesh from a loaded height image.
///
/// `img` is an 8-bit or 16-bit greyscale heightmap; the red channel maps to
/// [HEIGHT_RANGE[0], HEIGHT_RANGE[1]] metres. The landing pad is flattened to
/// `spec.pad_height` and the whole mesh is shifted down by that amount so
/// y=0 is the pad.
/// Read one height sample in metres from a loaded heightmap.
///
/// The heightmap is a 16-bit single-channel PNG encoding a signed linear
/// range: `metres = value / 65535 * 1000 - 500`. Bevy hands us the decoded
/// bytes, so for `R16Uint` the sample is a big-endian u16 pair, while an
/// 8-bit image would simply be `byte / 255`. We detect the format and decode
/// accordingly.
pub(super) fn sample_height_m(img: &Image, idx_px: usize) -> f32 {
    let format = img.texture_descriptor.format;
    let data = match img.data.as_ref() {
        Some(d) => d.as_slice(),
        None => return 0.0,
    };
    // Bytes per texel for the channel layouts we handle.
    let stride: usize = match format {
        // 4 channels x 16-bit each.
        TextureFormat::Rgba16Unorm => 8,
        // 4 channels x 8-bit each.
        TextureFormat::Rgba8Unorm | TextureFormat::Rgba8UnormSrgb => 4,
        // 1 channel.
        TextureFormat::R16Unorm | TextureFormat::R16Uint => 2,
        TextureFormat::R8Unorm | TextureFormat::R8Uint => 1,
        _ => format.block_dimensions().0.max(1) as usize * 4,
    };
    let byte = idx_px * stride;
    match format {
        // 16-bit channels: value is stored little-endian in the first channel.
        TextureFormat::Rgba16Unorm | TextureFormat::R16Unorm => {
            let lo = *data.get(byte).unwrap_or(&0) as u16;
            let hi = *data.get(byte + 1).unwrap_or(&0) as u16;
            let v = (lo | (hi << 8)) as f32 / 65535.0;
            v * 1000.0 - 500.0
        }
        TextureFormat::R16Uint => {
            let hi = *data.get(byte).unwrap_or(&0) as u16;
            let lo = *data.get(byte + 1).unwrap_or(&0) as u16;
            let v = (hi << 8 | lo) as f32 / 65535.0;
            v * 1000.0 - 500.0
        }
        // 8-bit greyscale fallback (older assets): value/255 over 0..1000 m.
        TextureFormat::R8Uint | TextureFormat::R8Unorm => {
            let v = *data.get(byte).unwrap_or(&0) as f32 / 255.0;
            v * 1000.0 - 500.0
        }
        // Anything else (RGBA8 etc.): take the first channel, 8-bit.
        _ => {
            let v = *data.get(byte).unwrap_or(&0) as f32 / 255.0;
            v * 1000.0 - 500.0
        }
    }
}

// Non-uniform grid keeps full LiDAR resolution around home while
// limiting the triangle budget at the perimeter. Shared rows avoid cracks.
pub(super) fn mesh_axis(n: u32) -> Vec<u32> {
    (0..n)
        .filter(|&i| {
            let d = i.abs_diff(n / 2);
            n < 1000
                || i == 0
                || i == n - 1
                || d <= 260
                || (d <= 480 && d % 2 == 0)
                || (d <= 920 && d % 4 == 0)
                || d % 8 == 0
        })
        .collect()
}

pub fn heightfield_mesh(img: &Image, spec: &TerrainSpec) -> Mesh {
    let xs = mesh_axis(img.width());
    let zs = mesh_axis(img.height());
    let (w, h) = (xs.len() as u32, zs.len() as u32);
    let cell = spec.patch_m / (img.width() as f32 - 1.0);
    let rail = crate::rail::enabled();
    let pad_r2 = spec.pad_radius * spec.pad_radius;

    let mut positions = Vec::with_capacity((w * h) as usize);
    let mut uvs = Vec::with_capacity((w * h) as usize);
    let mut indices = Vec::with_capacity((w * h) as usize * 6);

    for &z in &zs {
        for &x in &xs {
            let mut elev = sample_height_m(img, (z * img.width() + x) as usize);
            let wx = (x as f32 - (img.width() as f32 - 1.0) * 0.5) * cell;
            let wz = (z as f32 - (img.height() as f32 - 1.0) * 0.5) * cell;
            // Flatten the landing pad with a smooth blend at the rim.
            let d2 = wx * wx + wz * wz;
            if d2 < pad_r2 * 2.25 {
                let t =
                    ((d2.sqrt() - spec.pad_radius * 0.6) / (spec.pad_radius * 0.9)).clamp(0.0, 1.0);
                elev = spec.pad_height * (1.0 - t) + elev * t;
            }
            if rail {
                let margin = ((wx - 125.).abs() - 127.).max((wz - 80.).abs() - 32.);
                let t = (margin / 12.).clamp(0., 1.);
                elev = spec.pad_height + (elev - spec.pad_height) * t * t * (3. - 2. * t);
            }
            positions.push([wx, elev - spec.pad_height, wz]);
            uvs.push([
                x as f32 / (img.width() as f32 - 1.0),
                z as f32 / (img.height() as f32 - 1.0),
            ]);
        }
    }
    for z in 0..(h - 1) {
        for x in 0..(w - 1) {
            let i = z * w + x;
            // Counter-clockwise when viewed from +Y so the ground faces up.
            indices.push(i);
            indices.push(i + w);
            indices.push(i + 1);
            indices.push(i + 1);
            indices.push(i + w);
            indices.push(i + w + 1);
        }
    }

    let mut mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    );
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, uvs);
    mesh.insert_indices(Indices::U32(indices));
    mesh.compute_normals();
    mesh
}

/// Spawn the terrain once BOTH the heightmap and the albedo have loaded.
/// The albedo is a 2048x2048 PNG decoded off the main thread, so it can lag
/// the 300x300 heightmap by a second; spawning early would bake a flat green
/// fallback into the material. Returns true once the entity exists.
pub fn spawn_terrain_if_ready(
    bases: &crate::tiles::TreeBases,
    assets: &AssetServer,
    ground: &mut Assets<crate::field::Ground>,
    horizons: &mut Assets<crate::horizon::Horizon>,
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    images: &mut Assets<Image>,
    height: &Handle<Image>,
    albedo: &Handle<Image>,
    normal: &Handle<Image>,
    spawned: &mut bool,
    spec: &TerrainSpec,
    wet: f32,
) -> bool {
    if *spawned {
        return true;
    }
    let Some(himg) = images.get(height) else {
        return false;
    };
    info!(
        "height image: {}x{} format={:?} data_bytes={} first_px_elev={:.1} m",
        himg.width(),
        himg.height(),
        himg.texture_descriptor.format,
        himg.data.as_ref().map(|d| d.len()).unwrap_or(0),
        sample_height_m(himg, 0),
    );
    let Some(_aimg) = images.get(albedo) else {
        return false;
    };
    let Some(_nimg) = images.get(normal) else {
        return false;
    };
    // Report what the decoder actually produced, so a corrupt or empty GPU
    // texture can be told apart from a lighting or camera problem.
    {
        let a = images.get(albedo).unwrap();
        let n = a.data.as_ref().map(|d| d.len()).unwrap_or(0);
        let first_pixel: Vec<u32> = a
            .data
            .as_ref()
            .map(|d| (0..4).map(|i| *d.get(i).unwrap_or(&0) as u32).collect())
            .unwrap_or_default();
        let mid_pixel: Vec<u32> = a
            .data
            .as_ref()
            .map(|d| {
                let off = (a.width() as usize / 2 * a.height() as usize / 2) * 4;
                (0..4)
                    .map(|i| *d.get(off + i).unwrap_or(&0) as u32)
                    .collect()
            })
            .unwrap_or_default();
        info!(
            "albedo decoded: {}x{} format={:?} data_bytes={} px0={:?} pxCentre={:?}",
            a.width(),
            a.height(),
            a.texture_descriptor.format,
            n,
            first_pixel,
            mid_pixel
        );
    }
    let mesh = heightfield_mesh(himg, spec);
    info!(
        "spawning terrain: {}x{} height, albedo {}x{}",
        himg.width(),
        himg.height(),
        images.get(albedo).map(|i| i.width()).unwrap_or(0),
        images.get(albedo).map(|i| i.height()).unwrap_or(0),
    );
    // DIAGNOSTIC switch: KESTREL_FLAT_RED=1 renders the terrain untextured and
    // emissive (a red frame means mesh + lighting are fine). KESTREL_TEX_PLANE=1
    // additionally spawns a 200 m quad 40 m above the pad using the same albedo
    // handle, unlit, so we can tell a broken texture from a lighting problem.
    // Diagnostic overrides are debug-build only: a release build should never
    // silently pick up a leftover KESTREL_FLAT_RED/TEX_PLANE env var (e.g. a
    // CI variable collision) and render an unexpected scene with no hint why.
    let flat_red = cfg!(debug_assertions) && std::env::var("KESTREL_FLAT_RED").is_ok();
    let mat = if flat_red {
        info!("diagnostic: flat emissive red terrain (no texture)");
        StandardMaterial {
            base_color: Color::srgb(1.0, 0.0, 0.0),
            emissive: LinearRgba::rgb(0.8, 0.05, 0.05),
            perceptual_roughness: 1.0,
            ..default()
        }
    } else {
        // Lit PBR: the relief must cast shadows, otherwise hills and flat
        // ground look identical from above. The Esri mosaic is already
        // display-referred, so keep albedo near 1.0 and let the sun shape it.
        // The normal map adds surface micro-detail (rock/foliage relief) on
        // top of the heightfield mesh's own resolution.
        StandardMaterial {
            base_color_texture: Some(albedo.clone()),
            base_color: Color::srgb(0.92 - 0.19 * wet, 0.96 - 0.17 * wet, 0.95 - 0.13 * wet),
            normal_map_texture: (himg.width() < 1000).then(|| normal.clone()),
            perceptual_roughness: 0.92 - 0.42 * wet,
            metallic: 0.0,
            ..default()
        }
    };
    if cfg!(debug_assertions) && std::env::var("KESTREL_TEX_PLANE").is_ok() {
        let white = std::env::var("KESTREL_WHITE_PLANE").is_ok();
        info!(
            "diagnostic: spawning {} plane at y=60",
            if white { "white" } else { "albedo" }
        );
        let mut quad = Mesh::new(
            PrimitiveTopology::TriangleList,
            RenderAssetUsages::RENDER_WORLD,
        );
        let s = 300.0f32;
        quad.insert_attribute(
            Mesh::ATTRIBUTE_POSITION,
            vec![[-s, 60.0, -s], [s, 60.0, -s], [s, 60.0, s], [-s, 60.0, s]],
        );
        quad.insert_attribute(
            Mesh::ATTRIBUTE_UV_0,
            vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]],
        );
        quad.insert_indices(Indices::U32(vec![0, 1, 2, 0, 2, 3]));
        let mat = if white {
            StandardMaterial {
                base_color: Color::srgb(1.0, 1.0, 1.0),
                emissive: LinearRgba::rgb(1.0, 1.0, 1.0),
                perceptual_roughness: 1.0,
                ..default()
            }
        } else {
            StandardMaterial {
                base_color_texture: Some(albedo.clone()),
                base_color: Color::srgb(1.0, 1.0, 1.0),
                emissive: LinearRgba::rgb(1.0, 1.0, 1.0),
                perceptual_roughness: 1.0,
                ..default()
            }
        };
        commands.spawn((
            Mesh3d(meshes.add(quad)),
            MeshMaterial3d(materials.add(mat)),
            Transform::IDENTITY,
        ));
    }
    let mut distant = None;
    let mut cover = crate::field::Cover::default();
    if himg.width() == 3001 && himg.height() == 3001 && spec.patch_m == 3000. {
        let meta = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("assets/terrain/terrain_meta.json");
        let site = std::fs::read(meta)
            .ok()
            .and_then(|m| serde_json::from_slice::<serde_json::Value>(&m).ok());
        if site
            .is_some_and(|m| m["site"]["lat_deg"] == 48.55614 && m["site"]["lon_deg"] == -123.38194)
        {
            distant = Some(crate::horizon::build(himg, spec.pad_height));
            if std::env::var_os("KESTREL_NO_DETAIL").is_none()
                && std::env::var_os("KESTREL_NO_TILES").is_none()
            {
                cover.farm = true;
                for &(pos, r) in &bases.0 {
                    cover.stamp(pos, r);
                }
                crate::field::populate(&mut cover, commands, meshes, materials, assets, |x, z| {
                    let i = (z.round() + 1500.) as usize * 3001 + (x.round() + 1500.) as usize;
                    let blend = ((x.hypot(z) - spec.pad_radius * 0.6) / (spec.pad_radius * 0.9))
                        .clamp(0., 1.);
                    (sample_height_m(himg, i) - spec.pad_height) * blend
                });
            }
        }
    }
    let satellite = distant.map(|remote| {
        let rgb = images.add(crate::horizon::satellite());
        for (patch, part) in remote {
            let material = crate::horizon::Horizon {
                base: StandardMaterial {
                    base_color: mat.base_color,
                    perceptual_roughness: mat.perceptual_roughness,
                    ..default()
                },
                extension: patch.relief(rgb.clone()),
            };
            commands.spawn((
                patch,
                Mesh3d(meshes.add(part)),
                MeshMaterial3d(horizons.add(material)),
                bevy::light::NotShadowCaster,
                bevy::light::NotShadowReceiver,
            ));
        }
        rgb
    });
    let surface = Mesh3d(meshes.add(mesh));
    if flat_red || std::env::var_os("KESTREL_NO_DETAIL").is_some() {
        commands.spawn((surface, MeshMaterial3d(materials.add(mat))));
    } else {
        let mut extension = crate::field::Grass::new(images, cover);
        extension.satellite = satellite;
        extension.recovery = if crate::rail::enabled() { 1. } else { 0. };
        extension.satellite_tint = mat.base_color.to_linear().to_vec4();
        commands.spawn((
            surface,
            MeshMaterial3d(ground.add(crate::field::Ground {
                base: mat,
                extension,
            })),
        ));
    }
    *spawned = true;
    true
}

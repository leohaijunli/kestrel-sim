//! Local 3D Tiles 1.1, explicit additive hierarchy, Z-up local ENU metres.
use bevy::prelude::*;
use serde::Deserialize;
use std::path::{Component as Part, Path};

#[derive(Deserialize)]
struct Tile {
    transform: Option<[f32; 16]>,
    content: Option<Content>,
    #[serde(default)]
    children: Vec<Tile>,
}
#[derive(Deserialize)]
struct Content {
    uri: String,
}

#[derive(Deserialize)]
struct Set {
    root: Tile,
    extras: Option<Site>,
}
#[derive(Deserialize)]
struct Site {
    lat_deg: f64,
    lon_deg: f64,
}

fn visit(tile: Tile, parent: Mat4, emit: &mut impl FnMut(String, Transform)) {
    let world = parent
        * tile
            .transform
            .map(|m| Mat4::from_cols_array(&m))
            .unwrap_or(Mat4::IDENTITY);
    if let Some(c) = tile.content {
        let path = Path::new(&c.uri);
        if c.uri.ends_with(".glb") && path.components().all(|p| matches!(p, Part::Normal(_))) {
            // glTF is Y-up. Convert to Z-up before applying the tile matrix.
            emit(
                c.uri,
                Transform::from_matrix(world * Mat4::from_rotation_x(std::f32::consts::FRAC_PI_2)),
            );
        }
    }
    for child in tile.children {
        visit(child, world, emit)
    }
}

#[derive(Resource, Default)]
pub struct TreeBases(pub Vec<(Vec2, f32)>);

fn stand_height(t: &Transform) -> f32 {
    // The tile matrix converts glTF local Y into world up.
    (t.rotation * Vec3::Y * t.scale.y).length()
}

pub fn load(mut commands: Commands, assets: Res<AssetServer>, mut bases: ResMut<TreeBases>) {
    if std::env::var_os("KESTREL_NO_TILES").is_some() {
        return;
    }
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("assets");
    let Ok(data) = std::fs::read(root.join("tiles/tileset.json")) else {
        return;
    };
    let Ok(set) = serde_json::from_slice::<Set>(&data) else {
        warn!("Invalid local tileset");
        return;
    };
    if let Some(site) = set.extras {
        let meta = std::fs::read(root.join("terrain/terrain_meta.json"))
            .ok()
            .and_then(|b| serde_json::from_slice::<serde_json::Value>(&b).ok());
        if !meta.is_some_and(|m| {
            m["site"]["lat_deg"].as_f64() == Some(site.lat_deg)
                && m["site"]["lon_deg"].as_f64() == Some(site.lon_deg)
        }) {
            return;
        }
    }
    // Replace selected crowns in place, never invent a new tree location.
    let paths = ["megascans/aspenA.glb", "megascans/aspenB.glb"];
    let shrub = "megascans/willow/scene.gltf";
    let plants = (std::env::var_os("KESTREL_NO_MEGASCANS").is_none()
        && std::env::var_os("KESTREL_NO_DETAIL").is_none()
        && paths.iter().all(|p| root.join(p).is_file())
        && root.join(shrub).is_file())
    .then(|| {
        (
            paths.map(|p| crate::vegetation::Plant::load(&assets, p, 0)),
            [2, 5, 9].map(|i| crate::vegetation::Plant::load(&assets, shrub, i)),
        )
    });
    let mut count = 0;
    let mut replaced = 0;
    visit(
        set.root,
        Mat4::from_rotation_x(-std::f32::consts::FRAC_PI_2),
        &mut |uri, tf| {
            if let Some((aspens, willows)) = &plants {
                let h = stand_height(&tf);
                let pos = tf.translation.xz();
                let variant = count % 2;
                if pos.length() < 325. && matches!(uri.as_str(), "tree2.glb" | "tree3.glb") {
                    if h < 9. {
                        willows[count % 3].place(
                            &mut commands,
                            Transform {
                                scale: Vec3::splat(0.92),
                                ..tf
                            },
                            0.38,
                        );
                    } else if replaced < 14 {
                        let scale = h / [14.61, 10.84][variant];
                        aspens[variant].place(
                            &mut commands,
                            Transform {
                                scale: Vec3::new(scale * 1.28, scale, scale * 1.28),
                                ..tf
                            },
                            0.065,
                        );
                        bases.0.push((pos, (h * 0.24).clamp(1.2, 8.)));
                        replaced += 1;
                        count += 1;
                        return;
                    }
                }
            }
            commands.spawn((
                WorldAssetRoot(
                    assets.load(GltfAssetLabel::Scene(0).from_asset(format!("tiles/{uri}"))),
                ),
                tf,
            ));
            // Bundled meshes have a separate leaf primitive. Reuse it, without
            // duplicating the trunk, to fill gaps inside large nearby crowns.
            if matches!(
                uri.as_str(),
                "tree0.glb" | "tree1.glb" | "tree2.glb" | "tree3.glb"
            ) {
                let h = stand_height(&tf);
                let pos = tf.translation.xz();
                bases.0.push((pos, (h * 0.24).clamp(1.2, 8.)));
                if h > 10. && pos.length() < 390. && std::env::var_os("KESTREL_NO_DETAIL").is_none()
                {
                    let phase = (pos.x * 0.71 + pos.y * 0.49).sin();
                    let mut inner = tf;
                    inner.rotation *= Quat::from_rotation_y(1.8 + phase * 0.63);
                    inner.scale *= Vec3::new(0.92, 0.87 + 0.06 * phase, 0.87);
                    inner.translation.y += h * 0.05;
                    let path = format!("tiles/{uri}");
                    commands.spawn((
                        Mesh3d(
                            assets.load(
                                GltfAssetLabel::Primitive {
                                    mesh: 0,
                                    primitive: 1,
                                }
                                .from_asset(path.clone()),
                            ),
                        ),
                        // Bevy 0.20 stores the PBR conversion under /std.
                        MeshMaterial3d::<StandardMaterial>(
                            assets.load(format!("{path}#Material1/std")),
                        ),
                        inner,
                    ));
                }
            }
            count += 1;
        },
    );
    info!("Local 3D Tiles: {count} GLB placements");
}

#[test]
fn enu_to_bevy() {
    let tile:Tile=serde_json::from_str(r#"{"transform":[1,0,0,0,0,1,0,0,0,0,1,0,2,3,4,1],"children":[{"content":{"uri":"a.glb"}},{"content":{"uri":"../bad.glb"}}]}"#).unwrap();
    let mut out = vec![];
    visit(
        tile,
        Mat4::from_rotation_x(-std::f32::consts::FRAC_PI_2),
        &mut |_, t| out.push(t),
    );
    assert_eq!(out.len(), 1);
    assert!(out[0].translation.distance(Vec3::new(2., 4., -3.)) < 1e-5);
}

#[test]
fn bundled_tiles_reference_local_glbs() {
    let base = Path::new(env!("CARGO_MANIFEST_DIR")).join("assets/tiles");
    let set: Set =
        serde_json::from_slice(&std::fs::read(base.join("tileset.json")).unwrap()).unwrap();
    let total = set.root.children.len();
    let mut count = 0;
    visit(set.root, Mat4::IDENTITY, &mut |uri, tf| {
        assert!(base.join(uri).is_file());
        assert!(tf.translation.is_finite() && tf.scale.min_element() > 0.);
        count += 1;
    });
    assert!(count > 0);
    assert_eq!(count, total);
}

// Validate the same root transforms used by the renderer against the
// unmodified ENU catalogue, including the open foreground of the farm.
#[test]
fn farm_tree_roots_match_source_coordinates() {
    let set: Set = serde_json::from_str(include_str!("../assets/tiles/tileset.json")).unwrap();
    let source: Vec<_> = set
        .root
        .children
        .iter()
        .map(|tile| {
            let m = tile.transform.unwrap();
            Vec2::new(m[12], -m[13])
        })
        .collect();
    let mut roots = Vec::new();
    visit(
        set.root,
        Mat4::from_rotation_x(-std::f32::consts::FRAC_PI_2),
        &mut |_, tf| roots.push(tf.translation.xz()),
    );
    assert_eq!(roots.len(), source.len());
    for (root, point) in roots.iter().zip(source) {
        assert!(root.distance(point) < 0.001);
        assert!(
            root.length() > 190.,
            "check new foreground point against survey data"
        );
    }
}

// Only the surveyed tree assets use this leaf treatment. Aircraft decals
// and other imported glTF materials retain their original cutoffs.
pub fn foliage(
    mut events: MessageReader<AssetEvent<StandardMaterial>>,
    server: Res<AssetServer>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    for event in events.read() {
        let AssetEvent::Added { id } = *event else {
            continue;
        };
        let Some(path) = server.get_path(id) else {
            continue;
        };
        let Some(i) = [
            "tiles/tree0.glb",
            "tiles/tree1.glb",
            "tiles/tree2.glb",
            "tiles/tree3.glb",
        ]
        .iter()
        .position(|s| path.path() == Path::new(s)) else {
            continue;
        };
        let Some(mut mat) = materials.get_mut(id) else {
            continue;
        };
        if matches!(mat.alpha_mode, AlphaMode::Mask(_)) {
            mat.alpha_mode = AlphaMode::AlphaToCoverage;
            mat.perceptual_roughness = 0.86;
            let [r, g, b] = [
                [0.68, 0.83, 0.73],
                [0.85, 0.94, 0.79],
                [1.0, 0.97, 0.74],
                [0.85, 0.97, 0.84],
            ][i];
            mat.base_color = Color::linear_rgb(r, g, b);
        }
    }
}

#[test]
fn spawned_woody_models_stay_on_catalogue_points() {
    if std::env::var_os("KESTREL_NO_TILES").is_some() {
        return;
    }
    // Exercise both spawn paths: the previous arbitrary groves were in
    // field::populate, outside the catalogue loader.
    fn field(
        mut commands: Commands,
        server: Res<AssetServer>,
        mut meshes: ResMut<Assets<Mesh>>,
        mut materials: ResMut<Assets<StandardMaterial>>,
    ) {
        let mut cover = crate::field::Cover::default();
        cover.farm = true;
        crate::field::populate(
            &mut cover,
            &mut commands,
            &mut meshes,
            &mut materials,
            &server,
            |_, _| 0.,
        );
    }
    let mut app = App::new();
    app.add_plugins((MinimalPlugins, AssetPlugin::default()))
        .init_asset::<WorldAsset>()
        .init_asset::<Mesh>()
        .init_asset::<StandardMaterial>()
        .init_resource::<TreeBases>()
        .add_systems(Startup, (load, field));
    app.update();
    let set: Set = serde_json::from_str(include_str!("../assets/tiles/tileset.json")).unwrap();
    let source: Vec<_> = set
        .root
        .children
        .iter()
        .map(|tile| {
            let m = tile.transform.unwrap();
            Vec2::new(m[12], -m[13])
        })
        .collect();
    let world = app.world_mut();
    let mut roots = world.query::<(&Transform, Option<&WorldAssetRoot>, Option<&Mesh3d>)>();
    let actual: Vec<_> = roots
        .iter(world)
        .filter_map(|(tf, scene, mesh)| {
            let path = scene
                .and_then(|s| s.0.path())
                .or_else(|| mesh.and_then(|m| m.0.path()))?
                .path();
            if path.starts_with("megascans/grass") || path.starts_with("megascans/moss") {
                return None;
            }
            Some(tf.translation.xz())
        })
        .collect();
    assert!(actual.len() >= source.len());
    for p in &actual {
        assert!(
            source.iter().any(|a| a.distance(*p) < 0.001),
            "no location data for {p}"
        );
    }
    for p in &source {
        assert!(
            actual.iter().any(|a| a.distance(*p) < 0.001),
            "missing location {p}"
        );
    }
}

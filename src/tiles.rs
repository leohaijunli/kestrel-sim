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

pub fn load(
    finishes: Res<crate::survey::Finishes>,
    mut commands: Commands,
    assets: Res<AssetServer>,
    mut bases: ResMut<TreeBases>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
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
    if let Some(site) = &set.extras {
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
    let mut stands = Vec::new();
    visit(
        set.root,
        Mat4::from_rotation_x(-std::f32::consts::FRAC_PI_2),
        &mut |uri, tf| {
            if let Some(i) = NAMES.iter().position(|s| *s == uri) {
                stands.push((i, tf));
            } else {
                commands.spawn((
                    WorldAssetRoot(
                        assets.load(GltfAssetLabel::Scene(0).from_asset(format!("tiles/{uri}"))),
                    ),
                    tf,
                ));
            }
        },
    );
    if let Ok(bytes) = std::fs::read(root.join("tiles/saanich.json")) {
        if let Ok(s) = serde_json::from_slice::<crate::survey::Survey>(&bytes) {
            if set
                .extras
                .as_ref()
                .is_some_and(|p| p.lat_deg == s.lat_deg && p.lon_deg == s.lon_deg)
            {
                s.spawn(&mut commands, &mut meshes, &mut materials);
                s.houses(&mut commands, &mut meshes, &finishes);
                extend(&mut stands, &s);
            }
        }
    }
    plant(
        stands,
        &mut commands,
        &assets,
        &mut meshes,
        Some(&mut bases),
    );
}
pub fn extend(stands: &mut Vec<(usize, Transform)>, s: &crate::survey::Survey) {
    for &[x, n, y, h] in &s.trees {
        let phase = (x * 0.267 + n * 0.731).sin();
        let w = h.min(22.) * (1.12 + 0.15 * phase);
        let tf = Transform::from_xyz(x, y, -n)
            .with_rotation(Quat::from_rotation_y(phase * 3.14))
            .with_scale(Vec3::new(w, h, w));
        let variant = if h > 18. && phase < 0.3 { 0 } else { 2 };
        stands.push((variant + usize::from(phase > 0.), tf));
    }
}
pub fn plant(
    stands: Vec<(usize, Transform)>,
    commands: &mut Commands,
    assets: &AssetServer,
    meshes: &mut Assets<Mesh>,
    mut bases: Option<&mut TreeBases>,
) -> Vec<Entity> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("assets");
    let mut ids = Vec::new();
    let detailed = std::env::var_os("KESTREL_NO_DETAIL").is_none();
    let near = detailed
        && std::env::var_os("KESTREL_NO_MEGASCANS").is_none()
        && EPIC.iter().all(|path| root.join(path).is_file());
    let far: Vec<_> = (0..4)
        .map(|i| meshes.add(crate::survey::crown(i)))
        .collect();
    let foliage: [Handle<StandardMaterial>; 4] =
        NAMES.map(|uri| assets.load(format!("tiles/{uri}#Material1/std")));
    for (i, tf) in stands {
        if let Some(bases) = bases.as_deref_mut() {
            bases.0.push((
                tf.translation.xz(),
                (stand_height(&tf) * 0.24).clamp(1.2, 8.),
            ));
        }
        ids.push(
            commands
                .spawn((
                    Mesh3d(far[i].clone()),
                    MeshMaterial3d(foliage[i].clone()),
                    tf,
                    Tree {
                        variant: i,
                        near: near && i >= 2,
                        level: 0,
                        active: Vec::new(),
                    },
                ))
                .id(),
        );
    }
    ids
}

const NAMES: [&str; 4] = ["tree0.glb", "tree1.glb", "tree2.glb", "tree3.glb"];
const EPIC: [&str; 3] = [
    "megascans/aspenA.glb",
    "megascans/aspenB.glb",
    "megascans/willow/scene.gltf",
];
#[derive(Component)]
pub struct Tree {
    variant: usize,
    near: bool,
    level: u8,
    pub active: Vec<Entity>,
}

// Keep the cheap crown until the GLB and material have finished loading.
// Budget applies to instances, not species. Strong handles survive a camera cut.
pub fn detail(
    mut commands: Commands,
    camera: Query<&Transform, With<crate::OrbitCamera>>,
    mut trees: Query<(Entity, &Transform, &mut Tree, &mut Visibility)>,
    server: Res<AssetServer>,
    mut pool: Local<Option<[crate::vegetation::Plant; 3]>>,
    mut last: Local<Option<(usize, usize)>>,
) {
    let Ok(cam) = camera.single() else { return };
    let mut candidates = Vec::new();
    for (id, tf, tree, _) in &trees {
        if tree.near {
            let d = tf.translation.distance(cam.translation);
            let score = if tree.level == 2 { d - 16. } else { d };
            if score < 170. {
                candidates.push((score, id));
            }
        }
    }
    candidates.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
    candidates.truncate(24);
    if !candidates.is_empty() && pool.is_none() {
        *pool = Some(std::array::from_fn(|i| {
            crate::vegetation::Plant::load(&server, EPIC[i], if i == 2 { 2 } else { 0 })
        }));
    }
    let selected: std::collections::HashSet<_> = candidates.iter().map(|p| p.1).collect();
    let mut counts = (0, 0);
    for (id, tf, mut tree, mut vis) in &mut trees {
        let d = tf.translation.distance(cam.translation);
        let h = stand_height(tf);
        let index = if h < 7. { 2 } else { tree.variant % 2 };
        let scan = pool
            .as_ref()
            .map(|p| &p[index])
            .filter(|p| selected.contains(&id) && p.ready(&server));
        let level = if scan.is_some() {
            2
        } else if d < if tree.level == 0 { 370. } else { 410. } {
            1
        } else {
            0
        };
        counts.0 += usize::from(level == 1);
        counts.1 += usize::from(level == 2);
        if tree.level == level {
            continue;
        }
        for entity in tree.active.drain(..) {
            commands.entity(entity).despawn();
        }
        *vis = if level == 0 {
            Visibility::Inherited
        } else {
            Visibility::Hidden
        };
        if let Some(plant) = scan {
            let scale = h / [14.61, 10.84, 1.856][index];
            let width = if index == 2 {
                scale * 0.56
            } else {
                scale * 1.32
            };
            let root = Transform {
                scale: Vec3::new(width, scale, width),
                ..*tf
            };
            tree.active.push(plant.place(&mut commands, root, 0.065));
        } else if level == 1 {
            let path = format!("tiles/{}", NAMES[tree.variant]);
            for primitive in 0..2 {
                tree.active.push(
                    commands
                        .spawn((
                            Mesh3d(
                                server.load(
                                    GltfAssetLabel::Primitive { mesh: 0, primitive }
                                        .from_asset(path.clone()),
                                ),
                            ),
                            MeshMaterial3d::<StandardMaterial>(
                                server.load(format!("{path}#Material{primitive}/std")),
                            ),
                            *tf,
                        ))
                        .id(),
                );
            }
        }
        tree.level = level;
    }
    if *last != Some(counts) && std::env::var_os("KESTREL_FRAMES").is_some() {
        eprintln!("canopy LOD medium={} megascans={}", counts.0, counts.1);
        *last = Some(counts);
    }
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
        .init_asset::<Image>()
        .init_resource::<crate::survey::Finishes>()
        .init_resource::<TreeBases>()
        .add_systems(Startup, (load, field));
    app.update();
    let set: Set = serde_json::from_str(include_str!("../assets/tiles/tileset.json")).unwrap();
    let mut source: Vec<_> = set
        .root
        .children
        .iter()
        .map(|tile| {
            let m = tile.transform.unwrap();
            Vec2::new(m[12], -m[13])
        })
        .collect();
    let survey: crate::survey::Survey =
        serde_json::from_str(include_str!("../assets/tiles/saanich.json")).unwrap();
    source.extend(survey.trees.iter().map(|[x, n, _, _]| Vec2::new(*x, -*n)));
    let world = app.world_mut();
    let mut roots = world.query::<(
        &Transform,
        Option<&WorldAssetRoot>,
        Option<&Mesh3d>,
        Option<&Tree>,
    )>();
    let mut actual: Vec<_> = roots
        .iter(world)
        .filter_map(|(tf, scene, mesh, tree)| {
            if tree.is_some() {
                return Some(tf.translation.xz());
            }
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
    // Check the complete one-to-one inventory, including procedural far meshes.
    assert_eq!(actual.len(), source.len());
    for points in [&mut actual, &mut source] {
        points.sort_by_key(|p| ((p.x * 100.).round() as i32, (p.y * 100.).round() as i32));
    }
    for (p, q) in actual.iter().zip(source) {
        assert!(p.distance(q) < 0.001, "misplaced root {p} vs {q}");
    }
}

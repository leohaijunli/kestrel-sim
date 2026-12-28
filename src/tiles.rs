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

pub fn load(mut commands: Commands, assets: Res<AssetServer>) {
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
    let mut count = 0;
    visit(
        set.root,
        Mat4::from_rotation_x(-std::f32::consts::FRAC_PI_2),
        &mut |uri, tf| {
            commands.spawn((
                WorldAssetRoot(
                    assets.load(GltfAssetLabel::Scene(0).from_asset(format!("tiles/{uri}"))),
                ),
                tf,
            ));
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

//! Shared mesh + material pairs let Bevy batch opaque and alpha-mask draws.
//! Only instance transforms change. Replay time is the animation clock.
use crate::SimResource;
use bevy::prelude::*;

#[derive(Resource)]
pub struct Wind(pub Vec2);

#[derive(Clone)]
pub struct Plant {
    mesh: Handle<Mesh>,
    material: Handle<StandardMaterial>,
    local: Transform,
}

impl Plant {
    pub fn ready(&self, server: &AssetServer) -> bool {
        server.is_loaded_with_dependencies(self.mesh.id())
            && server.is_loaded_with_dependencies(self.material.id())
    }
    pub fn load(server: &AssetServer, path: &'static str, mesh: usize) -> Self {
        // The standard Quixel plant GLTFs have centimetre vertices and a
        // +90 degree X node rotation. The baked aspen GLBs are Y-up metres.
        let local = if path.ends_with(".gltf") {
            Transform::from_rotation(Quat::from_rotation_x(std::f32::consts::FRAC_PI_2))
                .with_scale(Vec3::splat(0.01))
        } else {
            Transform::IDENTITY
        };
        Self {
            mesh: server.load(GltfAssetLabel::Primitive { mesh, primitive: 0 }.from_asset(path)),
            material: server.load(format!("{path}#Material0/std")),
            local,
        }
    }
    pub fn place(&self, commands: &mut Commands, root: Transform, flex: f32) -> Entity {
        let tf = root.mul_transform(self.local);
        commands
            .spawn((
                Mesh3d(self.mesh.clone()),
                MeshMaterial3d(self.material.clone()),
                tf,
                Sway {
                    rest: tf.rotation,
                    flex,
                },
            ))
            .id()
    }
}

#[derive(Component)]
pub struct Sway {
    rest: Quat,
    flex: f32,
}

fn bend(pos: Vec3, wind: Vec2, aircraft: Vec3, motor: f32, t: f32, flex: f32) -> Quat {
    let p = pos.xz();
    let phase = p.dot(Vec2::new(0.35, 0.19));
    let gust = 0.68 + 0.23 * (t * 1.7 - phase).sin() + 0.09 * (t * 4.7 + phase * 3.2).sin();
    let mut drift = wind.clamp_length_max(12.) * (0.035 * gust);
    let delta = p - aircraft.xz();
    let height = aircraft.y - pos.y;
    if motor > 0. && (0.0..6.).contains(&height) && delta.length_squared() < 25. {
        let wash = (1. - height / 6.) * (1. - delta.length() / 5.).powi(2);
        drift += delta.normalize_or_zero() * wash * motor * (1.25 + 0.42 * (t * 13. + phase).sin());
    }
    let d = drift.clamp_length_max(0.55) * flex;
    Quat::from_scaled_axis(Vec3::new(d.y, 0., -d.x))
}

pub fn animate(
    wind: Res<Wind>,
    sim: Option<Res<SimResource>>,
    mut plants: Query<(&Sway, &mut Transform)>,
) {
    let Some(sim) = sim else { return };
    let (t, aircraft, motor) = {
        let state = sim.snapshots.lock().unwrap();
        let Some(s) = state.first() else { return };
        (
            s.t_sec as f32,
            kestrel_sim::main_types::ned_to_world(s.pos_ned),
            if s.armed {
                s.motors.iter().sum::<f32>() * 0.25
            } else {
                0.
            },
        )
    };
    for (plant, mut tf) in &mut plants {
        let q = bend(tf.translation, wind.0, aircraft, motor, t, plant.flex) * plant.rest;
        if q != tf.rotation {
            tf.rotation = q;
        }
    }
}

#[test]
fn plants_are_seekable_and_wash_is_local() {
    let sample = |t, w, h| bend(Vec3::X, w, Vec3::Y * h, 0.7, t, 1.);
    assert_eq!(sample(1., Vec2::ZERO, 60.), Quat::IDENTITY);
    assert_ne!(sample(1., Vec2::ZERO, 1.), Quat::IDENTITY);
    assert_ne!(sample(1., Vec2::X, 60.), sample(2., Vec2::X, 60.));
    assert_eq!(sample(1., Vec2::X, 60.), sample(1., Vec2::X, 60.));
}

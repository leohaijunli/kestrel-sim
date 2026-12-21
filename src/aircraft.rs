//! Aircraft visual model: the iris quadrotor loaded from STL.
//!
//! The mesh is read from `assets/aircraft/iris.stl` once at startup and shared
//! by every spawned aircraft. Each aircraft entity carries an [`AircraftMarker`];
//! a per-frame system reads the simulation vehicle state and writes it to the
//! entity's Transform, so the rendered pose always matches what the
//! simulation / JSBSim believes.
//!
//! To swap in another vehicle, replace `assets/aircraft/*.stl` — no code change
//! required beyond the vehicle name.

use bevy::light::NotShadowCaster;
use bevy::prelude::*;
use bevy::camera::visibility::RenderLayers;
use bevy::camera::RenderTarget;

use crate::stl::load_stl_mesh;

/// Marks an entity as a simulated vehicle; `index` selects the vehicle slot in
/// the Simulation's state array.
#[derive(Component)]
pub struct AircraftMarker {
    pub index: usize,
}

/// Default STL path for the iris quadrotor (relative to the crate manifest).
pub const AIRCRAFT_STL: &str = "assets/aircraft/iris.stl";

/// Spawn one aircraft visual from the STL asset. Missing mesh falls back to a
/// simple box so the sim is still visible.
pub fn spawn_aircraft(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    index: usize,
) -> Entity {
    let manifest = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
    let mesh = load_stl_mesh(&manifest.join(AIRCRAFT_STL)).map_err(|e| {
        warn!("{e}; falling back to a placeholder box");
    });
    let mesh_handle = match mesh {
        Ok(m) => meshes.add(m),
        Err(()) => meshes.add(Cuboid::new(0.4, 0.15, 0.4)),
    };
    let mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.25, 0.25, 0.30),
        metallic: 0.15,
        perceptual_roughness: 0.6,
        ..default()
    });

    let parent = commands
        .spawn((
            AircraftMarker { index },
            Transform::from_xyz(0.0, 1.0, 0.0),
            Visibility::default(),
        ))
        .with_children(|b| {
            b.spawn((Mesh3d(mesh_handle), MeshMaterial3d(mat)));
            // Spinning props: two-blade boxes per motor, positioned in STL
            // model coordinates (x fwd, y left, z up): motor hubs sit at the
            // four corners measured from the mesh itself
            // (x ≈ ±0.124, y ≈ ±0.195, top z ≈ 0.047).
            let blade_mat = materials.add(StandardMaterial {
                base_color: Color::srgb(0.05, 0.06, 0.08),
                alpha_mode: AlphaMode::Blend,
                ..default()
            });
            let blade_mesh = meshes.add(Cuboid::new(0.19, 0.028, 0.012));
            for (motor, (sx, sy)) in [(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)]
                .into_iter()
                .enumerate()
            {
                let hub = Vec3::new(sx * 0.124, sy * 0.195, 0.05);
                b.spawn((
                    Mesh3d(blade_mesh.clone()),
                    MeshMaterial3d(blade_mat.clone()),
                    Transform::from_translation(hub).with_rotation(Quat::IDENTITY),
                    PropBlade {
                        base_rot: Quat::IDENTITY,
                        phase: 0.0,
                        motor,
                    },
                ));
            }
        })
        .id();
    spawn_ring(commands, meshes, materials, index);
    parent
}

/// Marks the aircraft-mounted "nose camera" child entity. Its render target
/// is the `Image` handle `main.rs::setup` also shows as an on-screen inset;
/// feeding those pixels to an external consumer (a vision algorithm, a
/// MAVLink camera stream) still needs a GPU->CPU readback step this does not
/// add yet — see the call site for why that is left as a follow-up.
#[derive(Component)]
pub struct NoseCameraMarker;

/// Spawn a camera mounted at the aircraft's nose, rendering into `target`
/// instead of the window. Parented to `aircraft_root` so it inherits that
/// entity's world transform every frame with no extra sync system, the same
/// way the propeller/ring children do.
///
/// The local offset/orientation below is approximate (a downward-facing
/// belly mount just below the model centre, looking straight down) —
/// nudge it once you can see the inset on screen, the STL's exact underside
/// position was not re-derived here.
pub fn spawn_nose_camera(commands: &mut Commands, aircraft_root: Entity, target: Handle<Image>) {
    commands.entity(aircraft_root).with_children(|b| {
        b.spawn((
            NoseCameraMarker,
            Camera3d::default(),
            Camera {
                order: 1,
                ..default()
            },
            // Bevy 0.20 moved the render target out of `Camera` into its own
            // component (`RenderTarget::Image`).
            RenderTarget::Image(target.into()),
            // Layer 0 only (explicit): the flight-path trail and its ground
            // projection live on `hud::TRAIL_RENDER_LAYER` for the main
            // orbit view and must not show up in this camera feed.
            RenderLayers::layer(0),
            // The aircraft root carries the model->body rotation
            // (`sync_aircraft_transform`), so this local space is the STL
            // model frame (x forward, y left, z up), NOT Bevy camera space.
            // This is a downward-facing belly camera: just below the model
            // centre looking along local -z (straight down in model space),
            // with +x (forward) as image up. The mount is only slightly
            // below the centre so that, parked on the ground, it stays
            // above the terrain instead of ending up underneath it.
            Transform::from_xyz(0.0, 0.0, -0.03).looking_to(Vec3::NEG_Z, Vec3::X),
            // Near plane well below the parked camera height (~0.1 m above
            // the pad) so the ground right below is not clipped away.
            Projection::Perspective(PerspectiveProjection {
                near: 0.01,
                ..default()
            }),
        ));
    });
}

/// Spins the propeller blades. Each blade stores its hub position and base
/// rotation; the spin is a rotation about the hub's local Y axis applied in
/// world space.
#[derive(Component)]
pub struct PropBlade {
    pub base_rot: Quat,
    pub phase: f32,
    /// Motor index (0..4) this blade belongs to.
    pub motor: usize,
}

/// Spins each propeller blade according to its own motor command.
///
/// `motors` are the per-motor actuator commands in `0..=1` from the latest
/// simulation snapshot (index matches [`PropBlade::motor`]). A motor command of
/// zero means stopped: the blade keeps its current angle instead of idling.
pub fn animate_props_with(
    time: Res<Time>,
    motors: [f32; 4],
    mut q: Query<(&mut PropBlade, &mut Transform)>,
) {
    let dt = time.delta_secs();
    for (mut blade, mut tf) in &mut q {
        let cmd = motors.get(blade.motor).copied().unwrap_or(0.0).clamp(0.0, 1.0);
        if cmd > 0.005 {
            // Visually readable spin rate (rad/s) proportional to motor command.
            let omega = 4.0 + 32.0 * cmd;
            blade.phase = (blade.phase + dt * omega) % std::f32::consts::TAU;
        }
        // Spin about the model Z axis (STL up), in local model space.
        let spin = Quat::from_rotation_z(blade.phase);
        tf.rotation = blade.base_rot.mul_quat(spin);
    }
}

/// Marks the dashed pulsing ring around an aircraft; `index` says which one.
#[derive(Component)]
pub struct RingMarker {
    pub index: usize,
}

/// Number of dashes in the ring.
const RING_DASHES: usize = 24;
/// Radius of the dashed ring around the aircraft, metres.
const RING_RADIUS: f32 = 1.5;

/// Build the dashed ring root entity (a child of the aircraft parent so it
/// follows the drone; the parent keeps the ring horizontal relative to the
/// ground since we overwrite its transform every frame).
pub fn spawn_ring(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    index: usize,
) -> Entity {
    let dash_mat = materials.add(StandardMaterial {
        base_color: Color::srgba(1.0, 0.6, 0.0, 0.9),
        emissive: LinearRgba::rgb(0.8, 0.35, 0.0),
        unlit: true,
        alpha_mode: AlphaMode::Blend,
        ..default()
    });
    let dash_mesh = meshes.add(Cuboid::new(0.16, 0.022, 0.022));

    let mut root = commands.spawn((
        RingMarker { index },
        Transform::from_xyz(0.0, 0.6, 0.0),
        Visibility::default(),
    ));
    root.with_children(|b| {
        for i in 0..RING_DASHES {
            let angle = i as f32 / RING_DASHES as f32 * std::f32::consts::TAU;
            let (s, c) = angle.sin_cos();
            b.spawn((
                Mesh3d(dash_mesh.clone()),
                MeshMaterial3d(dash_mat.clone()),
                Transform::from_translation(Vec3::new(c * RING_RADIUS, 0.0, s * RING_RADIUS))
                    .with_rotation(Quat::from_rotation_y(angle)),
                NotShadowCaster,
            ));
        }
    });
    root.id()
}

/// Keep the dashed ring glued to its aircraft and animate it (rotate + pulse).
pub fn animate_ring(
    time: Res<Time>,
    mut rings: Query<(&RingMarker, &mut Transform), Without<AircraftMarker>>,
    aircraft: Query<(&AircraftMarker, &Transform)>,
) {
    let t = time.elapsed_secs();
    let spin = 1.2 * t; // dashes travel around the drone
    let pulse = 1.0 + 0.25 * (t * 4.0).sin();
    for (ring, mut rt) in &mut rings {
        if let Some((_, atf)) = aircraft.iter().find(|(a, _)| a.index == ring.index) {
            rt.translation = atf.translation + Vec3::new(0.0, 0.6, 0.0);
        }
        rt.rotation = Quat::from_rotation_y(spin);
        rt.scale = Vec3::splat(pulse);
    }
}

/// Copy the simulation vehicle state into the aircraft's transform.
///
/// The vehicle state is NED (x north, y east, z down, metres) relative to the
/// home ground point; the bevy world is x east, y up, z south with y=0 at the
/// terrain pad. So: x_world = +ned.east, y_world = -ned.down, z_world = -ned.north.
pub fn sync_aircraft_transform(
    pos_ned: [f64; 3],
    quat: [f64; 4],
    tf: &mut Transform,
) {
    let (n, e, d) = (pos_ned[0], pos_ned[1], pos_ned[2]);
    tf.translation = Vec3::new(e as f32, -d as f32, -n as f32);

    // NED -> bevy basis change: north->-z, east->+x, down->-y.
    // This is a 180 deg rotation about the (1,1,-1)/sqrt(3) axis, i.e. the
    // unit quaternion (w=1/2, x=1/2, y=1/2, z=-1/2) in bevy (x,y,z,w) order.
    let q_ned_to_bevy = Quat::from_xyzw(0.5, 0.5, -0.5, 0.5);
    // body -> NED from the simulation (already in bevy's (x,y,z,w) memory order).
    let q_body_to_ned = Quat::from_xyzw(quat[1] as f32, quat[2] as f32, quat[3] as f32, quat[0] as f32);
    // The iris.stl is authored in Gazebo coordinates (x forward, y left,
    // z up; measured bbox 0.30 x 0.48 x 0.11 m, motor hubs at x ±0.124,
    // y ±0.195 matching the quadrotor motor layout). Map model -> body FRD
    // (x forward, y right, z down) with a 180 deg rotation about the forward
    // axis: right-handed FLU -> FRD.
    let q_model_to_body = Quat::from_rotation_x(std::f32::consts::PI);
    tf.rotation = q_ned_to_bevy.mul_quat(q_body_to_ned).mul_quat(q_model_to_body);
}

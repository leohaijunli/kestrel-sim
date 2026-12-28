//! Per-vehicle visual meshes use metres in the FLU frame.
use kestrel_sim::config::VisualModel;

use bevy::camera::visibility::RenderLayers;
use bevy::camera::RenderTarget;
use bevy::prelude::*;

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
    visual: VisualModel,
    custom: Option<std::path::PathBuf>,
) -> Entity {
    let manifest = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
    let (file, hub_x, hub_y, hub_z, diameter) = match visual {
        VisualModel::Iris => (AIRCRAFT_STL, 0.124, 0.195, 0.05, 0.19),
        // Hub positions from tools/prepare_tarot.py, with blade clearance.
        VisualModel::X500 => ("assets/aircraft/x500.stl", 0.174, 0.174, 0.06, 0.33),
        VisualModel::Ironman650 | VisualModel::Tarot650 => (
            "assets/aircraft/tarot650.stl",
            0.22564,
            0.23391,
            0.142,
            0.33,
        ),
    };
    let mesh = load_stl_mesh(&custom.clone().unwrap_or_else(|| manifest.join(file))).map_err(|e| {
        warn!("{e}; falling back to a placeholder box");
    });
    let mesh_handle = match mesh {
        Ok(m) => meshes.add(m),
        Err(()) => meshes.add(Cuboid::new(0.4, 0.15, 0.4)),
    };
    let mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.27, 0.29, 0.32),
        metallic: 0.25,
        perceptual_roughness: 0.36,
        ..default()
    });

    let parent = commands
        .spawn((
            AircraftMarker { index },
            Transform::from_xyz(0.0, 1.0, 0.0),
            Visibility::default(),
        ))
        .with_children(|b| {
            b.spawn((Mesh3d(mesh_handle), MeshMaterial3d(mat.clone())));
            if custom.is_some() {
                return;
            }
            let alloy = materials.add(StandardMaterial {
                base_color: Color::srgb(0.68, 0.71, 0.74),
                metallic: 0.78,
                perceptual_roughness: 0.31,
                ..default()
            });
            let orange = materials.add(StandardMaterial {
                base_color: Color::srgb(1., 0.41, 0.045),
                perceptual_roughness: 0.44,
                ..default()
            });
            let mount = meshes.add(Cylinder::new(0.027, 0.023));
            let cap = meshes.add(Cylinder::new(0.017, 0.014));
            let upright = Quat::from_rotation_x(std::f32::consts::FRAC_PI_2);
            if matches!(visual, VisualModel::Tarot650 | VisualModel::Ironman650) {
                for (mesh, material, z) in [
                    (
                        meshes.add(Cuboid::new(0.125, 0.068, 0.036)),
                        mat.clone(),
                        0.14,
                    ),
                    (meshes.add(Cylinder::new(0.004, 0.087)), alloy.clone(), 0.2),
                    (
                        meshes.add(Cylinder::new(0.028, 0.012)),
                        alloy.clone(),
                        0.246,
                    ),
                ] {
                    b.spawn((
                        Mesh3d(mesh),
                        MeshMaterial3d(material),
                        Transform::from_xyz(0., 0., z).with_rotation(if z > 0.15 {
                            upright
                        } else {
                            Quat::IDENTITY
                        }),
                    ));
                }
            }
            let blade_mat = materials.add(StandardMaterial {
                base_color: Color::srgba(0.03, 0.04, 0.05, 0.40),
                alpha_mode: AlphaMode::Blend,
                ..default()
            });
            let blade_mesh = meshes.add(Sphere::new(1.).mesh().uv(32, 8));
            for (motor, (sx, sy)) in [(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)]
                .into_iter()
                .enumerate()
            {
                let hub = Vec3::new(sx * hub_x, sy * hub_y, hub_z);
                for (mesh, material, dz) in [
                    (
                        mount.clone(),
                        if sx < 0. { orange.clone() } else { mat.clone() },
                        -0.033,
                    ),
                    (cap.clone(), alloy.clone(), -0.013),
                ] {
                    b.spawn((
                        Mesh3d(mesh),
                        MeshMaterial3d(material),
                        Transform::from_translation(hub + Vec3::Z * dz).with_rotation(upright),
                    ));
                }
                b.spawn((
                    Mesh3d(blade_mesh.clone()),
                    MeshMaterial3d(blade_mat.clone()),
                    Transform::from_translation(hub).with_scale(Vec3::new(
                        diameter * 0.5,
                        0.012,
                        0.003,
                    )),
                    PropBlade {
                        vehicle: index,
                        base_rot: Quat::IDENTITY,
                        phase: 0.0,
                        motor,
                    },
                ));
            }
        })
        .id();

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
    pub vehicle: usize,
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
    dt: f32,
    snapshots: &[kestrel_sim::main_types::VehicleSnapshot],
    playback: Option<&crate::replay::Replay>,
    mut q: Query<(&mut PropBlade, &mut Transform)>,
) {
    for (mut blade, mut tf) in &mut q {
        let cmd = snapshots[blade.vehicle]
            .motors
            .get(blade.motor)
            .copied()
            .unwrap_or(0.0)
            .clamp(0.0, 1.0);
        if let Some(record) = playback {
            blade.phase = record.angle(blade.vehicle, blade.motor);
        } else if cmd > 0.005 {
            // Visually readable spin rate (rad/s) proportional to motor command.
            let omega = 4.0 + 32.0 * cmd;
            blade.phase = (blade.phase + dt * omega) % std::f32::consts::TAU;
        }
        // Widen the swept silhouette as motor speed rises.
        tf.scale.y = 0.012 + (tf.scale.x - 0.012) * (cmd * 2.1).min(1.);
        // Spin about the model Z axis (STL up), in local model space.
        let spin = Quat::from_rotation_z(blade.phase);
        tf.rotation = blade.base_rot.mul_quat(spin);
    }
}

/// Copy the simulation vehicle state into the aircraft's transform.
///
/// The vehicle state is NED (x north, y east, z down, metres) relative to the
/// home ground point; the bevy world is x east, y up, z south with y=0 at the
/// terrain pad. So: x_world = +ned.east, y_world = -ned.down, z_world = -ned.north.
pub fn sync_aircraft_transform(pos_ned: [f64; 3], quat: [f64; 4], tf: &mut Transform) {
    let (n, e, d) = (pos_ned[0], pos_ned[1], pos_ned[2]);
    tf.translation = Vec3::new(e as f32, -d as f32, -n as f32);

    // NED -> bevy basis change: north->-z, east->+x, down->-y.
    // This is a 180 deg rotation about the (1,1,-1)/sqrt(3) axis, i.e. the
    // unit quaternion (w=1/2, x=1/2, y=1/2, z=-1/2) in bevy (x,y,z,w) order.
    let q_ned_to_bevy = Quat::from_xyzw(0.5, 0.5, -0.5, 0.5);
    // body -> NED from the simulation (already in bevy's (x,y,z,w) memory order).
    let q_body_to_ned = Quat::from_xyzw(
        quat[1] as f32,
        quat[2] as f32,
        quat[3] as f32,
        quat[0] as f32,
    );
    // The iris.stl is authored in Gazebo coordinates (x forward, y left,
    // z up; measured bbox 0.30 x 0.48 x 0.11 m, motor hubs at x ±0.124,
    // y ±0.195 matching the quadrotor motor layout). Map model -> body FRD
    // (x forward, y right, z down) with a 180 deg rotation about the forward
    // axis: right-handed FLU -> FRD.
    let q_model_to_body = Quat::from_rotation_x(std::f32::consts::PI);
    tf.rotation = q_ned_to_bevy
        .mul_quat(q_body_to_ned)
        .mul_quat(q_model_to_body);
}

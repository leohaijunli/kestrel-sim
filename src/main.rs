//! KestrelSim: standalone flight simulator
//! (JSBSim flight dynamics + bevy PBR rendering + HUD + generic MAVLink link).

use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use bevy::core_pipeline::tonemapping::Tonemapping;
use bevy::input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll};
use bevy::light::CascadeShadowConfigBuilder;
use bevy::light::EnvironmentMapLight;
use bevy::pbr::{DistanceFog, FogFalloff};
use bevy::prelude::*;
use bevy::render::view::screenshot::{save_to_disk, Screenshot};
use bevy::window::{MonitorSelection, PrimaryWindow, WindowMode};
use bevy_egui::{EguiPlugin, EguiPrimaryContextPass};

use kestrel_sim::config::SimConfig;
use kestrel_sim::main_types::{SimResource, VehicleSnapshot};
use kestrel_sim::sim::Simulation;

mod aircraft;
mod director;
mod export;
mod rail;
mod replay;
mod shots;
#[derive(Resource)]
struct Atmosphere(kestrel_sim::config::Weather);
mod field;
mod horizon;
mod hud;
mod scenery;
mod sectors;
mod stl;
mod stream;
mod survey;
mod terrain;
mod tiles;
mod vegetation;

use aircraft::AircraftMarker;
use hud::{TrailEnabled, TrailTracker};
use terrain::TerrainSpec;

/// Config path relative to the crate manifest dir.
const CONFIG_PATH: &str = "config/kestrel_sim.json";

fn main() {
    kestrel_sim::studio_control::listen();
    // NOTE: `log_env_overrides()` is called from `setup_simulation`, not
    // here: the tracing subscriber is only installed once the Bevy app
    // starts running its startup systems, so an `info!` at this point in
    // `main()` would be silently dropped.
    // Resolve assets at runtime (KESTREL_ASSETS_DIR -> <install_root>/assets),
    // falling back to CARGO_MANIFEST_DIR only in a dev checkout.
    let asset_root = kestrel_sim::assets_dir();
    let capture = std::env::var_os("KESTREL_FRAMES").is_some();
    let (width, height) = match std::env::var("KESTREL_RESOLUTION").as_deref() {
        Ok("1600x900") => (1600, 900),
        Ok("1920x1080") => (1920, 1080),
        Ok("3840x2160") => (3840, 2160),
        Ok("2560x1440") => (2560, 1440),
        _ => (1280, 720),
    };
    let mut resolution = bevy::window::WindowResolution::new(width, height);
    if capture {
        // Keep every video frame at the requested pixel dimensions on HiDPI displays.
        resolution = resolution.with_scale_factor_override(1.);
    }
    let mut app = App::new();
    app.insert_resource(ClearColor(Color::srgb(0.55, 0.72, 0.88)))
        .add_plugins(
            DefaultPlugins
                // During offline export, a HUD can be ready while the scene
                // pipelines are still compiling. Wait for each required pipeline
                // before presenting that tick, without slowing interactive flight.
                .set(bevy::render::RenderPlugin {
                    synchronous_pipeline_compilation: capture,
                    ..default()
                })
                .set(AssetPlugin {
                    file_path: asset_root.to_string_lossy().into_owned(),
                    ..default()
                })
                .set(WindowPlugin {
                    primary_window: Some(Window {
                        title: "KestrelSim".into(),
                        resolution,
                        // Adaptive: the user can freely resize / maximize the
                        // window (F11 toggles borderless fullscreen) and the
                        // HUD reflows to the current client size.
                        resizable: !capture,
                        resize_constraints: bevy::window::WindowResizeConstraints {
                            min_width: 800.0,
                            min_height: 450.0,
                            ..default()
                        },
                        ..default()
                    }),
                    ..default()
                }),
        )
        .add_plugins(MaterialPlugin::<field::Ground>::default())
        .add_plugins(MaterialPlugin::<horizon::Horizon>::default())
        .add_systems(Update, horizon::stream)
        .add_plugins(EguiPlugin::default())
        .insert_resource(bevy_egui::EguiGlobalSettings {
            auto_create_primary_context: false,
            ..default()
        })
        .insert_resource(Presentation {
            clean: std::env::var("KESTREL_CLEAN").as_deref() == Ok("1"),
            inset: false,
        })
        .insert_resource(TrailEnabled(false))
        .init_resource::<TrailTracker>()
        .init_resource::<hud::FlightMap>()
        .init_resource::<tiles::TreeBases>()
        .init_resource::<survey::Finishes>()
        .init_resource::<survey::Display>()
        .init_resource::<sectors::Manager>()
        .add_systems(
            Update,
            sectors::update.after(tiles::detail).after(stream::update),
        )
        .add_systems(Update, survey::toggle)
        .add_systems(
            Update,
            stream::update.after(rail::track).after(survey::toggle),
        )
        .add_systems(EguiPrimaryContextPass, survey::legend)
        .add_systems(
            Startup,
            (setup.after(setup_simulation), setup_simulation, tiles::load),
        )
        .add_systems(
            Update,
            replay::advance
                .before(sync_aircraft_from_sim)
                .before(animate_props_from_sim),
        )
        // Simulation-sync systems: copy the latest sim-thread snapshot into
        // the render world every frame.
        .add_systems(
            Update,
            (
                spawn_terrain_when_ready,
                tiles::foliage,
                vegetation::animate.after(replay::advance),
                sync_aircraft_from_sim,
                toggle_inset,
                animate_props_from_sim,
            ),
        )
        // User-interaction systems (camera orbit, window shortcuts,
        // Space/`.` pause-step time control).
        .add_systems(
            Update,
            (
                orbit_camera.after(sync_aircraft_from_sim),
                director::switch.after(orbit_camera),
                rail::track.after(director::switch),
                tiles::detail.after(rail::track),
                rail::actuate.after(replay::advance),
                window_shortcuts,
                sim_time_control_keys.run_if(not(resource_exists::<export::Capture>)),
            ),
        )
        .add_systems(
            Update,
            (
                hud::toggle_trail,
                hud::record_track.after(sync_aircraft_from_sim),
            ),
        )
        .add_systems(EguiPrimaryContextPass, hud::draw_hud);

    // Development-only diagnostics: a fixed-time auto-screenshot and a
    // one-shot camera/terrain log line. These exist to verify the rendered
    // scene during development and have no place in a release build.
    #[cfg(debug_assertions)]
    app.add_systems(
        Update,
        (
            auto_screenshot.run_if(not(resource_exists::<export::Capture>)),
            log_camera_once,
        ),
    );

    app.add_systems(Last, export::request);
    app.run();
}

/// Print which of KestrelSim's documented environment-variable overrides are
/// currently set, so a user debugging "why didn't my texture/config load"
/// does not have to grep the source to find out what is read where and by
/// which module. Variables that are unset are not printed, to keep normal
/// runs quiet.
fn log_env_overrides() {
    const VARS: &[&str] = &[
        "KESTREL_HOME",
        "KESTREL_USER_DIR",
        "KESTREL_LOG_DIR",
        "KESTREL_CACHE_DIR",
        "KESTREL_ASSETS_DIR",
        "KESTREL_SIM_CONFIG",
        "KESTREL_ALBEDO",
        "KESTREL_NORMAL",
        "KESTREL_FLAT_RED",
        "KESTREL_TEX_PLANE",
        "KESTREL_WHITE_PLANE",
        "GZ_ALBEDO",
        "FLIGHT_SIM_PYTHON",
        "FLIGHT_SIM_BRIDGE",
    ];
    for &name in VARS {
        if let Ok(value) = std::env::var(name) {
            info!("env override: {name}={value}");
        }
    }
}

/// Create the flight simulation from `config/kestrel_sim.json` and store it as a
/// resource. The JSBSim Python bridge is spawned here.
fn setup_simulation(
    mut images: ResMut<Assets<Image>>,
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    log_env_overrides();
    let config_path = std::env::var_os("KESTREL_SIM_CONFIG")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            kestrel_sim::paths::resolve_config_path(
                std::path::Path::new(CONFIG_PATH),
                option_env!("CARGO_MANIFEST_DIR").map(std::path::Path::new),
            )
        });
    // Log the absolute path we are about to load, not just the (possibly
    // relative, possibly env-overridden) candidate: this is the single most
    // common "why didn't my config/texture load" question, and the windowed
    // and headless binaries resolve a bare relative path differently (see
    // `kestrel_headless.rs`), so making the winning path visible here saves
    // a trip into the source to find out which rule applied.
    let config_path_display = std::fs::canonicalize(&config_path)
        .map(|p| p.display().to_string())
        .unwrap_or_else(|_| config_path.display().to_string());
    info!("resolved config path: {config_path_display}");
    let loaded = SimConfig::from_file(&config_path);
    let flow = loaded.as_ref().map(|c| c.wind_ned_mps).unwrap_or_default();
    commands.insert_resource(vegetation::Wind(Vec2::new(flow[1] as f32, -flow[0] as f32)));
    let mut camera = loaded
        .as_ref()
        .map(|c| c.camera.clone())
        .unwrap_or_default();
    if let Ok(data) = std::env::var("KESTREL_CAMERA_JSON") {
        camera = serde_json::from_str(&data).expect("camera settings");
    }
    if let Ok(mode) = std::env::var("KESTREL_SHOT") {
        camera.mode = mode;
    }
    if let Ok(d) = std::env::var("KESTREL_CAMERA_DISTANCE") {
        camera.distance_m = d.parse().expect("camera distance");
    }
    camera.validate().expect("camera settings");
    commands.insert_resource(shots::Settings(camera));
    commands.insert_resource(director::Desk::new(
        loaded
            .as_ref()
            .map(|cfg| cfg.director.clone())
            .unwrap_or_default(),
    ));
    commands.insert_resource(Atmosphere(
        loaded.as_ref().map(|c| c.weather).unwrap_or_default(),
    ));
    let cad = |s: &str| (!s.is_empty()).then(|| config_path.parent().unwrap().join(s));
    let custom = loaded
        .as_ref()
        .ok()
        .and_then(|c| c.vehicles.first())
        .and_then(|v| cad(&v.cad_stl));
    let visual = loaded
        .as_ref()
        .ok()
        .and_then(|c| c.vehicles.first())
        .map(|v| v.visual_model)
        .unwrap_or_default();
    let aircraft0 = if rail::enabled() {
        assert!(
            std::env::var_os("KESTREL_REPLAY_CSV").is_some(),
            "Use python/rail.py"
        );
        rail::spawn(&mut commands, &mut meshes, &mut materials, &config_path)
    } else {
        aircraft::spawn_aircraft(
            &mut commands,
            &mut meshes,
            &mut materials,
            0,
            visual,
            custom,
        )
    };
    setup_inset(&mut commands, &mut images, aircraft0);
    let cfg = match loaded {
        Ok(c) => c,
        Err(e) => {
            error!("failed to load config {}: {e}", config_path.display());
            return;
        }
    };
    // Resolve relative CSV log paths against the writable logs/install root.
    let log_path: Option<PathBuf> = match &cfg.log_csv {
        Some(p) => {
            let pb = PathBuf::from(p);
            if pb.is_absolute() {
                Some(pb)
            } else if let Ok(stripped) = pb.strip_prefix("logs") {
                Some(kestrel_sim::logs_dir().join(stripped))
            } else {
                Some(kestrel_sim::install_root().join(pb))
            }
        }
        None => None,
    };
    if let Some(csv) = std::env::var_os("KESTREL_REPLAY_CSV") {
        for (i, v) in cfg.vehicles.iter().enumerate().skip(1) {
            aircraft::spawn_aircraft(
                &mut commands,
                &mut meshes,
                &mut materials,
                i,
                v.visual_model,
                cad(&v.cad_stl),
            );
        }
        replay::load(csv.into(), &cfg, &mut commands).expect("load recorded flight");
        return;
    }
    match Simulation::new(cfg, log_path) {
        Ok(mut sim) => {
            info!(
                "simulation bound: udp={:?} hil_tcp={:?} vehicles={}",
                sim.link().local_addrs(),
                sim.link().hil_tcp_addrs(),
                sim.config().vehicles.len(),
            );
            let dt = sim.config().dt;
            let n = sim.config().vehicles.len();
            // Vehicle 0's visual was already spawned above; spawn the
            // rest now that the vehicle count is known (configs may declare
            // 1..=16 vehicles, see `config.rs::SimConfig::validate`).
            for i in 1..n {
                aircraft::spawn_aircraft(
                    &mut commands,
                    &mut meshes,
                    &mut materials,
                    i,
                    sim.config().vehicles[i].visual_model,
                    cad(&sim.config().vehicles[i].cad_stl),
                );
            }
            let snapshots = Arc::new(Mutex::new(
                (0..n)
                    .map(|i| {
                        let s = sim.state(i);
                        VehicleSnapshot {
                            pos_ned: [s.pos_ned[0], s.pos_ned[1], s.pos_ned[2]],
                            quat: [s.quat[0], s.quat[1], s.quat[2], s.quat[3]],
                            throttle: sim.telemetry(i).throttle,
                            t_sec: sim.sim_time(),
                            vel_ned: [s.vel_ned[0], s.vel_ned[1], s.vel_ned[2]],
                            on_ground: s.on_ground,
                            motors: motors_from_sim(&sim, i),
                            has_autopilot: sim.autopilot(i).is_some(),
                            armed: sim.armed(i),
                            mode: sim.autopilot(i).map(|a| a.mode.name()).unwrap_or("HIL"),
                        }
                    })
                    .collect::<Vec<_>>(),
            ));
            let shared = snapshots.clone();
            // Simulation thread: fixed-step at cfg.dt, paced to the wall
            // clock so HIL timestamps never fall behind real time. Missed
            // ticks are dropped (no catch-up spiral).
            let (cmd_tx, cmd_rx) = std::sync::mpsc::channel::<SimCommand>();
            // Optional reproducible simulation tick for screenshot comparisons.
            let offline = std::env::var_os("KESTREL_FRAMES").is_some();
            if offline {
                assert!(
                    sim.config()
                        .vehicles
                        .iter()
                        .all(|v| v.input_mode == kestrel_sim::config::InputMode::Direct),
                    "Native capture needs Direct mode"
                );
            }
            let stop_tick = export::Capture::setup(dt, &mut commands).or_else(|| {
                std::env::var("KESTREL_STOP_TICK")
                    .ok()
                    .and_then(|s| s.parse::<u32>().ok())
            });
            std::thread::spawn(move || {
                let mut paused = stop_tick.is_some();
                let mut pending_steps = stop_tick.unwrap_or(0);
                loop {
                    // Drain every queued command so the latest pause/resume
                    // intent wins; Step() accumulates on top of an
                    // already-paused state so queued single-steps aren't lost.
                    while let Ok(cmd) = cmd_rx.try_recv() {
                        match cmd {
                            SimCommand::Pause => paused = true,
                            SimCommand::Resume => {
                                paused = false;
                                pending_steps = 0;
                            }
                            SimCommand::Step(n) => {
                                paused = true;
                                pending_steps = pending_steps.saturating_add(n);
                            }
                        }
                    }
                    if paused && pending_steps == 0 {
                        // Idle: poll for the next command instead of busy
                        // waiting, and reset the pacing clock so resuming
                        // doesn't trigger a burst of catch-up ticks for the
                        // wall-clock time spent paused.
                        std::thread::sleep(Duration::from_millis(10));
                        continue;
                    }
                    if pending_steps > 0 {
                        pending_steps -= 1;
                    }
                    if let Err(e) = sim.step_paced(!offline) {
                        error!("simulation stopped, retaining last snapshot: {e}");
                        break;
                    }
                    {
                        let mut g = shared.lock().unwrap();
                        for (i, snap) in g.iter_mut().enumerate() {
                            let s = sim.state(i);
                            snap.pos_ned = [s.pos_ned[0], s.pos_ned[1], s.pos_ned[2]];
                            snap.quat = [s.quat[0], s.quat[1], s.quat[2], s.quat[3]];
                            snap.throttle = sim.telemetry(i).throttle;
                            snap.t_sec = sim.sim_time();
                            snap.vel_ned = [s.vel_ned[0], s.vel_ned[1], s.vel_ned[2]];
                            snap.on_ground = s.on_ground;
                            snap.motors = motors_from_sim(&sim, i);
                            snap.has_autopilot = sim.autopilot(i).is_some();
                            snap.armed = sim.armed(i);
                            snap.mode = sim.autopilot(i).map(|a| a.mode.name()).unwrap_or("HIL");
                        }
                    }
                }
            });
            commands.insert_resource(SimResource { snapshots });
            commands.insert_resource(SimControl {
                tx: cmd_tx,
                paused: stop_tick.is_some(),
            });
        }
        Err(e) => {
            error!("failed to start simulation: {e}");
            // Keep the window alive so the error is visible; no sim resource
            // is inserted and the sync systems become no-ops.
        }
    }
}

/// Per-motor actuator commands (0..=1) applied to the FDM on the latest step.
fn motors_from_sim(sim: &Simulation, i: usize) -> [f32; 4] {
    let ch = sim.last_command(i);
    std::array::from_fn(|k| ch.get(k).copied().unwrap_or(0.0).clamp(0.0, 1.0) as f32)
}

/// Copy the latest simulation snapshots into the aircraft entities' transforms.
fn sync_aircraft_from_sim(
    res: Option<Res<SimResource>>,
    mut query: Query<(&AircraftMarker, &mut Transform)>,
) {
    let Some(res) = res else {
        return;
    };
    let snaps = res.snapshots.lock().unwrap();
    for (marker, mut tf) in &mut query {
        let Some(s) = snaps.get(marker.index) else {
            continue;
        };
        aircraft::sync_aircraft_transform(s.pos_ned, s.quat, &mut tf);
    }
}

/// Capture a screenshot a couple of times so we can verify the rendered scene.
/// Each shot is triggered exactly once when `elapsed >= at` (no narrow time
/// window, so slow software rendering / low frame rates still fire it).
fn auto_screenshot(time: Res<Time>, mut commands: Commands, mut fired: Local<[bool; 2]>) {
    let t = time.elapsed_secs();
    // Screenshots go to <project>/logs (absolute, since the working dir varies).
    let dir = kestrel_sim::logs_dir();
    let shots: [(f32, &str); 2] = [(12.0, "terrain_shot1.png"), (16.0, "terrain_shot2.png")];
    for (i, (at, name)) in shots.iter().enumerate() {
        if !fired[i] && t >= *at {
            fired[i] = true;
            let e = commands.spawn(Screenshot::primary_window()).id();
            let path = dir.join(name);
            commands.entity(e).observe(save_to_disk(path));
        }
    }
}

#[derive(Component)]
struct OrbitCamera {
    shot: Option<String>,
    yaw: f32,
    pitch: f32,
    distance: f32,
    /// Point the camera orbits around (dragged by right-button pan).
    focus: Vec3,
    /// When true the focus follows the aircraft (index 0).
    follow_aircraft: bool,
    cinematic: bool,
    survey: Option<Vec3>,
}

#[derive(Resource)]
struct TerrainHandles {
    height: Handle<Image>,
    albedo: Handle<Image>,
    normal: Handle<Image>,
    spawned: bool,
}

/// Pause/resume/single-step commands sent from the render/input thread to
/// the simulation thread (see `setup_simulation`). The simulation thread
/// owns the authoritative paused/stepping state; this is just the mailbox.
enum SimCommand {
    Pause,
    Resume,
    /// Advance exactly this many ticks while otherwise paused.
    Step(u32),
}

/// Render-thread handle for sending `SimCommand`s, plus a render-thread-side
/// mirror of the last requested paused state (so the key-binding system can
/// toggle without asking the sim thread for its current state first).
#[derive(Resource)]
struct SimControl {
    tx: std::sync::mpsc::Sender<SimCommand>,
    paused: bool,
}

fn setup(
    settings: Res<shots::Settings>,
    weather: Res<Atmosphere>,
    mut images: ResMut<Assets<Image>>,
    mut commands: Commands,
    assets: Res<AssetServer>,
) {
    let clouds = weather.0.cloud_pct / 100.;
    let sun = scenery::sun_direction(&weather.0);
    let height = terrain::load_heightmap(&assets);
    let albedo = if rail::enabled()
        && std::env::var_os("KESTREL_ALBEDO").is_none()
        && !kestrel_sim::assets_dir()
            .join("terrain/terrain_albedo.png")
            .is_file()
    {
        images.add(rail::fallback())
    } else {
        terrain::load_albedo(&assets)
    };
    let normal = terrain::load_normal_map(&assets);
    // Terrain scale/pad come from terrain_meta.json (auto-downloaded per home);
    // the trail needs the same scale to project the ground track correctly.
    let spec = terrain::TerrainSpec::from_meta();
    info!(
        "terrain spec: patch={} m pad={} m radius={} m",
        spec.patch_m, spec.pad_height, spec.pad_radius
    );
    commands.insert_resource(spec);
    commands.insert_resource(TerrainHandles {
        height,
        albedo,
        normal,
        spawned: false,
    });

    // Soft, cool fill for the silhouette facing the chase camera.
    commands.spawn((
        DirectionalLight {
            color: Color::srgb(0.84, 0.91, 1.),
            illuminance: 265. + 1095. * clouds,
            ..default()
        },
        Transform::from_xyz(1., 0.7, 2.).looking_at(Vec3::ZERO, Vec3::Y),
    ));
    // The sky disc and shadow caster use the same world direction.
    // Illuminance is calibrated against the aerial texture's albedo so the
    // lit ground stays near its source brightness instead of clipping.
    commands.spawn((
        DirectionalLight {
            color: Color::srgb(
                1.0,
                0.77 + 0.2 * (sun.y * 2.).min(1.),
                0.52 + 0.39 * (sun.y * 2.).min(1.),
            ),
            illuminance: 6300.0 * (1. - 0.94 * clouds),
            shadow_depth_bias: 0.012,
            shadow_normal_bias: 0.82,
            shadow_maps_enabled: std::env::var("KESTREL_SHADOWS").as_deref() != Ok("0"),
            ..default()
        },
        Transform::from_translation(sun)
            .looking_at(Vec3::ZERO, if sun.y > 0.999 { Vec3::Z } else { Vec3::Y }),
        CascadeShadowConfigBuilder {
            num_cascades: 4,
            maximum_distance: 640.0,
            first_cascade_far_bound: 16.0,
            ..default()
        }
        .build(),
    ));
    let sky = images.add(scenery::daylight(896, sun, clouds));
    director::screens(
        &mut commands,
        &mut images,
        sky.clone(),
        clouds,
        weather.0.visibility_km,
    );
    commands.spawn((
        bevy::light::Skybox {
            image: Some(sky.clone()),
            brightness: 1030. - 530. * clouds,
            ..default()
        },
        AmbientLight {
            color: Color::srgb(0.78, 0.85, 1.0),
            brightness: 105.0 + 95.0 * clouds,
            affects_lightmapped_meshes: false,
        },
        Camera3d::default(),
        bevy_egui::PrimaryEguiContext,
        IsDefaultUiCamera,
        Projection::Perspective(PerspectiveProjection {
            fov: 0.59,
            ..default()
        }),
        Tonemapping::Linear,
        bevy::anti_alias::fxaa::Fxaa::default(),
        // 4x MSAA: cheap, immediate win on the aerial texture's sharp edges
        // and the terrain mesh silhouette against the sky.
        match std::env::var("KESTREL_MSAA").as_deref() {
            Ok("1") => Msaa::Off,
            Ok("2") => Msaa::Sample2,
            _ => Msaa::Sample4,
        },
        aerial_perspective(weather.0.visibility_km),
        EnvironmentMapLight {
            diffuse_map: sky.clone(),
            specular_map: sky,
            intensity: 405.0 + 135.0 * clouds,
            ..default()
        },
        OrbitCamera {
            shot: Some(settings.0.mode.clone()),
            yaw: 0.28,
            pitch: 0.075,
            distance: settings.0.distance_m,
            focus: Vec3::ZERO,
            follow_aircraft: true,
            cinematic: false,
            survey: None,
        },
        Transform::from_xyz(0.0, 4.5, 14.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));
}
fn setup_inset(commands: &mut Commands, images: &mut Assets<Image>, aircraft0: Entity) {
    // Nose camera: a second `Camera3d` parented to vehicle 0, rendering into
    // an off-screen texture instead of the window. Being a child entity, it
    // inherits the aircraft's world transform every frame for free - no sync
    // system needed, unlike the orbit camera.
    //
    // NOTE: this gives you a live render-to-texture feed you can see on
    // screen (the inset below) but does NOT yet perform a GPU->CPU readback,
    // so nothing outside the renderer (a vision algorithm, a MAVLink camera
    // stream) can consume these pixels yet. That needs `bevy::render::render_resource::Readback`
    // (or an equivalent async map-and-copy) wired up as a follow-up; the
    // exact readback API has moved between Bevy versions, so verify it
    // against the bevy 0.20 docs/examples before wiring it to a consumer.
    let nose_cam_size = bevy::render::render_resource::Extent3d {
        width: 320,
        height: 240,
        depth_or_array_layers: 1,
    };
    let mut nose_cam_image = Image::new_fill(
        nose_cam_size,
        bevy::render::render_resource::TextureDimension::D2,
        &[20, 20, 24, 255],
        bevy::render::render_resource::TextureFormat::Bgra8UnormSrgb,
        bevy::asset::RenderAssetUsages::default(),
    );
    nose_cam_image.texture_descriptor.usage =
        bevy::render::render_resource::TextureUsages::TEXTURE_BINDING
            | bevy::render::render_resource::TextureUsages::COPY_DST
            | bevy::render::render_resource::TextureUsages::RENDER_ATTACHMENT;
    let nose_cam_target = images.add(nose_cam_image);

    aircraft::spawn_nose_camera(commands, aircraft0, nose_cam_target.clone());

    // On-screen inset so the nose camera's output is visually verifiable
    // without needing the readback step above.
    commands.spawn((
        Inset,
        Visibility::Hidden,
        ImageNode::new(nose_cam_target),
        Node {
            position_type: PositionType::Absolute,
            left: Val::Px(16.0),
            // Keep the lower-left flight readouts clear.
            top: Val::Px(76.0),
            width: Val::Px(240.0),
            height: Val::Px(180.0),
            border: UiRect::all(Val::Px(2.0)),
            ..default()
        },
        BorderColor::from(Color::srgb(0.32, 0.71, 0.91)),
    ));
}

#[derive(Component)]
struct Inset;
#[derive(Resource, Default)]
struct Presentation {
    clean: bool,
    inset: bool,
}
fn toggle_inset(
    keys: Res<ButtonInput<KeyCode>>,
    mut state: ResMut<Presentation>,
    mut nodes: Query<&mut Visibility, With<Inset>>,
    mut cameras: Query<&mut Camera, With<aircraft::NoseCameraMarker>>,
) {
    if keys.just_pressed(KeyCode::KeyV) {
        state.inset = !state.inset;
    }
    if keys.just_pressed(KeyCode::KeyH) {
        state.clean = !state.clean;
    }
    if state.is_changed() {
        let active = state.inset && !state.clean;
        for mut v in &mut nodes {
            *v = if active {
                Visibility::Visible
            } else {
                Visibility::Hidden
            };
        }
        for mut cam in &mut cameras {
            cam.is_active = active;
        }
    }
}
fn spawn_terrain_when_ready(
    bases: Res<tiles::TreeBases>,
    weather: Res<Atmosphere>,
    assets: Res<AssetServer>,
    mut ground: ResMut<Assets<field::Ground>>,
    mut horizons: ResMut<Assets<horizon::Horizon>>,
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut images: ResMut<Assets<Image>>,
    mut handles: ResMut<TerrainHandles>,
    spec: Res<TerrainSpec>,
) {
    if handles.spawned {
        return;
    }
    let h = handles.height.clone();
    let a = handles.albedo.clone();
    let nmap = handles.normal.clone();
    terrain::spawn_terrain_if_ready(
        &bases,
        &assets,
        &mut ground,
        &mut horizons,
        &mut commands,
        &mut meshes,
        &mut materials,
        &mut images,
        &h,
        &a,
        &nmap,
        &mut handles.spawned,
        &spec,
        (weather.0.rain_mm_h / 22.).clamp(0., 1.),
    );
}

/// Window shortcuts: `Esc` closes the app, `F11` toggles borderless fullscreen
/// so the window can adapt to any display / the user can resize freely.
fn window_shortcuts(
    keys: Res<ButtonInput<KeyCode>>,
    mut exit: MessageWriter<AppExit>,
    mut windows: Query<&mut Window, With<PrimaryWindow>>,
) {
    if keys.just_pressed(KeyCode::Escape) || kestrel_sim::studio_control::stopping() {
        info!("Exit requested");
        exit.write(AppExit::Success);
    }
    if keys.just_pressed(KeyCode::F11) {
        if let Ok(mut window) = windows.single_mut() {
            window.mode = match window.mode {
                WindowMode::Windowed => WindowMode::BorderlessFullscreen(MonitorSelection::Current),
                _ => WindowMode::Windowed,
            };
            info!("window mode -> {:?}", window.mode);
        }
    }
}

/// `Space` toggles pause/resume; `.` steps exactly one simulation tick while
/// paused (pausing first if not already paused). Both act through the
/// `SimCommand` mailbox in `SimControl` — the simulation thread's own pacing
/// clock stays authoritative; this system only expresses user intent.
/// A no-op (not an error) before `setup_simulation` has inserted `SimControl`,
/// e.g. the one frame where the config failed to load.
fn sim_time_control_keys(keys: Res<ButtonInput<KeyCode>>, control: Option<ResMut<SimControl>>) {
    let Some(mut control) = control else {
        return;
    };
    if keys.just_pressed(KeyCode::Space) {
        control.paused = !control.paused;
        let cmd = if control.paused {
            SimCommand::Pause
        } else {
            SimCommand::Resume
        };
        match control.tx.send(cmd) {
            Ok(()) => info!(
                "simulation {}",
                if control.paused { "paused" } else { "resumed" }
            ),
            Err(_) => warn!("sim_time_control_keys: simulation thread is gone"),
        }
    }
    if keys.just_pressed(KeyCode::Period) {
        control.paused = true;
        match control.tx.send(SimCommand::Step(1)) {
            Ok(()) => info!("simulation: single step"),
            Err(_) => warn!("sim_time_control_keys: simulation thread is gone"),
        }
    }
}

fn orbit_camera(
    settings: Res<shots::Settings>,
    presentation: Res<Presentation>,
    desk: Res<director::Desk>,
    window: Query<&Window, With<PrimaryWindow>>,
    mut map_press: Local<bool>,
    sim: Option<Res<SimResource>>,
    time: Res<Time>,
    mouse: Res<ButtonInput<MouseButton>>,
    keys: Res<ButtonInput<KeyCode>>,
    mouse_motion: Res<AccumulatedMouseMotion>,
    mouse_scroll: Res<AccumulatedMouseScroll>,
    mut query: Query<(&mut OrbitCamera, &mut Transform, &mut Projection), With<Camera3d>>,
    aircraft: Query<(&AircraftMarker, &Transform), Without<Camera3d>>,
) {
    let Ok((mut cam, mut tf, mut projection)) = query.single_mut() else {
        return;
    };
    let dt = time.delta_secs();

    if mouse.just_pressed(MouseButton::Left) {
        *map_press =
            !presentation.clean && !desk.grid && window.single().is_ok_and(hud::flight_map_hit);
    }
    if !mouse.pressed(MouseButton::Left) {
        *map_press = false;
    }
    let orbit_drag = mouse.pressed(MouseButton::Left) && !*map_press;

    if let Some(i) = shots::KEYS.iter().position(|k| keys.just_pressed(*k)) {
        cam.shot = Some(kestrel_sim::config::SHOTS[i].into());
        cam.follow_aircraft = true;
        cam.survey = None;
        cam.cinematic = false;
        cam.distance = settings.0.distance_m;
    }
    if cam.shot.is_some()
        && (orbit_drag
            || mouse.pressed(MouseButton::Right)
            || [
                KeyCode::Digit0,
                KeyCode::Digit1,
                KeyCode::Digit2,
                KeyCode::Digit3,
                KeyCode::Digit4,
                KeyCode::Digit5,
                KeyCode::Digit6,
                KeyCode::Digit7,
                KeyCode::Digit8,
                KeyCode::Digit9,
                KeyCode::KeyC,
                KeyCode::KeyA,
                KeyCode::KeyD,
                KeyCode::KeyW,
                KeyCode::KeyQ,
            ]
            .iter()
            .any(|k| keys.just_pressed(*k)))
    {
        let d = tf.translation - cam.focus;
        cam.pitch = d.normalize_or_zero().y.asin().min(1.4);
        cam.yaw = d.x.atan2(d.z);
        cam.distance = d.length().clamp(1.3, 6000.);
        cam.shot = None;
    }
    // Stabilized payload views. Keep north at the top for the nadir shot.
    if [
        KeyCode::Digit0,
        KeyCode::Digit1,
        KeyCode::Digit2,
        KeyCode::Digit3,
        KeyCode::Digit4,
        KeyCode::Digit5,
        KeyCode::Digit6,
        KeyCode::KeyC,
    ]
    .iter()
    .any(|k| keys.just_pressed(*k))
    {
        cam.survey = None;
    }
    for (key, direction) in [
        (KeyCode::Digit7, Vec3::NEG_Y),
        (KeyCode::Digit8, Vec3::new(-1., -0.75, -0.48)),
        (KeyCode::Digit9, Vec3::new(0., -0.85, -1.)),
    ] {
        if keys.just_pressed(key) {
            cam.cinematic = false;
            cam.follow_aircraft = true;
            cam.survey = Some(direction);
        }
    }
    if let Projection::Perspective(p) = projection.as_mut() {
        let fov = if cam.survey.is_some() {
            1.10
        } else {
            settings.0.fov_deg.to_radians()
        };
        if p.fov != fov {
            p.fov = fov;
        }
    }
    if let Some(dir) = cam.survey {
        if let Some((_, body)) = aircraft.iter().find(|(m, _)| m.index == 0) {
            tf.translation = body.translation - Vec3::Y * 0.36;
            tf.look_to(
                dir,
                if dir == Vec3::NEG_Y {
                    Vec3::NEG_Z
                } else {
                    Vec3::Y
                },
            );
        }
        return;
    }
    if keys.just_pressed(KeyCode::KeyC) {
        cam.cinematic = !cam.cinematic;
        cam.follow_aircraft = true;
    }
    if [
        KeyCode::Digit0,
        KeyCode::Digit1,
        KeyCode::Digit2,
        KeyCode::Digit3,
    ]
    .iter()
    .any(|k| keys.just_pressed(*k))
    {
        cam.cinematic = false;
    }
    if cam.cinematic {
        cam.yaw += 0.115 * dt.min(0.1);
    }
    // Low, close chase and high establishing shot.
    if keys.just_pressed(KeyCode::Digit2) {
        cam.follow_aircraft = true;
        cam.pitch = 0.075;
        cam.yaw = 0.28;
        cam.distance = 2.1;
    }
    if keys.just_pressed(KeyCode::Digit3) {
        cam.follow_aircraft = true;
        cam.pitch = 0.36;
        cam.yaw = -0.75;
        cam.distance = 5.;
    }
    // Fixed location scouts for the bundled Saanich orchard.
    for (key, focus, yaw, pitch, distance) in [
        (KeyCode::Digit4, Vec3::new(17., 10., -198.), 0.42, 0.04, 45.),
        (
            KeyCode::Digit5,
            Vec3::new(-128., 10., -204.),
            -0.75,
            0.22,
            58.,
        ),
        (
            KeyCode::Digit6,
            Vec3::new(-370., 12., -270.),
            0.9,
            0.48,
            138.,
        ),
    ] {
        if keys.just_pressed(key) {
            cam.cinematic = false;
            cam.follow_aircraft = false;
            cam.focus = focus;
            cam.yaw = yaw;
            cam.pitch = pitch;
            cam.distance = distance;
        }
    }
    // Mode switching.
    if keys.just_pressed(KeyCode::Digit1) {
        cam.follow_aircraft = true;
    }
    if keys.just_pressed(KeyCode::Digit0) {
        cam.follow_aircraft = false;
    }

    // Mouse orbit (left button) using the accumulated motion delta.
    if orbit_drag {
        let d = mouse_motion.delta;
        cam.yaw -= d.x * 0.005;
        cam.pitch = (cam.pitch + d.y * 0.005).clamp(-0.05, 1.4);
    }
    // Mouse pan (right button) moves the focus in the camera plane.
    if mouse.pressed(MouseButton::Right) {
        let d = mouse_motion.delta;
        let fwd = Vec3::from(tf.forward());
        let right = Vec3::from(tf.right());
        let k = cam.distance * 0.0015;
        cam.focus += (-right * d.x + fwd * d.y) * k;
    }
    // Scroll zoom.
    let scroll = mouse_scroll.delta.y;
    if scroll.abs() > 1e-6 {
        cam.distance = (cam.distance * (1.0 - scroll * 0.08)).clamp(1.3, 6000.0);
    }
    // Keyboard zoom / tilt / pan.
    if keys.pressed(KeyCode::KeyZ) {
        cam.distance = (cam.distance * (1.0 + 1.5 * dt)).clamp(1.3, 6000.0);
    }
    if keys.pressed(KeyCode::KeyX) {
        cam.distance = (cam.distance * (1.0 - 1.5 * dt)).clamp(1.3, 6000.0);
    }
    if keys.pressed(KeyCode::KeyQ) {
        cam.pitch = (cam.pitch + 0.5 * dt).clamp(-0.05, 1.4);
    }
    if keys.pressed(KeyCode::KeyW) {
        cam.pitch = (cam.pitch - 0.5 * dt).clamp(-0.05, 1.4);
    }
    if keys.pressed(KeyCode::KeyA) {
        cam.yaw += 0.6 * dt;
    }
    if keys.pressed(KeyCode::KeyD) {
        cam.yaw -= 0.6 * dt;
    }

    // Follow the aircraft (index 0): keep the focus on it.
    if cam.follow_aircraft {
        if let Some((_, atf)) = aircraft.iter().find(|(m, _)| m.index == 0) {
            cam.focus = atf.translation;
        }
    }

    if let (Some(mode), Some(res)) = (cam.shot.as_deref(), sim) {
        let snap = res.snapshots.lock().unwrap()[0];
        *tf = shots::pose(&settings.0, mode, &snap, cam.focus, cam.distance);
        if let Projection::Perspective(p) = projection.as_mut() {
            p.fov = shots::vertical_fov(&settings.0, mode, tf.translation.distance(cam.focus));
        }
        return;
    }
    let dir = Vec3::new(
        cam.yaw.sin() * cam.pitch.cos(),
        cam.pitch.sin(),
        cam.yaw.cos() * cam.pitch.cos(),
    );
    tf.translation = cam.focus + dir * cam.distance;
    tf.look_at(cam.focus, Vec3::Y);
}

/// Wrapper: read each motor's actuator command from the latest snapshot and
/// spin the corresponding propeller blade (stopped when the command is zero).
fn animate_props_from_sim(
    time: Res<Time>,
    playback: Option<Res<replay::Replay>>,
    capture: Option<Res<export::Capture>>,
    mut last: Local<f64>,
    res: Option<Res<SimResource>>,
    q: Query<(&mut aircraft::PropBlade, &mut Transform)>,
) {
    let dt = if playback.is_some() || capture.is_some() {
        let t = res.as_ref().unwrap().snapshots.lock().unwrap()[0].t_sec;
        let delta = t - *last;
        *last = t;
        delta as f32
    } else {
        time.delta_secs()
    };
    if let Some(sim) = res {
        let snapshots = sim.snapshots.lock().unwrap();
        aircraft::animate_props_with(dt, &snapshots, playback.as_deref(), q);
    }
}

/// One-shot diagnostic: report the camera pose and the terrain entity so a
/// black frame can be told apart from a camera that is simply not looking at
/// anything.
fn log_camera_once(
    mut done: Local<bool>,
    query: Query<(&OrbitCamera, &Transform), With<Camera3d>>,
    terrain: Query<Entity, With<Mesh3d>>,
) {
    if *done {
        return;
    }
    let Some((cam, tf)) = query.iter().next() else {
        return;
    };
    let n = terrain.iter().count();
    info!(
        "cam pos {:?} yaw {:.2} pitch {:.2} dist {:.0}; mesh entities: {}",
        tf.translation, cam.yaw, cam.pitch, cam.distance, n
    );
    *done = true;
}

fn aerial_perspective(visibility_km: f32) -> DistanceFog {
    // Approximate wavelength-dependent extinction and in-scattering.
    let density = 2.996 / (1000. * visibility_km.max(0.05));
    DistanceFog {
        color: Color::srgb(0.62, 0.72, 0.78),
        falloff: FogFalloff::Atmospheric {
            extinction: Vec3::new(0.94, 1., 1.10) * density,
            inscattering: Vec3::new(0.73, 0.83, 1.0) * density,
        },
        ..default()
    }
}

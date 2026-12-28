//! Four preview textures share the same sampled aircraft pose. Only the
//! programme camera runs during normal exports.
use super::{export, shots, OrbitCamera, SimResource};
use bevy::{camera::RenderTarget, prelude::*, window::PrimaryWindow};
use kestrel_sim::config::Director;

#[derive(Component)]
pub struct Monitor(usize);
#[derive(Component)]
pub struct Pane;
#[derive(Resource)]
pub struct Desk {
    pub plan: Director,
    pub grid: bool,
    pub manual: Option<usize>,
    pub program: bool,
    pub active: usize,
    pub time: f64,
    released: bool,
}
impl Desk {
    pub fn new(base: Director) -> Self {
        let plan = std::env::var("KESTREL_DIRECTOR_JSON")
            .ok()
            .map(|s| serde_json::from_str::<Director>(&s).expect("director JSON"))
            .unwrap_or(base);
        plan.validate().expect("director settings");
        let program = (plan.enabled && std::env::var_os("KESTREL_SHOT").is_none())
            || std::env::var("KESTREL_GRID").as_deref() == Ok("1");
        let grid = program && std::env::var("KESTREL_GRID").as_deref() == Ok("1");
        Self {
            plan,
            grid,
            manual: None,
            program,
            active: 0,
            time: 0.,
            released: true,
        }
    }
}

pub fn screens(
    commands: &mut Commands,
    images: &mut Assets<Image>,
    sky: Handle<Image>,
    clouds: f32,
    visibility: f32,
) {
    use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat, TextureUsages};
    for i in 0..4 {
        let mut image = Image::new_fill(
            Extent3d {
                width: 640,
                height: 360,
                depth_or_array_layers: 1,
            },
            TextureDimension::D2,
            &[16, 20, 27, 255],
            TextureFormat::Bgra8UnormSrgb,
            bevy::asset::RenderAssetUsages::default(),
        );
        image.texture_descriptor.usage = TextureUsages::TEXTURE_BINDING
            | TextureUsages::COPY_DST
            | TextureUsages::RENDER_ATTACHMENT;
        let handle = images.add(image);
        commands.spawn((
            Monitor(i),
            Camera3d::default(),
            Camera {
                order: -1,
                is_active: false,
                ..default()
            },
            RenderTarget::Image(handle.clone().into()),
            Msaa::Off,
            super::Tonemapping::Linear,
            bevy::light::Skybox {
                image: Some(sky.clone()),
                brightness: 1030. - 530. * clouds,
                ..default()
            },
            AmbientLight {
                color: Color::srgb(0.78, 0.85, 1.),
                brightness: 200.,
                affects_lightmapped_meshes: false,
            },
            super::EnvironmentMapLight {
                diffuse_map: sky.clone(),
                specular_map: sky.clone(),
                intensity: 540.,
                ..default()
            },
            super::DistanceFog {
                color: Color::srgb(0.62, 0.72, 0.78),
                falloff: super::FogFalloff::Exponential {
                    density: 2.996 / (1000. * visibility),
                },
                ..default()
            },
            Transform::default(),
        ));
        commands.spawn((
            Pane,
            Visibility::Hidden,
            ImageNode::new(handle),
            Node {
                position_type: PositionType::Absolute,
                left: Val::Percent((i % 2) as f32 * 50.),
                top: Val::Percent((i / 2) as f32 * 50.),
                width: Val::Percent(50.),
                height: Val::Percent(50.),
                ..default()
            },
        ));
    }
}

pub fn switch(
    mut desk: ResMut<Desk>,
    sim: Option<Res<SimResource>>,
    keys: Res<ButtonInput<KeyCode>>,
    mouse: Res<ButtonInput<MouseButton>>,
    window: Query<&Window, With<PrimaryWindow>>,
    capture: Option<Res<export::Capture>>,
    mut output: Query<(&mut Transform, &mut Projection, &mut OrbitCamera), Without<Monitor>>,
    mut feeds: Query<
        (&Monitor, &mut Transform, &mut Projection, &mut Camera),
        Without<OrbitCamera>,
    >,
    mut panes: Query<&mut Visibility, With<Pane>>,
) {
    let Some(sim) = sim else { return };
    let Ok((mut tf, mut projection, mut orbit)) = output.single_mut() else {
        return;
    };
    if capture.is_none() {
        if keys.just_pressed(KeyCode::KeyG) {
            desk.grid = !desk.grid;
            desk.program = true;
            orbit.shot = Some("chase".into());
        }
        if keys.just_pressed(KeyCode::Enter) {
            desk.manual = None;
            desk.grid = false;
            desk.program = true;
            orbit.shot = Some("chase".into());
        }
        if shots::KEYS.iter().any(|k| keys.just_pressed(*k)) {
            desk.grid = false;
            desk.program = false;
        }
        if !mouse.pressed(MouseButton::Left) {
            desk.released = true;
        }
        if desk.grid && mouse.just_pressed(MouseButton::Left) {
            if let Ok(w) = window.single() {
                if let Some(p) = w.cursor_position() {
                    let i = usize::from(p.x >= w.width() * 0.5)
                        + 2 * usize::from(p.y >= w.height() * 0.5);
                    desk.manual = Some(i);
                    desk.grid = false;
                    desk.program = true;
                    desk.released = false;
                }
            }
        } else if !desk.grid && desk.released && orbit.shot.is_none() {
            desk.program = false;
        }
        if desk.program {
            if orbit.shot.is_none() {
                orbit.shot = Some("chase".into());
            }
            orbit.survey = None;
            orbit.follow_aircraft = true;
        }
    }
    for mut pane in &mut panes {
        let next = if desk.grid {
            Visibility::Visible
        } else {
            Visibility::Hidden
        };
        if *pane != next {
            *pane = next;
        }
    }
    let snap = sim.snapshots.lock().unwrap()[0];
    let focus = kestrel_sim::main_types::ned_to_world(snap.pos_ned);
    desk.time = snap.t_sec;
    desk.active = desk.manual.unwrap_or_else(|| desk.plan.active(snap.t_sec));
    let pose = |slot: usize, tf: &mut Transform, p: &mut Projection| {
        let lens = &desk.plan.cameras[slot];
        *tf = shots::pose(lens, &lens.mode, &snap, focus, lens.distance_m);
        if let Projection::Perspective(p) = p {
            p.fov = shots::vertical_fov(lens, &lens.mode, tf.translation.distance(focus));
        }
    };
    if desk.program {
        pose(desk.active, &mut tf, &mut projection);
    }
    for (index, mut tf, mut p, mut camera) in &mut feeds {
        if camera.is_active != desk.grid {
            camera.is_active = desk.grid;
        }
        if desk.grid {
            pose(index.0, &mut tf, &mut p);
        }
    }
}

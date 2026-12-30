//! Native fixed-tick capture. A completed GPU readback unlocks the next step.
use super::{SimCommand, SimControl, SimResource, TerrainHandles};
use bevy::{
    prelude::*,
    render::view::screenshot::{Screenshot, ScreenshotCaptured},
};
use std::path::PathBuf;

#[derive(Resource)]
pub struct Capture {
    directory: PathBuf,
    dt: f64,
    start: u32,
    stride: f64,
    count: u32,
    index: u32,
    warmup: u32,
    busy: bool,
    blank_retries: u8,
}
fn tick(start: u32, stride: f64, index: u32) -> u32 {
    start + (stride * f64::from(index)).round() as u32
}
impl Capture {
    pub fn timestamp(&self) -> f64 {
        f64::from(tick(self.start, self.stride, self.index)) * self.dt
    }
    pub fn setup(dt: f64, commands: &mut Commands) -> Option<u32> {
        let directory = PathBuf::from(std::env::var_os("KESTREL_FRAMES")?);
        let read = |key: &str| std::env::var(key).unwrap_or_else(|_| panic!("missing {key}"));
        let count = read("KESTREL_FRAME_COUNT")
            .parse::<u32>()
            .expect("frame count");
        let start = (read("KESTREL_START_SEC").parse::<f64>().unwrap() / dt).round() as u32;
        let stride = read("KESTREL_FRAME_STEP").parse::<f64>().unwrap() / dt;
        assert!(
            count > 0
                && stride.is_finite()
                && stride >= 1.
                && start as f64 + stride * (count as f64) < u32::MAX as f64
        );
        std::fs::create_dir_all(&directory).expect("create frames folder");
        let index = std::env::var("KESTREL_FIRST_FRAME")
            .ok()
            .map(|s| s.parse::<u32>().expect("first frame"))
            .unwrap_or(0);
        assert!(index < count);
        commands.insert_resource(Self {
            directory,
            start,
            stride,
            dt,
            count,
            index,
            warmup: std::env::var("KESTREL_CAPTURE_WARMUP")
                .ok()
                .and_then(|s| s.parse::<u32>().ok())
                .unwrap_or(10)
                .clamp(4, 120),
            busy: false,
            blank_retries: 0,
        });
        Some(tick(start, stride, index))
    }
}
pub fn request(
    mut commands: Commands,
    job: Option<ResMut<Capture>>,
    terrain: Res<TerrainHandles>,
    sectors: Res<crate::sectors::Manager>,
    sim: Option<Res<SimResource>>,
) {
    let (Some(mut job), Some(sim)) = (job, sim) else {
        return;
    };
    if sectors.waiting || job.busy || !terrain.spawned || job.index >= job.count {
        return;
    }
    if job.warmup > 0 {
        job.warmup -= 1;
        return;
    }
    let t = sim.snapshots.lock().unwrap()[0].t_sec;
    if (t / job.dt).round() as u32 != tick(job.start, job.stride, job.index) {
        return;
    }
    job.busy = true;
    commands.spawn(Screenshot::primary_window()).observe(saved);
}
fn saved(
    shot: On<ScreenshotCaptured>,
    mut job: ResMut<Capture>,
    control: Option<Res<SimControl>>,
    mut exit: MessageWriter<AppExit>,
) {
    let path = job.directory.join(format!("{:06}.png", job.index));
    let rgb = shot
        .image
        .clone()
        .try_into_dynamic()
        .expect("screen image")
        .into_rgb8();
    // Pipeline compilation and the first texture upload may still be pending
    // after the terrain entity exists. Retry at the same tick, never skip it.
    let mut samples = rgb.pixels().step_by(97);
    if let Some(first) = samples.next() {
        if samples.all(|pixel| pixel == first) {
            assert!(
                job.blank_retries < 12,
                "renderer returned repeated blank images"
            );
            job.blank_retries += 1;
            job.warmup = 3;
            job.busy = false;
            return;
        }
    }
    job.blank_retries = 0;
    let part = path.with_extension("part.png");
    rgb.save(&part).expect("write native frame");
    std::fs::rename(part, path).expect("publish complete frame");
    let previous = tick(job.start, job.stride, job.index);
    job.index += 1;
    eprintln!(
        "native frame {}/{} at tick {}",
        job.index, job.count, previous
    );
    if job.index == job.count {
        exit.write(AppExit::Success);
        return;
    }
    let delta = tick(job.start, job.stride, job.index) - previous;
    if let Some(control) = control {
        control
            .tx
            .send(SimCommand::Step(delta))
            .expect("simulation stopped");
    }
    // The next frame must pass through sync_aircraft_from_sim before capture.
    job.warmup = 1;
    job.busy = false;
}
#[test]
fn fractional_frame_intervals_do_not_drift() {
    assert_eq!(tick(15, 250. / 24., 240), 2515);
}

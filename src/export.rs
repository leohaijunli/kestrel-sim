//! Fixed-tick capture. Live simulations advance only after a completed PNG.
//! CSV replay can also stream ordered BGRA frames directly to an encoder.
use super::{SimCommand, SimControl, SimResource, TerrainHandles};
use bevy::{
    prelude::*,
    render::{
        render_resource::TextureFormat,
        view::screenshot::{Screenshot, ScreenshotCaptured},
    },
};
use std::{collections::BTreeMap, io::Write, path::PathBuf};

#[derive(Component)]
struct FrameIndex(u32);

// Screenshot callbacks can arrive out of order. Bound both the pending GPU
// copies and the reorder buffer, even if one readback is unusually slow.
#[derive(Default)]
struct ReplayPipe {
    next: u32,
    ready: BTreeMap<u32, Vec<u8>>,
}

impl ReplayPipe {
    fn publish(&mut self, index: u32, bytes: Vec<u8>, mut out: impl Write) -> std::io::Result<()> {
        assert!(index >= self.next && self.ready.insert(index, bytes).is_none());
        while let Some(frame) = self.ready.remove(&self.next) {
            out.write_all(&frame)?;
            self.next += 1;
        }
        Ok(())
    }
}

#[derive(Resource)]
pub struct Capture {
    directory: PathBuf,
    pipe: Option<ReplayPipe>,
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
        // Hold the last pose while draining pending readbacks.
        f64::from(tick(
            self.start,
            self.stride,
            self.index.min(self.count - 1),
        )) * self.dt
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
        let index = std::env::var("KESTREL_FIRST_FRAME")
            .ok()
            .map(|s| s.parse::<u32>().expect("first frame"))
            .unwrap_or(0);
        assert!(index < count);
        let pipe = if directory.as_os_str() == "-" {
            assert!(
                std::env::var_os("KESTREL_REPLAY_CSV").is_some(),
                "streaming requires a recorded flight"
            );
            Some(ReplayPipe {
                next: index,
                ..default()
            })
        } else {
            std::fs::create_dir_all(&directory).expect("create frames folder");
            None
        };
        commands.insert_resource(Self {
            directory,
            pipe,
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
    if let Some(pipe) = &job.pipe {
        if job.index - pipe.next < 6 {
            commands
                .spawn((Screenshot::primary_window(), FrameIndex(job.index)))
                .observe(streamed);
            job.index += 1;
        }
    } else {
        job.busy = true;
        commands.spawn(Screenshot::primary_window()).observe(saved);
    }
}

fn streamed(
    mut shot: On<ScreenshotCaptured>,
    indices: Query<&FrameIndex>,
    mut job: ResMut<Capture>,
    mut exit: MessageWriter<AppExit>,
) {
    let index = indices.get(shot.entity).expect("capture index").0;
    let format = shot.image.texture_descriptor.format;
    let mut pixels = shot.image.data.take().expect("screenshot data");
    match format {
        TextureFormat::Bgra8UnormSrgb | TextureFormat::Bgra8Unorm => (),
        TextureFormat::Rgba8UnormSrgb | TextureFormat::Rgba8Unorm => {
            for p in pixels.chunks_exact_mut(4) {
                p.swap(0, 2);
            }
        }
        _ => panic!("unsupported screenshot format {format:?}"),
    }
    assert!(
        pixels
            .chunks_exact(4)
            .step_by(97)
            .any(|p| p[..3] != pixels[..3]),
        "blank replay frame {index}"
    );
    let pipe = job.pipe.as_mut().unwrap();
    let first = pipe.next;
    pipe.publish(index, pixels, std::io::stdout().lock())
        .expect("write BGRA frames");
    let next = pipe.next;
    for i in first..next {
        eprintln!(
            "native frame {}/{} at tick {}",
            i + 1,
            job.count,
            tick(job.start, job.stride, i)
        );
    }
    if next == job.count {
        exit.write(AppExit::Success);
    }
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

#[test]
fn replay_pipe_preserves_order_across_a_gap() {
    let mut pipe = ReplayPipe::default();
    let mut out = vec![];
    pipe.publish(2, vec![3, 4], &mut out).unwrap();
    pipe.publish(0, vec![1], &mut out).unwrap();
    assert_eq!(out, [1]);
    pipe.publish(1, vec![2], &mut out).unwrap();
    assert_eq!(out, [1, 2, 3, 4]);
    assert_eq!(pipe.next, 3);
}

//! Read the native CSV once. Playback never constructs an FDM or binds to MAVLink.
use super::{SimResource, VehicleSnapshot};
use bevy::prelude::*;
use kestrel_sim::math::{quat_from_euler, quat_normalize};
use std::sync::{Arc, Mutex};

#[derive(Resource)]
pub struct Replay {
    tracks: Vec<Vec<VehicleSnapshot>>,
    phases: Vec<Vec<[f64; 4]>>,
    cursor: f64,
    start: f64,
    end: f64,
    paused: bool,
    looping: bool,
    pub(crate) seek_revision: u64,
}

fn speed(command: f32) -> f64 {
    if command > 0.005 {
        4. + 32. * f64::from(command.min(1.))
    } else {
        0.
    }
}
fn phases(track: &[VehicleSnapshot]) -> Vec<[f64; 4]> {
    let mut result = vec![[0.; 4]];
    for span in track.windows(2) {
        let last = *result.last().unwrap();
        result.push(std::array::from_fn(|m| {
            last[m]
                + 0.5
                    * (span[1].t_sec - span[0].t_sec)
                    * (speed(span[0].motors[m]) + speed(span[1].motors[m]))
        }));
    }
    result
}
impl Replay {
    pub fn angle(&self, vehicle: usize, motor: usize) -> f32 {
        let track = &self.tracks[vehicle];
        let i = track
            .partition_point(|s| s.t_sec <= self.cursor)
            .saturating_sub(1);
        let mut angle = self.phases[vehicle][i][motor];
        if let Some(next) = track.get(i + 1) {
            let dt = (self.cursor - track[i].t_sec).max(0.);
            let w = speed(track[i].motors[motor]);
            let dw = speed(next.motors[motor]) - w;
            angle += dt * (w + 0.5 * dw * dt / (next.t_sec - track[i].t_sec));
        }
        (angle % std::f64::consts::TAU) as f32
    }
}

fn interpolate(track: &[VehicleSnapshot], t: f64) -> VehicleSnapshot {
    let n = track.partition_point(|s| s.t_sec <= t);
    let mut a = track[n.saturating_sub(1)];
    if n > 0 && n < track.len() {
        let b = track[n];
        let x = (t - a.t_sec) / (b.t_sec - a.t_sec);
        for i in 0..3 {
            a.pos_ned[i] += x * (b.pos_ned[i] - a.pos_ned[i]);
            a.vel_ned[i] += x * (b.vel_ned[i] - a.vel_ned[i]);
        }
        a.throttle += x * (b.throttle - a.throttle);
        let dot: f64 = a.quat.iter().zip(b.quat).map(|(u, v)| u * v).sum();
        let angle = dot.abs().min(1.).acos();
        let (u, v) = if angle < 1e-5 {
            (1. - x, x)
        } else {
            (
                ((1. - x) * angle).sin() / angle.sin(),
                (x * angle).sin() / angle.sin(),
            )
        };
        for i in 0..4 {
            a.motors[i] += x as f32 * (b.motors[i] - a.motors[i]);
            a.quat[i] = u * a.quat[i] + v * dot.signum() * b.quat[i];
        }
        a.quat = quat_normalize(a.quat);
    }
    a.t_sec = t;
    a
}

pub fn load(
    path: std::path::PathBuf,
    cfg: &super::SimConfig,
    commands: &mut Commands,
) -> anyhow::Result<()> {
    let mut tracks = vec![Vec::<VehicleSnapshot>::new(); cfg.vehicles.len()];
    let mut csv = csv::Reader::from_path(path)?;
    let header = csv.headers()?.clone();
    let mut modes = std::collections::HashMap::<String, &'static str>::new();
    for row in csv.records() {
        let row = row?;
        let field = |name: &str| -> anyhow::Result<&str> {
            let i = header
                .iter()
                .position(|h| h == name)
                .ok_or_else(|| anyhow::anyhow!("missing {name}"))?;
            Ok(&row[i])
        };
        let val = |name: &str| -> anyhow::Result<f64> {
            let v = field(name)?.parse::<f64>()?;
            anyhow::ensure!(v.is_finite(), "nonfinite {name}");
            Ok(v)
        };
        let name = field("vehicle")?;
        let i = cfg
            .vehicles
            .iter()
            .position(|v| v.name == name)
            .ok_or_else(|| anyhow::anyhow!("unknown vehicle {name}"))?;
        let mode = field("mode")?;
        anyhow::ensure!(mode.len() <= 64 && modes.len() < 256, "invalid mode table");
        let mode = *modes
            .entry(mode.into())
            .or_insert_with(|| Box::leak(mode.to_owned().into_boxed_str()));
        let t = val("time_s")?;
        anyhow::ensure!(
            t >= 0. && tracks[i].last().is_none_or(|s| s.t_sec < t),
            "non-monotonic log"
        );
        tracks[i].push(VehicleSnapshot {
            t_sec: t,
            pos_ned: [val("pos_n_m")?, val("pos_e_m")?, val("pos_d_m")?],
            vel_ned: [val("vn_mps")?, val("ve_mps")?, val("vd_mps")?],
            quat: quat_from_euler(
                val("roll_deg")?.to_radians(),
                val("pitch_deg")?.to_radians(),
                val("yaw_deg")?.to_radians(),
            ),
            throttle: val("throttle")?,
            on_ground: field("on_ground")? == "1",
            armed: field("armed")? == "1",
            mode,
            has_autopilot: mode != "HIL",
            motors: [
                val("act0")? as f32,
                val("act1")? as f32,
                val("act2")? as f32,
                val("act3")? as f32,
            ],
        });
    }
    anyhow::ensure!(
        tracks.iter().all(|v| !v.is_empty()),
        "incomplete flight log"
    );
    let end = tracks
        .iter()
        .map(|v| v.last().unwrap().t_sec)
        .fold(f64::INFINITY, f64::min);
    let cursor = std::env::var("KESTREL_START_SEC")
        .unwrap_or_else(|_| "0".into())
        .parse::<f64>()?;
    anyhow::ensure!((0.0..=end).contains(&cursor), "start time outside log");
    let (start, end) = if let Ok(stop) = std::env::var("KESTREL_END_SEC") {
        let stop = stop.parse::<f64>()?;
        anyhow::ensure!(cursor < stop && stop <= end, "invalid clip end");
        (cursor, stop)
    } else {
        (0., end)
    };
    super::export::Capture::setup(cfg.dt, commands);
    let initial = tracks.iter().map(|v| interpolate(v, cursor)).collect();
    commands.insert_resource(SimResource {
        snapshots: Arc::new(Mutex::new(initial)),
    });
    let phases = tracks.iter().map(|t| phases(t)).collect();
    commands.insert_resource(Replay {
        tracks,
        phases,
        cursor,
        start,
        end,
        paused: crate::rail::enabled(),
        looping: false,
        seek_revision: 0,
    });
    Ok(())
}

pub fn advance(
    replay: Option<ResMut<Replay>>,
    sim: Option<Res<SimResource>>,
    clock: Res<Time<Real>>,
    keys: Res<ButtonInput<KeyCode>>,
    capture: Option<Res<super::export::Capture>>,
) {
    let (Some(mut r), Some(sim)) = (replay, sim) else {
        return;
    };
    if let Some(job) = capture {
        r.cursor = job.timestamp();
    } else {
        if keys.just_pressed(KeyCode::KeyL) {
            r.looping = !r.looping;
        }
        if keys.just_pressed(KeyCode::Space) {
            if r.paused && r.cursor >= r.end {
                r.cursor = r.start;
            }
            r.paused = !r.paused;
        }
        if !r.paused {
            r.cursor += clock.delta_secs_f64();
            if r.looping && r.cursor >= r.end && r.end > r.start {
                r.cursor = r.start + (r.cursor - r.start) % (r.end - r.start);
            }
        }
        if [KeyCode::ArrowLeft, KeyCode::ArrowRight, KeyCode::Home]
            .iter()
            .any(|key| keys.just_pressed(*key))
        {
            r.seek_revision = r.seek_revision.wrapping_add(1);
        }
        if keys.just_pressed(KeyCode::ArrowLeft) {
            r.cursor -= 5.;
        }
        if keys.just_pressed(KeyCode::ArrowRight) {
            r.cursor += 5.;
        }
        if keys.just_pressed(KeyCode::Home) {
            r.cursor = r.start;
        }
        r.cursor = r.cursor.clamp(r.start, r.end);
        if r.cursor >= r.end {
            r.paused = true;
        }
    }
    for (s, track) in sim.snapshots.lock().unwrap().iter_mut().zip(&r.tracks) {
        *s = interpolate(track, r.cursor);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn sample(t: f64, yaw: f64) -> VehicleSnapshot {
        VehicleSnapshot {
            t_sec: t,
            pos_ned: [t, 0., -60.],
            vel_ned: [1., 0., 0.],
            quat: quat_from_euler(0., 0., yaw.to_radians()),
            throttle: 0.5,
            motors: [0.5; 4],
            has_autopilot: true,
            armed: t < 2.,
            on_ground: false,
            mode: "AUTO",
        }
    }
    #[test]
    fn blade_phase_depends_on_log_not_seek_history() {
        let track = vec![sample(0., 0.), sample(1., 0.), sample(2., 0.)];
        let mut replay = Replay {
            phases: vec![phases(&track)],
            tracks: vec![track],
            cursor: 1.15,
            start: 0.,
            end: 2.,
            paused: true,
            looping: false,
            seek_revision: 0,
        };
        let angle = replay.angle(0, 1);
        replay.cursor = 0.1;
        assert_ne!(angle, replay.angle(0, 1));
        replay.cursor = 1.15;
        assert_eq!(angle, replay.angle(0, 1));
    }
    #[test]
    fn crosses_heading_wrap_without_reversing() {
        let track = [sample(1., 179.), sample(2., -179.)];
        let mid = interpolate(&track, 1.5);
        assert!((mid.pos_ned[0] - 1.5).abs() < 1e-8);
        assert!(kestrel_sim::math::quat_to_euler(mid.quat).2.abs() > 3.13);
        assert!(mid.armed && !interpolate(&track, 2.).armed);
        assert_eq!(interpolate(&track, 0.).pos_ned, track[0].pos_ned);
    }
    #[test]
    fn shots_repeat_and_fixed_camera_stays_put() {
        let cfg = kestrel_sim::config::CameraConfig::default();
        for (i, mode) in kestrel_sim::config::SHOTS[..6].iter().enumerate() {
            let s = sample(i as f64 * 8., 42.);
            let pose = |name| crate::shots::pose(&cfg, name, &s, Vec3::ZERO, 5.);
            assert_eq!(pose("auto"), pose(mode));
        }
        let a = crate::shots::pose(&cfg, "fixed", &sample(0., 0.), Vec3::ZERO, 5.);
        let b = crate::shots::pose(&cfg, "fixed", &sample(1., 0.), Vec3::X, 5.);
        assert_eq!(a.translation, b.translation);
        assert_ne!(a.rotation, b.rotation);
    }
}

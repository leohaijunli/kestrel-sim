//! This opt-in observer measures completed TCP sends. Neither the simulator
//! clock nor the per-vehicle reply gate depends on the diagnostics worker.
use super::Timing;
use kestrel_sitl::{Hil, Probe, Rate, Rates};
use mavlink::dialects::ardupilotmega::MavMessage;
use std::time::Instant;

#[derive(Default)]
struct Counter {
    last: Option<u64>,
    count: u32,
    rate: Rate,
}

impl Counter {
    fn record(&mut self, stamp: u64) {
        self.count += 1;
        if let Some(last) = self.last.replace(stamp) {
            let gap = stamp - last;
            let bounds = self.rate.gap_us.get_or_insert([gap; 2]);
            let counts = &mut self.rate.gap_counts;
            for i in 0..2 {
                if (i == 0 && gap < bounds[i]) || (i == 1 && gap > bounds[i]) {
                    bounds[i] = gap;
                    counts[i] = 0;
                }
                counts[i] += u32::from(bounds[i] == gap);
            }
        }
    }

    fn finish(&mut self, elapsed: f64) -> Rate {
        let mut rate = std::mem::take(&mut self.rate);
        rate.hz = f64::from(std::mem::take(&mut self.count)) / elapsed;
        if matches!(rate.gap_us, Some([a,b]) if a == b) {
            rate.gap_counts[1] = 0;
        }
        rate
    }
}

#[derive(Default)]
struct Meter {
    start: Option<(u64, Instant)>,
    previous: Option<(u64, Instant)>,
    peak_jitter_us: u64,
    sensor: Counter,
    gps: Counter,
    truth: Counter,
}

impl Meter {
    fn sent(&mut self, t: u64, wall: Instant, batch: &[MavMessage]) -> Option<Rates> {
        if let Some((last, at)) = self.previous.replace((t, wall)) {
            let actual = wall.duration_since(at).as_micros() as u64;
            self.peak_jitter_us = self.peak_jitter_us.max(actual.abs_diff(t - last));
        }
        // Count events in (start, end]; keep the preceding stamp across
        // windows so gaps spanning a window boundary are also measured.
        for msg in batch {
            let stream = match msg {
                MavMessage::HIL_SENSOR(_) => &mut self.sensor,
                MavMessage::HIL_GPS(_) => &mut self.gps,
                MavMessage::HIL_STATE_QUATERNION(_) => &mut self.truth,
                _ => continue,
            };
            if self.start.is_some() {
                stream.record(t);
            } else {
                stream.last = Some(t);
            }
        }
        let (first, begin) = *self.start.get_or_insert((t, wall));
        if t - first < 1_000_000 {
            return None;
        }
        let elapsed = (t - first) as f64 / 1e6;
        self.start = Some((t, wall));
        Some(Rates {
            sensor: self.sensor.finish(elapsed),
            gps: self.gps.finish(elapsed),
            truth: self.truth.finish(elapsed),
            rtf: elapsed / wall.duration_since(begin).as_secs_f64().max(1e-9),
            peak_jitter_us: std::mem::take(&mut self.peak_jitter_us),
        })
    }
}

pub(crate) struct Diagnostics {
    probe: Probe,
    meter: Meter,
    last: Hil,
}

impl Diagnostics {
    pub(crate) fn from_env(vehicle_type: u8) -> Result<Option<Self>, String> {
        let Some(path) = std::env::var_os("KESTREL_SITL_DIAGNOSTICS") else {
            return Ok(None);
        };
        let probe = Probe::managed(path.into(), vehicle_type)
            .map_err(|e| format!("SITL diagnostics: {e}"))?;
        Ok(Some(Self {
            probe,
            meter: Meter::default(),
            last: Hil::default(),
        }))
    }

    pub(crate) fn reset_window(&mut self) {
        self.meter = Meter::default();
        self.last.rates = None;
    }

    pub(crate) fn sent(
        &mut self,
        stamp: u64,
        batch: &[MavMessage],
        timing: &Timing,
        armed: bool,
        truth_us: Option<u64>,
    ) {
        if self.last.truth_us != truth_us {
            self.reset_window();
        }
        if let Some(rates) = self.meter.sent(stamp, Instant::now(), batch) {
            self.last.rates = Some(rates);
        }
        self.last.sensor_us = stamp;
        self.last.truth_us = truth_us;
        self.last.armed = armed;
        self.sample(timing, false);
    }

    pub(crate) fn sample(&mut self, timing: &Timing, stalled: bool) {
        self.last.reply_us = timing.reply;
        self.last.accepted = timing.accepted;
        self.last.rejected = timing.rejected;
        self.last.waits = timing.waits;
        self.last.holds = timing.deadline_holds;
        self.last.misses = timing.misses + u64::from(stalled);
        self.last.max_wait_us = timing.max_wait_us as u64;
        self.last.stalled = stalled;
        self.probe.sample(self.last);
    }
}

#[test]
fn measures_emitted_batches_in_sim_time() {
    use std::time::Duration;
    let mut meter = Meter::default();
    let start = Instant::now();
    for k in 0..=500 {
        let mut batch = vec![MavMessage::HIL_SENSOR(Default::default())];
        if k % 25 == 0 {
            batch.push(MavMessage::HIL_GPS(Default::default()));
        }
        if k <= 250 && super::truth_due(Some(5000), k + 1, 0.004, 25) {
            batch.push(MavMessage::HIL_STATE_QUATERNION(Default::default()));
        }
        let at = start + Duration::from_micros(k * 4000 + u64::from(k == 9) * 50);
        let output = meter.sent(4000 * k, at, &batch);
        if k == 250 || k == 500 {
            let r = output.unwrap();
            assert_eq!((r.sensor.hz, r.gps.hz, r.rtf), (250., 10., 1.));
            assert_eq!(r.gps.gap_us, Some([100_000; 2]));
            if k == 250 {
                assert_eq!(r.peak_jitter_us, 50);
                assert_eq!(r.truth.hz, 200.);
                assert_eq!(r.truth.gap_us, Some([4000, 8000]));
                assert_eq!(r.truth.gap_counts, [150, 49]);
            } else {
                assert_eq!(r.peak_jitter_us, 0);
                assert_eq!(r.truth, Rate::default());
            }
        } else {
            assert!(output.is_none());
        }
    }
}

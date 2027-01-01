//! Common HIL clock, source-frame acceptance, pacing and debug control.
mod diagnostics;
pub(crate) use diagnostics::Diagnostics;
use mavlink::dialects::ardupilotmega::MavResult;
use std::path::PathBuf;
use std::time::{Duration, Instant};

/// PX4 requests message 115 in microseconds. Cross absolute simulation
/// deadlines so a 5 ms period is not rounded to one 4 ms physics tick.
pub(crate) fn truth_due(interval: Option<u64>, tick: u64, dt: f64, default_steps: u64) -> bool {
    match interval {
        None => tick == 1 || tick.is_multiple_of(default_steps.max(1)),
        Some(0) => false,
        Some(us) => {
            let bucket = |t: u64| (t as f64 * dt * 1e6).round() as u64 / us;
            bucket(tick) != bucket(tick.saturating_sub(1))
        }
    }
}

pub(crate) fn truth_request(us: f32, dt: f64) -> Result<Option<u64>, MavResult> {
    match us {
        -1. => Ok(Some(0)),
        0. => Ok(None),
        n if n.is_finite() && n >= 1. && n.round() as f64 >= (dt * 1e6).round() => {
            Ok(Some(n.round() as u64))
        }
        _ => Err(MavResult::MAV_RESULT_DENIED),
    }
}

#[derive(Debug, Default)]
pub(crate) struct Timing {
    pub(crate) truth_count: u64,
    pub(crate) sent: Option<Instant>,
    pub(crate) reply: u64,
    pub(crate) ready: bool,
    pub(crate) accepted: u64,
    pub(crate) rejected: u64,
    pub(crate) misses: u64,
    pub(crate) deadline_holds: u64,
    pub(crate) waits: u64,
    waited_for: Option<u64>,
    pub(crate) streak: u32,
    pub(crate) max_wait_us: u128,
    pub(crate) max_interval_us: u128,
}
impl Timing {
    pub(crate) fn wait_for(&mut self, stamp: u64) {
        if self.waited_for.replace(stamp) != Some(stamp) {
            self.waits += 1;
        }
    }

    pub(crate) fn report(&self, vehicle: usize, tick: u64) {
        if tick.is_multiple_of(250) {
            eprintln!("HIL vehicle={vehicle} ticks={tick} truth={} accepted={} rejected={} holds={} misses={} max_wait_us={}",
                self.truth_count,self.accepted,self.rejected,self.deadline_holds,self.misses,self.max_wait_us);
        }
    }

    pub(crate) fn pending(&self, required: bool, now: u64, preflight: bool) -> bool {
        (required || (self.ready && preflight)) && self.reply < now
    }
    pub(crate) fn accept(&mut self, t: u64, now: u64, finite: bool) -> bool {
        // A late valid sample may enable the next wait, never drive motors.
        self.ready |= finite && t > 0 && t <= now;
        if !finite || t <= self.reply || t != now {
            self.rejected += 1;
            return false;
        }
        self.reply = t;
        self.accepted += 1;
        true
    }
    pub(crate) fn check(&mut self, armed: bool, now: u64, wait: Duration) -> Result<(), String> {
        if self.waited_for == Some(now) {
            self.max_wait_us = self.max_wait_us.max(wait.as_micros());
        }
        if !armed {
            self.streak = 0;
            return Ok(());
        }
        if let Some(t) = self.sent {
            self.max_interval_us = self.max_interval_us.max(t.elapsed().as_micros());
        }
        if self.reply == now {
            self.streak = 0;
            return Ok(());
        }
        self.misses += 1;
        self.streak += 1;
        if self.streak == 1 && self.misses.is_power_of_two() {
            eprintln!("HIL timeout: {self:?}");
        }
        if self.streak >= 8 {
            return Err(format!("stopped after 8 missing HIL replies: {self:?}"));
        }
        Ok(())
    }
}
// Keep simulation dt fixed. Recover a temporary host delay gradually, with
// no step skipping, no back-to-back bursts, and no debt after a long pause.
pub(crate) fn next_deadline(
    phase: Instant,
    period: Duration,
    emitted: Instant,
) -> (Instant, Instant) {
    let late = emitted.saturating_duration_since(phase);
    let next = if late >= Duration::from_secs(1) {
        emitted + period
    } else {
        phase + period
    };
    (next, next.max(emitted + (period - period / 4)))
}

pub(crate) enum Decision {
    Advance,
    Wait(Instant),
    Hold,
}

pub(crate) struct Window {
    deadline: Instant,
    extended: bool,
}
impl Window {
    pub(crate) fn new(sent: Instant, period: Duration) -> Self {
        Self {
            deadline: sent + period + Duration::from_millis(20),
            extended: false,
        }
    }
    pub(crate) fn extended(&self) -> bool {
        self.extended
    }
    pub(crate) fn extend(&mut self) {
        self.extended = true;
        self.deadline += Duration::from_secs(2);
    }
    pub(crate) fn decide(
        &self,
        pending: bool,
        required_pending: bool,
        t: u64,
    ) -> Result<Decision, String> {
        if !pending {
            return Ok(Decision::Advance);
        }
        if Instant::now() < self.deadline {
            return Ok(Decision::Wait(self.deadline));
        }
        if !required_pending {
            return Ok(Decision::Advance);
        }
        if self.extended {
            return Err(format!("HIL lockstep stalled at {t} us, simulation frozen"));
        }
        Ok(Decision::Hold)
    }
}

/// Explicit opt-in only. Debugger commands are run-local marker files.
/// Pause at a frame boundary before stopping PX4 in GDB.
pub(crate) struct Gate(Option<PathBuf>);
impl Gate {
    pub(crate) const STOPPED: &'static str = "Debug session stopped";
    pub(crate) fn from_env() -> Self {
        Self(std::env::var_os("KESTREL_DEBUG_DIR").map(PathBuf::from))
    }
    pub(crate) fn stopping(&self) -> bool {
        crate::studio_control::stopping()
            || self.0.as_ref().is_some_and(|dir| dir.join("stop").exists())
    }
    pub(crate) fn boundary(&self, tick: u64) -> Result<bool, String> {
        let Some(dir) = &self.0 else { return Ok(false) };
        let pause = dir.join("pause");
        if !pause.try_exists().map_err(|e| e.to_string())? {
            return Ok(false);
        }
        let status = dir.join("paused");
        let tmp = dir.join("paused.tmp");
        std::fs::write(&tmp, tick.to_string())
            .and_then(|_| std::fs::rename(tmp, &status))
            .map_err(|e| e.to_string())?;
        while pause.try_exists().map_err(|e| e.to_string())? {
            if self.stopping() {
                let _ = std::fs::remove_file(&status);
                return Err(Self::STOPPED.into());
            }
            match std::fs::remove_file(dir.join("step")) {
                Ok(()) => break,
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => (),
                Err(e) => return Err(e.to_string()),
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        std::fs::remove_file(status).map_err(|e| e.to_string())?;
        Ok(true)
    }
}

#[test]
fn same_frame_timeout() {
    let sent = Instant::now() - Duration::from_millis(30);
    let mut w = Window::new(sent, Duration::from_millis(4));
    assert_eq!(w.deadline, sent + Duration::from_millis(24));
    assert!(matches!(w.decide(true, false, 4000), Ok(Decision::Advance)));
    assert!(matches!(w.decide(true, true, 4000), Ok(Decision::Hold)));
    w.extend();
    assert_eq!(w.deadline, sent + Duration::from_millis(2024));
    assert!(matches!(w.decide(true, true, 4000), Ok(Decision::Wait(_))));
    w.deadline = Instant::now();
    assert!(w.decide(true, true, 4000).is_err());
    assert!(matches!(
        w.decide(false, false, 4000),
        Ok(Decision::Advance)
    ));
}

#[test]
fn only_a_finite_new_reply_for_the_current_tick_releases_lockstep() {
    let mut t = Timing::default();
    for (stamp, finite) in [(0, true), (12000, true), (8000, false)] {
        assert!(!t.accept(stamp, 8000, finite));
        assert!(!t.ready);
    }
    // A stale startup packet can establish phase, but cannot drive this step.
    assert!(!t.accept(4000, 8000, true));
    assert!(t.pending(false, 8000, true));
    assert!(t.accept(8000, 8000, true));
    assert!(!t.accept(8000, 8000, true));
    for stamp in [4000, 8000, 16000] {
        assert!(!t.accept(stamp, 12000, true));
        assert!(t.pending(true, 12000, false));
        assert_eq!(t.reply, 8000);
    }
    assert!(t.accept(12000, 12000, true));
    assert!(!t.pending(true, 12000, false));
    assert_eq!((t.accepted, t.rejected), (2, 8));
}

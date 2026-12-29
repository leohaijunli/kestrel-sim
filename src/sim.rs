//! Fixed-step multi-vehicle simulation loop.
//!
//! [`Simulation`] owns the FDM backend, the MAVLink [`Link`] and the per-vehicle
//! Direct-mode autopilots. Each call to [`Simulation::step`] performs:
//!
//! 1. non-blocking receive on every UDP / HIL TCP endpoint and dispatch to the
//!    vehicle's autopilot (Direct) or actuator decoder (HIL);
//! 2. compute actuator commands (built-in autopilot or latched HIL command with
//!    failsafe timeout);
//! 3. advance the FDM backend for all vehicles with a shared wind vector;
//! 4. emit Direct telemetry or HIL sensor streams (`HIL_SENSOR`, `HIL_GPS`,
//!    `HIL_STATE_QUATERNION`);
//! 5. append a decimated row to the optional CSV log.

use std::fs::File;
use std::io::{BufWriter, Write};
use std::net::{SocketAddr, UdpSocket};
use std::path::PathBuf;
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::*;
use mavlink::MavHeader;

use crate::autopilot::DirectAutopilot;
use crate::config::{InputMode, SimConfig};
use crate::fdm::{ActuatorCommand, FdmBackend, FdmKind, FdmTelemetry, VehicleState};
use crate::link::{IncomingPacket, Link, LinkChannel};
use crate::math::quat_to_euler;
use crate::mavlink_io::{
    attitude_message, decode_available, global_position_int_message, gps_raw_int_message,
    heartbeat_message, hil_gps_message, hil_gps_message_legacy, hil_sensor_message,
    hil_sensor_message_legacy, hil_state_quaternion_message, hil_state_quaternion_message_legacy,
    home_position_message, local_position_ned_message, mission_current_message, sys_status_message,
    vfr_hud_message,
};

/// Telemetry and sensor emission intervals expressed in simulation ticks.
struct Rates {
    heartbeat: u64,
    attitude: u64,
    global_pos: u64,
    local_pos: u64,
    vfr: u64,
    sys: u64,
    gps: u64,
    home: u64,
    mission: u64,
    hil_gps: u64,
    hil_state: u64,
    log: u64,
    snapshot: u64,
}

fn steps_for(period_s: f64, dt: f64) -> u64 {
    (period_s / dt).round().max(1.0) as u64
}

impl Rates {
    fn new(dt: f64) -> Self {
        Self {
            heartbeat: steps_for(1.0, dt),
            attitude: steps_for(0.05, dt),
            global_pos: steps_for(0.1, dt),
            local_pos: steps_for(0.1, dt),
            vfr: steps_for(0.1, dt),
            sys: steps_for(1.0, dt),
            gps: steps_for(0.2, dt),
            home: steps_for(1.0, dt),
            mission: steps_for(1.0, dt),
            hil_gps: steps_for(0.2, dt),
            hil_state: steps_for(0.1, dt),
            log: steps_for(0.05, dt),
            snapshot: steps_for(1.0 / 30.0, dt),
        }
    }
}

/// True on the very first tick (so late-joining peers see state immediately)
/// or when `tick` is a multiple of `interval`.
fn due(tick: u64, interval: u64) -> bool {
    tick == 1 || tick.is_multiple_of(interval.max(1))
}

/// PX4 requests message 115 in microseconds. Cross absolute simulation
/// deadlines so a 5 ms period is not rounded to one 4 ms physics tick.
fn truth_due(interval: Option<u64>, tick: u64, dt: f64, default_steps: u64) -> bool {
    match interval {
        None => due(tick, default_steps),
        Some(0) => false,
        Some(us) => {
            let bucket = |t: u64| (t as f64 * dt * 1e6).round() as u64 / us;
            bucket(tick) != bucket(tick.saturating_sub(1))
        }
    }
}

fn truth_request(us: f32, dt: f64) -> Result<Option<u64>, MavResult> {
    match us {
        -1. => Ok(Some(0)),
        0. => Ok(None),
        n if n.is_finite() && n >= 1. && n.round() as f64 >= (dt * 1e6).round() => {
            Ok(Some(n.round() as u64))
        }
        _ => Err(MavResult::MAV_RESULT_DENIED),
    }
}

#[test]
fn px4_truth_request_250hz() {
    let dt = 0.004;
    let rate = truth_request(5000., dt).unwrap();
    let ticks: Vec<_> = (1..=2500).filter(|&t| truth_due(rate, t, dt, 25)).collect();
    assert_eq!(ticks.len(), 2000);
    assert_eq!(&ticks[..4], &[2, 3, 4, 5]);
    assert!(ticks.windows(2).all(|p| matches!(p[1] - p[0], 1 | 2)));
    assert!(!truth_due(truth_request(-1., dt).unwrap(), 25, dt, 25));
    assert!(truth_due(truth_request(0., dt).unwrap(), 25, dt, 25));
    assert!(truth_request(4000., dt).is_ok());
    for bad in [f32::NAN, f32::INFINITY, -2., 3000.] {
        assert!(truth_request(bad, dt).is_err());
    }
}

#[derive(Default)]
struct HilVehicleState {
    truth_us: Option<u64>,
    command: ActuatorCommand,
    armed: bool,
    timing: Timing,
    battery_seq: u8,
    gz_gps: crate::sensor_model::GzGps,
    last_rx_time: Option<f64>,
    sensors: Option<crate::sensor_model::SensorModel>,
}

/// One CSV log row; field order here *is* the column order, and the header
/// line is derived from these field names by the `csv` writer on the first
/// row. There is no separate header constant to keep in sync with a
/// hand-written positional `format!` string, which was the previous design
/// (a field inserted in the wrong position would silently misalign every
/// column after it). Numeric fields are pre-formatted to the same fixed
/// precision the old `format!` used, so existing tooling that parses this
/// CSV (monitor_analysis.py, dashboard_template.html) sees byte-identical
/// column text.
#[derive(serde::Serialize)]
struct LogRow<'a> {
    time_s: String,
    vehicle: &'a str,
    lat_deg: String,
    lon_deg: String,
    alt_msl_m: String,
    alt_rel_m: String,
    pos_n_m: String,
    pos_e_m: String,
    pos_d_m: String,
    vn_mps: String,
    ve_mps: String,
    vd_mps: String,
    roll_deg: String,
    pitch_deg: String,
    yaw_deg: String,
    p_rps: String,
    q_rps: String,
    r_rps: String,
    airspeed_mps: String,
    throttle: String,
    on_ground: u8,
    armed: u8,
    mode: &'a str,
    act0: String,
    act1: String,
    act2: String,
    act3: String,
    volts: f64,
    amps: f64,
    soc: f64,
    used_mah: f64,
    used_wh: f64,
    rpm_mean: f64,
}

struct CsvLog {
    writer: csv::Writer<BufWriter<File>>,
}

impl CsvLog {
    fn open(path: &std::path::Path) -> Result<Self, String> {
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                std::fs::create_dir_all(parent).map_err(|e| {
                    format!("failed to create log directory {}: {e}", parent.display())
                })?;
            }
        }
        let file = File::create(path)
            .map_err(|e| format!("failed to create log file {}: {e}", path.display()))?;
        // `has_headers(true)` (the default) writes the header row from
        // `LogRow`'s field names the first time `serialize` is called below.
        let writer = csv::WriterBuilder::new().from_writer(BufWriter::new(file));
        Ok(Self { writer })
    }
}

pub struct Simulation {
    config: SimConfig,
    backend: Box<dyn FdmBackend>,
    link: Link,
    autopilots: Vec<Option<DirectAutopilot>>,
    hil: Vec<HilVehicleState>,
    last_commands: Vec<ActuatorCommand>,
    log: Option<CsvLog>,
    snapshot: Option<(UdpSocket, SocketAddr)>,
    sim_time: f64,
    tick: u64,
    shut_down: bool,
    deadline: Option<Instant>,
    phase: Option<Instant>,
    trace: Option<BufWriter<File>>,
    hil_trace: Option<BufWriter<File>>,
    truth_trace: Option<BufWriter<File>>,
    hil_batch: Vec<MavMessage>,
}

impl Simulation {
    /// Create the simulation: validate config, bind all endpoints, start the
    /// FDM backend and open the optional CSV log.
    pub fn new(config: SimConfig, log_path: Option<PathBuf>) -> Result<Self, String> {
        config.validate()?;
        let link = Link::bind(&config)?;
        let backend = crate::fdm::create_backend(&config)?;
        let n = config.vehicles.len();
        let autopilots: Vec<Option<DirectAutopilot>> = config
            .vehicles
            .iter()
            .map(|v| {
                if v.input_mode == InputMode::Direct {
                    let mut ap = DirectAutopilot::new(
                        v.fdm.kind(),
                        v.sysid,
                        v.compid,
                        v.autopilot.clone(),
                        config.home,
                    );
                    // A bad/missing script is a warning, not a fatal error:
                    // the vehicle still flies under MAVLink/mission control,
                    // it just never receives scripted overrides.
                    if let Some(path) = &v.script_path {
                        if let Err(e) = ap.load_script(path) {
                            tracing::warn!("vehicle '{}': {e}", v.name);
                        }
                    }
                    // A built-in demo mission (e.g. `"demo_mission": "sweep"`)
                    // arms the vehicle and starts the mission right at launch,
                    // so no ground station is needed to see a full flight path.
                    if let Some(name) = &v.demo_mission {
                        ap.start_demo_mission(name)
                            .map_err(|e| format!("vehicle '{}': {e}", v.name))?;
                        tracing::info!(
                            "vehicle '{}': demo mission '{name}' armed and started",
                            v.name
                        );
                    }
                    Ok(Some(ap))
                } else {
                    Ok(None)
                }
            })
            .collect::<Result<_, String>>()?;
        let hil = (0..n)
            .map(|i| HilVehicleState {
                command: ActuatorCommand::zero(config.vehicles[i].fdm.kind().actuator_channels()),
                armed: false,
                timing: Timing::default(),
                truth_us: None,
                battery_seq: 0,
                gz_gps: Default::default(),
                last_rx_time: None,
                sensors: if config.vehicles[i].sensors.enabled {
                    Some(crate::sensor_model::SensorModel::new(
                        &config.vehicles[i].sensors,
                    ))
                } else {
                    None
                },
            })
            .collect();
        let last_commands = (0..n)
            .map(|i| ActuatorCommand::zero(config.vehicles[i].fdm.kind().actuator_channels()))
            .collect();
        let log = match &log_path {
            Some(p) => Some(CsvLog::open(p)?),
            None => None,
        };
        let snapshot = match &config.snapshot_udp {
            Some(addr) => {
                let target: SocketAddr = addr
                    .parse()
                    .map_err(|_| format!("invalid snapshot_udp '{addr}'"))?;
                let socket = UdpSocket::bind("0.0.0.0:0")
                    .map_err(|e| format!("failed to bind snapshot socket: {e}"))?;
                socket.set_nonblocking(true).ok();
                Some((socket, target))
            }
            None => None,
        };
        Ok(Self {
            config,
            backend,
            link,
            autopilots,
            hil,
            last_commands,
            log,
            snapshot,
            sim_time: 0.0,
            tick: 0,
            shut_down: false,
            deadline: None,
            phase: None,
            hil_batch: Vec::with_capacity(3),
            truth_trace: if std::env::var_os("KESTREL_TIMING").is_some() {
                Some(BufWriter::new(
                    File::create("hil_truth.csv").map_err(|e| e.to_string())?,
                ))
            } else {
                None
            },
            hil_trace: if std::env::var_os("KESTREL_TIMING").is_some() {
                Some(BufWriter::new(
                    File::create("rust_hil.csv").map_err(|e| e.to_string())?,
                ))
            } else {
                None
            },
            trace: if std::env::var_os("KESTREL_TIMING").is_some() {
                Some(BufWriter::new(
                    File::create("scheduler.csv").map_err(|e| e.to_string())?,
                ))
            } else {
                None
            },
        })
    }

    pub fn config(&self) -> &SimConfig {
        &self.config
    }

    pub fn sim_time(&self) -> f64 {
        self.sim_time
    }

    pub fn tick(&self) -> u64 {
        self.tick
    }

    pub fn link(&self) -> &Link {
        &self.link
    }

    pub fn state(&self, i: usize) -> &VehicleState {
        self.backend.state(i)
    }

    pub fn telemetry(&self, i: usize) -> &FdmTelemetry {
        self.backend.telemetry(i)
    }

    pub fn armed(&self, i: usize) -> bool {
        self.autopilot(i).map_or(self.hil[i].armed, |a| a.armed)
    }

    pub fn autopilot(&self, i: usize) -> Option<&DirectAutopilot> {
        self.autopilots[i].as_ref()
    }

    /// Actuator command applied to the FDM on the most recent step.
    pub fn last_command(&self, i: usize) -> &[f64] {
        &self.last_commands[i].channels
    }

    pub fn vehicle_kind(&self, i: usize) -> FdmKind {
        self.config.vehicles[i].fdm.kind()
    }

    /// Advance by exactly one fixed timestep.
    pub fn step(&mut self) -> Result<(), String> {
        self.step_paced(false)
    }

    /// Receive the previous frame's controls and integrate before waiting for
    /// the next emission. Armed synchronous HIL stays paced even in offline mode.
    pub fn step_paced(&mut self, realtime: bool) -> Result<(), String> {
        // 1. Receive and dispatch incoming MAVLink.
        // PX4 lockstep uses the preceding HIL_SENSOR timestamp. Never wait
        // indefinitely on a stalled/disconnected peer or during startup.
        let sent_us = (self.sim_time * 1e6).round() as u64;
        let period = Duration::from_secs_f64(self.config.dt);
        let start = Instant::now();
        let was_armed = self
            .hil
            .iter()
            .zip(&self.config.vehicles)
            .any(|(h, v)| h.armed && v.hil_tcp.as_ref().is_some_and(|c| c.sync_actuators));
        let previous = self
            .hil
            .iter()
            .zip(&self.config.vehicles)
            .filter(|(h, v)| {
                (h.armed || h.timing.ready) && v.hil_tcp.as_ref().is_some_and(|c| c.sync_actuators)
            })
            .filter_map(|(h, _)| h.timing.sent)
            .max();
        // Preserve the former reply budget (one frame plus 20 ms grace),
        // anchored to the emission instead of restarting after a sleep.
        let timeout = previous.unwrap_or(start) + period + Duration::from_millis(20);
        // In offline benchmarks a stalled host must not advance the simulated
        // clock through multiple stale actuator steps. Keep the normal budget
        // as a measured deadline, with a separate bounded liveness check.
        let mut deadline = timeout;
        loop {
            for pkt in self.link.poll_recv() {
                self.handle_packet(&pkt)?;
            }
            for (i, h) in self.hil.iter_mut().enumerate() {
                if self.config.vehicles[i]
                    .hil_tcp
                    .as_ref()
                    .is_some_and(|c| c.sync_actuators)
                    && !self.link.hil_tcp_connected(i)
                {
                    if h.armed {
                        return Err(format!("HIL {i} disconnected while armed at {sent_us} us"));
                    }
                    h.timing = Timing::default();
                    h.truth_us = None;
                    h.last_rx_time = None;
                }
            }
            // Acquire phase while disarmed. A missing preflight publication
            // must never prevent PX4 from advancing its initialization clock.
            let pending = |i: usize| {
                self.hil[i]
                    .timing
                    .pending(self.hil[i].armed, sent_us, deadline == timeout)
                    && self.config.vehicles[i]
                        .hil_tcp
                        .as_ref()
                        .is_some_and(|c| c.sync_actuators)
            };
            if !(0..self.hil.len()).any(pending) {
                break;
            }
            if Instant::now() >= deadline {
                if !(0..self.hil.len()).any(|i| self.hil[i].armed && pending(i)) {
                    break;
                }
                if deadline != timeout {
                    return Err(format!(
                        "HIL lockstep stalled at {sent_us} us, simulation frozen"
                    ));
                }
                for i in 0..self.hil.len() {
                    if self.hil[i].armed
                        && self.hil[i].timing.reply < sent_us
                        && self.config.vehicles[i]
                            .hil_tcp
                            .as_ref()
                            .is_some_and(|c| c.sync_actuators)
                    {
                        self.hil[i].timing.deadline_holds += 1;
                    }
                }
                deadline = timeout + Duration::from_secs(2);
                continue;
            }
            self.link.wait_hil(pending, deadline)?;
        }
        for (i, h) in self.hil.iter_mut().enumerate() {
            if self.config.vehicles[i]
                .hil_tcp
                .as_ref()
                .is_some_and(|c| c.sync_actuators)
            {
                h.timing
                    .check(h.armed, sent_us, start.elapsed())
                    .map_err(|e| format!("vehicle {i} at {sent_us} us: {e}"))?;
            }
        }
        let received = Instant::now();
        // 2. Actuator commands.
        let dt = self.config.dt;
        let n = self.config.vehicles.len();
        let mut commands: Vec<ActuatorCommand> = Vec::with_capacity(n);
        for i in 0..n {
            let cmd = match self.config.vehicles[i].input_mode {
                InputMode::Hil => self.hil_command(i),
                InputMode::Direct => {
                    let ap = self.autopilots[i]
                        .as_mut()
                        .ok_or_else(|| format!("missing autopilot for direct vehicle {i}"))?;
                    ap.update(self.backend.state(i), self.backend.telemetry(i), dt)
                }
            };
            commands.push(cmd);
        }

        let before = Instant::now();
        // 3. Advance flight dynamics.
        self.backend
            .step_all(&commands, self.config.wind_ned_mps, dt)?;
        let after = Instant::now();
        self.last_commands = commands;
        self.tick += 1;
        self.sim_time = self.tick as f64 * dt;

        // 4. Emit telemetry / HIL sensors.
        let paced = realtime || previous.is_some();
        let synchronized = self
            .hil
            .iter()
            .zip(&self.config.vehicles)
            .any(|(h, v)| h.armed && v.hil_tcp.as_ref().is_some_and(|c| c.sync_actuators));
        let target = self.deadline.unwrap_or(start + period);
        if paced {
            let remaining = target.saturating_duration_since(Instant::now());
            if !remaining.is_zero() {
                std::thread::sleep(remaining);
            }
        }
        let emitted = Instant::now();
        let phase = if was_armed == synchronized {
            self.phase.unwrap_or(target)
        } else {
            target
        };
        let (next_phase, next_target) = next_deadline(phase, period, emitted);
        self.phase = paced.then_some(next_phase);
        self.deadline = paced.then_some(next_target);
        self.emit_telemetry()?;
        if let Some(log) = &mut self.trace {
            writeln!(
                log,
                "{},{},{},{},{},{},{}",
                self.tick,
                synchronized as u8,
                received.duration_since(start).as_nanos(),
                after.duration_since(before).as_nanos(),
                emitted.duration_since(after).as_nanos(),
                emitted.saturating_duration_since(target).as_nanos(),
                crate::link::host_ns()
            )
            .map_err(|e| e.to_string())?;
        }

        // 5. State snapshots for visual frontends (decimated to ~30 Hz).
        let rates = Rates::new(dt);
        if self.snapshot.is_some() && due(self.tick, rates.snapshot) {
            self.emit_snapshot();
        }

        // 6. CSV logging (decimated to roughly 20 Hz).
        if self.tick.is_multiple_of(rates.log) {
            self.log_row()?;
        }
        Ok(())
    }

    /// Run until `duration_s` of simulated time has elapsed. `None` runs until
    /// the process is interrupted. With `realtime`, simulation time is paced
    /// to wall-clock time.
    pub fn run(&mut self, duration_s: Option<f64>, realtime: bool) -> Result<(), String> {
        if let Some(d) = duration_s {
            if !d.is_finite() || d < 0.0 {
                return Err(format!("duration must be finite and >= 0 (got {d})"));
            }
        }
        self.deadline = None;
        self.phase = None;
        let start_sim = self.sim_time;
        while !crate::studio_control::stopping() {
            if let Some(d) = duration_s {
                if self.sim_time - start_sim + 1e-9 >= d {
                    break;
                }
            }
            self.step_paced(realtime)?;
        }
        Ok(())
    }

    /// Release backend resources (JSBSim child process). Idempotent.
    pub fn shutdown(&mut self) {
        if !self.shut_down {
            self.shut_down = true;
            for (i, h) in self.hil.iter().enumerate() {
                if h.timing.accepted > 0 {
                    eprintln!("HIL {i}: {:?}", h.timing);
                }
            }
            self.backend.shutdown();
        }
    }

    fn hil_command(&self, i: usize) -> ActuatorCommand {
        let v = &self.config.vehicles[i];
        let channels = v.fdm.kind().actuator_channels();
        let hs = &self.hil[i];
        let live = match hs.last_rx_time {
            Some(t) => {
                v.hil_failsafe_timeout_s <= 0.0 || (self.sim_time - t) <= v.hil_failsafe_timeout_s
            }
            None => false,
        };
        if live && hs.command.channels.len() == channels {
            hs.command.clone()
        } else {
            ActuatorCommand::zero(channels)
        }
    }

    fn handle_packet(&mut self, pkt: &IncomingPacket) -> Result<(), String> {
        if pkt.vehicle >= self.config.vehicles.len() {
            return Ok(());
        }
        let (msgs, _consumed) = decode_available(&pkt.bytes);
        for (hdr, msg) in msgs {
            if pkt.channel == LinkChannel::HilTcp {
                if let (Some(trace), MavMessage::HIL_ACTUATOR_CONTROLS(d)) =
                    (&mut self.hil_trace, &msg)
                {
                    writeln!(
                        trace,
                        "R,{},{},{},{}",
                        pkt.vehicle, d.time_usec, hdr.sequence, pkt.received_ns
                    )
                    .map_err(|e| e.to_string())?;
                }
            }
            if pkt.channel == LinkChannel::HilTcp
                && self.config.vehicles[pkt.vehicle]
                    .hil_tcp
                    .as_ref()
                    .is_some_and(|c| c.sync_actuators)
            {
                if let MavMessage::HIL_ACTUATOR_CONTROLS(d) = &msg {
                    if d.flags.bits() & 1 == 0 {
                        return Err(format!(
                            "HIL {} requires PX4 LOCKSTEP actuator flag",
                            pkt.vehicle
                        ));
                    }
                }
            }
            self.handle_message(pkt.vehicle, pkt.channel, &hdr, &msg);
        }
        Ok(())
    }

    fn handle_message(
        &mut self,
        vehicle: usize,
        channel: LinkChannel,
        hdr: &MavHeader,
        msg: &MavMessage,
    ) {
        let v = &self.config.vehicles[vehicle];
        match v.input_mode {
            InputMode::Direct => {
                // Direct mode only listens on the vehicle's UDP endpoint and
                // ignores frames that echo our own system id.
                if channel != LinkChannel::Udp {
                    return;
                }
                if hdr.system_id as u8 == v.sysid {
                    return;
                }
                if let Some(ap) = self.autopilots[vehicle].as_mut() {
                    ap.handle_message(hdr, msg, self.backend.state(vehicle));
                }
            }
            InputMode::Hil => {
                let kind = v.fdm.kind();
                let sync = v.hil_tcp.as_ref().is_some_and(|c| c.sync_actuators);
                if sync && channel != LinkChannel::HilTcp {
                    return;
                }
                let raw: Option<[f32; 16]> = match msg {
                    MavMessage::COMMAND_LONG(d)
                        if channel == LinkChannel::HilTcp
                            && d.command == MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL
                            && (d.target_system == 0 || d.target_system == v.sysid)
                            && (d.target_component == 0 || d.target_component == v.compid)
                            && d.param1 == 115.0 =>
                    {
                        let result = match truth_request(d.param2, self.config.dt) {
                            Ok(interval) => {
                                self.hil[vehicle].truth_us = interval;
                                eprintln!("HIL_STATE_QUATERNION vehicle={vehicle} interval_us={interval:?}");
                                MavResult::MAV_RESULT_ACCEPTED
                            }
                            Err(reason) => reason,
                        };
                        let ack = crate::mavlink_io::command_ack_message(d.command, result);
                        if let Err(e) = self.link.send_batch(vehicle, LinkChannel::HilTcp, &[ack]) {
                            eprintln!("HIL interval acknowledgement failed: {e}");
                        }
                        return;
                    }
                    MavMessage::HIL_ACTUATOR_CONTROLS(d) => {
                        let hs = &mut self.hil[vehicle];
                        if sync
                            && (!hs.timing.accept(
                                d.time_usec,
                                (self.sim_time * 1e6).round() as u64,
                                d.controls.iter().all(|c| c.is_finite()),
                            ))
                        {
                            return;
                        }
                        let armed = d.mode.bits() & 128 != 0;
                        if sync && hs.armed && !armed {
                            eprintln!("HIL {vehicle} disarmed: {:?}", hs.timing);
                        }
                        hs.armed = armed;
                        if sync && !hs.armed {
                            hs.last_rx_time = None;
                            return;
                        }
                        Some(d.controls)
                    }
                    MavMessage::SET_ACTUATOR_CONTROL_TARGET(d) if !sync => {
                        if !(d.target_system == v.sysid || d.target_system == 0)
                            || !(d.target_component == v.compid
                                || d.target_component == 0
                                || d.target_component == 1)
                        {
                            return;
                        }
                        let mut ch = [0.0f32; 16];
                        ch[..8].copy_from_slice(&d.controls);
                        Some(ch)
                    }
                    _ => None,
                };
                if let Some(raw) = raw {
                    let mut cmd =
                        v.resolved_hil_encoding()
                            .decode(kind, &raw, v.hil_channels.as_deref());
                    let hs = &mut self.hil[vehicle];
                    // The Gazebo X500 ESC maps an armed unit command to
                    // 150..1000 rad/s. Disarmed frames exit before this mapping.
                    if hs.armed && sync {
                        let min = v.hil_tcp.as_ref().map_or(0., |c| c.esc_idle_fraction);
                        if min > 0. {
                            for u in &mut cmd.channels {
                                *u = armed_esc(*u, min);
                            }
                        }
                    }
                    hs.command = cmd;
                    hs.last_rx_time = Some(self.sim_time);
                }
            }
        }
    }

    fn emit_telemetry(&mut self) -> Result<(), String> {
        let n = self.config.vehicles.len();
        let dt = self.config.dt;
        let tick = self.tick;
        let rates = Rates::new(dt);
        let now_us = (self.sim_time * 1.0e6).round() as u64;
        let boot_ms = (self.sim_time * 1000.0).round() as u32;
        let home = self.config.home;

        for i in 0..n {
            let v = &self.config.vehicles[i];
            let kind = v.fdm.kind();
            let hil_tcp = v.hil_tcp.is_some();
            let direct = v.input_mode == InputMode::Direct;
            let gps_due = if v.sensors.enabled {
                let period = v.sensors.gps.period_s;
                tick == 1
                    || period <= 0.
                    || ((self.sim_time + 1e-12) / period).floor()
                        > ((self.sim_time - dt + 1e-12) / period).floor()
            } else {
                due(tick, rates.hil_gps)
            };
            let state = self.backend.state(i).clone();
            let telem = self.backend.telemetry(i).clone();

            if direct {
                let ap = match self.autopilots[i].as_mut() {
                    Some(ap) => ap,
                    None => continue,
                };
                let mut msgs = ap.take_outbox();
                if due(tick, rates.heartbeat) {
                    msgs.push(heartbeat_message(
                        kind,
                        ap.armed,
                        ap.custom_mode(),
                        ap.mode_flags(),
                    ));
                }
                if due(tick, rates.attitude) {
                    msgs.push(attitude_message(&state, boot_ms));
                }
                if due(tick, rates.global_pos) {
                    msgs.push(global_position_int_message(&state, &home, boot_ms));
                }
                if due(tick, rates.local_pos) {
                    msgs.push(local_position_ned_message(&state, boot_ms));
                }
                if due(tick, rates.vfr) {
                    msgs.push(vfr_hud_message(&state, &telem));
                }
                if due(tick, rates.sys) {
                    msgs.push(sys_status_message());
                }
                if due(tick, rates.gps) {
                    msgs.push(gps_raw_int_message(&state, now_us));
                }
                if due(tick, rates.home) {
                    msgs.push(home_position_message(&home));
                }
                if due(tick, rates.mission) && ap.mission_len() > 0 {
                    msgs.push(mission_current_message(ap.mission_seq() as u16));
                }
                if !msgs.is_empty() {
                    let _ = self.link.send_batch(i, LinkChannel::Udp, &msgs);
                }
            } else if hil_tcp {
                if let Some(power) = v
                    .jsbsim()
                    .physics
                    .as_ref()
                    .map(|p| &p.power)
                    .filter(|p| p.enabled && p.px4_port > 0 && due(tick, steps_for(0.1, dt)))
                {
                    let [volts, amps, soc, mah, wh] = telem.power;
                    let mut cells = [u16::MAX; 10];
                    cells[..power.cells as usize]
                        .fill((volts * 1000. / power.cells as f64).round() as u16);
                    let msg = MavMessage::BATTERY_STATUS(BATTERY_STATUS_DATA {
                        voltages: cells,
                        current_battery: (amps * 100.).round() as i16,
                        current_consumed: mah.round() as i32,
                        energy_consumed: (wh * 36.).round() as i32,
                        battery_remaining: (soc * 100.).round() as i8,
                        temperature: i16::MAX,
                        ..BATTERY_STATUS_DATA::DEFAULT
                    });
                    let bytes = crate::mavlink_io::encode_batch(
                        v.sysid,
                        180,
                        &mut self.hil[i].battery_seq,
                        &[msg],
                    );
                    self.link.battery(i, power.px4_port, &bytes);
                }
                let gz_mode = v.hil_tcp.as_ref().is_some_and(|c| c.gz_navsat);
                let state_due = truth_due(self.hil[i].truth_us, tick, dt, rates.hil_state);
                // HIL MAVLink TCP link: stream sensors only over the dedicated
                // TCP connection. Never emit a vehicle HEARTBEAT on this link.
                if self.link.hil_tcp_connected(i) {
                    self.hil[i].timing.sent = Some(Instant::now());
                    let sm = self.hil[i].sensors.as_mut();
                    let msgs = &mut self.hil_batch;
                    msgs.clear();
                    match sm {
                        Some(sm) => {
                            // High-fidelity sensor model enabled.
                            msgs.push(hil_sensor_message(
                                &state,
                                &telem,
                                now_us,
                                self.sim_time,
                                sm,
                                dt,
                            ));
                            if !gz_mode && gps_due {
                                msgs.push(hil_gps_message(
                                    &state,
                                    &home,
                                    now_us,
                                    self.sim_time,
                                    sm,
                                ));
                            }
                            if state_due {
                                msgs.push(hil_state_quaternion_message(
                                    &state,
                                    &telem,
                                    now_us,
                                    self.sim_time,
                                    sm,
                                    dt,
                                ));
                            }
                        }
                        None => {
                            // Legacy HIL stream (no sensor model).
                            msgs.push(hil_sensor_message_legacy(&state, &telem, now_us));
                            if !gz_mode && gps_due {
                                msgs.push(hil_gps_message_legacy(&state, now_us));
                            }
                            if state_due {
                                msgs.push(hil_state_quaternion_message_legacy(
                                    &state, &telem, now_us,
                                ));
                            }
                        }
                    }
                    if v.hil_tcp.as_ref().is_some_and(|c| c.gz_x500_rates) {
                        if let Some(MavMessage::HIL_SENSOR(sensor)) = msgs.first_mut() {
                            sensor.fields_updated = mavlink::dialects::ardupilotmega::HilSensorUpdatedFlags::from_bits_truncate(x500_sensor_mask(tick));
                        }
                    }
                    if gz_mode && navsat_due(tick, dt) {
                        msgs.extend(crate::mavlink_io::gz_gps_message(
                            &mut self.hil[i].gz_gps,
                            v.sysid,
                            &state,
                            now_us,
                            v.sensors.gps.satellites,
                        ));
                    }
                    let sent_ns = self.hil_trace.as_ref().map(|_| crate::link::host_ns());
                    let delivered = self.link.send_batch(i, LinkChannel::HilTcp, msgs);
                    if v.hil_tcp.as_ref().is_some_and(|c| c.sync_actuators)
                        && !matches!(delivered, Ok(1))
                    {
                        return Err(format!(
                            "HIL {i} sensor send failed at {now_us} us: {delivered:?}"
                        ));
                    }
                    if state_due && matches!(delivered, Ok(1)) {
                        if let Some(log) = &mut self.truth_trace {
                            let _ = writeln!(log, "{i},{tick},{now_us}");
                        }
                    }
                    if let (Ok(1), Some(ns), Some(log)) = (delivered, sent_ns, &mut self.hil_trace)
                    {
                        let _ = writeln!(log, "S,{i},{now_us},0,{ns}");
                    }
                } else {
                    self.hil[i].truth_us = None;
                }
            } else if self.link.udp_peer_count(i) > 0 {
                // Generic HIL pass-through over UDP: stream HIL sensors to the
                // learned peer(s) and accept HIL_ACTUATOR_CONTROLS back.
                self.hil[i].timing.sent = Some(Instant::now());
                let sm = self.hil[i].sensors.as_mut();
                let mut msgs = Vec::with_capacity(3);
                match sm {
                    Some(sm) => {
                        msgs.push(hil_sensor_message(
                            &state,
                            &telem,
                            now_us,
                            self.sim_time,
                            sm,
                            dt,
                        ));
                        if gps_due {
                            msgs.push(hil_gps_message(&state, &home, now_us, self.sim_time, sm));
                        }
                        if due(tick, rates.hil_state) {
                            msgs.push(hil_state_quaternion_message(
                                &state,
                                &telem,
                                now_us,
                                self.sim_time,
                                sm,
                                dt,
                            ));
                        }
                    }
                    None => {
                        msgs.push(hil_sensor_message_legacy(&state, &telem, now_us));
                        if gps_due {
                            msgs.push(hil_gps_message_legacy(&state, now_us));
                        }
                        if due(tick, rates.hil_state) {
                            msgs.push(hil_state_quaternion_message_legacy(&state, &telem, now_us));
                        }
                    }
                }
                let _ = self.link.send_batch(i, LinkChannel::Udp, &msgs);
            }
        }
        Ok(())
    }

    /// Send one JSON state snapshot datagram to the configured visual frontend.
    ///
    /// The payload is self-contained so a late-joining renderer can start at any
    /// time: simulation time, home anchor and every vehicle's pose, velocity,
    /// actuator outputs and autopilot status. Frames are in NED (x north,
    /// y east, z down) meters; `quat` is `[w, x, y, z]` body(FRD)->NED.
    fn emit_snapshot(&self) {
        let Some((socket, target)) = &self.snapshot else {
            return;
        };
        let mut vehicles = Vec::with_capacity(self.config.vehicles.len());
        for i in 0..self.config.vehicles.len() {
            let v = &self.config.vehicles[i];
            let state = self.backend.state(i);
            let telem = self.backend.telemetry(i);
            let (armed, mode) = match &self.autopilots[i] {
                Some(ap) => (Some(ap.armed), Some(ap.mode.name())),
                None => (Some(self.hil[i].armed), None),
            };
            vehicles.push(serde_json::json!({
                "name": v.name,
                "input_mode": match v.input_mode {
                    InputMode::Direct => "direct",
                    InputMode::Hil => "hil",
                },
                "kind": if v.fdm.kind().is_multirotor() { "multirotor" } else { "fixed_wing" },
                "model": v.jsbsim().model,
                "lat_deg": state.lat_deg,
                "lon_deg": state.lon_deg,
                "alt_msl_m": state.alt_msl_m,
                "alt_rel_m": state.altitude_rel_m(),
                "pos_ned": state.pos_ned,
                "vel_ned": state.vel_ned,
                "quat": state.quat,
                "omega_body": state.omega_body,
                "on_ground": state.on_ground,
                "armed": armed,
                "mode": mode,
                "airspeed_mps": telem.airspeed_mps,
                "throttle": telem.throttle,
                "controls": self.last_commands[i].channels,
            }));
        }
        let home = self.config.home;
        let packet = serde_json::json!({
            "sim_time": self.sim_time,
            "home": {
                "lat_deg": home.lat_deg,
                "lon_deg": home.lon_deg,
                "alt_msl": home.alt_msl,
            },
            "vehicles": vehicles,
        });
        if let Ok(bytes) = serde_json::to_vec(&packet) {
            let _ = socket.send_to(&bytes, target);
        }
    }

    fn log_row(&mut self) -> Result<(), String> {
        if self.log.is_none() {
            return Ok(());
        }
        let n = self.config.vehicles.len();
        for i in 0..n {
            let state = self.backend.state(i);
            let telem = self.backend.telemetry(i);
            let (roll, pitch, yaw) = quat_to_euler(state.quat);
            let (mode, armed) = match &self.autopilots[i] {
                Some(ap) => (ap.mode.name(), if ap.armed { 1u8 } else { 0u8 }),
                None => ("HIL", u8::from(self.hil[i].armed)),
            };
            let cmd = &self.last_commands[i];
            let row = LogRow {
                time_s: format!("{:.3}", self.sim_time),
                vehicle: &self.config.vehicles[i].name,
                lat_deg: format!("{:.7}", state.lat_deg),
                lon_deg: format!("{:.7}", state.lon_deg),
                alt_msl_m: format!("{:.3}", state.alt_msl_m),
                alt_rel_m: format!("{:.3}", state.altitude_rel_m()),
                pos_n_m: format!("{:.3}", state.pos_ned[0]),
                pos_e_m: format!("{:.3}", state.pos_ned[1]),
                pos_d_m: format!("{:.3}", state.pos_ned[2]),
                vn_mps: format!("{:.3}", state.vel_ned[0]),
                ve_mps: format!("{:.3}", state.vel_ned[1]),
                vd_mps: format!("{:.3}", state.vel_ned[2]),
                roll_deg: format!("{:.3}", roll.to_degrees()),
                pitch_deg: format!("{:.3}", pitch.to_degrees()),
                yaw_deg: format!("{:.3}", yaw.to_degrees()),
                p_rps: format!("{:.4}", state.omega_body[0]),
                q_rps: format!("{:.4}", state.omega_body[1]),
                r_rps: format!("{:.4}", state.omega_body[2]),
                airspeed_mps: format!("{:.3}", telem.airspeed_mps),
                throttle: format!("{:.3}", telem.throttle),
                on_ground: if state.on_ground { 1 } else { 0 },
                armed,
                mode,
                act0: format!("{:.4}", cmd.get(0)),
                act1: format!("{:.4}", cmd.get(1)),
                act2: format!("{:.4}", cmd.get(2)),
                act3: format!("{:.4}", cmd.get(3)),
                volts: telem.power[0],
                amps: telem.power[1],
                soc: telem.power[2],
                used_mah: telem.power[3],
                used_wh: telem.power[4],
                rpm_mean: telem.engine_rpm.iter().sum::<f64>() / 4.,
            };
            if let Some(log) = self.log.as_mut() {
                log.writer
                    .serialize(&row)
                    .map_err(|e| format!("failed to write CSV row: {e}"))?;
            }
        }
        if let Some(log) = self.log.as_mut() {
            log.writer
                .flush()
                .map_err(|e| format!("failed to flush CSV log: {e}"))?;
        }
        Ok(())
    }
}

impl Drop for Simulation {
    fn drop(&mut self) {
        self.shutdown();
    }
}

#[derive(Debug, Default)]
struct Timing {
    sent: Option<Instant>,
    reply: u64,
    ready: bool,
    accepted: u64,
    rejected: u64,
    misses: u64,
    deadline_holds: u64,
    streak: u32,
    max_wait_us: u128,
    max_interval_us: u128,
}
impl Timing {
    fn pending(&self, armed: bool, now: u64, preflight: bool) -> bool {
        (armed || (self.ready && preflight)) && self.reply < now
    }
    fn accept(&mut self, t: u64, now: u64, finite: bool) -> bool {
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
    fn check(&mut self, armed: bool, now: u64, wait: Duration) -> Result<(), String> {
        if !armed {
            self.streak = 0;
            return Ok(());
        }
        self.max_wait_us = self.max_wait_us.max(wait.as_micros());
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
#[test]
fn sync_window_and_watchdog() {
    let mut t = Timing::default();
    for ts in [0, 1000, 12001] {
        assert!(!t.accept(ts, 12000, true));
    }
    assert!(!t.accept(12000, 12000, false));
    assert!(!t.accept(11999, 12000, true));
    assert!(!t.accept(8000, 12000, true));
    for _ in 0..7 {
        t.check(true, 12000, Duration::ZERO).unwrap();
    }
    assert!(t.accept(12000, 12000, true));
    t.check(true, 12000, Duration::ZERO).unwrap();
    for _ in 0..7 {
        t.check(true, 16000, Duration::ZERO).unwrap();
    }
    assert!(t.check(true, 16000, Duration::ZERO).is_err());
    t.check(false, 16000, Duration::ZERO).unwrap();
    assert_eq!(t.streak, 0);
}

// Keep simulation dt fixed. Recover a temporary host delay gradually, with
// no step skipping, no back-to-back bursts, and no debt after a long pause.
fn next_deadline(phase: Instant, period: Duration, emitted: Instant) -> (Instant, Instant) {
    let late = emitted.saturating_duration_since(phase);
    let next = if late >= Duration::from_secs(1) {
        emitted + period
    } else {
        phase + period
    };
    (next, next.max(emitted + (period - period / 4)))
}

#[test]
fn prearm_phase_rejects_stale_commands() {
    let mut t = Timing::default();
    assert!(!t.pending(false, 4000, true));
    assert!(!t.accept(4000, 8000, true));
    assert!(t.pending(false, 8000, true));
    assert!(!t.pending(false, 8000, false));
    assert!(t.accept(8000, 8000, true));
    assert!(!t.pending(true, 8000, true));
    assert!(t.pending(true, 12000, false));
}

#[test]
fn bounded_phase_recovery() {
    let start = Instant::now();
    let dt = Duration::from_millis(4);
    let mut emitted = start + Duration::from_millis(24);
    let mut phase = start;
    for _ in 0..250 {
        let (next, target) = next_deadline(phase, dt, emitted);
        assert!(target >= emitted + Duration::from_millis(3));
        phase = next;
        emitted = target;
    }
    assert_eq!(emitted, start + Duration::from_secs(1));
    let resume = start + Duration::from_secs(20);
    assert_eq!(next_deadline(start, dt, resume), (resume + dt, resume + dt));
}

fn armed_esc(command: f64, idle: f64) -> f64 {
    idle + (1. - idle) * command.clamp(0., 1.)
}

#[test]
fn x500_esc_range() {
    for (command, rad_s) in [
        (-0.1, 150.),
        (0., 150.),
        (0.5, 575.),
        (1., 1000.),
        (1.1, 1000.),
    ] {
        assert!((1000. * armed_esc(command, 0.15) - rad_s).abs() < 1e-9);
    }
}

// Fractional rate divider: 30 Hz is not an integer divisor of 250 Hz.
fn navsat_due(tick: u64, dt: f64) -> bool {
    let index = |t: u64| (t as f64 * dt * 30. + 1e-9).floor() as u64;
    tick == 1 || index(tick.saturating_sub(1)) > index(tick.saturating_sub(2))
}
#[test]
fn navsat_rate_is_unbiased() {
    let ticks: Vec<_> = (1..=2500).filter(|t| navsat_due(*t, 0.004)).collect();
    assert_eq!(ticks.len(), 300);
    assert!(ticks.windows(2).all(|w| matches!(w[1] - w[0], 8 | 9)));
}

// PX4 SimulatorMavlink::SensorSource bit groups. The X500 has no pitot tube.
fn x500_sensor_mask(tick: u64) -> u32 {
    let phase = tick.saturating_sub(1) % 5;
    let mag = if matches!(phase, 0 | 3) { 0x1c0 } else { 0 };
    let baro = if phase == 0 { 0x1a00 } else { 0 };
    0x3f | mag | baro
}

#[test]
fn x500_sensor_update_counts() {
    for (mask, count) in [(0x3f, 250), (0x1c0, 100), (0x1a00, 50), (0x400, 0)] {
        assert_eq!(
            (1..=250)
                .filter(|t| x500_sensor_mask(*t) & mask == mask)
                .count(),
            count
        );
    }
}

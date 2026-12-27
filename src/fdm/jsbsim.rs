//! Persistent Python/JSBSim bridge backend.
//!
//! All vehicles are hosted inside a single long-lived Python process
//! (`python/jsbsim_bridge.py`), which owns one `FGFDMExec` per vehicle. The
//! process is started lazily when [`JsbsimBackend::new`] is called and is shut
//! down when the backend is dropped.

use std::env;
use std::io::{BufRead, BufReader, Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};
use std::time::{Duration, Instant};

use serde_json::{json, Value};

use crate::config::{FdmConfig, JsbsimControl, SimConfig};
use crate::fdm::{ActuatorCommand, FdmBackend, FdmKind, FdmTelemetry, VehicleState};
use crate::math::{quat_from_euler, quat_rotate, GeoHome, Vec3, GRAVITY};

const RECORD_FIELDS: usize = 30;

pub struct JsbsimBackend {
    child: Child,
    stdin: ChildStdin,
    stdout: BufReader<ChildStdout>,
    states: Vec<VehicleState>,
    telemetry: Vec<FdmTelemetry>,
    kinds: Vec<FdmKind>,
    home: GeoHome,
    n: usize,
    shutdown_sent: bool,
}

impl JsbsimBackend {
    pub fn new(config: &SimConfig) -> Result<Self, String> {
        config.validate()?;
        let python = find_python()?;
        let script = find_bridge_script()?;

        let mut cmd = Command::new(&python);
        cmd.arg(&script)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::inherit());
        let mut child = cmd
            .spawn()
            .map_err(|e| format!("failed to start JSBSim bridge ({}): {e}", python.display()))?;

        let stdin = child
            .stdin
            .take()
            .ok_or_else(|| "failed to open bridge stdin".to_string())?;
        let stdout = child
            .stdout
            .take()
            .ok_or_else(|| "failed to open bridge stdout".to_string())?;
        let mut stdout = BufReader::new(stdout);

        let init = build_init_json(config);
        let init_line = serde_json::to_string(&init)
            .map_err(|e| format!("failed to serialize bridge init: {e}"))?;

        // No mutable binding is needed after the handshake; write via a local.
        let mut stdin = stdin;
        writeln!(stdin, "{init_line}")
            .and_then(|_| stdin.flush())
            .map_err(|e| format!("failed to write bridge init: {e}"))?;

        let mut line = String::new();
        let read = stdout
            .read_line(&mut line)
            .map_err(|e| format!("failed to read bridge handshake: {e}"))?;
        if read == 0 {
            let _ = child.kill();
            let _ = child.wait();
            return Err(
                "JSBSim bridge exited before handshake (is jsbsim installed in .venv?)".into(),
            );
        }
        let resp: Value = serde_json::from_str(line.trim())
            .map_err(|e| format!("invalid bridge handshake '{}': {e}", line.trim()))?;
        if resp.get("ok").and_then(Value::as_bool) != Some(true) {
            let msg = resp
                .get("error")
                .and_then(Value::as_str)
                .unwrap_or("unknown bridge initialisation error");
            let _ = child.kill();
            let _ = child.wait();
            return Err(format!("JSBSim bridge init failed: {msg}"));
        }

        let n = config.vehicles.len();
        let kinds: Vec<FdmKind> = config.vehicles.iter().map(|v| v.fdm.kind()).collect();
        let home = config.home;
        let states = vec![VehicleState::default(); n];
        let telemetry = vec![FdmTelemetry::default(); n];

        let mut backend = Self {
            child,
            stdin,
            stdout,
            states,
            telemetry,
            kinds,
            home,
            n,
            shutdown_sent: false,
        };
        let initial = match backend.read_response() {
            Ok(flat) => flat,
            Err(e) => {
                backend.shutdown();
                return Err(format!("failed to read initial bridge state: {e}"));
            }
        };
        if let Err(e) = backend.refresh_states(&initial) {
            backend.shutdown();
            return Err(e);
        }
        Ok(backend)
    }

    fn refresh_states(&mut self, flat: &[f64]) -> Result<(), String> {
        if flat.len() < self.n * RECORD_FIELDS {
            return Err(format!(
                "bridge returned {} values, expected at least {}",
                flat.len(),
                self.n * RECORD_FIELDS
            ));
        }
        for i in 0..self.n {
            let base = i * RECORD_FIELDS;
            let r = &flat[base..base + RECORD_FIELDS];
            let lat = r[0];
            let lon = r[1];
            let alt = r[2];
            let pos = self.home.geo_to_ned(lat, lon, alt);
            let vel: Vec3 = [r[3], r[4], r[5]];
            let roll = r[6];
            let pitch = r[7];
            let yaw = r[8];
            let quat = quat_from_euler(roll, pitch, yaw);
            let omega: Vec3 = [r[9], r[10], r[11]];
            let sf: Vec3 = [r[12], r[13], r[14]];
            let mut accel = quat_rotate(quat, sf);
            // Convert specific force (body FRD) to inertial acceleration in NED.
            accel[2] += GRAVITY;
            let on_ground = r[19] > 0.5;
            let airspeed = r[15];
            let st = &mut self.states[i];
            st.pos_ned = pos;
            st.vel_ned = vel;
            st.quat = quat;
            st.omega_body = omega;
            st.accel_ned = accel;
            st.specific_force_body = sf;
            st.on_ground = on_ground;
            st.lat_deg = lat;
            st.lon_deg = lon;
            st.alt_msl_m = alt;

            let t = &mut self.telemetry[i];
            t.airspeed_mps = airspeed;
            t.groundspeed_mps = (vel[0] * vel[0] + vel[1] * vel[1]).sqrt();
            t.throttle = r[18];
            t.alpha_rad = r[16];
            t.beta_rad = r[17];
            t.engine_thrust_n = [r[20], r[21], r[22], r[23]];
            t.engine_rpm = [r[24], r[25], r[26], r[27]];
            t.abs_pressure_pa = r[28];
            t.temperature_k = r[29];
            t.gear_wow = on_ground;
        }
        Ok(())
    }

    fn read_response(&mut self) -> Result<Vec<f64>, String> {
        let mut status = [0u8; 1];
        self.stdout
            .read_exact(&mut status)
            .map_err(|e| format!("failed to read bridge status: {e}"))?;
        match status[0] {
            0 => {
                let mut bytes = vec![0u8; self.n * RECORD_FIELDS * 8];
                self.stdout
                    .read_exact(&mut bytes)
                    .map_err(|e| format!("failed to read bridge records: {e}"))?;
                let mut out = Vec::with_capacity(self.n * RECORD_FIELDS);
                for chunk in bytes.as_chunks::<8>().0 {
                    out.push(f64::from_le_bytes(*chunk));
                }
                Ok(out)
            }
            1 => {
                let mut len_bytes = [0u8; 4];
                self.stdout
                    .read_exact(&mut len_bytes)
                    .map_err(|e| format!("failed to read bridge error length: {e}"))?;
                let len = u32::from_le_bytes(len_bytes) as usize;
                if len > 1_000_000 {
                    return Err(format!("bridge returned oversized error ({len} bytes)"));
                }
                let mut msg = vec![0u8; len];
                self.stdout
                    .read_exact(&mut msg)
                    .map_err(|e| format!("failed to read bridge error: {e}"))?;
                Err(String::from_utf8_lossy(&msg).into_owned())
            }
            other => Err(format!("bridge returned unknown status byte {other}")),
        }
    }

    fn send_shutdown(&mut self) {
        if self.shutdown_sent {
            return;
        }
        self.shutdown_sent = true;
        let _ = self.stdin.write_all(&[3u8]);
        let _ = self.stdin.flush();
        let deadline = Instant::now() + Duration::from_millis(500);
        loop {
            match self.child.try_wait() {
                Ok(Some(_)) => break,
                Ok(None) => {
                    if Instant::now() >= deadline {
                        let _ = self.child.kill();
                        let _ = self.child.wait();
                        break;
                    }
                    std::thread::sleep(Duration::from_millis(10));
                }
                Err(_) => break,
            }
        }
    }
}

impl FdmBackend for JsbsimBackend {
    fn len(&self) -> usize {
        self.n
    }

    fn kind(&self, i: usize) -> FdmKind {
        self.kinds[i]
    }

    fn state(&self, i: usize) -> &VehicleState {
        &self.states[i]
    }

    fn telemetry(&self, i: usize) -> &FdmTelemetry {
        &self.telemetry[i]
    }

    fn step_all(
        &mut self,
        controls: &[ActuatorCommand],
        wind_ned: Vec3,
        dt: f64,
    ) -> Result<(), String> {
        if controls.len() != self.n {
            return Err(format!(
                "step_all expected {} control sets, got {}",
                self.n,
                controls.len()
            ));
        }
        let mut frame = Vec::with_capacity(1 + 8 + 24 + self.n * 32);
        frame.push(1u8);
        frame.extend_from_slice(&dt.to_le_bytes());
        for x in wind_ned {
            frame.extend_from_slice(&x.to_le_bytes());
        }
        for (i, c) in controls.iter().enumerate() {
            for ch in 0..4 {
                let v = c.get(ch);
                if !v.is_finite() {
                    return Err(format!("vehicle {i}: non-finite actuator command {v}"));
                }
                frame.extend_from_slice(&v.to_le_bytes());
            }
        }
        self.stdin
            .write_all(&frame)
            .and_then(|_| self.stdin.flush())
            .map_err(|e| format!("failed to write bridge step: {e}"))?;
        let flat = self.read_response()?;
        self.refresh_states(&flat)
    }

    fn reset_all(&mut self) -> Result<(), String> {
        self.stdin
            .write_all(&[2u8])
            .and_then(|_| self.stdin.flush())
            .map_err(|e| format!("failed to write bridge reset: {e}"))?;
        let flat = self.read_response()?;
        self.refresh_states(&flat)
    }

    fn shutdown(&mut self) {
        self.send_shutdown();
    }
}

impl Drop for JsbsimBackend {
    fn drop(&mut self) {
        self.send_shutdown();
    }
}

fn build_init_json(config: &SimConfig) -> Value {
    let mut vehicles = Vec::with_capacity(config.vehicles.len());
    for v in &config.vehicles {
        let FdmConfig::Jsbsim(j) = &v.fdm;
        let init = &v.initial;
        let roll_rad = init.roll_deg.to_radians();
        let pitch_rad = init.pitch_deg.to_radians();
        let yaw_rad = init.yaw_deg.to_radians();
        let (lat, lon, alt) = config.home.ned_to_geo(init.pos_ned);
        let q = quat_from_euler(roll_rad, pitch_rad, yaw_rad);
        let vel = init
            .vel_ned
            .unwrap_or_else(|| quat_rotate(q, [init.airspeed_mps, 0.0, 0.0]));
        let control = match j.control {
            JsbsimControl::QuadX => "quad_x",
            JsbsimControl::FixedWing => "fixed_wing",
        };
        vehicles.push(json!({
            "model": j.model,
            "control": control,
            "root_dir": j.root_dir,
            "aircraft_path": j.aircraft_path,
            "engine_path": j.engine_path,
            "systems_path": j.systems_path,
            "start_engines": j.start_engines,
            "init_properties": j.init_properties,
            "weather": config.weather,
            "lat_deg": lat,
            "lon_deg": lon,
            "alt_msl_m": alt,
            "terrain_elev_m": config.home.alt_msl,
            "clearance_m": j.resolved_ground_clearance_m(),
            "roll_rad": roll_rad,
            "pitch_rad": pitch_rad,
            "yaw_rad": yaw_rad,
            "vn": vel[0],
            "ve": vel[1],
            "vd": vel[2],
        }));
    }
    json!({
        "dt": config.dt,
        "vehicles": vehicles,
    })
}

pub fn find_bridge_script() -> Result<PathBuf, String> {
    if let Some(p) = env::var_os("FLIGHT_SIM_BRIDGE") {
        let p = PathBuf::from(p);
        if p.is_file() {
            return Ok(p);
        }
        return Err(format!(
            "FLIGHT_SIM_BRIDGE points to a missing file: {}",
            p.display()
        ));
    }
    let mut candidates: Vec<PathBuf> = Vec::new();
    if let Some(dir) = option_env!("CARGO_MANIFEST_DIR") {
        candidates.push(Path::new(dir).join("python").join("jsbsim_bridge.py"));
    }
    if let Ok(cwd) = env::current_dir() {
        candidates.push(cwd.join("python").join("jsbsim_bridge.py"));
    }
    if let Ok(exe) = env::current_exe() {
        if let Some(dir) = exe.parent() {
            candidates.push(dir.join("python").join("jsbsim_bridge.py"));
            if let Some(parent) = dir.parent() {
                candidates.push(parent.join("python").join("jsbsim_bridge.py"));
            }
        }
    }
    for c in &candidates {
        if c.is_file() {
            return Ok(c.clone());
        }
    }
    Err(format!(
        "could not find python/jsbsim_bridge.py (tried: {}). Set FLIGHT_SIM_BRIDGE.",
        candidates
            .iter()
            .map(|p| p.display().to_string())
            .collect::<Vec<_>>()
            .join(", ")
    ))
}

pub fn find_python() -> Result<PathBuf, String> {
    if let Some(p) = env::var_os("FLIGHT_SIM_PYTHON") {
        let p = PathBuf::from(p);
        if p.is_file() {
            return Ok(p);
        }
        return Err(format!(
            "FLIGHT_SIM_PYTHON points to a missing file: {}",
            p.display()
        ));
    }
    let mut roots: Vec<PathBuf> = Vec::new();
    if let Some(dir) = option_env!("CARGO_MANIFEST_DIR") {
        roots.push(PathBuf::from(dir));
    }
    if let Ok(cwd) = env::current_dir() {
        roots.push(cwd);
    }
    if let Ok(exe) = env::current_exe() {
        if let Some(dir) = exe.parent() {
            roots.push(dir.to_path_buf());
            if let Some(parent) = dir.parent() {
                roots.push(parent.to_path_buf());
                if let Some(grand) = parent.parent() {
                    roots.push(grand.to_path_buf());
                }
            }
        }
    }
    let mut tried: Vec<PathBuf> = Vec::new();
    for root in &roots {
        let venv = root.join(".venv");
        let candidates = if cfg!(windows) {
            vec![venv.join("Scripts").join("python.exe")]
        } else {
            vec![venv.join("bin").join("python")]
        };
        for c in candidates {
            if c.is_file() {
                return Ok(c);
            }
            tried.push(c);
        }
    }
    // Last resort: rely on PATH. This never fails *here* (the actual PATH
    // lookup happens when the command spawns), so without this log a
    // missing JSBSim install only ever surfaces later as the opaque
    // "JSBSim bridge exited before handshake" error in `new()` above, with
    // no indication of which interpreter was used or that a project .venv
    // was expected in the first place.
    let fallback = if cfg!(windows) { "python" } else { "python3" };
    tracing::warn!(
        "no project .venv python found (tried: {}); falling back to '{fallback}' on PATH - \
         if the JSBSim bridge fails to start, run `python tools/setup_env.py --setup venv` \
         or set FLIGHT_SIM_PYTHON to an interpreter with `jsbsim` installed",
        tried
            .iter()
            .map(|p| p.display().to_string())
            .collect::<Vec<_>>()
            .join(", ")
    );
    Ok(PathBuf::from(fallback))
}

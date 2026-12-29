//! Replay a 4-channel SI motor trace through the shipping Kestrel FDM.
//! Run in a fresh case directory prepared by tools/x500_vv/run.py.
use kestrel_sim::{
    config::{jsbsim_request, FdmConfig, SimConfig},
    fdm::{create_backend, ActuatorCommand},
    math::quat_to_euler,
};
use std::{error::Error, f64::consts::TAU, fs, path::Path};

fn main() -> Result<(), Box<dyn Error>> {
    let cfg = SimConfig::from_file(Path::new("scenario.json"))?;
    let FdmConfig::Jsbsim(model) = &cfg.vehicles[0].fdm;
    if cfg.vehicles.len() != 1 || model.model != "X500" || model.physics.is_some() {
        return Err("expected one stock X500".into());
    }
    // Reuse this exact request when reading additional JSBSim force channels.
    fs::write(
        "request.json",
        serde_json::to_vec_pretty(&jsbsim_request(&cfg))?,
    )?;
    let mut fdm = create_backend(&cfg)?;
    let mut input = csv::Reader::from_path("commands.csv")?;
    let mut out = csv::Writer::from_path("kestrel.csv")?;
    let mut count = 0;
    eprintln!("Kestrel FDM: {} via JSBSim, dt={} s", model.model, cfg.dt);
    out.write_record([
        "step", "time_s", "u0", "u1", "u2", "u3", "w0", "w1", "w2", "w3", "t0", "t1", "t2", "t3",
        "h", "vn", "ve", "vd", "roll", "pitch", "yaw", "p", "q", "r",
    ])?;
    for (i, row) in input.deserialize::<(usize, [f64; 4])>().enumerate() {
        let (step, speed) = row?;
        if step != i + 1 || !speed.iter().all(|w| (0.0..=1000.0).contains(w)) {
            return Err(format!("invalid command at step {}", i + 1).into());
        }
        let u = speed.map(|w| w / 1000.0);
        fdm.step_all(
            &[ActuatorCommand::from_channels(u)],
            cfg.wind_ned_mps,
            cfg.dt,
        )?;
        let s = fdm.state(0);
        if s.on_ground {
            return Err(format!("unexpected ground contact at step {step}").into());
        }
        let t = fdm.telemetry(0);
        out.serialize((
            step,
            step as f64 * cfg.dt,
            u.map(|x| x * 1000.0),
            t.engine_rpm.map(|rpm| rpm * TAU / 60.0),
            t.engine_thrust_n,
            s.alt_msl_m,
            s.vel_ned,
            quat_to_euler(s.quat),
            s.omega_body,
        ))?;
        count += 1;
    }
    out.flush()?;
    fdm.shutdown();
    eprintln!("Completed {count} open-loop steps, backend shut down.");
    Ok(())
}

//! Headless (no-render) simulation runner.
//!
//! `Simulation` (see `src/sim.rs`) has no dependency on bevy — the physics/
//! MAVLink/HIL loop is plain Rust running on its own thread even in the
//! windowed `kestrel-sim` binary. This binary exploits that: it calls
//! `Simulation` directly with no `bevy::App`, no window, no GPU. Use it for
//! batch parameter sweeps, CI regression runs, or any scripted scenario
//! validation where a render window is unnecessary overhead (or unavailable,
//! e.g. a headless CI runner).
//!
//! Usage:
//!     kestrel_headless [--config PATH] [--duration SECS] [--realtime]
//!     kestrel_headless --replay-model VEHICLE_NUMBER CONFIG_PATH
//!
//! `--config` defaults to `$KESTREL_SIM_CONFIG`, then `config/kestrel_sim.json`
//! relative to the current working directory; if that does not exist it
//! falls back to the same path relative to the crate manifest dir, matching
//! the windowed binary's resolution rule (see `resolve_config_path` below).
//! Either way the resolved path is logged at startup, so running this from
//! outside the repo without `--config` fails loudly instead of silently.
//! `--duration` omitted runs until interrupted (Ctrl-C). `--realtime` paces
//! simulation time to the wall clock; omitted runs as fast as the FDM
//! backend allows, which is the normal choice for batch/CI use.
//!
//! Exit code is non-zero if the config fails to load or a simulation step
//! fails (e.g. the JSBSim bridge process died).

use std::path::PathBuf;

use kestrel_sim::config::SimConfig;
use kestrel_sim::sim::Simulation;

struct Args {
    config: PathBuf,
    duration_s: Option<f64>,
    realtime: bool,
}

fn parse_args() -> Args {
    let mut config = std::env::var_os("KESTREL_SIM_CONFIG")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("config/kestrel_sim.json"));
    let mut duration_s: Option<f64> = None;
    let mut realtime = false;

    let mut iter = std::env::args().skip(1);
    while let Some(arg) = iter.next() {
        match arg.as_str() {
            "--config" => {
                if let Some(v) = iter.next() {
                    config = PathBuf::from(v);
                } else {
                    eprintln!("--config requires a path argument");
                    std::process::exit(2);
                }
            }
            "--duration" => {
                if let Some(v) = iter.next() {
                    match v.parse::<f64>() {
                        Ok(d) if d.is_finite() && d >= 0.0 => duration_s = Some(d),
                        _ => {
                            eprintln!("--duration must be a finite number >= 0 (got '{v}')");
                            std::process::exit(2);
                        }
                    }
                } else {
                    eprintln!("--duration requires a numeric argument (seconds)");
                    std::process::exit(2);
                }
            }
            "--realtime" => realtime = true,
            "-h" | "--help" => {
                println!("kestrel_headless [--config PATH] [--duration SECS] [--realtime]");
                println!("kestrel_headless --replay-model VEHICLE_NUMBER CONFIG_PATH");
                std::process::exit(0);
            }
            other => {
                eprintln!("warning: ignoring unknown argument '{other}'");
            }
        }
    }

    Args {
        config,
        duration_s,
        realtime,
    }
}

/// Resolve the config path, falling back to a path relative to the crate
/// manifest dir (dev-convenience) if the cwd-relative candidate does not
/// exist. The windowed binary (`src/main.rs`) resolves a bare relative path
/// at compile time against the manifest dir; this binary historically
/// resolved it against the runtime cwd instead, so the two silently disagree
/// on the same config string. This fallback does not change the cwd-relative
/// behavior when it already works (CI/batch use from the repo root keeps
/// working exactly as before) - it only closes the gap for the common case
/// of running `kestrel_headless` from some other directory, and always logs
/// which rule actually won so the ambiguity is visible instead of silent.
fn resolve_config_path(candidate: PathBuf) -> PathBuf {
    if candidate.is_absolute() || candidate.exists() {
        eprintln!("kestrel_headless: using config {}", candidate.display());
        return candidate;
    }
    let resolved = kestrel_sim::paths::resolve_config_path(
        &candidate,
        option_env!("CARGO_MANIFEST_DIR").map(std::path::Path::new),
    );
    if resolved.exists() {
        eprintln!(
            "kestrel_headless: config '{}' not found relative to cwd; using '{}'",
            candidate.display(),
            resolved.display()
        );
        return resolved;
    }
    eprintln!(
        "kestrel_headless: config '{}' not found relative to cwd ({}) or install root ({}); loading will likely fail",
        candidate.display(),
        std::env::current_dir()
            .map(|d| d.display().to_string())
            .unwrap_or_else(|_| "?".into()),
        resolved.display()
    );
    candidate
}

/// Print which of KestrelSim's documented environment-variable overrides are
/// relevant to this binary and currently set, mirroring the equivalent log
/// line in the windowed binary (`src/main.rs::log_env_overrides`).
fn log_env_overrides() {
    const VARS: &[&str] = &[
        "KESTREL_SIM_CONFIG",
        "FLIGHT_SIM_PYTHON",
        "FLIGHT_SIM_BRIDGE",
    ];
    for &name in VARS {
        if let Ok(value) = std::env::var(name) {
            eprintln!("kestrel_headless: env override: {name}={value}");
        }
    }
}

fn main() {
    // Separate offline export from normal startup: no bridge, logs, ports or flight.
    if std::env::args_os().nth(1).as_deref() == Some(std::ffi::OsStr::new("--replay-model")) {
        let args: Vec<_> = std::env::args_os().skip(2).collect();
        let index = args
            .first()
            .and_then(|v| v.to_str()?.parse::<usize>().ok()?.checked_sub(1));
        let Some(index) = index.filter(|_| args.len() == 2) else {
            eprintln!("Expected --replay-model VEHICLE_NUMBER CONFIG_PATH (one-based)");
            std::process::exit(2);
        };
        let result = SimConfig::from_file(std::path::Path::new(&args[1]))
            .and_then(|cfg| kestrel_sim::config::quad_replay_model(&cfg, index));
        match result {
            Ok(model) => println!("{model}"),
            Err(e) => {
                eprintln!("{e}");
                std::process::exit(1);
            }
        }
        return;
    }
    kestrel_sim::studio_control::listen();
    log_env_overrides();
    let args = parse_args();
    let config_path = resolve_config_path(args.config);

    let cfg = match SimConfig::from_file(&config_path) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("failed to load config {}: {e}", config_path.display());
            std::process::exit(1);
        }
    };

    let log_path = cfg.log_csv.as_ref().map(PathBuf::from);

    let mut sim = match Simulation::new(cfg, log_path) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("failed to start simulation: {e}");
            std::process::exit(1);
        }
    };

    eprintln!(
        "kestrel_headless: {} vehicle(s), dt={:.4}s, duration={}, realtime={}",
        sim.config().vehicles.len(),
        sim.config().dt,
        args.duration_s
            .map(|d| format!("{d:.1}s"))
            .unwrap_or_else(|| "until interrupted".into()),
        args.realtime,
    );

    let result = sim.run(args.duration_s, args.realtime);
    sim.shutdown();

    if let Err(e) = result {
        eprintln!("simulation step failed: {e}");
        std::process::exit(1);
    }

    eprintln!(
        "kestrel_headless: finished at sim_time={:.3}s, tick={}",
        sim.sim_time(),
        sim.tick(),
    );
}

use super::{Hil, Side, Snapshot};
use std::{
    fs::{self, File},
    io::{self, Write},
    net::{Ipv4Addr, SocketAddr, UdpSocket},
    path::{Path, PathBuf},
    sync::mpsc::{self, Receiver, SyncSender, TryRecvError},
    thread,
    time::{Duration, Instant},
};

pub const RELAY_PORT: u16 = 14559;

#[cfg(test)]
#[path = "transport_tests.rs"]
mod tests;

/// The simulator owns this worker for the lifetime of its TCP endpoint.
/// Sending a sample never blocks the 250 Hz loop on the GUI, UDP or disk.
pub struct Probe {
    tx: Option<SyncSender<Hil>>,
    worker: Option<thread::JoinHandle<io::Result<()>>>,
}

impl Probe {
    pub fn managed(dir: PathBuf, vehicle_type: u8) -> io::Result<Self> {
        Self::start(dir, vehicle_type, RELAY_PORT, Some([18570, 14550]))
    }

    pub fn monitor(dir: PathBuf, vehicle_type: u8, port: u16) -> io::Result<Self> {
        if matches!(
            port,
            0 | 4560 | 13030 | 14280 | 14540 | 14550 | RELAY_PORT | 14562 | 14580 | 18570
        ) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "请使用独立的遥测转发端口，例如 14551",
            ));
        }
        Self::start(dir, vehicle_type, port, None)
    }

    fn start(
        dir: PathBuf,
        vehicle_type: u8,
        port: u16,
        ports: Option<[u16; 2]>,
    ) -> io::Result<Self> {
        let socket = UdpSocket::bind((Ipv4Addr::LOCALHOST, port))?;
        socket.set_read_timeout(Some(Duration::from_millis(20)))?;
        let log = File::create_new(dir.join("events.log"))?;
        let (tx, rx) = mpsc::sync_channel(16);
        let worker = thread::Builder::new()
            .name("sitl-telemetry".into())
            .spawn(move || observe(&dir, log, vehicle_type, socket, ports, rx))?;
        Ok(Self {
            tx: Some(tx),
            worker: Some(worker),
        })
    }

    pub fn sample(&self, data: Hil) {
        if let Some(tx) = &self.tx {
            let _ = tx.try_send(data);
        }
    }
}

impl Drop for Probe {
    fn drop(&mut self) {
        self.tx.take();
        if let Some(handle) = self.worker.take() {
            if let Ok(Err(error)) = handle.join() {
                eprintln!("SITL diagnostics: {error}");
            }
        }
    }
}

/// Forward only between the two explicitly configured loopback ports, byte
/// for byte (including dialects unknown to the inspector). In mirror mode
/// there is no transmit path and the first PX4 heartbeat pins the sender.
struct Route {
    peers: Option<[SocketAddr; 2]>,
    mirror: Option<SocketAddr>,
}

impl Route {
    fn packet(
        &mut self,
        socket: &UdpSocket,
        peer: SocketAddr,
        bytes: &[u8],
        state: &mut Snapshot,
        log: &mut File,
    ) {
        let side = match self.peers {
            Some([px, ground]) => {
                let (dest, side) = if peer == px {
                    (ground, Side::Px4)
                } else if peer == ground {
                    (px, Side::Ground)
                } else {
                    return;
                };
                if let Err(e) = socket.send_to(bytes, dest) {
                    let _ = writeln!(log, "{} UDP {dest}: {e}", state.now_ms);
                }
                side
            }
            None if self.mirror.is_some_and(|p| p != peer) => return,
            None => Side::Mirror,
        };
        let now = state.now_ms;
        if side == Side::Mirror && self.mirror.is_none() {
            let mut first = Snapshot {
                now_ms: now,
                monitor_only: true,
                ..Default::default()
            };
            first.ingest(bytes, side, |_| ());
            if first.px_ms.is_none() {
                return;
            }
            self.mirror = Some(peer);
            let _ = writeln!(log, "{now} MAVLink mirror {peer}");
        }
        state.ingest(bytes, side, |line| {
            let _ = writeln!(log, "{now} {line}");
        });
    }
}

fn observe(
    dir: &Path,
    mut log: File,
    vehicle_type: u8,
    socket: UdpSocket,
    ports: Option<[u16; 2]>,
    rx: Receiver<Hil>,
) -> io::Result<()> {
    let mut route = Route {
        peers: ports.map(|p| p.map(|n| SocketAddr::from((Ipv4Addr::LOCALHOST, n)))),
        mirror: None,
    };
    let mut s = Snapshot {
        monitor_only: ports.is_none(),
        ..Default::default()
    };
    let mut buf = [0; 65535];
    let mut last = Instant::now();
    let mut active = Duration::ZERO;
    let mut publish = last;
    let paused = dir.join("paused");
    let tmp = dir.join("diagnostics.tmp");
    let path = dir.join("diagnostics.json");
    loop {
        let now = Instant::now();
        if s.paused_tick.is_none() {
            active += now - last;
        }
        last = now;
        s.now_ms = active.as_millis() as u64;
        let done = loop {
            match rx.try_recv() {
                Ok(data) => {
                    s.hil_ms = Some(s.now_ms);
                    s.hil = Some(data);
                }
                Err(TryRecvError::Empty) => break false,
                Err(TryRecvError::Disconnected) => break true,
            }
        };
        if done || now >= publish {
            // PX4 sends no terminator when the length is exactly 50 or 100.
            if done
                || s.partial_text
                    .as_ref()
                    .is_some_and(|p| s.now_ms.saturating_sub(p.at_ms) > 500)
            {
                let ms = s.now_ms;
                s.finish_text(|line| {
                    let _ = writeln!(log, "{ms} {line}");
                });
            }
            if !s.monitor_only {
                s.paused_tick = fs::read_to_string(&paused)
                    .ok()
                    .and_then(|t| t.trim().parse().ok());
            }
            let issue = s.first_issue(vehicle_type);
            s.qgc_restart_allowed = !done && s.can_restart_qgc();
            if s.issue != issue || s.serial == 0 {
                let first = issue
                    .map(|i| format!("{i:?}"))
                    .unwrap_or_else(|| "OK".into());
                let _ = writeln!(log, "{} first={first} flags={:#x}", s.now_ms, s.flags);
                s.issue = issue;
            }
            s.serial += 1;
            // A storage failure must not take down a connected GCS.
            if let Err(e) =
                fs::write(&tmp, serde_json::to_vec(&s)?).and_then(|_| fs::rename(&tmp, &path))
            {
                eprintln!("SITL diagnostics {}: {e}", path.display());
            }
            if done {
                return Ok(());
            }
            publish = now + Duration::from_millis(200);
        }
        match socket.recv_from(&mut buf) {
            Ok((n, peer)) => route.packet(&socket, peer, &buf[..n], &mut s, &mut log),
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock
                        | io::ErrorKind::TimedOut
                        | io::ErrorKind::Interrupted
                ) =>
            {
                ()
            }
            Err(e) => return Err(e),
        }
    }
}

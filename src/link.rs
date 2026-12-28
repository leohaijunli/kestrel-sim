//! MAVLink transport endpoints.
//!
//! Every vehicle gets its own non-blocking UDP socket. Peers (ground control
//! stations, autopilot SITL, mock pilot scripts) are learned from incoming
//! datagrams, so no static peer table is required for basic use.
//!
//! Each vehicle may additionally expose an optional HIL MAVLink TCP server
//! (default `127.0.0.1:4560`). An external autopilot / HIL bridge connects as a
//! TCP client; the simulator sends `HIL_SENSOR`, `HIL_GPS` and
//! `HIL_STATE_QUATERNION` and receives `HIL_ACTUATOR_CONTROLS`.

use std::io::{ErrorKind, Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream, UdpSocket};
use std::time::Duration;

use mavlink::dialects::ardupilotmega::MavMessage;

use crate::config::SimConfig;
use crate::mavlink_io::encode_batch;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum LinkChannel {
    Udp,
    HilTcp,
}

#[derive(Debug)]
pub struct IncomingPacket {
    pub vehicle: usize,
    pub channel: LinkChannel,
    pub source: Option<SocketAddr>,
    pub bytes: Vec<u8>,
}

struct UdpEndpoint {
    socket: UdpSocket,
    local_addr: SocketAddr,
    peers: Vec<SocketAddr>,
}

struct HilTcpEndpoint {
    listener: TcpListener,
    local_addr: SocketAddr,
    stream: Option<TcpStream>,
    peer: Option<SocketAddr>,
    pending: Vec<u8>,
}

pub struct Link {
    udp: Vec<UdpEndpoint>,
    hil_tcp: Vec<Option<HilTcpEndpoint>>,
    identities: Vec<(u8, u8)>,
    seq_udp: Vec<u8>,
    seq_hil_tcp: Vec<u8>,
    rx_buf: Vec<u8>,
}

impl Link {
    pub fn bind(config: &SimConfig) -> Result<Self, String> {
        let n = config.vehicles.len();
        let mut udp = Vec::with_capacity(n);
        let mut hil_tcp = Vec::with_capacity(n);
        let mut identities = Vec::with_capacity(n);
        for (i, v) in config.vehicles.iter().enumerate() {
            let bind_addr: SocketAddr = v
                .udp_bind
                .parse()
                .map_err(|_| format!("vehicle '{}': invalid udp_bind '{}'", v.name, v.udp_bind))?;
            let socket = UdpSocket::bind(bind_addr).map_err(|e| {
                format!(
                    "vehicle '{}': failed to bind UDP {}: {e}",
                    v.name, bind_addr
                )
            })?;
            socket
                .set_nonblocking(true)
                .map_err(|e| format!("vehicle '{}': set_nonblocking UDP failed: {e}", v.name))?;
            let local_addr = socket
                .local_addr()
                .map_err(|e| format!("vehicle '{}': UDP local_addr failed: {e}", v.name))?;
            udp.push(UdpEndpoint {
                socket,
                local_addr,
                peers: Vec::new(),
            });
            identities.push((v.sysid, v.compid));

            if let Some(p) = &v.hil_tcp {
                let bind_addr: SocketAddr = p.bind.parse().map_err(|_| {
                    format!("vehicle '{}': invalid hil_tcp.bind '{}'", v.name, p.bind)
                })?;
                let listener = TcpListener::bind(bind_addr).map_err(|e| {
                    format!(
                        "vehicle '{}': failed to bind HIL TCP {}: {e}",
                        v.name, bind_addr
                    )
                })?;
                listener.set_nonblocking(true).map_err(|e| {
                    format!(
                        "vehicle '{}': set_nonblocking TCP listener failed: {e}",
                        v.name
                    )
                })?;
                let local_addr = listener
                    .local_addr()
                    .map_err(|e| format!("vehicle '{}': TCP local_addr failed: {e}", v.name))?;
                hil_tcp.push(Some(HilTcpEndpoint {
                    listener,
                    local_addr,
                    stream: None,
                    peer: None,
                    pending: Vec::new(),
                }));
            } else {
                hil_tcp.push(None);
            }
            let _ = i;
        }
        Ok(Self {
            udp,
            hil_tcp,
            identities,
            seq_udp: vec![0; n],
            seq_hil_tcp: vec![0; n],
            rx_buf: vec![0; 65_535],
        })
    }

    pub fn len(&self) -> usize {
        self.udp.len()
    }

    pub fn is_empty(&self) -> bool {
        self.udp.is_empty()
    }

    /// UDP addresses the simulator is listening on (useful for `port 0` tests).
    pub fn local_addrs(&self) -> Vec<SocketAddr> {
        self.udp.iter().map(|u| u.local_addr).collect()
    }

    /// HIL TCP server addresses, if configured for a vehicle.
    pub fn hil_tcp_addrs(&self) -> Vec<Option<SocketAddr>> {
        self.hil_tcp
            .iter()
            .map(|p| p.as_ref().map(|p| p.local_addr))
            .collect()
    }

    pub fn hil_tcp_connected(&self, vehicle: usize) -> bool {
        self.hil_tcp
            .get(vehicle)
            .and_then(|p| p.as_ref())
            .map(|p| p.stream.is_some())
            .unwrap_or(false)
    }

    pub fn udp_peer_count(&self, vehicle: usize) -> usize {
        self.udp.get(vehicle).map(|u| u.peers.len()).unwrap_or(0)
    }

    /// Poll all endpoints without blocking. Call frequently (every sim tick).
    pub fn poll_recv(&mut self) -> Vec<IncomingPacket> {
        let mut out = Vec::new();
        let n = self.udp.len();
        for i in 0..n {
            // ---- UDP ----
            for _ in 0..32 {
                let (len, src) = match self.udp[i].socket.recv_from(&mut self.rx_buf) {
                    Ok(v) => v,
                    Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                    Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                    Err(_) => break,
                };
                if len == 0 {
                    continue;
                }
                let bytes = self.rx_buf[..len].to_vec();
                if !self.udp[i].peers.contains(&src) {
                    self.udp[i].peers.push(src);
                }
                out.push(IncomingPacket {
                    vehicle: i,
                    channel: LinkChannel::Udp,
                    source: Some(src),
                    bytes,
                });
            }

            // ---- HIL MAVLink TCP server ----
            if let Some(hil) = self.hil_tcp[i].as_mut() {
                for _ in 0..32 {
                    match hil.listener.accept() {
                        Ok((stream, peer)) => {
                            let _ = stream.set_nonblocking(true);
                            let _ = stream.set_nodelay(true);
                            if hil.stream.is_some() {
                                continue;
                            }
                            hil.pending.clear();
                            hil.stream = Some(stream);
                            hil.peer = Some(peer);
                        }
                        Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                        Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                        Err(_) => break,
                    }
                }
                let mut disconnected = false;
                if let Some(stream) = hil.stream.as_mut() {
                    for _ in 0..32 {
                        match stream.read(&mut self.rx_buf) {
                            Ok(0) => {
                                disconnected = true;
                                break;
                            }
                            Ok(len) => {
                                hil.pending.extend_from_slice(&self.rx_buf[..len]);
                                for bytes in frames(&mut hil.pending) {
                                    out.push(IncomingPacket {
                                        vehicle: i,
                                        channel: LinkChannel::HilTcp,
                                        source: hil.peer,
                                        bytes,
                                    });
                                }
                            }
                            Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                            Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                            Err(_) => {
                                disconnected = true;
                                break;
                            }
                        }
                    }
                }
                if disconnected {
                    hil.stream = None;
                    hil.peer = None;
                }
            }
        }
        out
    }

    /// Encode a batch of messages and send it for `vehicle` on `channel`.
    /// Returns the number of peers the batch was sent to. A return value of 0
    /// is normal before any peer/FC has connected.
    pub fn send_batch(
        &mut self,
        vehicle: usize,
        channel: LinkChannel,
        msgs: &[MavMessage],
    ) -> Result<usize, String> {
        if msgs.is_empty() {
            return Ok(0);
        }
        let (sysid, compid) = *self
            .identities
            .get(vehicle)
            .ok_or_else(|| format!("invalid vehicle index {vehicle}"))?;
        let seq = match channel {
            LinkChannel::Udp => &mut self.seq_udp[vehicle],
            LinkChannel::HilTcp => &mut self.seq_hil_tcp[vehicle],
        };
        let buf = encode_batch(sysid, compid, seq, msgs);
        match channel {
            LinkChannel::Udp => {
                let mut sent = 0;
                for peer in &self.udp[vehicle].peers {
                    if self.udp[vehicle].socket.send_to(&buf, peer).is_ok() {
                        sent += 1;
                    }
                }
                Ok(sent)
            }
            LinkChannel::HilTcp => {
                let Some(hil) = self.hil_tcp[vehicle].as_mut() else {
                    return Ok(0);
                };
                let Some(stream) = hil.stream.as_mut() else {
                    return Ok(0);
                };
                match stream.write_all(&buf).and_then(|_| stream.flush()) {
                    Ok(()) => Ok(1),
                    Err(e) => {
                        // Drop a broken HIL TCP connection; the peer may reconnect.
                        hil.stream = None;
                        hil.peer = None;
                        Err(format!("HIL TCP write failed on vehicle {vehicle}: {e}"))
                    }
                }
            }
        }
    }
}

impl Drop for Link {
    fn drop(&mut self) {
        // Best effort: avoid lingering non-blocking sockets in tests.
        let _ = Duration::from_millis(0);
    }
}

// TCP reads have no message boundaries. Keep only the incomplete tail.
// decode_available checks CRC and dialect after framing.
fn frames(buf: &mut Vec<u8>) -> Vec<Vec<u8>> {
    let mut pos = 0;
    let mut out = Vec::new();
    while pos < buf.len() {
        let b = &buf[pos..];
        if !matches!(b[0], 0xfe | 0xfd) {
            pos += 1;
            continue;
        }
        if b.len() < 3 {
            break;
        }
        let n = b[1] as usize
            + if b[0] == 0xfe {
                8
            } else {
                12 + 13 * (b[2] & 1) as usize
            };
        if b.len() < n {
            break;
        }
        out.push(b[..n].to_vec());
        pos += n;
    }
    buf.drain(..pos);
    out
}
#[test]
fn split_and_coalesced_tcp_frames() {
    let mut stream = vec![0, 1, 2];
    let mut want = vec![];
    for (magic, flags, n) in [(0xfe, 0, 10), (0xfd, 0, 14), (0xfd, 1, 27)] {
        let mut f = vec![magic, 2, flags];
        f.resize(n, 0xfd);
        stream.extend(&f);
        want.push(f);
    }
    for split in 0..=stream.len() {
        let mut buf = stream[..split].to_vec();
        let mut got = frames(&mut buf);
        buf.extend(&stream[split..]);
        got.extend(frames(&mut buf));
        assert_eq!(got, want);
        assert!(buf.is_empty());
    }
}

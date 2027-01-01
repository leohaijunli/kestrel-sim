use super::*;
use crate::tests::{bytes, px_beat};

fn local() -> UdpSocket {
    let socket = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
    socket
        .set_read_timeout(Some(Duration::from_secs(1)))
        .unwrap();
    socket
}

fn empty(socket: &UdpSocket) {
    socket.set_nonblocking(true).unwrap();
    assert_eq!(
        socket.recv_from(&mut [0; 1]).unwrap_err().kind(),
        io::ErrorKind::WouldBlock
    );
}

#[test]
fn relay_preserves_datagram_boundaries_and_ignores_foreign_ports() {
    let (relay, px, qgc, other) = (local(), local(), local(), local());
    let mut log = tempfile::tempfile().unwrap();
    let mut s = Snapshot::default();
    let mut route = Route {
        peers: Some([px.local_addr().unwrap(), qgc.local_addr().unwrap()]),
        mirror: None,
    };
    let beat = bytes((1, 1), &[px_beat(false), px_beat(true)]);
    route.packet(&relay, other.local_addr().unwrap(), &beat, &mut s, &mut log);
    assert!(s.px_ms.is_none());
    let unknown = [0xfd, 3, 0x7f, 9, 12, 15];
    let mut buf = [0; 256];
    for (src, dst, data) in [(&px, &qgc, beat.as_slice()), (&qgc, &px, &unknown)] {
        route.packet(&relay, src.local_addr().unwrap(), data, &mut s, &mut log);
        let (n, from) = dst.recv_from(&mut buf).unwrap();
        assert_eq!(&buf[..n], data);
        assert_eq!(from, relay.local_addr().unwrap());
    }
    assert!(s.armed);
    for socket in [&px, &qgc, &other] {
        empty(socket);
    }
}

#[test]
fn monitor_pins_first_valid_heartbeat_and_never_replies() {
    let (listener, owner, foreign) = (local(), local(), local());
    let mut route = Route {
        peers: None,
        mirror: None,
    };
    let mut s = Snapshot {
        monitor_only: true,
        ..Default::default()
    };
    let mut log = tempfile::tempfile().unwrap();
    let a = owner.local_addr().unwrap();
    let b = foreign.local_addr().unwrap();
    route.packet(
        &listener,
        b,
        &bytes((1, 2), &[px_beat(true)]),
        &mut s,
        &mut log,
    );
    assert!(route.mirror.is_none());
    route.packet(
        &listener,
        a,
        &bytes((1, 1), &[px_beat(false)]),
        &mut s,
        &mut log,
    );
    assert_eq!(route.mirror, Some(a));
    s.now_ms = 4000;
    let update = bytes((1, 1), &[px_beat(true)]);
    route.packet(&listener, b, &update, &mut s, &mut log);
    assert!(!s.armed && !s.fresh(s.px_ms));
    route.packet(&listener, a, &update, &mut s, &mut log);
    assert!(s.armed && s.fresh(s.px_ms));
    empty(&owner);
    empty(&foreign);
}

#[test]
fn monitor_rejects_reserved_ports_and_finishes_its_snapshot() {
    let dir = tempfile::tempdir().unwrap();
    for port in [
        0, 4560, 14550, 14540, 14580, 14562, 14280, 13030, RELAY_PORT, 18570,
    ] {
        let err = Probe::monitor(dir.path().to_owned(), 2, port)
            .err()
            .unwrap();
        assert_eq!(err.kind(), io::ErrorKind::InvalidInput);
    }
    let held = local();
    let port = held.local_addr().unwrap().port();
    assert!(Probe::monitor(dir.path().to_owned(), 2, port).is_err());
    drop(Probe::start(dir.path().to_owned(), 2, 0, None).unwrap());
    let data = fs::read(dir.path().join("diagnostics.json")).unwrap();
    let s: Snapshot = serde_json::from_slice(&data).unwrap();
    assert!(s.monitor_only && s.hil.is_none());
    assert_eq!(s.issue, Some(crate::Issue::Heartbeat));
    assert!(!dir.path().join("diagnostics.tmp").exists());
}

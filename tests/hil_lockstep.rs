//! Run in an isolated SITL environment: cargo test --test hil_lockstep -- --ignored
//! Exercise the production MAVLink endpoints, without a PX4 or a GCS process.
use kestrel_sim::{config::SimConfig, mavlink_io::encode_batch, sim::Simulation, wing_hil::Wing};
use mavlink::dialects::ardupilotmega::*;
use mavlink::MavlinkReader;
use std::io::Write;
use std::net::{Shutdown, SocketAddr, TcpStream};
use std::time::{Duration, Instant};

struct Peer {
    rx: MavlinkReader<TcpStream>,
    seq: u8,
    truth: Vec<u64>,
    gps: Vec<u64>,
    acks: Vec<MavResult>,
}

impl Peer {
    fn connect(addr: SocketAddr) -> Self {
        let stream = TcpStream::connect(addr).unwrap();
        stream.set_nodelay(true).unwrap();
        stream
            .set_read_timeout(Some(Duration::from_secs(3)))
            .unwrap();
        Self {
            rx: MavlinkReader::new(stream),
            seq: 0,
            truth: vec![],
            gps: vec![],
            acks: vec![],
        }
    }

    fn send(&mut self, messages: &[MavMessage]) {
        let data = encode_batch(1, 1, &mut self.seq, messages);
        self.rx.get_mut().write_all(&data).unwrap();
    }

    fn request(&mut self, us: f32) {
        self.send(&[MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            command: MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
            param1: 115.,
            param2: us,
            ..COMMAND_LONG_DATA::DEFAULT
        })]);
    }

    fn sensor(&mut self, expected: u64) {
        loop {
            match self.rx.read_any_message::<MavMessage>().unwrap().1 {
                MavMessage::HIL_SENSOR(d) => {
                    assert_eq!(d.time_usec, expected);
                    return;
                }
                MavMessage::HIL_GPS(d) => self.gps.push(d.time_usec),
                MavMessage::HIL_STATE_QUATERNION(d) => self.truth.push(d.time_usec),
                MavMessage::COMMAND_ACK(d) => {
                    assert_eq!(d.command, MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL);
                    self.acks.push(d.result);
                }
                other => panic!("Unexpected HIL message: {other:?}"),
            }
        }
    }

    fn disconnect(self) {
        self.rx.get_ref().shutdown(Shutdown::Both).unwrap();
    }
}

fn check_stream(peer: &mut Peer, start: u64, gps_hz: usize, mut step: impl FnMut()) {
    use MavResult::{MAV_RESULT_ACCEPTED as OK, MAV_RESULT_DENIED as DENIED};
    let stamp = |tick: u64| start + (tick - 1) * 4000;
    step();
    peer.sensor(start);
    let mut tick = 1;
    // X500 processes requests before emission, the wing after emission. Exclude
    // the transition tick, then use the next sensor to delimit both wire orders.
    for (us, result, count) in [
        (5000., OK, 200),
        (3000., DENIED, 200),
        (-1., OK, 0),
        (0., OK, 10),
    ] {
        peer.request(us);
        let first = tick + 2;
        for _ in 0..252 {
            tick += 1;
            step();
            peer.sensor(stamp(tick));
        }
        assert_eq!(peer.acks, [result]);
        peer.acks.clear();
        let samples = |data: &[u64]| {
            data.iter()
                .copied()
                .filter(|t| (stamp(first)..stamp(tick)).contains(t))
                .collect::<Vec<_>>()
        };
        let expected: Vec<_> = (first..tick)
            .filter(|k| match count {
                200 => k * 4 / 5 != (k - 1) * 4 / 5,
                10 => k % 25 == 0,
                _ => false,
            })
            .map(stamp)
            .collect();
        assert_eq!(expected.len(), count);
        assert_eq!(samples(&peer.truth), expected, "interval {us} us");
        assert_eq!(samples(&peer.gps).len(), gps_hz);
    }
}

#[test]
#[ignore = "requires the JSBSim Python bridge"]
fn x500_stream_and_preflight_reconnect() {
    let mut cfg = SimConfig::from_json(include_str!("../config/x500_px4_gps.json")).unwrap();
    cfg.home = SimConfig::from_json(include_str!("../config/powered.json"))
        .unwrap()
        .home;
    let v = &mut cfg.vehicles[0];
    v.udp_bind = "127.0.0.1:0".into();
    v.hil_tcp.as_mut().unwrap().bind = "127.0.0.1:0".into();
    let mut sim = Simulation::new(cfg, None).unwrap();
    let addr = sim.link().hil_tcp_addrs()[0].unwrap();
    let mut peer = Peer::connect(addr);
    check_stream(&mut peer, 4000, 30, || sim.step().unwrap());
    peer.request(-1.);
    sim.step().unwrap();
    peer.sensor(sim.tick() * 4000);
    peer.disconnect();
    sim.step().unwrap();
    assert!(!sim.link().hil_tcp_connected(0));
    let mut next = Peer::connect(addr);
    for _ in 0..26 {
        sim.step().unwrap();
        next.sensor(sim.tick() * 4000);
    }
    assert_eq!(next.truth.len(), 1);
    assert_eq!(next.truth[0] % 100_000, 0);
}

fn control(time_usec: u64, value: f32) -> MavMessage {
    MavMessage::HIL_ACTUATOR_CONTROLS(HIL_ACTUATOR_CONTROLS_DATA {
        time_usec,
        flags: HilActuatorControlsFlags::HIL_ACTUATOR_CONTROLS_FLAGS_LOCKSTEP,
        mode: MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED,
        controls: [value; 16],
    })
}

#[test]
#[ignore = "requires isolated SITL port 4560"]
fn wing_requires_same_frame_through_postflight_logging() {
    let mut wing = Wing::bind().unwrap();
    let mut peer = Peer::connect("127.0.0.1:4560".parse().unwrap());
    let disarmed = |stamp| {
        let MavMessage::HIL_ACTUATOR_CONTROLS(mut data) = control(stamp, 0.) else {
            unreachable!()
        };
        data.mode = MavModeFlag::empty();
        MavMessage::HIL_ACTUATOR_CONTROLS(data)
    };
    let sample = [0.; 26];
    wing.exchange(&sample, 1.).unwrap();
    peer.sensor(1_000_000);
    peer.send(&[control(1_004_000, 0.5)]);
    assert_eq!(wing.exchange(&sample, 1.).unwrap()[1], 1.);
    peer.sensor(1_004_000);
    peer.send(&[disarmed(1_008_000)]);
    assert_eq!(&wing.exchange(&sample, 1.).unwrap()[..2], &[1_008_000., 0.]);
    peer.sensor(1_008_000);
    let client = std::thread::spawn(move || {
        peer.sensor(1_012_000);
        peer.send(&[control(1_008_000, 1.)]); // A late duplicate cannot rearm.
        std::thread::sleep(Duration::from_millis(90));
        peer.send(&[disarmed(1_012_000)]);
        peer
    });
    let out = wing.exchange(&sample, 1.).unwrap();
    assert_eq!(&out[..3], &[1_012_000., 0., 0.]);
    let mut peer = client.join().unwrap();
    let error = wing.exchange(&sample, 1.).unwrap_err();
    assert!(error.contains("stalled at 1016000 us"), "{error}");
    peer.sensor(1_016_000);
}

#[test]
#[ignore = "requires isolated SITL port 4560"]
fn wing_stream_disconnect_restart_and_same_frame_hold() {
    let addr = "127.0.0.1:4560".parse().unwrap();
    let sample = [0.; 26];
    let mut wing = Wing::bind().unwrap();
    let mut peer = Peer::connect(addr);
    check_stream(&mut peer, 1_000_000, 10, || {
        wing.exchange(&sample, 1000.).unwrap();
    });
    peer.disconnect();
    assert!(wing.exchange(&sample, 1.).is_err());
    drop(wing);

    let mut wing = Wing::bind().unwrap();
    let mut peer = Peer::connect(addr);
    wing.exchange(&sample, 1.).unwrap();
    peer.sensor(1_000_000);
    assert_eq!(peer.truth, [1_000_000]);
    peer.send(&[control(1_004_000, 0.5), control(1_004_000, 1.)]);
    let out = wing.exchange(&sample, 1.).unwrap();
    assert_eq!(&out[..3], &[1_004_000., 1., 0.5]);
    peer.sensor(1_004_000);
    let client = std::thread::spawn(move || {
        peer.sensor(1_008_000);
        peer.send(&[
            control(1_004_000, 1.),
            control(1_012_000, 1.),
            control(1_008_000, f32::NAN),
        ]);
        std::thread::sleep(Duration::from_millis(80));
        peer.send(&[control(1_008_000, 0.25)]);
        peer
    });
    let before = Instant::now();
    let out = wing.exchange(&sample, 1.).unwrap();
    assert!(before.elapsed() >= Duration::from_millis(80));
    assert_eq!(&out[..3], &[1_008_000., 1., 0.25]);
    let mut peer = client.join().unwrap();
    let before = Instant::now();
    let error = wing.exchange(&sample, 1.).unwrap_err();
    assert!(error.contains("stalled at 1012000 us"), "{error}");
    assert!(before.elapsed() >= Duration::from_millis(2024));
    peer.sensor(1_012_000);
    peer.disconnect();
    assert!(wing.exchange(&sample, 1.).is_err());
}

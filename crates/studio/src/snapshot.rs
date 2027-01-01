//! One-shot telemetry import. Never transmit, bind a flight endpoint, or feed
//! estimator output back into a running FDM.
use kestrel_config::math::GeoHome;
use mavlink::{dialects::ardupilotmega::MavMessage, MavlinkReader};
use std::{
    net::UdpSocket,
    time::{Duration, Instant},
};

#[derive(Debug, Clone)]
pub struct Sample {
    pub pos: [f64; 3],
    pub vel: [f64; 3],
    pub angles: [f64; 3],
    pub skew: u32,
    pub reference: &'static str,
}
impl Sample {
    pub fn apply(&self, p: &mut crate::project::Project, i: usize) {
        let base = format!("/vehicles/{i}/initial");
        for (j, v) in self.pos.iter().enumerate() {
            p.edits.insert(format!("{base}/pos_ned/{j}"), v.to_string());
        }
        for (k, v) in ["roll_deg", "pitch_deg", "yaw_deg"].iter().zip(self.angles) {
            p.edits.insert(format!("{base}/{k}"), v.to_string());
        }
        p.edits.insert(
            format!("{base}/vel_ned"),
            serde_json::to_string(&self.vel).unwrap(),
        );
    }
}
pub fn receive(
    port: u16,
    system: u8,
    component: u8,
    home: GeoHome,
    global: bool,
) -> Result<Sample, String> {
    if port == 0 {
        return Err(crate::i18n::tr("请填写有效端口", "Enter a valid port").into());
    }
    let sock = UdpSocket::bind(("127.0.0.1", port)).map_err(|e| e.to_string())?;
    listen(sock, system, component, home, global)
}
fn listen(
    sock: UdpSocket,
    system: u8,
    component: u8,
    home: GeoHome,
    global: bool,
) -> Result<Sample, String> {
    let deadline = Instant::now() + Duration::from_secs(6);
    let mut buf = [0; 65535];
    let mut health = None;
    let mut estimator = None;
    let mut origin = None;
    let mut paired_global = None;
    let mut reason = crate::i18n::tr("缺少 ATTITUDE 或位置报文", "Missing ATTITUDE or position");
    let mut pos = None;
    let mut angles = None;
    sock.set_read_timeout(Some(Duration::from_millis(200)))
        .map_err(|e| e.to_string())?;
    while Instant::now() < deadline {
        let (n, peer) = match sock.recv_from(&mut buf) {
            Ok(data) => data,
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::TimedOut | std::io::ErrorKind::WouldBlock
                ) =>
            {
                continue
            }
            Err(e) => return Err(e.to_string()),
        };
        let mut reader = MavlinkReader::new(&buf[..n]);
        while let Ok((h, msg)) = reader.read_any_message::<MavMessage>() {
            if h.system_id != u32::from(system) || h.component_id != component {
                continue;
            }
            let now = Instant::now();
            match msg {
                MavMessage::SYS_STATUS(d) => {
                    // PX4 reports combined IMU present as gyro, but reports
                    // accelerometer health separately. Require both healthy.
                    let available = d.onboard_control_sensors_present.bits()
                        & d.onboard_control_sensors_enabled.bits();
                    let healthy = d.onboard_control_sensors_health.bits();
                    health = Some((
                        peer,
                        now,
                        available & 0x2d == 0x2d && healthy & 0x2f == 0x2f,
                    ));
                }
                MavMessage::ESTIMATOR_STATUS(d) => {
                    estimator = Some((
                        peer,
                        now,
                        (d.time_usec / 1000) as u32,
                        ready(d.flags.bits()),
                    ));
                }
                MavMessage::GPS_GLOBAL_ORIGIN(d)
                    if d.latitude.unsigned_abs() <= 900000000
                        && d.longitude.unsigned_abs() <= 1800000000 =>
                {
                    origin = Some((
                        peer,
                        GeoHome {
                            lat_deg: d.latitude as f64 * 1e-7,
                            lon_deg: d.longitude as f64 * 1e-7,
                            alt_msl: d.altitude as f64 * 0.001,
                        },
                    ));
                }
                MavMessage::ATTITUDE(d) => {
                    angles = Some((
                        peer,
                        now,
                        d.time_boot_ms,
                        [d.roll, d.pitch, d.yaw].map(|v| f64::from(v).to_degrees()),
                    ))
                }
                MavMessage::LOCAL_POSITION_NED(d) if !global => {
                    pos = Some((
                        peer,
                        now,
                        d.time_boot_ms,
                        [d.x, d.y, d.z].map(f64::from),
                        [d.vx, d.vy, d.vz].map(f64::from),
                    ))
                }
                MavMessage::GLOBAL_POSITION_INT(d)
                    if d.lat.unsigned_abs() <= 900000000 && d.lon.unsigned_abs() <= 1800000000 =>
                {
                    let xyz = home.geo_to_ned(
                        f64::from(d.lat) * 1e-7,
                        f64::from(d.lon) * 1e-7,
                        f64::from(d.alt) * 0.001,
                    );
                    if !global {
                        paired_global = Some((peer, now, d.time_boot_ms, xyz));
                    } else {
                        pos = Some((
                            peer,
                            now,
                            d.time_boot_ms,
                            xyz,
                            [d.vx, d.vy, d.vz].map(|v| f64::from(v) * 0.01),
                        ));
                    }
                }
                _ => continue,
            }
            if let (Some((src, t1, a, xyz, vel)), Some((other, t2, b, rpy))) = (pos, angles) {
                let skew = a.wrapping_sub(b).min(b.wrapping_sub(a));
                if src == other
                    && skew <= 250
                    && now.duration_since(t1.min(t2)) <= Duration::from_millis(250)
                    && xyz.iter().chain(&vel).chain(&rpy).all(|v| v.is_finite())
                {
                    let fresh = Duration::from_millis(2500);
                    if !health.is_some_and(|(id, t, ok)| {
                        id == src && ok && now.duration_since(t) <= fresh
                    }) {
                        reason = crate::i18n::tr("SYS_STATUS 缺失、过期或 IMU / 磁罗盘 / 气压计 / GPS 未就绪", "SYS_STATUS missing or stale, or IMU, compass, barometer or GPS not ready");
                        continue;
                    }
                    if !estimator.is_some_and(|(id, t, ts, ok)| {
                        id == src
                            && ok
                            && now.duration_since(t) <= fresh
                            && (a.wrapping_sub(ts) as i32).unsigned_abs() <= 2500
                    }) {
                        reason = crate::i18n::tr(
                            "ESTIMATOR_STATUS 缺失、过期或 EKF 未收敛",
                            "ESTIMATOR_STATUS missing or stale, or EKF not converged",
                        );
                        continue;
                    }
                    // Keep the project's physical terrain/home fixed. Rebase
                    // the position, not the terrain, into its local frame.
                    let (xyz, reference) = if global {
                        (xyz, crate::i18n::tr("全球位置 MSL", "Global MSL"))
                    } else if let Some((_, o)) = origin.filter(|(id, _)| *id == src) {
                        let (lat, lon, alt) = o.ned_to_geo(xyz);
                        (
                            home.geo_to_ned(lat, lon, alt),
                            crate::i18n::tr(
                                "EKF 原点已换算至项目 Home",
                                "EKF origin converted to project Home",
                            ),
                        )
                    } else if let Some((_, _, _, geo)) = paired_global.filter(|(id, t, ts, _)| {
                        *id == src
                            && now.duration_since(*t) <= Duration::from_millis(250)
                            && (a.wrapping_sub(*ts) as i32).unsigned_abs() <= 4
                    }) {
                        (
                            geo,
                            crate::i18n::tr(
                                "同步全球位置对齐 · 保留本地速度",
                                "Aligned to global position, local velocity retained",
                            ),
                        )
                    } else {
                        reason = crate::i18n::tr(
                            "缺少 GPS_GLOBAL_ORIGIN 或同步全球位置",
                            "Missing GPS_GLOBAL_ORIGIN or synchronized global position",
                        );
                        continue;
                    };
                    return Ok(Sample {
                        reference,
                        pos: xyz,
                        vel,
                        angles: rpy,
                        skew,
                    });
                }
            }
        }
    }
    Err(format!("{reason} · SYS {system} / COMP {component}"))
}

// MAV_ESTIMATOR_STATUS_FLAGS: attitude, horizontal/vertical velocity,
// relative & absolute horizontal position, absolute vertical position.
// Reject constant-position mode, GPS glitches and bad acceleration.
fn ready(flags: u16) -> bool {
    flags & 0x3f == 0x3f && flags & 0xc80 == 0
}

#[test]
fn estimator_gate() {
    assert!(ready(895));
    for bit in [1, 2, 4, 8, 16, 32] {
        assert!(!ready(895 & !bit));
    }
    for bit in [128, 1024, 2048] {
        assert!(!ready(895 | bit));
    }
}
#[cfg(test)]
fn status(ms: u64) -> [MavMessage; 2] {
    use mavlink::dialects::ardupilotmega::*;
    let sensors = MavSysStatusSensor::from_bits_truncate(47);
    [
        MavMessage::SYS_STATUS(SYS_STATUS_DATA {
            onboard_control_sensors_present: sensors,
            onboard_control_sensors_enabled: sensors,
            onboard_control_sensors_health: sensors,
            ..Default::default()
        }),
        MavMessage::ESTIMATOR_STATUS(ESTIMATOR_STATUS_DATA {
            time_usec: ms * 1000,
            flags: EstimatorStatusFlags::from_bits_truncate(895),
            ..Default::default()
        }),
    ]
}
#[test]
fn udp_pairs_by_id_and_time() {
    use mavlink::dialects::ardupilotmega::*;
    let rx = UdpSocket::bind("127.0.0.1:0").unwrap();
    let tx = UdpSocket::bind("127.0.0.1:0").unwrap();
    let mut bytes = vec![];
    let mut send = |id, msg: MavMessage| {
        mavlink::write_v2_msg(
            &mut bytes,
            mavlink::MavHeader {
                system_id: id,
                component_id: 1,
                sequence: 1,
            },
            &msg,
        )
        .unwrap()
    };
    for m in status(510) {
        send(1, m);
    }
    send(
        1,
        MavMessage::GPS_GLOBAL_ORIGIN(GPS_GLOBAL_ORIGIN_DATA {
            latitude: 480000000,
            longitude: 80000000,
            altitude: 25000,
            ..Default::default()
        }),
    );
    send(
        1,
        MavMessage::LOCAL_POSITION_NED(LOCAL_POSITION_NED_DATA {
            time_boot_ms: 510,
            z: -60.,
            vx: 5.,
            ..Default::default()
        }),
    );
    for (id, ms, yaw) in [
        (2, 511, 0.),
        (1, 1, 0.),
        (1, 520, std::f32::consts::FRAC_PI_2),
    ] {
        send(
            id,
            MavMessage::ATTITUDE(ATTITUDE_DATA {
                time_boot_ms: ms,
                yaw,
                ..Default::default()
            }),
        );
    }
    tx.send_to(&bytes, rx.local_addr().unwrap()).unwrap();
    let v = listen(rx, 1, 1, GeoHome::default(), false).unwrap();
    assert_eq!(v.skew, 10);
    assert_eq!(v.pos[2], GeoHome::default().alt_msl - 85.);
    assert_eq!(v.vel[0], 5.);
    assert!((v.angles[2] - 90.).abs() < 0.001);
}

#[test]
fn global_snapshot_survives_save_and_builds_runtime_initial_conditions() {
    use mavlink::dialects::ardupilotmega::*;
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("demo.json");
    std::fs::copy(crate::root().join("config/box60.json"), &path).unwrap();
    let mut p = crate::project::Project::open(path.clone()).unwrap();
    let rx = UdpSocket::bind("127.0.0.1:0").unwrap();
    let tx = UdpSocket::bind("127.0.0.1:0").unwrap();
    for msg in status(83000).into_iter().chain([
        MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
            time_boot_ms: 83000,
            lat: 485569100,
            lon: -1233819400,
            alt: 79000,
            vx: 500,
            vy: -120,
            vz: 30,
            ..Default::default()
        }),
        MavMessage::ATTITUDE(ATTITUDE_DATA {
            time_boot_ms: 83020,
            roll: 0.03,
            pitch: -0.04,
            yaw: 0.1,
            ..Default::default()
        }),
    ]) {
        let mut bytes = vec![];
        mavlink::write_v2_msg(
            &mut bytes,
            mavlink::MavHeader {
                system_id: 1,
                component_id: 1,
                sequence: 1,
            },
            &msg,
        )
        .unwrap();
        tx.send_to(&bytes, rx.local_addr().unwrap()).unwrap();
    }
    let sample = listen(rx, 1, 1, p.draft().unwrap().1.home, true).unwrap();
    assert_eq!(sample.pos[2], -60.);
    sample.apply(&mut p, 0);
    p.save().unwrap();
    let cfg = crate::project::Project::open(path)
        .unwrap()
        .draft()
        .unwrap()
        .1;
    let spec = &kestrel_config::config::jsbsim_request(&cfg)["vehicles"][0];
    for (key, expected) in [
        ("lat_deg", 48.55691),
        ("lon_deg", -123.38194),
        ("alt_msl_m", 79.),
        ("vn", 5.),
        ("ve", -1.2),
        ("vd", 0.3),
        ("roll_rad", 0.03),
        ("pitch_rad", -0.04),
        ("yaw_rad", 0.1),
    ] {
        assert!(
            (spec[key].as_f64().unwrap() - expected).abs() < 1e-7,
            "{key}"
        );
    }
}

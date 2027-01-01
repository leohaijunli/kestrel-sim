use super::*;
use mavlink::MavHeader;

pub(super) fn bytes(id: (u32, u8), messages: &[MavMessage]) -> Vec<u8> {
    let mut bytes = Vec::new();
    for (n, msg) in messages.iter().enumerate() {
        mavlink::write_v2_msg(
            &mut bytes,
            MavHeader {
                system_id: id.0,
                component_id: id.1,
                sequence: n as u8,
            },
            msg,
        )
        .unwrap();
    }
    bytes
}

const PX: (u32, u8) = (1, 1);
const QGC: (u32, u8) = (255, 190);

pub(super) fn px_beat(armed: bool) -> MavMessage {
    MavMessage::HEARTBEAT(HEARTBEAT_DATA {
        mavtype: MavType::MAV_TYPE_QUADROTOR,
        autopilot: MavAutopilot::MAV_AUTOPILOT_PX4,
        base_mode: MavModeFlag::from_bits_truncate(if armed { 128 } else { 0 }),
        ..Default::default()
    })
}

fn gcs() -> MavMessage {
    MavMessage::HEARTBEAT(HEARTBEAT_DATA {
        mavtype: MavType::MAV_TYPE_GCS,
        autopilot: MavAutopilot::MAV_AUTOPILOT_INVALID,
        ..Default::default()
    })
}

fn arm(value: f32) -> MavMessage {
    MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        command: MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
        target_system: 1,
        target_component: 1,
        param1: value,
        ..Default::default()
    })
}

fn ack(result: MavResult) -> MavMessage {
    MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
        command: MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
        result,
    })
}

fn ready() -> Snapshot {
    let mut s = Snapshot {
        now_ms: 10,
        hil_ms: Some(10),
        hil: Some(Hil {
            accepted: 1,
            sensor_us: 8000,
            reply_us: 4000,
            ..Default::default()
        }),
        ..Default::default()
    };
    let sensors = MavSysStatusSensor::from_bits_truncate(45);
    let msgs = [
        px_beat(false),
        MavMessage::SYS_STATUS(SYS_STATUS_DATA {
            onboard_control_sensors_enabled: sensors,
            onboard_control_sensors_present: sensors,
            onboard_control_sensors_health: MavSysStatusSensor::from_bits_truncate(47)
                | MavSysStatusSensor::MAV_SYS_STATUS_PREARM_CHECK,
            ..Default::default()
        }),
        MavMessage::GPS_RAW_INT(GPS_RAW_INT_DATA {
            fix_type: GpsFixType::GPS_FIX_TYPE_3D_FIX,
            satellites_visible: 10,
            ..Default::default()
        }),
        MavMessage::ESTIMATOR_STATUS(ESTIMATOR_STATUS_DATA {
            flags: EstimatorStatusFlags::from_bits_truncate(959),
            ..Default::default()
        }),
        MavMessage::GPS_GLOBAL_ORIGIN(GPS_GLOBAL_ORIGIN_DATA {
            latitude: 485561400,
            longitude: -1233819400,
            altitude: 19350,
        }),
        MavMessage::LOCAL_POSITION_NED(Default::default()),
        MavMessage::GLOBAL_POSITION_INT(Default::default()),
    ];
    s.ingest(&bytes(PX, &msgs), Side::Px4, |_| ());
    s.ingest(&bytes(QGC, &[gcs()]), Side::Ground, |_| ());
    assert_eq!(s.first_issue(2), None);
    s
}

#[test]
fn restart_requires_fresh_disarmed_feedback_and_no_pending_arm() {
    let mut s = ready();
    assert!(s.can_restart_qgc());
    s.monitor_only = true;
    assert!(!s.can_restart_qgc());
    s.monitor_only = false;
    s.armed = true;
    assert!(!s.can_restart_qgc());
    s.armed = false;
    s.hil.as_mut().unwrap().armed = true;
    assert!(!s.can_restart_qgc());
    s.hil.as_mut().unwrap().armed = false;
    s.hil.as_mut().unwrap().sensor_us = 504_000;
    assert!(!s.can_restart_qgc());
    s.hil.as_mut().unwrap().reply_us = 500_000;
    s.ingest(&bytes(QGC, &[arm(1.)]), Side::Ground, drop);
    assert!(!s.can_restart_qgc());
    s.ingest(
        &bytes(PX, &[ack(MavResult::MAV_RESULT_ACCEPTED)]),
        Side::Px4,
        drop,
    );
    assert!(!s.can_restart_qgc());
    s.now_ms += 3001;
    assert!(!s.can_restart_qgc());
    s.hil_ms = Some(s.now_ms);
    assert!(!s.can_restart_qgc());
    s.px_ms = Some(s.now_ms);
    assert!(s.can_restart_qgc());
}

#[test]
fn heartbeat_loss_and_recovery_are_distinct_from_no_connection() {
    let mut s = ready();
    s.now_ms = 3011;
    assert_eq!(s.first_issue(2), Some(Issue::HeartbeatLost));
    s.ingest(&bytes(PX, &[px_beat(false)]), Side::Px4, |_| ());
    assert_eq!(s.first_issue(2), Some(Issue::Hil));
    s.hil_ms = Some(s.now_ms);
    assert_eq!(s.first_issue(2), Some(Issue::GroundStation));
    s.monitor_only = true;
    assert_eq!(s.first_issue(2), Some(Issue::Imu));
    s.px_ms = None;
    assert_eq!(s.first_issue(2), Some(Issue::Heartbeat));
}

#[test]
fn reject_foreign_endpoints_and_corrupt_data() {
    let mut s = Snapshot::default();
    let mut bad = bytes(PX, &[px_beat(true)]);
    bad[13] ^= 1;
    s.ingest(&bad, Side::Px4, |_| ());
    s.ingest(&bytes(PX, &[px_beat(true)]), Side::Ground, |_| ());
    s.ingest(&bytes((1, 2), &[px_beat(true)]), Side::Mirror, |_| ());
    s.ingest(&bytes((2, 1), &[px_beat(true)]), Side::Px4, |_| ());
    s.ingest(&bytes((254, 190), &[gcs(), arm(1.)]), Side::Ground, |_| ());
    s.ingest(&bytes(QGC, &[gcs(), arm(1.)]), Side::Px4, |_| ());
    assert!(s.px_ms.is_none() && s.gcs_ms.is_none() && !s.armed && s.arm.is_none());
}

#[test]
fn distinguish_at_rest_with_aiding_from_bad_ekf() {
    let mut s = ready();
    assert_eq!(s.origin, Some([48.55614, -123.38194, 19.35]));
    assert_eq!(s.first_issue(1), Some(Issue::Vehicle));
    for flags in [0, 959 & !32, 959 & !256, 959 | 1024, 959 | 2048] {
        s.flags = flags;
        assert_eq!(s.first_issue(2), Some(Issue::Ekf));
    }
    s.flags = 831;
    assert_eq!(s.first_issue(2), None);
    s.ekf_ms = None;
    assert_eq!(s.first_issue(2), Some(Issue::Ekf));
    s.gps_healthy = false;
    assert_eq!(s.first_issue(2), Some(Issue::Ekf));
    s.ekf_ms = Some(s.now_ms);
    assert_eq!(s.first_issue(2), Some(Issue::Gps));
    s.fix = 2;
    s.flags = 0;
    assert_eq!(s.first_issue(2), Some(Issue::Gps));
    s.imu = false;
    assert_eq!(s.first_issue(2), Some(Issue::Imu));
}

#[test]
fn arm_request_ack_heartbeat_and_hil_remain_independent() {
    let mut s = ready();
    let deny = ack(MavResult::MAV_RESULT_DENIED);
    s.ingest(&bytes(PX, &[deny.clone()]), Side::Px4, |_| ());
    assert!(s.arm.is_none());
    s.ingest(&bytes(QGC, &[arm(1.)]), Side::Ground, |_| ());
    let why = MavMessage::STATUSTEXT(STATUSTEXT_DATA {
        text: "Arming denied: preflight".into(),
        ..Default::default()
    });
    s.ingest(&bytes(PX, &[deny, why]), Side::Px4, |_| ());
    assert_eq!(s.first_issue(2), Some(Issue::Denied));
    assert_eq!(s.rejection.as_deref(), Some("Arming denied: preflight"));
    s.ingest(&bytes(QGC, &[arm(1.)]), Side::Ground, |_| ());
    assert!(s.rejection.is_none());
    s.now_ms += 3100;
    assert_eq!(s.arm_issue(), Some(Issue::NoAck));
    s.ingest(
        &bytes(PX, &[ack(MavResult::MAV_RESULT_ACCEPTED)]),
        Side::Px4,
        |_| (),
    );
    assert!(!s.armed);
    s.now_ms += 3001;
    assert_eq!(s.arm_issue(), Some(Issue::NotArmed));
    s.ingest(&bytes(PX, &[px_beat(true)]), Side::Px4, |_| ());
    assert_eq!(s.arm_issue(), None);
    assert!(s.armed && !s.hil.unwrap().armed);
    s.ingest(&bytes(PX, &[px_beat(false)]), Side::Px4, |_| ());
    assert_eq!(s.arm.unwrap().disarmed_ms, Some(s.now_ms));
    s.ingest(&bytes(QGC, &[arm(1.), arm(0.)]), Side::Ground, |_| ());
    s.ingest(
        &bytes(PX, &[ack(MavResult::MAV_RESULT_ACCEPTED)]),
        Side::Px4,
        |_| (),
    );
    assert!(s.arm.is_none());
}

#[test]
fn feedback_origin_prearm_and_lockstep_boundary() {
    let mut s = ready();
    s.prearm = false;
    assert_eq!(s.first_issue(2), Some(Issue::Prearm));
    s.hil.as_mut().unwrap().sensor_us += 500_000;
    assert_eq!(s.first_issue(2), Some(Issue::Actuator));
    s.origin = None;
    assert_eq!(s.first_issue(2), Some(Issue::Origin));
    s.hil.as_mut().unwrap().stalled = true;
    assert_eq!(s.first_issue(2), Some(Issue::Lockstep));
}

#[test]
fn ack_is_for_this_ground_station_and_request() {
    let mut s = ready();
    s.ingest(&bytes(QGC, &[arm(1.)]), Side::Ground, drop);
    // Real MAVLink 2 extension bytes and checksums, generated by pymavlink.
    let payload = [253, 10, 0, 0, 0, 1, 1, 77, 0, 0, 144, 1, 2, 0, 0, 0, 0, 0];
    for suffix in [[254, 190, 76, 146], [255, 191, 72, 209]] {
        s.ingest(&[payload.as_slice(), &suffix].concat(), Side::Px4, drop);
        assert!(s.arm.unwrap().result.is_none());
    }
    s.ingest(
        &[payload.as_slice(), &[255, 190, 144, 200]].concat(),
        Side::Px4,
        drop,
    );
    assert_eq!(s.arm.unwrap().ack(), "DENIED");
    s.ingest(
        &bytes(PX, &[ack(MavResult::MAV_RESULT_ACCEPTED)]),
        Side::Px4,
        drop,
    );
    assert_eq!(s.arm_issue(), Some(Issue::Denied));
}

#[test]
fn fence_ack_does_not_confirm_or_replace_a_flight_plan() {
    let mut s = ready();
    let count = [253, 4, 0, 0, 0, 255, 190, 44, 0, 0, 31, 0, 1, 1, 119, 143];
    let fence = [
        253, 5, 0, 0, 0, 255, 190, 44, 0, 0, 31, 0, 1, 1, 1, 110, 180,
    ];
    let fence_ack = [253, 4, 0, 0, 0, 1, 1, 47, 0, 0, 255, 190, 0, 1, 160, 233];
    let ok = [253, 2, 0, 0, 0, 1, 1, 47, 0, 0, 255, 190, 220, 84];
    s.ingest(&ok, Side::Px4, drop);
    assert!(s.upload.is_none());
    s.ingest(&count, Side::Ground, drop);
    assert_eq!(s.upload.unwrap().count, 31);
    s.ingest(&fence_ack, Side::Px4, drop);
    assert!(s.upload.unwrap().result.is_none());
    s.ingest(&ok, Side::Px4, drop);
    s.ingest(&fence, Side::Ground, drop);
    assert_eq!(s.upload.unwrap().result, Some(0));
    s.ingest(&count, Side::Ground, drop);
    assert_eq!(s.upload.unwrap().result, None);
}

#[test]
fn transient_preflight_warning_is_not_an_arm_denial() {
    let mut s = ready();
    let warning = MavMessage::STATUSTEXT(STATUSTEXT_DATA {
        text: "Preflight Fail: No GCS".into(),
        ..Default::default()
    });
    s.ingest(&bytes(PX, &[warning]), Side::Px4, drop);
    assert_eq!(s.current_rejection(), None);
    s.issue = Some(Issue::Prearm);
    assert_eq!(s.current_rejection(), Some("Preflight Fail: No GCS"));
    s.now_ms += 3001;
    assert_eq!(s.current_rejection(), None);
    s.ingest(&bytes(QGC, &[arm(1.)]), Side::Ground, drop);
    s.ingest(
        &bytes(PX, &[ack(MavResult::MAV_RESULT_TEMPORARILY_REJECTED)]),
        Side::Px4,
        drop,
    );
    s.issue = s.arm_issue();
    assert_eq!(s.current_rejection(), None);
    let reason = MavMessage::STATUSTEXT(STATUSTEXT_DATA {
        text: "Arm auth: No response".into(),
        ..Default::default()
    });
    s.ingest(&bytes(PX, &[reason]), Side::Px4, drop);
    assert_eq!(s.current_rejection(), Some("Arm auth: No response"));
}

#[test]
fn commander_summary_is_reassembled_without_hiding_the_authorization_error() {
    // Reproduce the two MAVLink 2 frames from a PX4 1.18 denial (id 15).
    let mut first = vec![253, 52, 0, 0, 0, 1, 1, 253, 0, 0, 2];
    first.extend_from_slice(b"Arming denied: Resolve system health failures firs");
    first.extend_from_slice(&[15, 166, 124]);
    let mut last = vec![253, 54, 0, 0, 0, 1, 1, 253, 0, 0, 2, b't', b'\t'];
    last.resize(61, 0);
    last.extend_from_slice(&[15, 0, 1, 199, 20]);
    let mut s = ready();
    s.ingest(&bytes(QGC, &[arm(1.)]), Side::Ground, drop);
    let why = MavMessage::STATUSTEXT(STATUSTEXT_DATA {
        text: "Arm auth: No response".into(),
        ..Default::default()
    });
    s.ingest(
        &bytes(PX, &[why, ack(MavResult::MAV_RESULT_TEMPORARILY_REJECTED)]),
        Side::Px4,
        drop,
    );
    s.issue = s.first_issue(2);
    let mut log = vec![];
    s.ingest(&first, Side::Px4, |line| log.push(line));
    assert!(log.is_empty());
    s.ingest(&last, Side::Px4, |line| log.push(line));
    let summary = "Arming denied: Resolve system health failures first";
    assert_eq!(log, [format!("PX4 STATUSTEXT 2: {summary}")]);
    assert_eq!(s.status_text.as_deref(), Some(summary));
    assert_eq!(s.current_rejection(), Some("Arm auth: No response"));
    s.ingest(&last, Side::Px4, |_| panic!("orphan chunk"));
    s.ingest(&bytes(QGC, &[arm(1.)]), Side::Ground, drop);
    assert!(s.rejection.is_none());
}

#[test]
fn status_chunks_need_matching_identity_order_and_time() {
    let mut s = Snapshot::default();
    let mut first = [b'A'; 54];
    first[0] = 2;
    first[51..].copy_from_slice(&[1, 3, 0]);
    s.status_chunk(&first, drop);
    let mut tail = [0; 54];
    tail[0] = 2;
    tail[1] = b'B';
    for suffix in [[1, 0, 1], [1, 3, 2], [1, 3, 1]] {
        tail[51..].copy_from_slice(&suffix);
        if suffix == [1, 3, 1] {
            s.now_ms += 501;
        }
        s.status_chunk(&tail, |_| panic!("unrelated chunk"));
    }
    // Exactly 50 bytes: no terminating fragment, emit on flush.
    s.finish_text(drop);
    assert_eq!(s.status_text, Some("A".repeat(50)));
    first[49..51].copy_from_slice(&[0xe4, 0xb8]);
    tail[1] = 0xad;
    s.status_chunk(&first, drop);
    s.status_chunk(&tail, drop);
    assert_eq!(s.status_text, Some("A".repeat(48) + "中"));
}

//! Built-in demo missions for Direct-mode vehicles.
//!
//! These missions need no ground station: `Simulation` arms the autopilot and
//! starts the mission a moment after startup, so a stock `config/kestrel_sim.json`
//! with `input_mode = "direct"` and `demo_mission = "sweep"` immediately shows
//! the takeoff -> loiter circle -> lawnmower sweep -> RTL/land flight path.
//!
//! The sweep geometry mirrors `mission/sweep_land.py` (the MAVLink GCS variant),
//! so both entry points trace the same route for the same config parameters.

use mavlink::dialects::ardupilotmega::*;

use crate::math::Vec3;
use crate::mavlink_io::mission_current_message;

use super::{DirectAutopilot, FlightMode, MissionItem};

/// Default sweep geometry (metres, local NED, home = origin). Matches
/// `mission/sweep_land.py` defaults.
const ALT: f64 = 20.0;
const RADIUS: f64 = 20.0;
const CIRCLE_POINTS: usize = 8;
const SWEEP_N0: f64 = 20.0;
const SWEEP_N1: f64 = 80.0;
const SWEEP_E0: f64 = -30.0;
const SWEEP_E1: f64 = 30.0;
const LANES: usize = 5;
const SWEEP_SPEED: f64 = 5.0;
const WP_ACCEPT_M: f64 = 3.0;

fn add(items: &mut Vec<MissionItem>, command: MavCmd, target: Vec3, param1: f32, param2: f32) {
    items.push(MissionItem {
        command,
        frame: MavFrame::MAV_FRAME_LOCAL_NED,
        x: 0,
        y: 0,
        z: 0.0,
        param1,
        param2,
        param3: 0.0,
        param4: 0.0,
        current: 0,
        autocontinue: 1,
        target_ned: target,
        has_target: true,
    });
}

/// Build the sweep mission items: cruise speed, vertical takeoff, a clockwise
/// 20 m-radius loiter circle, a 5-lane boustrophedon sweep north of home, then
/// RTL (which descends and disarms automatically).
pub(super) fn sweep_mission() -> Vec<MissionItem> {
    let mut items: Vec<MissionItem> = Vec::with_capacity(1 + 1 + CIRCLE_POINTS + 2 * LANES + 1);

    // Cruise speed for the whole mission (param2 < 0 leaves throttle untouched).
    add(
        &mut items,
        MavCmd::MAV_CMD_DO_CHANGE_SPEED,
        [0.0; 3],
        SWEEP_SPEED as f32,
        -1.0,
    );

    // Vertical takeoff at home to ALT metres above home.
    add(
        &mut items,
        MavCmd::MAV_CMD_NAV_TAKEOFF,
        [0.0, 0.0, -ALT],
        0.0,
        0.0,
    );

    // Clockwise loiter circle around home.
    for i in 0..CIRCLE_POINTS {
        let ang = 2.0 * std::f64::consts::PI * i as f64 / CIRCLE_POINTS as f64;
        let n = RADIUS * ang.cos();
        let e = RADIUS * ang.sin();
        add(
            &mut items,
            MavCmd::MAV_CMD_NAV_WAYPOINT,
            [n, e, -ALT],
            0.0,
            WP_ACCEPT_M as f32,
        );
    }

    // Boustrophedon (lawnmower) sweep over the rectangle north of home.
    for lane in 0..LANES {
        let e = SWEEP_E0 + (SWEEP_E1 - SWEEP_E0) * lane as f64 / (LANES - 1) as f64;
        let (n_start, n_end) = if lane % 2 == 0 {
            (SWEEP_N0, SWEEP_N1)
        } else {
            (SWEEP_N1, SWEEP_N0)
        };
        add(
            &mut items,
            MavCmd::MAV_CMD_NAV_WAYPOINT,
            [n_start, e, -ALT],
            0.0,
            WP_ACCEPT_M as f32,
        );
        add(
            &mut items,
            MavCmd::MAV_CMD_NAV_WAYPOINT,
            [n_end, e, -ALT],
            0.0,
            WP_ACCEPT_M as f32,
        );
    }

    // Fly home; RTL descends to the pad and disarms.
    add(
        &mut items,
        MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH,
        [0.0, 0.0, -ALT],
        0.0,
        0.0,
    );
    items
}

/// Saanich visual demonstration. Stay on the field side of the tree line.
fn orchard_mission(altitude: f64) -> Vec<MissionItem> {
    let mut items = Vec::new();
    add(
        &mut items,
        MavCmd::MAV_CMD_DO_CHANGE_SPEED,
        [0.; 3],
        5.,
        -1.,
    );
    add(
        &mut items,
        MavCmd::MAV_CMD_NAV_TAKEOFF,
        [0., 0., -altitude],
        0.,
        0.,
    );
    for (n, e) in [(171., 17.), (174., -155.), (148., -155.), (148., 17.)] {
        add(
            &mut items,
            MavCmd::MAV_CMD_NAV_WAYPOINT,
            [n, e, -altitude],
            0.,
            3.,
        );
    }
    add(
        &mut items,
        MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH,
        [0., 0., -altitude],
        0.,
        0.,
    );
    items
}

/// Clockwise circle east of the pad, then a rectangular circuit to the west.
/// The multirotor loiter command holds a point, so use sampled arc waypoints.
fn box60_mission() -> Vec<MissionItem> {
    let mut items = Vec::new();
    add(
        &mut items,
        MavCmd::MAV_CMD_DO_CHANGE_SPEED,
        [0.; 3],
        5.,
        -1.,
    );
    add(
        &mut items,
        MavCmd::MAV_CMD_NAV_TAKEOFF,
        [0., 0., -60.],
        0.,
        0.,
    );
    for i in 1..=24 {
        let a = std::f64::consts::TAU * i as f64 / 24.;
        add(
            &mut items,
            MavCmd::MAV_CMD_NAV_WAYPOINT,
            [30. * a.sin(), 30. * (1. - a.cos()), -60.],
            0.,
            2.,
        );
    }
    for (n, e) in [(120., 0.), (120., -80.), (0., -80.), (0., 0.)] {
        add(
            &mut items,
            MavCmd::MAV_CMD_NAV_WAYPOINT,
            [n, e, -60.],
            0.,
            2.,
        );
    }
    add(
        &mut items,
        MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH,
        [0., 0., -60.],
        0.,
        0.,
    );
    items
}

impl DirectAutopilot {
    /// Load and immediately start a built-in demo mission.
    ///
    /// `name` selects the mission. Arms
    /// the vehicle, switches to AUTO at the first mission item and publishes a
    /// `MISSION_CURRENT(0)` so the state stays consistent for ground stations.
    pub fn start_demo_mission(&mut self, name: &str) -> Result<(), String> {
        let items = match name {
            "box60" => box60_mission(),
            "sweep" => sweep_mission(),
            "orchard" => orchard_mission(12.),
            "orchard100" => orchard_mission(100.),
            other => {
                return Err(format!(
                    "unknown demo mission '{other}' (supported: sweep, orchard, orchard100, box60)"
                ));
            }
        };
        self.mission = items;
        self.mission_seq = 0;
        self.mission_item_time = self.time;
        self.upload = None;
        self.armed = true;
        self.mode = FlightMode::Auto;
        self.guided = super::GuidedTarget::None;
        self.vz_integral = 0.0;
        self.fw_alt_int = 0.0;
        self.land_timer = 0.0;
        self.outbox.push(mission_current_message(0));
        self.status_text(
            MavSeverity::MAV_SEVERITY_INFO,
            &format!("Demo mission '{name}' started"),
        );
        Ok(())
    }
}

#[test]
fn orchard_altitudes_preserve_horizontal_track() {
    let low = orchard_mission(12.);
    let high = orchard_mission(100.);
    assert_eq!(low.len(), high.len());
    assert_eq!(low.len(), 7);
    for (a, b) in low.iter().zip(&high).skip(1) {
        assert_eq!(a.command, b.command);
        assert_eq!(a.target_ned[..2], b.target_ned[..2]);
        assert_eq!(a.target_ned[2], -12.);
        assert_eq!(b.target_ned[2], -100.);
    }
}

#[test]
fn box60_closes_circle_and_rectangle_before_return() {
    let m = box60_mission();
    assert_eq!(m[1].command, MavCmd::MAV_CMD_NAV_TAKEOFF);
    for item in &m[2..26] {
        let [n, e, d] = item.target_ned;
        assert!((n.hypot(e - 30.) - 30.).abs() < 1e-6);
        assert_eq!(d, -60.);
    }
    assert!(m[25].target_ned[0].abs() < 1e-6);
    assert_eq!(m[25].target_ned[1], 0.);
    assert_eq!(
        m[26..30]
            .iter()
            .map(|item| item.target_ned)
            .collect::<Vec<_>>(),
        [
            [120., 0., -60.],
            [120., -80., -60.],
            [0., -80., -60.],
            [0., 0., -60.]
        ]
    );
    assert_eq!(m[30].command, MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH);
}

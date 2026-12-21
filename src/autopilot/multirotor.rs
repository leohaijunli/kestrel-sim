//! Multirotor control laws for [`super::DirectAutopilot`] (Direct mode).
//!
//! The control stack itself lives in [`super::px4_mc`]: a Rust port of the
//! PX4 v1.18.0 multirotor stack (position control -> attitude control ->
//! rate control -> sequential-desaturation control allocation, with
//! jerk-limited PositionSmoothing for AUTO legs and the PX4 takeoff ramp).
//! This file only maps the autopilot's modes (GUIDED / LOITER / TAKEOFF /
//! LAND / RTL / AUTO mission items) onto that stack's setpoints; the
//! MAVLink message handling and mission upload protocol live in `super`.

use mavlink::dialects::ardupilotmega::*;

use crate::fdm::{ActuatorCommand, FdmTelemetry, VehicleState};
use crate::math::{clamp, wrap_pi, Vec3};
use crate::mavlink_io::{mission_current_message, mission_item_reached_message};

use super::{
    AttTarget, DirectAutopilot, FlightMode, GuidedTarget, MissionItem, PosTarget,
    MAX_IMMEDIATE_SKIPS,
};

impl DirectAutopilot {
    pub(super) fn update_mr(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        dt: f64,
    ) -> ActuatorCommand {
        match self.mode {
            FlightMode::Guided => match self.guided.clone() {
                GuidedTarget::Attitude(t) => self.mr_attitude_control(state, telemetry, &t, dt),
                GuidedTarget::Position(t) => {
                    if let Some(yaw) = t.yaw {
                        self.hold_yaw = wrap_pi(yaw);
                    } else if let Some(rate) = t.yaw_rate {
                        self.hold_yaw = wrap_pi(self.hold_yaw + rate * dt);
                    }
                    self.mr_pos_control(state, telemetry, &t, dt)
                }
                GuidedTarget::None => {
                    let t = PosTarget::hold(self.hold_pos, self.hold_yaw);
                    self.mr_pos_control(state, telemetry, &t, dt)
                }
            },
            FlightMode::Loiter => {
                let t = PosTarget::hold(self.hold_pos, self.hold_yaw);
                self.mr_pos_control(state, telemetry, &t, dt)
            }
            FlightMode::Takeoff => self.mr_takeoff_control(state, telemetry, dt),
            FlightMode::Land => self.mr_land_control(state, telemetry, dt),
            FlightMode::Rtl => self.mr_rtl_control(state, telemetry, dt),
            FlightMode::Auto => self.mr_auto_control(state, telemetry, dt),
        }
    }

    /// Cruise speed for AUTO legs (`MAV_CMD_DO_CHANGE_SPEED` override wins).
    fn mr_cruise_speed(&self) -> f64 {
        self.speed_override.unwrap_or(self.cfg.mpc_xy_cruise)
    }

    fn mr_takeoff_control(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        dt: f64,
    ) -> ActuatorCommand {
        let alt = self.takeoff_alt_rel;
        if !state.on_ground && state.altitude_rel_m() >= alt - self.cfg.nav_mc_alt_rad {
            self.mode = FlightMode::Loiter;
            self.hold_pos = [state.pos_ned[0], state.pos_ned[1], -alt];
            self.status_text(MavSeverity::MAV_SEVERITY_INFO, "Takeoff complete");
            let t = PosTarget::hold(self.hold_pos, self.hold_yaw);
            return self.mr_pos_control(state, telemetry, &t, dt);
        }
        // PX4 takeoff: spoolup + vertical ramp handled inside the stack.
        let target: Vec3 = [self.hold_pos[0], self.hold_pos[1], -alt];
        let prev: Vec3 = [target[0], target[1], state.pos_ned[2]];
        self.mc.update_auto(
            state,
            telemetry,
            dt,
            self.armed,
            &[prev, target, target],
            0.5,
            true,
            self.hold_yaw,
            None,
            self.mr_cruise_speed(),
        )
    }

    fn mr_land_control(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        dt: f64,
    ) -> ActuatorCommand {
        if state.on_ground || state.altitude_rel_m() <= 0.10 {
            self.land_timer += dt;
            if self.land_timer >= 0.35 {
                self.armed = false;
                self.mode = FlightMode::Loiter;
                self.land_timer = 0.0;
                self.vz_integral = 0.0;
                self.fw_alt_int = 0.0;
                self.status_text(MavSeverity::MAV_SEVERITY_INFO, "Landed, disarmed");
            }
            return ActuatorCommand::zero(self.kind.actuator_channels());
        }
        self.land_timer = 0.0;
        // PX4 landing: fast descent far from the ground, crawl near it
        // (MPC_LAND_SPEED below MPC_LAND_ALT2, MPC_Z_VEL_MAX_DN above
        // MPC_LAND_ALT1 in between).
        let alt = state.altitude_rel_m();
        let vz_down = if alt > self.cfg.mpc_land_alt1 {
            self.cfg.mpc_z_vel_max_dn
        } else if alt > self.cfg.mpc_land_alt2 {
            // Linear interpolation ALT1..ALT2 between LAND_SPEED and Z_VEL_MAX_DN.
            let t = ((alt - self.cfg.mpc_land_alt2)
                / (self.cfg.mpc_land_alt1 - self.cfg.mpc_land_alt2).max(0.1))
                .clamp(0.0, 1.0);
            self.cfg.mpc_land_speed
                + t * (self.cfg.mpc_z_vel_max_dn - self.cfg.mpc_land_speed)
        } else {
            // Near the ground PX4 crawls; keep a gentle fixed rate so the
            // final touchdown still happens without a range sensor.
            self.cfg.mpc_land_speed
        };
        // Hold horizontal position while descending (NED +z velocity).
        let cmd = PosTarget {
            pos: [self.hold_pos[0], self.hold_pos[1], state.pos_ned[2]],
            vel: [0.0, 0.0, vz_down],
            acc: [0.0; 3],
            use_pos: [true, true, false],
            use_vel: [false, false, true],
            use_acc: [false; 3],
            yaw: Some(self.hold_yaw),
            yaw_rate: None,
        };
        self.mr_pos_control(state, telemetry, &cmd, dt)
    }

    fn mr_rtl_control(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        dt: f64,
    ) -> ActuatorCommand {
        let dist_h =
            (state.pos_ned[0] * state.pos_ned[0] + state.pos_ned[1] * state.pos_ned[1]).sqrt();
        let capture = clamp(self.cfg.nav_acc_rad, 1.0, 3.0);
        if dist_h <= capture {
            self.mode = FlightMode::Land;
            self.hold_pos = [0.0, 0.0, state.pos_ned[2]];
            self.land_timer = 0.0;
            self.vz_integral = 0.0;
            self.fw_alt_int = 0.0;
            return self.mr_land_control(state, telemetry, dt);
        }
        let target: Vec3 = [0.0, 0.0, -self.rtl_alt_rel];
        self.mc.update_auto(
            state,
            telemetry,
            dt,
            self.armed,
            &[state.pos_ned, target, target],
            capture,
            false,
            self.hold_yaw,
            None,
            self.mr_cruise_speed(),
        )
    }

    /// Advance to the next mission item, publishing `MISSION_ITEM_REACHED`
    /// and `MISSION_CURRENT`. Completes the mission into LOITER at the end.
    pub(super) fn advance_mission(&mut self, state: &VehicleState) {
        if self.mission_seq < self.mission.len() {
            self.outbox
                .push(mission_item_reached_message(self.mission_seq as u16));
        }
        self.mission_seq += 1;
        self.mission_item_time = self.time;
        if self.mission_seq >= self.mission.len() {
            self.mode = FlightMode::Loiter;
            self.hold_pos = state.pos_ned;
            self.hold_yaw = state.heading_rad();
            self.vz_integral = 0.0;
            self.fw_alt_int = 0.0;
            self.status_text(MavSeverity::MAV_SEVERITY_INFO, "Mission complete");
        } else {
            self.outbox
                .push(mission_current_message(self.mission_seq as u16));
        }
    }

    pub(super) fn loiter_duration(item: &MissionItem, turns_seconds_per_turn: f64) -> f64 {
        match item.command {
            MavCmd::MAV_CMD_NAV_LOITER_TIME => (item.param1 as f64).max(0.0),
            MavCmd::MAV_CMD_NAV_LOITER_TURNS => {
                (item.param1 as f64).abs().max(1.0) * turns_seconds_per_turn
            }
            _ => 0.0,
        }
    }

    /// Waypoint triple `[prev, current, next]` for PositionSmoothing: the
    /// previous/next mission targets (or the current target at the ends).
    fn mission_waypoints(&self, target: Vec3) -> [Vec3; 3] {
        let prev = if self.mission_seq > 0 {
            let p = &self.mission[self.mission_seq - 1];
            if p.has_target {
                p.target_ned
            } else {
                target
            }
        } else {
            target
        };
        let next = match self.mission.get(self.mission_seq + 1) {
            Some(n) if n.has_target => n.target_ned,
            _ => target,
        };
        [prev, target, next]
    }

    fn mr_auto_control(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        dt: f64,
    ) -> ActuatorCommand {
        for _ in 0..MAX_IMMEDIATE_SKIPS {
            if self.mission_seq >= self.mission.len() {
                self.mode = FlightMode::Loiter;
                self.hold_pos = state.pos_ned;
                self.vz_integral = 0.0;
                self.fw_alt_int = 0.0;
                let t = PosTarget::hold(self.hold_pos, self.hold_yaw);
                return self.mr_pos_control(state, telemetry, &t, dt);
            }
            let item = self.mission[self.mission_seq].clone();
            match item.command {
                MavCmd::MAV_CMD_NAV_TAKEOFF => {
                    let alt = if item.has_target {
                        (-item.target_ned[2]).max(1.0)
                    } else {
                        15.0
                    };
                    if !state.on_ground && state.altitude_rel_m() >= alt - self.cfg.nav_mc_alt_rad {
                        self.hold_pos = [state.pos_ned[0], state.pos_ned[1], -alt];
                        self.advance_mission(state);
                        continue;
                    }
                    let target: Vec3 = [self.hold_pos[0], self.hold_pos[1], -alt];
                    let prev: Vec3 = [target[0], target[1], state.pos_ned[2]];
                    return self.mc.update_auto(
                        state,
                        telemetry,
                        dt,
                        self.armed,
                        &[prev, target, target],
                        0.5,
                        true,
                        self.hold_yaw,
                        None,
                        self.mr_cruise_speed(),
                    );
                }
                MavCmd::MAV_CMD_NAV_WAYPOINT => {
                    if !item.has_target {
                        self.advance_mission(state);
                        continue;
                    }
                    let radius = if item.param2.is_finite() && item.param2 > 0.1 {
                        item.param2 as f64
                    } else {
                        self.cfg.nav_acc_rad
                    };
                    let target = item.target_ned;
                    let dh = ((state.pos_ned[0] - target[0]).powi(2)
                        + (state.pos_ned[1] - target[1]).powi(2))
                        .sqrt();
                    let dz = (state.pos_ned[2] - target[2]).abs();
                    if dh <= radius && dz <= radius.max(2.0) {
                        self.advance_mission(state);
                        continue;
                    }
                    let waypoints = self.mission_waypoints(target);
                    return self.mc.update_auto(
                        state,
                        telemetry,
                        dt,
                        self.armed,
                        &waypoints,
                        radius,
                        false,
                        self.hold_yaw,
                        None,
                        self.mr_cruise_speed(),
                    );
                }
                MavCmd::MAV_CMD_NAV_LOITER_UNLIM => {
                    let target = if item.has_target {
                        item.target_ned
                    } else {
                        self.hold_pos
                    };
                    let waypoints = self.mission_waypoints(target);
                    return self.mc.update_auto(
                        state,
                        telemetry,
                        dt,
                        self.armed,
                        &waypoints,
                        0.5,
                        false,
                        self.hold_yaw,
                        None,
                        self.mr_cruise_speed(),
                    );
                }
                MavCmd::MAV_CMD_NAV_LOITER_TIME | MavCmd::MAV_CMD_NAV_LOITER_TURNS => {
                    let duration = Self::loiter_duration(&item, 18.0);
                    if self.time - self.mission_item_time >= duration {
                        self.advance_mission(state);
                        continue;
                    }
                    let target = if item.has_target {
                        item.target_ned
                    } else {
                        self.hold_pos
                    };
                    let waypoints = self.mission_waypoints(target);
                    return self.mc.update_auto(
                        state,
                        telemetry,
                        dt,
                        self.armed,
                        &waypoints,
                        0.5,
                        false,
                        self.hold_yaw,
                        None,
                        self.mr_cruise_speed(),
                    );
                }
                MavCmd::MAV_CMD_NAV_LOITER_TO_ALT => {
                    if item.has_target {
                        let alt = -item.target_ned[2];
                        if (state.altitude_rel_m() - alt).abs() < 1.0 {
                            self.advance_mission(state);
                            continue;
                        }
                        let target = item.target_ned;
                        let waypoints = self.mission_waypoints(target);
                        return self.mc.update_auto(
                            state,
                            telemetry,
                            dt,
                            self.armed,
                            &waypoints,
                            0.5,
                            false,
                            self.hold_yaw,
                            None,
                            self.mr_cruise_speed(),
                        );
                    }
                    self.advance_mission(state);
                    continue;
                }
                MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH => {
                    self.start_rtl(state);
                    return self.mr_rtl_control(state, telemetry, dt);
                }
                MavCmd::MAV_CMD_NAV_LAND => {
                    let xy = if item.has_target
                        && item.target_ned[0].hypot(item.target_ned[1]) < 1.0e5
                    {
                        Some([item.target_ned[0], item.target_ned[1]])
                    } else {
                        None
                    };
                    self.start_land(state, xy);
                    return self.mr_land_control(state, telemetry, dt);
                }
                MavCmd::MAV_CMD_DO_CHANGE_SPEED => {
                    self.apply_change_speed(item.param1 as f64, item.param2 as f64);
                    self.advance_mission(state);
                    continue;
                }
                _ => {
                    let seq = self.mission_seq;
                    self.status_text(
                        MavSeverity::MAV_SEVERITY_WARNING,
                        &format!("Skipping unsupported mission item at seq {seq}"),
                    );
                    self.advance_mission(state);
                    continue;
                }
            }
        }
        let t = PosTarget::hold(self.hold_pos, self.hold_yaw);
        self.mr_pos_control(state, telemetry, &t, dt)
    }

    /// Position/velocity setpoint -> PX4 PositionControl stack.
    fn mr_pos_control(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        target: &PosTarget,
        dt: f64,
    ) -> ActuatorCommand {
        let yaw = target.yaw.unwrap_or(self.hold_yaw);
        self.mc.update_position_target(
            state,
            telemetry,
            target,
            yaw,
            target.yaw_rate,
            dt,
            self.armed,
            self.speed_override,
        )
    }

    /// Attitude/rate setpoint -> PX4 AttitudeControl + RateControl stack.
    fn mr_attitude_control(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        target: &AttTarget,
        dt: f64,
    ) -> ActuatorCommand {
        self.mc
            .update_attitude_target(state, telemetry, target, self.armed, dt)
    }
}

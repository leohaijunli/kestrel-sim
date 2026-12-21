//! Fixed-wing control laws for [`super::DirectAutopilot`] (Direct mode).
//!
//! Split out of the original single-file `autopilot.rs`: bank-to-turn
//! lateral guidance, pitch-for-altitude longitudinal guidance, and the
//! AUTO/TAKEOFF/LAND/RTL/LOITER state machine for `FdmKind::FixedWing`
//! vehicles. The MAVLink message handling, mission upload protocol, and the
//! `update()` dispatcher that calls into [`DirectAutopilot::update_fw`] all
//! still live in `super` (`mod.rs`).

use mavlink::dialects::ardupilotmega::*;

use crate::fdm::{ActuatorCommand, FdmTelemetry, VehicleState};
use crate::math::*;

use super::{
    AttTarget, DirectAutopilot, FlightMode, GuidedTarget, MissionItem, PosTarget,
    MAX_IMMEDIATE_SKIPS,
};

#[derive(Clone, Debug)]
enum FwNav {
    FlyTo {
        target_h: [f64; 2],
        alt_rel: f64,
        yaw_override: Option<f64>,
    },
    Orbit {
        center_h: [f64; 2],
        radius: f64,
        right: bool,
        alt_rel: f64,
    },
    HeadingAlt {
        heading: f64,
        alt_rel: f64,
        speed: f64,
    },
}

impl DirectAutopilot {
    fn fw_cruise_speed(&self) -> f64 {
        self.speed_override
            .unwrap_or(self.cfg.fw_cruise_airspeed_mps)
    }

    pub(super) fn update_fw(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        dt: f64,
    ) -> ActuatorCommand {
        match self.mode {
            FlightMode::Guided => match self.guided.clone() {
                GuidedTarget::Attitude(t) => self.fw_attitude_control(state, telemetry, &t),
                GuidedTarget::Position(t) => {
                    if let Some(yaw) = t.yaw {
                        self.hold_yaw = wrap_pi(yaw);
                    } else if let Some(rate) = t.yaw_rate {
                        self.hold_yaw = wrap_pi(self.hold_yaw + rate * dt);
                    }
                    self.fw_pos_target(state, telemetry, &t, dt)
                }
                GuidedTarget::None => self.fw_orbit(
                    state,
                    telemetry,
                    [self.hold_pos[0], self.hold_pos[1]],
                    self.cfg.fw_loiter_radius_m,
                    self.cfg.fw_loiter_right,
                    -self.hold_pos[2],
                    dt,
                ),
            },
            FlightMode::Loiter => self.fw_orbit(
                state,
                telemetry,
                [self.hold_pos[0], self.hold_pos[1]],
                self.cfg.fw_loiter_radius_m,
                self.cfg.fw_loiter_right,
                -self.hold_pos[2],
                dt,
            ),
            FlightMode::Takeoff => self.fw_takeoff_control(state, telemetry, dt),
            FlightMode::Land => self.fw_land_control(state, telemetry, dt),
            FlightMode::Rtl => self.fw_rtl_control(state, telemetry, dt),
            FlightMode::Auto => self.fw_auto_control(state, telemetry, dt),
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn fw_orbit(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        center_h: [f64; 2],
        radius: f64,
        right: bool,
        alt_rel: f64,
        dt: f64,
    ) -> ActuatorCommand {
        let nav = FwNav::Orbit {
            center_h,
            radius,
            right,
            alt_rel,
        };
        self.fw_nav(state, telemetry, &nav, dt)
    }

    /// Altitude error -> desired climb rate -> pitch command.
    ///
    /// Uses a flight-path-angle feed-forward (`gamma = climb / airspeed`)
    /// plus a small bank compensation so a level turn does not need a
    /// permanent altitude error to hold its pitch attitude, then adds
    /// climb-rate error feedback.
    #[allow(clippy::too_many_arguments)]
    fn fw_alt_to_pitch(
        &mut self,
        alt_target: f64,
        alt_rel: f64,
        climb: f64,
        airspeed: f64,
        bank: f64,
        dt: f64,
        use_integral: bool,
    ) -> (f64, f64) {
        let c = self.cfg.clone();
        let alt_err = alt_target - alt_rel;
        let climb_des = clamp(
            c.fw_k_alt * alt_err,
            -c.fw_max_climb_rate_mps,
            c.fw_max_climb_rate_mps,
        );
        if use_integral {
            // Slow integral on altitude error removes steady-state altitude
            // offsets caused by airframe trim / inner-loop droop. Bounded so
            // it cannot wind up into an unrecoverable pitch demand.
            self.fw_alt_int = clamp(
                self.fw_alt_int + c.fw_k_alt_i * alt_err * dt,
                -c.fw_max_pitch_rad,
                c.fw_max_pitch_rad,
            );
        }
        let int_term = if use_integral { self.fw_alt_int } else { 0.0 };
        let v = airspeed.max(c.fw_min_airspeed);
        let gamma = (climb_des / v).clamp(-0.35, 0.35).asin();
        let bank_comp = ((1.0 / bank.cos().max(0.5)) - 1.0) * 0.25;
        let pitch_ff = c.fw_pitch_trim_rad + gamma + bank_comp + int_term;
        let pitch_des = clamp(
            pitch_ff + c.fw_k_vz * (climb_des - climb),
            -c.fw_max_pitch_rad,
            c.fw_max_pitch_rad,
        );
        (pitch_des, climb_des)
    }

    /// Airspeed error plus climb/bank feed-forward -> throttle command.
    fn fw_speed_to_throttle(
        &self,
        speed_cmd: f64,
        airspeed: f64,
        climb_des: f64,
        bank: f64,
    ) -> f64 {
        let c = &self.cfg;
        if let Some(th) = self.throttle_override {
            return th;
        }
        let turn_drag = 0.5 * ((1.0 / bank.cos().max(0.5)) - 1.0);
        clamp(
            c.fw_cruise_throttle
                + c.fw_k_airspeed * (speed_cmd - airspeed)
                + c.fw_k_climb_throttle * (climb_des.max(0.0) + 6.0 * turn_drag),
            0.0,
            1.0,
        )
    }

    /// Inner-loop attitude controller. `r_des_override` replaces the
    /// coordinated-turn yaw-rate feed-forward when `Some`.
    fn fw_actuate(
        &self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        bank_des: f64,
        pitch_des: f64,
        throttle: f64,
        r_des_override: Option<f64>,
    ) -> ActuatorCommand {
        let c = &self.cfg;
        let (roll, pitch, _yaw) = quat_to_euler(state.quat);
        let (p, q, r) = (
            state.omega_body[0],
            state.omega_body[1],
            state.omega_body[2],
        );
        // Aileron: bank angle -> roll-rate command -> aileron.
        let p_des = c.fw_k_roll_att * (bank_des - roll);
        let aileron = clamp(c.fw_k_roll_rate * (p_des - p), -1.0, 1.0);
        // Elevator: pitch angle -> pitch-rate command -> elevator
        // (JSBSim: positive elevator = nose down).
        let q_des = c.fw_k_pitch_att * (pitch_des - pitch);
        let elevator = clamp(c.fw_k_pitch_rate * (q - q_des), -1.0, 1.0);
        // Rudder: coordinate turns (r_des = g*tan(bank)/V).
        // (JSBSim: positive rudder = nose left, positive r = yaw right.)
        let r_des = match r_des_override {
            Some(v) => v,
            None => {
                let v = telemetry.airspeed_mps.max(c.fw_min_airspeed);
                GRAVITY * bank_des.tan() / v
            }
        };
        let rudder = clamp(-c.fw_k_yaw_rate * (r_des - r), -1.0, 1.0);
        ActuatorCommand::from_channels([clamp(throttle, 0.0, 1.0), aileron, elevator, rudder])
    }

    /// Guidance layer: lateral heading/bank, altitude/pitch, airspeed/throttle
    /// and stall protection, then the inner-loop controller.
    fn fw_nav(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        nav: &FwNav,
        dt: f64,
    ) -> ActuatorCommand {
        let c = self.cfg.clone();
        // Non-takeoff guidance must never roll along the ground: if the
        // aircraft is on the ground (e.g. after a touch-down in RTL/LAND),
        // cut power and hold the wings level instead of taxiing.
        if state.on_ground {
            self.fw_alt_int = 0.0;
            return self.fw_actuate(state, telemetry, 0.0, 0.0, 0.0, None);
        }
        let (_, _, yaw) = quat_to_euler(state.quat);
        let pos = state.pos_ned;
        let alt_rel = state.altitude_rel_m();
        let climb = state.climb_rate_mps();
        let (bank_des, alt_target, nav_speed) = match nav {
            FwNav::FlyTo {
                target_h,
                alt_rel: alt,
                yaw_override,
            } => {
                let dx = target_h[0] - pos[0];
                let dy = target_h[1] - pos[1];
                let dist = dx.hypot(dy);
                let hdg_des = match yaw_override {
                    Some(y) if dist < 25.0 => *y,
                    _ => dy.atan2(dx),
                };
                let bank = clamp(
                    c.fw_k_heading * wrap_pi(hdg_des - yaw),
                    -c.fw_max_bank_rad,
                    c.fw_max_bank_rad,
                );
                (bank, *alt, self.fw_cruise_speed())
            }
            FwNav::Orbit {
                center_h,
                radius,
                right,
                alt_rel: alt,
            } => {
                let dx = pos[0] - center_h[0];
                let dy = pos[1] - center_h[1];
                let dist = dx.hypot(dy).max(1e-3);
                let (ex, ey) = (dx / dist, dy / dist);
                let r = radius.max(1.0);
                let k = 0.5 / r.max(10.0);
                let sign = if *right { 1.0 } else { -1.0 };
                let radial = -k * (dist - r);
                let mut tx = -sign * ey + radial * ex;
                let mut ty = sign * ex + radial * ey;
                let tn = tx.hypot(ty);
                if tn < 1e-6 {
                    tx = 1.0;
                    ty = 0.0;
                } else {
                    tx /= tn;
                    ty /= tn;
                }
                let hdg_des = ty.atan2(tx);
                let bank = clamp(
                    c.fw_k_heading * wrap_pi(hdg_des - yaw),
                    -c.fw_max_bank_rad,
                    c.fw_max_bank_rad,
                );
                (bank, *alt, self.fw_cruise_speed())
            }
            FwNav::HeadingAlt {
                heading,
                alt_rel: alt,
                speed,
            } => {
                let bank = clamp(
                    c.fw_k_heading * wrap_pi(*heading - yaw),
                    -c.fw_max_bank_rad,
                    c.fw_max_bank_rad,
                );
                (bank, *alt, *speed)
            }
        };
        let speed_cmd = self.speed_override.unwrap_or(nav_speed);
        // Reduce the bank limit when slow so turns do not eat the stall margin.
        let slow = (telemetry.airspeed_mps - c.fw_min_airspeed * 1.15)
            / (c.fw_cruise_airspeed_mps - c.fw_min_airspeed * 1.15).max(1.0);
        let bank_limit = c.fw_max_bank_rad * slow.clamp(0.35, 1.0);
        let mut bank = clamp(bank_des, -bank_limit, bank_limit);
        let (mut pitch_des, climb_des) = self.fw_alt_to_pitch(
            alt_target,
            alt_rel,
            climb,
            telemetry.airspeed_mps,
            bank,
            dt,
            true,
        );
        let mut throttle =
            self.fw_speed_to_throttle(speed_cmd, telemetry.airspeed_mps.max(0.0), climb_des, bank);
        if telemetry.airspeed_mps < c.fw_min_airspeed {
            // Stall protection: full power, nose down, wings level.
            throttle = 1.0;
            pitch_des = pitch_des.min(-0.12);
            bank = clamp(bank, -0.35, 0.35);
        }
        self.fw_actuate(state, telemetry, bank, pitch_des, throttle, None)
    }

    fn fw_attitude_control(
        &self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        target: &AttTarget,
    ) -> ActuatorCommand {
        let c = &self.cfg;
        let throttle = if target.ignore_thrust {
            self.throttle_override.unwrap_or(c.fw_cruise_throttle)
        } else {
            clamp(target.thrust, 0.0, 1.0)
        };
        if target.ignore_attitude {
            // Direct body-rate mode.
            let p_des = if target.ignore_rates[0] {
                0.0
            } else {
                target.rates[0]
            };
            let q_des = if target.ignore_rates[1] {
                0.0
            } else {
                target.rates[1]
            };
            let r_des = if target.ignore_rates[2] {
                0.0
            } else {
                target.rates[2]
            };
            let aileron = clamp(c.fw_k_roll_rate * (p_des - state.omega_body[0]), -1.0, 1.0);
            let elevator = clamp(c.fw_k_pitch_rate * (q_des - state.omega_body[1]), -1.0, 1.0);
            let rudder = clamp(-c.fw_k_yaw_rate * (r_des - state.omega_body[2]), -1.0, 1.0);
            return ActuatorCommand::from_channels([throttle, aileron, elevator, rudder]);
        }
        let (roll_des, pitch_des, yaw_des) = quat_to_euler(quat_normalize(target.quat));
        let (_, _, yaw) = quat_to_euler(state.quat);
        let bank_cmd = clamp(roll_des, -c.fw_max_bank_rad, c.fw_max_bank_rad);
        let pitch_cmd = clamp(pitch_des, -c.fw_max_pitch_rad, c.fw_max_pitch_rad);
        let r_des = clamp(c.fw_k_heading * wrap_pi(yaw_des - yaw), -0.7, 0.7);
        self.fw_actuate(state, telemetry, bank_cmd, pitch_cmd, throttle, Some(r_des))
    }

    fn fw_pos_target(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        t: &PosTarget,
        dt: f64,
    ) -> ActuatorCommand {
        let c = self.cfg.clone();
        let pos = state.pos_ned;
        let alt_now = -pos[2];
        let alt_target = if t.use_pos[2] {
            -t.pos[2]
        } else if t.use_vel[2] {
            alt_now + clamp(t.vel[2] * 10.0, -50.0, 50.0)
        } else {
            alt_now
        };
        let has_h_pos = t.use_pos[0] && t.use_pos[1];
        let has_h_vel = t.use_vel[0] && t.use_vel[1];
        let speed = self.fw_cruise_speed();
        let nav = if has_h_pos {
            let dist = (t.pos[0] - pos[0]).hypot(t.pos[1] - pos[1]);
            if let Some(yaw) = t.yaw {
                FwNav::FlyTo {
                    target_h: [t.pos[0], t.pos[1]],
                    alt_rel: alt_target,
                    yaw_override: Some(yaw),
                }
            } else if dist > c.fw_loiter_radius_m {
                FwNav::FlyTo {
                    target_h: [t.pos[0], t.pos[1]],
                    alt_rel: alt_target,
                    yaw_override: None,
                }
            } else {
                FwNav::Orbit {
                    center_h: [t.pos[0], t.pos[1]],
                    radius: c.fw_loiter_radius_m,
                    right: c.fw_loiter_right,
                    alt_rel: alt_target,
                }
            }
        } else if has_h_vel && t.vel[0].hypot(t.vel[1]) > 0.5 {
            FwNav::HeadingAlt {
                heading: t.vel[1].atan2(t.vel[0]),
                alt_rel: alt_target,
                speed: clamp(t.vel[0].hypot(t.vel[1]), c.fw_min_airspeed, 80.0),
            }
        } else if let Some(yaw) = t.yaw {
            FwNav::HeadingAlt {
                heading: yaw,
                alt_rel: alt_target,
                speed,
            }
        } else {
            FwNav::Orbit {
                center_h: [pos[0], pos[1]],
                radius: c.fw_loiter_radius_m,
                right: c.fw_loiter_right,
                alt_rel: alt_target,
            }
        };
        self.fw_nav(state, telemetry, &nav, dt)
    }

    /// Fixed-wing takeoff: full throttle ground roll, rotate above 1.1x
    /// minimum airspeed, then climb to `alt_target` while holding heading.
    fn fw_takeoff_actuate(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        alt_target: f64,
        dt: f64,
    ) -> ActuatorCommand {
        let c = self.cfg.clone();
        let (_, _, yaw) = quat_to_euler(state.quat);
        let bank_cmd = clamp(c.fw_k_heading * wrap_pi(self.hold_yaw - yaw), -0.3, 0.3);
        let pitch_cmd = if state.on_ground {
            if telemetry.airspeed_mps > c.fw_min_airspeed * 1.1 {
                0.12
            } else {
                0.0
            }
        } else {
            self.fw_alt_to_pitch(
                alt_target,
                state.altitude_rel_m(),
                state.climb_rate_mps(),
                telemetry.airspeed_mps,
                bank_cmd,
                dt,
                false,
            )
            .0
        };
        // Keep full power until the takeoff target altitude is captured. The
        // autopilot hands off to loiter within 1 m of the target, where the
        // cruise controller bleeds off any excess speed.
        let throttle = 1.0;
        self.fw_actuate(state, telemetry, bank_cmd, pitch_cmd, throttle, None)
    }

    fn fw_takeoff_control(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        dt: f64,
    ) -> ActuatorCommand {
        let cfg = self.cfg.clone();
        let c = &cfg;
        let alt = self.takeoff_alt_rel;
        if !state.on_ground && state.altitude_rel_m() >= alt - 1.0 {
            self.mode = FlightMode::Loiter;
            self.fw_alt_int = 0.0;
            self.hold_pos = [state.pos_ned[0], state.pos_ned[1], -alt];
            self.status_text(MavSeverity::MAV_SEVERITY_INFO, "Takeoff complete");
            return self.fw_orbit(
                state,
                telemetry,
                [state.pos_ned[0], state.pos_ned[1]],
                c.fw_loiter_radius_m,
                c.fw_loiter_right,
                alt,
                dt,
            );
        }
        self.fw_takeoff_actuate(state, telemetry, alt, dt)
    }

    fn fw_land_control(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        dt: f64,
    ) -> ActuatorCommand {
        let cfg = self.cfg.clone();
        let c = &cfg;
        if state.on_ground {
            self.land_timer += dt;
            if self.land_timer >= 1.0 && telemetry.airspeed_mps < 3.0 {
                self.armed = false;
                self.mode = FlightMode::Loiter;
                self.land_timer = 0.0;
                self.status_text(MavSeverity::MAV_SEVERITY_INFO, "Landed, disarmed");
            }
            // Idle, wings level on the ground.
            return self.fw_actuate(state, telemetry, 0.0, 0.0, 0.0, None);
        }
        self.land_timer = 0.0;
        let (_, _, yaw) = quat_to_euler(state.quat);
        let bank_cmd = clamp(
            c.fw_k_heading * wrap_pi(self.hold_yaw - yaw),
            -c.fw_max_bank_rad * 0.5,
            c.fw_max_bank_rad * 0.5,
        );
        let airspeed = telemetry.airspeed_mps;
        let (pitch_cmd, throttle) = if airspeed < c.fw_min_airspeed * 1.05 {
            (-0.15, 0.35)
        } else {
            (-0.04, 0.0)
        };
        self.fw_actuate(state, telemetry, bank_cmd, pitch_cmd, throttle, None)
    }

    fn fw_rtl_control(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        dt: f64,
    ) -> ActuatorCommand {
        let c = self.cfg.clone();
        let dist = state.pos_ned[0].hypot(state.pos_ned[1]);
        let alt = self.rtl_alt_rel;
        if dist > c.fw_loiter_radius_m {
            let nav = FwNav::FlyTo {
                target_h: [0.0, 0.0],
                alt_rel: alt,
                yaw_override: None,
            };
            self.fw_nav(state, telemetry, &nav, dt)
        } else {
            self.fw_orbit(
                state,
                telemetry,
                [0.0, 0.0],
                c.fw_loiter_radius_m,
                c.fw_loiter_right,
                alt,
                dt,
            )
        }
    }

    fn orbit_center_from_item(item: &MissionItem, state: &VehicleState) -> [f64; 2] {
        if item.has_target && item.target_ned[0].hypot(item.target_ned[1]) < 1.0e5 {
            [item.target_ned[0], item.target_ned[1]]
        } else {
            [state.pos_ned[0], state.pos_ned[1]]
        }
    }

    fn item_alt_rel(item: &MissionItem, state: &VehicleState) -> f64 {
        if item.has_target {
            let alt = -item.target_ned[2];
            if alt.is_finite() && alt > 2.0 {
                return alt;
            }
        }
        state.altitude_rel_m().max(10.0)
    }

    fn fw_auto_control(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        dt: f64,
    ) -> ActuatorCommand {
        let cfg = self.cfg.clone();
        let c = &cfg;
        for _ in 0..MAX_IMMEDIATE_SKIPS {
            if self.mission_seq >= self.mission.len() {
                self.mode = FlightMode::Loiter;
                self.hold_pos = state.pos_ned;
                let alt = state.altitude_rel_m().max(10.0);
                return self.fw_orbit(
                    state,
                    telemetry,
                    [state.pos_ned[0], state.pos_ned[1]],
                    c.fw_loiter_radius_m,
                    c.fw_loiter_right,
                    alt,
                    dt,
                );
            }
            let item = self.mission[self.mission_seq].clone();
            match item.command {
                MavCmd::MAV_CMD_NAV_TAKEOFF => {
                    let alt = if item.has_target {
                        (-item.target_ned[2]).max(1.0)
                    } else {
                        15.0
                    };
                    if !state.on_ground && state.altitude_rel_m() >= alt - 1.0 {
                        self.hold_pos = [state.pos_ned[0], state.pos_ned[1], -alt];
                        self.advance_mission(state);
                        continue;
                    }
                    return self.fw_takeoff_actuate(state, telemetry, alt, dt);
                }
                MavCmd::MAV_CMD_NAV_WAYPOINT => {
                    if !item.has_target {
                        self.advance_mission(state);
                        continue;
                    }
                    let radius = if item.param2.is_finite() && item.param2 > 0.5 {
                        item.param2 as f64
                    } else {
                        c.fw_wp_accept_radius
                    };
                    let dist = (state.pos_ned[0] - item.target_ned[0])
                        .hypot(state.pos_ned[1] - item.target_ned[1]);
                    if dist <= radius {
                        self.advance_mission(state);
                        continue;
                    }
                    let nav = FwNav::FlyTo {
                        target_h: [item.target_ned[0], item.target_ned[1]],
                        alt_rel: Self::item_alt_rel(&item, state),
                        yaw_override: None,
                    };
                    return self.fw_nav(state, telemetry, &nav, dt);
                }
                MavCmd::MAV_CMD_NAV_LOITER_UNLIM => {
                    let center = Self::orbit_center_from_item(&item, state);
                    let radius = if item.param3.is_finite() && item.param3 > 0.0 {
                        item.param3 as f64
                    } else {
                        c.fw_loiter_radius_m
                    };
                    return self.fw_orbit(
                        state,
                        telemetry,
                        center,
                        radius,
                        c.fw_loiter_right,
                        Self::item_alt_rel(&item, state),
                        dt,
                    );
                }
                MavCmd::MAV_CMD_NAV_LOITER_TIME | MavCmd::MAV_CMD_NAV_LOITER_TURNS => {
                    let center = Self::orbit_center_from_item(&item, state);
                    let radius = if item.param3.is_finite() && item.param3 > 0.0 {
                        item.param3 as f64
                    } else {
                        c.fw_loiter_radius_m
                    };
                    let speed = self.fw_cruise_speed().max(c.fw_min_airspeed);
                    let seconds_per_turn = std::f64::consts::TAU * radius.max(1.0) / speed;
                    let duration = Self::loiter_duration(&item, seconds_per_turn);
                    if self.time - self.mission_item_time >= duration {
                        self.advance_mission(state);
                        continue;
                    }
                    return self.fw_orbit(
                        state,
                        telemetry,
                        center,
                        radius,
                        c.fw_loiter_right,
                        Self::item_alt_rel(&item, state),
                        dt,
                    );
                }
                MavCmd::MAV_CMD_NAV_LOITER_TO_ALT => {
                    let center = Self::orbit_center_from_item(&item, state);
                    let radius = if item.param3.is_finite() && item.param3 > 0.0 {
                        item.param3 as f64
                    } else {
                        c.fw_loiter_radius_m
                    };
                    let alt = Self::item_alt_rel(&item, state);
                    if (state.altitude_rel_m() - alt).abs() < 1.0 {
                        self.advance_mission(state);
                        continue;
                    }
                    return self.fw_orbit(
                        state,
                        telemetry,
                        center,
                        radius,
                        c.fw_loiter_right,
                        alt,
                        dt,
                    );
                }
                MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH => {
                    self.start_rtl(state);
                    return self.fw_rtl_control(state, telemetry, dt);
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
                    return self.fw_land_control(state, telemetry, dt);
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
        let alt = state.altitude_rel_m().max(10.0);
        self.fw_orbit(
            state,
            telemetry,
            [state.pos_ned[0], state.pos_ned[1]],
            c.fw_loiter_radius_m,
            c.fw_loiter_right,
            alt,
            dt,
        )
    }
}

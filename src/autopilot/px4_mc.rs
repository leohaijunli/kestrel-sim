//! PX4-style multirotor control stack for [`super::DirectAutopilot`].
//!
//! Structure and parameters are ported from PX4-Autopilot v1.18.0:
//!
//! * **Rate control** (`RateControl`): `src/lib/rate_control/rate_control.cpp`,
//!   with `MC_ROLLRATE_*` / `MC_PITCHRATE_*` / `MC_YAWRATE_*` defaults and
//!   `MC_YAW_TQ_CUTOFF` low-pass on the yaw torque.
//! * **Attitude control** (`AttitudeControl`):
//!   `src/modules/mc_att_control/AttitudeControl/AttitudeControl.cpp`,
//!   including the quaternion error attitude law, yaw-weight prioritisation,
//!   rate limits (`MC_ROLLRATE_MAX`, ...), and the critically damped
//!   second-order attitude reference model (`MC_REF_W_N`, `MC_REF_FF`).
//! * **Position control** (`PositionControl`):
//!   `src/modules/mc_pos_control/PositionControl/PositionControl.cpp` and
//!   `ControlMath.cpp`, with `MPC_*` gains/limits, tilt limiting, thrust
//!   prioritisation, and tracking anti-windup.
//! * **Control allocation** (`ControlAllocation`): effectiveness matrix for
//!   the quad-X rotor layout from `ROMFS/.../airframes/4001_quad_x`, the
//!   normalised pseudo-inverse mixer, and sequential desaturation
//!   (`MC_AIRMODE`, default 0).
//! * **Takeoff ramp** (`TakeoffHandling`): `src/modules/mc_pos_control/Takeoff/`.
//! * **Trajectory smoothing** (`VelocitySmoothing` / `PositionSmoothing`):
//!   jerk-limited setpoint generation from `src/lib/motion_planning/` so
//!   waypoint legs are flown with continuous acceleration and jerk.
//!
//! All defaults mirror PX4 v1.18.0 parameter defaults (with the KestrelSim
//! F450 hover throttle 0.413 substituted for `MPC_THR_HOVER` in
//! [`AutopilotConfig`] defaults so the stock JSBSim model hovers level).

use std::f64::consts::PI;

use crate::fdm::{ActuatorCommand, FdmTelemetry, VehicleState};
use crate::math::*;

use super::{AttTarget, PosTarget};

// ---------------------------------------------------------------------------
// PX4-style parameter block (defaults from PX4 v1.18.0)
// ---------------------------------------------------------------------------

/// PX4 `MPC_*`, `MC_*` and `COM_SPOOLUP_TIME` tuning for the F450.
#[derive(Clone, Debug)]
pub struct Px4MultirotorParams {
    // PositionControl gains
    pub mpc_xy_p: f64,
    pub mpc_z_p: f64,
    pub mpc_xy_vel_p_acc: f64,
    pub mpc_z_vel_p_acc: f64,
    pub mpc_xy_vel_i_acc: f64,
    pub mpc_z_vel_i_acc: f64,
    pub mpc_xy_vel_d_acc: f64,
    pub mpc_z_vel_d_acc: f64,
    // PositionControl limits
    pub mpc_xy_vel_max: f64,
    pub mpc_z_vel_max_up: f64,
    pub mpc_z_vel_max_dn: f64,
    pub mpc_tiltmax_air_rad: f64,
    pub mpc_tiltmax_lnd_rad: f64,
    pub mpc_thr_min: f64,
    pub mpc_thr_max: f64,
    pub mpc_thr_xy_marg: f64,
    pub mpc_acc_decouple: bool,
    pub mpc_thr_hover: f64,
    // Position / takeoff / landing timing
    pub mpc_xy_cruise: f64,
    pub mpc_z_v_auto_up: f64,
    pub mpc_z_v_auto_dn: f64,
    pub mpc_acc_hor: f64,
    pub mpc_acc_up_max: f64,
    pub mpc_acc_down_max: f64,
    pub mpc_jerk_auto: f64,
    pub mpc_xy_traj_p: f64,
    pub mpc_xy_err_max: f64,
    pub mpc_z_err_max: f64,
    pub mpc_tko_ramp_t: f64,
    pub mpc_tko_speed: f64,
    pub mpc_land_alt1: f64,
    pub mpc_land_alt2: f64,
    pub mpc_land_speed: f64,
    pub com_spoolup_time: f64,
    pub nav_mc_alt_rad: f64,
    pub nav_acc_rad: f64,
    // Attitude loop
    pub mc_roll_p: f64,
    pub mc_pitch_p: f64,
    pub mc_yaw_p: f64,
    pub mc_yaw_weight: f64,
    pub mc_rollrate_max: f64,
    pub mc_pitchrate_max: f64,
    pub mc_yawrate_max: f64,
    pub mc_ref_w_n: f64,
    pub mc_ref_ff: f64,
    pub mc_ref_ff_max: f64,
    // Rate loop (parallel form: output = K * (P*e + I*int - D*ang_accel))
    pub mc_rollrate_p: f64,
    pub mc_rollrate_i: f64,
    pub mc_rollrate_d: f64,
    pub mc_rollrate_k: f64,
    pub mc_pitchrate_p: f64,
    pub mc_pitchrate_i: f64,
    pub mc_pitchrate_d: f64,
    pub mc_pitchrate_k: f64,
    pub mc_yawrate_p: f64,
    pub mc_yawrate_i: f64,
    pub mc_yawrate_d: f64,
    pub mc_yawrate_k: f64,
    pub mc_rr_int_lim: f64,
    pub mc_pr_int_lim: f64,
    pub mc_yr_int_lim: f64,
    pub mc_yaw_tq_cutoff: f64,
    // Control allocation
    pub mc_airmode: u8,
    pub mc_slew_rate_s: f64, // CA_R*_SLEW: full-range slew time, seconds
}

impl Default for Px4MultirotorParams {
    fn default() -> Self {
        Self {
            mpc_xy_p: 0.95,
            mpc_z_p: 1.0,
            mpc_xy_vel_p_acc: 1.8,
            mpc_z_vel_p_acc: 4.0,
            mpc_xy_vel_i_acc: 0.4,
            mpc_z_vel_i_acc: 2.0,
            mpc_xy_vel_d_acc: 0.2,
            mpc_z_vel_d_acc: 0.0,
            mpc_xy_vel_max: 12.0,
            mpc_z_vel_max_up: 3.0,
            mpc_z_vel_max_dn: 1.5,
            mpc_tiltmax_air_rad: 45.0_f64.to_radians(),
            mpc_tiltmax_lnd_rad: 12.0_f64.to_radians(),
            mpc_thr_min: 0.12,
            mpc_thr_max: 1.0,
            mpc_thr_xy_marg: 0.3,
            mpc_acc_decouple: true,
            mpc_thr_hover: 0.413,
            mpc_xy_cruise: 5.0,
            mpc_z_v_auto_up: 3.0,
            mpc_z_v_auto_dn: 1.5,
            mpc_acc_hor: 3.0,
            mpc_acc_up_max: 4.0,
            mpc_acc_down_max: 3.0,
            mpc_jerk_auto: 4.0,
            mpc_xy_traj_p: 0.5,
            mpc_xy_err_max: 2.0,
            mpc_z_err_max: 1.0,
            mpc_tko_ramp_t: 3.0,
            mpc_tko_speed: 1.5,
            mpc_land_alt1: 10.0,
            mpc_land_alt2: 5.0,
            mpc_land_speed: 0.7,
            com_spoolup_time: 1.0,
            nav_mc_alt_rad: 0.8,
            nav_acc_rad: 10.0,
            mc_roll_p: 4.0,
            mc_pitch_p: 4.0,
            mc_yaw_p: 2.8,
            mc_yaw_weight: 0.4,
            mc_rollrate_max: 220.0_f64.to_radians(),
            mc_pitchrate_max: 220.0_f64.to_radians(),
            mc_yawrate_max: 200.0_f64.to_radians(),
            mc_ref_w_n: 50.0,
            mc_ref_ff: 0.0,
            mc_ref_ff_max: 100.0_f64.to_radians(),
            mc_rollrate_p: 0.15,
            mc_rollrate_i: 0.2,
            mc_rollrate_d: 0.003,
            mc_rollrate_k: 1.0,
            mc_pitchrate_p: 0.15,
            mc_pitchrate_i: 0.2,
            mc_pitchrate_d: 0.003,
            mc_pitchrate_k: 1.0,
            mc_yawrate_p: 0.2,
            mc_yawrate_i: 0.1,
            mc_yawrate_d: 0.0,
            mc_yawrate_k: 1.0,
            mc_rr_int_lim: 0.3,
            mc_pr_int_lim: 0.3,
            mc_yr_int_lim: 0.3,
            mc_yaw_tq_cutoff: 2.0,
            mc_airmode: 0,
            mc_slew_rate_s: 0.0,
        }
    }
}

impl Px4MultirotorParams {
    /// Build from the JSON-facing [`crate::config::AutopilotConfig`], which
    /// carries the same PX4 parameter names (angles in degrees there).
    pub(super) fn from_config(c: &crate::config::AutopilotConfig) -> Self {
        let d = Self::default();
        let deg = |v: f64, fallback: f64| {
            let v = if v.is_finite() && v > 0.0 { v } else { fallback };
            v.to_radians()
        };
        Self {
            mpc_xy_p: c.mpc_xy_p,
            mpc_z_p: c.mpc_z_p,
            mpc_xy_vel_p_acc: c.mpc_xy_vel_p_acc,
            mpc_z_vel_p_acc: c.mpc_z_vel_p_acc,
            mpc_xy_vel_i_acc: c.mpc_xy_vel_i_acc,
            mpc_z_vel_i_acc: c.mpc_z_vel_i_acc,
            mpc_xy_vel_d_acc: c.mpc_xy_vel_d_acc,
            mpc_z_vel_d_acc: c.mpc_z_vel_d_acc,
            mpc_xy_vel_max: c.mpc_xy_vel_max,
            mpc_z_vel_max_up: c.mpc_z_vel_max_up,
            mpc_z_vel_max_dn: c.mpc_z_vel_max_dn,
            mpc_tiltmax_air_rad: deg(c.mpc_tiltmax_air_deg, d.mpc_tiltmax_air_rad.to_degrees()),
            mpc_tiltmax_lnd_rad: deg(c.mpc_tiltmax_lnd_deg, d.mpc_tiltmax_lnd_rad.to_degrees()),
            mpc_thr_min: c.mpc_thr_min,
            mpc_thr_max: c.mpc_thr_max,
            mpc_thr_xy_marg: c.mpc_thr_xy_marg,
            mpc_acc_decouple: c.mpc_acc_decouple,
            mpc_thr_hover: c.mpc_thr_hover,
            mpc_xy_cruise: c.mpc_xy_cruise,
            mpc_z_v_auto_up: c.mpc_z_v_auto_up,
            mpc_z_v_auto_dn: c.mpc_z_v_auto_dn,
            mpc_acc_hor: c.mpc_acc_hor,
            mpc_acc_up_max: c.mpc_acc_up_max,
            mpc_acc_down_max: c.mpc_acc_down_max,
            mpc_jerk_auto: c.mpc_jerk_auto,
            mpc_xy_traj_p: c.mpc_xy_traj_p,
            mpc_xy_err_max: c.mpc_xy_err_max,
            mpc_z_err_max: c.mpc_z_err_max,
            mpc_tko_ramp_t: c.mpc_tko_ramp_t,
            mpc_tko_speed: c.mpc_tko_speed,
            mpc_land_alt1: c.mpc_land_alt1,
            mpc_land_alt2: c.mpc_land_alt2,
            mpc_land_speed: c.mpc_land_speed,
            com_spoolup_time: c.com_spoolup_time,
            nav_mc_alt_rad: c.nav_mc_alt_rad,
            nav_acc_rad: c.nav_acc_rad,
            mc_roll_p: c.mc_roll_p,
            mc_pitch_p: c.mc_pitch_p,
            mc_yaw_p: c.mc_yaw_p,
            mc_yaw_weight: c.mc_yaw_weight,
            mc_rollrate_max: deg(c.mc_rollrate_max_deg, d.mc_rollrate_max.to_degrees()),
            mc_pitchrate_max: deg(c.mc_pitchrate_max_deg, d.mc_pitchrate_max.to_degrees()),
            mc_yawrate_max: deg(c.mc_yawrate_max_deg, d.mc_yawrate_max.to_degrees()),
            mc_ref_w_n: c.mc_ref_w_n,
            mc_ref_ff: c.mc_ref_ff,
            mc_ref_ff_max: deg(c.mc_ref_ff_max_deg, d.mc_ref_ff_max.to_degrees()),
            mc_rollrate_p: c.mc_rollrate_p,
            mc_rollrate_i: c.mc_rollrate_i,
            mc_rollrate_d: c.mc_rollrate_d,
            mc_rollrate_k: c.mc_rollrate_k,
            mc_pitchrate_p: c.mc_pitchrate_p,
            mc_pitchrate_i: c.mc_pitchrate_i,
            mc_pitchrate_d: c.mc_pitchrate_d,
            mc_pitchrate_k: c.mc_pitchrate_k,
            mc_yawrate_p: c.mc_yawrate_p,
            mc_yawrate_i: c.mc_yawrate_i,
            mc_yawrate_d: c.mc_yawrate_d,
            mc_yawrate_k: c.mc_yawrate_k,
            mc_rr_int_lim: c.mc_rr_int_lim,
            mc_pr_int_lim: c.mc_pr_int_lim,
            mc_yr_int_lim: c.mc_yr_int_lim,
            mc_yaw_tq_cutoff: c.mc_yaw_tq_cutoff,
            mc_airmode: c.mc_airmode,
            mc_slew_rate_s: c.mc_slew_rate_s,
        }
    }
}

// ---------------------------------------------------------------------------
// Small numeric helpers
// ---------------------------------------------------------------------------

#[inline]
fn v2_sub(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    [a[0] - b[0], a[1] - b[1]]
}

#[inline]
fn v2_add(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    [a[0] + b[0], a[1] + b[1]]
}

#[inline]
fn v2_scale(a: [f64; 2], s: f64) -> [f64; 2] {
    [a[0] * s, a[1] * s]
}

#[inline]
fn v2_norm(a: [f64; 2]) -> f64 {
    (a[0] * a[0] + a[1] * a[1]).sqrt()
}

#[inline]
fn v2_unit(a: [f64; 2]) -> [f64; 2] {
    let n = v2_norm(a);
    if n > 1e-9 {
        [a[0] / n, a[1] / n]
    } else {
        [0.0, 0.0]
    }
}

#[inline]
fn sign(x: f64) -> f64 {
    if x > 0.0 {
        1.0
    } else if x < 0.0 {
        -1.0
    } else {
        0.0
    }
}

/// PX4 `matrix::Quaternion(src, dst)`: shortest rotation from `src` to `dst`.
fn quat_from_two_vectors(src: Vec3, dst: Vec3) -> Quat {
    let cr = v_cross(src, dst);
    let dt = v_dot(src, dst);
    let q = if v_norm(cr) < 1e-5 && dt < 0.0 {
        // 180 degree rotation around any orthogonal axis
        let abs = [src[0].abs(), src[1].abs(), src[2].abs()];
        let axis = if abs[0] < abs[1] {
            if abs[0] < abs[2] {
                [1.0, 0.0, 0.0]
            } else {
                [0.0, 0.0, 1.0]
            }
        } else if abs[1] < abs[2] {
            [0.0, 1.0, 0.0]
        } else {
            [0.0, 0.0, 1.0]
        };
        let cr2 = v_cross(src, axis);
        [0.0, cr2[0], cr2[1], cr2[2]]
    } else {
        [
            dt + (v_dot(src, src) * v_dot(dst, dst)).sqrt(),
            cr[0],
            cr[1],
            cr[2],
        ]
    };
    quat_normalize(q)
}

/// PX4 `Quatf::canonical()` (canonicalise on the first non-zero component,
/// matching matrix::Quaternion::canonical's sign convention).
fn quat_canonical(mut q: Quat) -> Quat {
    for c in q {
        if c.abs() > f64::EPSILON {
            let s = sign(c);
            if s < 0.0 {
                q = [-q[0], -q[1], -q[2], -q[3]];
            }
            break;
        }
    }
    q
}

/// PX4 `Quatf::rotateVector`.
fn quat_rot(q: Quat, v: Vec3) -> Vec3 {
    quat_rotate(q, v)
}

/// PX4 `AxisAnglef(Quat)` -> (axis, angle). Used for the reference model.
fn quat_to_axis_angle(q: Quat) -> (Vec3, f64) {
    let q = quat_canonical(quat_normalize(q));
    let v = [q[1], q[2], q[3]];
    let vn = v_norm(v);
    if vn < 1e-9 {
        ([1.0, 0.0, 0.0], 0.0)
    } else {
        (v_scale(v, 1.0 / vn), 2.0 * vn.atan2(q[0]))
    }
}

fn quat_from_axis_angle(axis: Vec3, angle: f64) -> Quat {
    let half = 0.5 * angle;
    let s = half.sin();
    let n = v_norm(axis);
    let a = if n > 1e-9 {
        v_scale(axis, 1.0 / n)
    } else {
        [1.0, 0.0, 0.0]
    };
    [half.cos(), a[0] * s, a[1] * s, a[2] * s]
}

/// Body dcm_z: the third column of the body->NED rotation matrix.
fn quat_dcm_z(q: Quat) -> Vec3 {
    let [w, x, y, z] = q;
    [2.0 * (x * z + w * y), 2.0 * (y * z - w * x), 1.0 - 2.0 * (x * x + y * y)]
}

// ---------------------------------------------------------------------------
// Takeoff state machine (TakeoffHandling)
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum TakeoffState {
    Disarmed,
    Spoolup,
    ReadyForTakeoff,
    Rampup,
    Flight,
}

struct TakeoffHandling {
    state: TakeoffState,
    spoolup_time: f64,
    armed_time: f64,
    ramp_time: f64,
    ramp_vz_init: f64,
    ramp_progress: f64,
}

impl TakeoffHandling {
    fn new() -> Self {
        Self {
            state: TakeoffState::Disarmed,
            spoolup_time: 1.0,
            armed_time: 0.0,
            ramp_time: 3.0,
            ramp_vz_init: -GRAVITY / 4.0,
            ramp_progress: 0.0,
        }
    }

    fn configure(&mut self, spoolup_time: f64, ramp_time: f64, velocity_p_gain: f64) {
        self.spoolup_time = spoolup_time.max(0.0);
        self.ramp_time = ramp_time.max(0.0);
        self.ramp_vz_init = -GRAVITY / velocity_p_gain.max(0.01);
    }

    fn update_state(
        &mut self,
        armed: bool,
        landed: bool,
        want_takeoff: bool,
        now: f64,
        dt: f64,
        skip_takeoff: bool,
    ) {
        if armed && self.state == TakeoffState::Disarmed {
            self.armed_time = now;
        }
        if !armed {
            self.state = TakeoffState::Disarmed;
            return;
        }
        match self.state {
            TakeoffState::Disarmed => {
                self.state = TakeoffState::Spoolup;
            }
            _ => {}
        }
        if self.state == TakeoffState::Spoolup {
            if now - self.armed_time >= self.spoolup_time {
                self.state = TakeoffState::ReadyForTakeoff;
            }
        }
        if self.state == TakeoffState::ReadyForTakeoff && want_takeoff {
            self.state = TakeoffState::Rampup;
            self.ramp_progress = 0.0;
        }
        if self.state == TakeoffState::Rampup {
            if self.ramp_progress >= 1.0 {
                self.state = TakeoffState::Flight;
            }
        }
        if self.state == TakeoffState::Flight && landed {
            self.state = TakeoffState::ReadyForTakeoff;
        }
        if skip_takeoff {
            self.state = TakeoffState::Flight;
        }
        // Advance the ramp progress once per tick while ramping up.
        if self.state == TakeoffState::Rampup {
            if dt > 0.0 && self.ramp_time > 0.0 {
                self.ramp_progress += dt / self.ramp_time;
            } else {
                self.ramp_progress = 1.0;
            }
        }
    }

    fn reset_state(&mut self) {
        self.state = TakeoffState::Disarmed;
        self.ramp_progress = 0.0;
    }

    fn update_ramp(&mut self, dt: f64, desired_vz: f64) -> f64 {
        let _ = dt;
        let mut upwards_velocity_limit = desired_vz;
        if self.state < TakeoffState::Rampup {
            upwards_velocity_limit = self.ramp_vz_init;
        }
        if self.state == TakeoffState::Rampup {
            let p = self.ramp_progress.min(1.0);
            if p < 1.0 {
                upwards_velocity_limit =
                    self.ramp_vz_init + p * (desired_vz - self.ramp_vz_init);
            }
        }
        upwards_velocity_limit
    }
}

// ---------------------------------------------------------------------------
// PositionControl (PX4 PositionControl.cpp / ControlMath.cpp)
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, Default)]
struct ControlStates {
    pos: Vec3,
    vel: Vec3,
    accel: Vec3,
    yaw: f64,
}

#[derive(Clone, Copy, Debug, Default)]
struct TrajSetpoint {
    pos: Option<Vec3>,  // None = NaN
    vel: Option<Vec3>,  // None = NaN
    acc: Option<Vec3>,  // None = NaN
    yaw: Option<f64>,
    yawspeed: Option<f64>,
}

struct PositionControl {
    gain_pos_p: Vec3,
    gain_vel_p: Vec3,
    gain_vel_i: Vec3,
    gain_vel_d: Vec3,
    lim_vel_horizontal: f64,
    lim_vel_up: f64,
    lim_vel_down: f64,
    lim_thr_min: f64,
    lim_thr_max: f64,
    lim_thr_xy_margin: f64,
    lim_tilt: f64,
    hover_thrust: f64,
    decouple_horizontal_vertical: bool,
    // states
    pos: Vec3,
    vel: Vec3,
    vel_dot: Vec3,
    vel_int: Vec3,
    // setpoints / outputs
    pos_sp: Vec3,
    vel_sp: Vec3,
    acc_sp: Vec3,
    thr_sp: Vec3,
    yaw: f64,
    yaw_sp: f64,
    yawspeed_sp: f64,
}

impl PositionControl {
    fn new(hover_thrust: f64) -> Self {
        Self {
            gain_pos_p: [1.0; 3],
            gain_vel_p: [1.0; 3],
            gain_vel_i: [0.0; 3],
            gain_vel_d: [0.0; 3],
            lim_vel_horizontal: 12.0,
            lim_vel_up: 3.0,
            lim_vel_down: 1.5,
            lim_thr_min: 0.12,
            lim_thr_max: 1.0,
            lim_thr_xy_margin: 0.3,
            lim_tilt: 45.0_f64.to_radians(),
            hover_thrust: clamp(hover_thrust, 0.1, 0.9),
            decouple_horizontal_vertical: true,
            pos: [0.0; 3],
            vel: [0.0; 3],
            vel_dot: [0.0; 3],
            vel_int: [0.0; 3],
            pos_sp: [f64::NAN; 3],
            vel_sp: [f64::NAN; 3],
            acc_sp: [f64::NAN; 3],
            thr_sp: [0.0; 3],
            yaw: 0.0,
            yaw_sp: 0.0,
            yawspeed_sp: 0.0,
        }
    }

    fn reset_integral(&mut self) {
        self.vel_int = [0.0; 3];
    }

    fn reset_integral_xy(&mut self) {
        self.vel_int[0] = 0.0;
        self.vel_int[1] = 0.0;
    }

    fn set_state(&mut self, st: &ControlStates) {
        self.pos = st.pos;
        self.vel = st.vel;
        self.vel_dot = st.accel;
        self.yaw = st.yaw;
    }

    fn set_input_setpoint(&mut self, sp: &TrajSetpoint) {
        self.pos_sp = sp.pos.unwrap_or([f64::NAN; 3]);
        self.vel_sp = sp.vel.unwrap_or([f64::NAN; 3]);
        self.acc_sp = sp.acc.unwrap_or([f64::NAN; 3]);
        self.yaw_sp = sp.yaw.unwrap_or(f64::NAN);
        self.yawspeed_sp = sp.yawspeed.unwrap_or(f64::NAN);
    }

    fn input_valid(&self) -> bool {
        let mut valid = true;
        for i in 0..3 {
            valid = valid
                && (self.pos_sp[i].is_finite()
                    || self.vel_sp[i].is_finite()
                    || self.acc_sp[i].is_finite());
        }
        valid = valid && (self.pos_sp[0].is_finite() == self.pos_sp[1].is_finite());
        valid = valid && (self.vel_sp[0].is_finite() == self.vel_sp[1].is_finite());
        valid = valid && (self.acc_sp[0].is_finite() == self.acc_sp[1].is_finite());
        for i in 0..3 {
            if self.pos_sp[i].is_finite() {
                valid = valid && self.pos[i].is_finite();
            }
            if self.vel_sp[i].is_finite() {
                valid = valid && self.vel[i].is_finite() && self.vel_dot[i].is_finite();
            }
        }
        valid
    }

    fn update(&mut self, dt: f64) -> bool {
        let valid = self.input_valid();
        if valid {
            self.position_control();
            self.velocity_control(dt);
            if !self.yawspeed_sp.is_finite() {
                self.yawspeed_sp = 0.0;
            }
            if !self.yaw_sp.is_finite() {
                self.yaw_sp = self.yaw;
            }
        }
        valid
            && self.acc_sp.iter().all(|v| v.is_finite())
            && self.thr_sp.iter().all(|v| v.is_finite())
    }

    fn position_control(&mut self) {
        let mut vel_sp_position = [0.0; 3];
        for i in 0..3 {
            vel_sp_position[i] = if self.pos_sp[i].is_finite() {
                (self.pos_sp[i] - self.pos[i]) * self.gain_pos_p[i]
            } else {
                f64::NAN
            };
        }
        // addIfNotNanVector3f(_vel_sp, vel_sp_position)
        for i in 0..3 {
            if self.vel_sp[i].is_finite() && vel_sp_position[i].is_finite() {
                self.vel_sp[i] += vel_sp_position[i];
            } else if !self.vel_sp[i].is_finite() {
                self.vel_sp[i] = vel_sp_position[i];
            }
        }
        for v in vel_sp_position.iter_mut() {
            if !v.is_finite() {
                *v = 0.0;
            }
        }
        for i in 0..3 {
            if !self.vel_sp[i].is_finite() {
                self.vel_sp[i] = 0.0;
            }
        }
        // XY limiting: constrainXY(vel_sp_position.xy, (vel_sp - vel_sp_position).xy, limit)
        let v0 = [vel_sp_position[0], vel_sp_position[1]];
        let v1 = [
            self.vel_sp[0] - vel_sp_position[0],
            self.vel_sp[1] - vel_sp_position[1],
        ];
        let xy = ControlMath::constrain_xy(v0, v1, self.lim_vel_horizontal);
        self.vel_sp[0] = xy[0];
        self.vel_sp[1] = xy[1];
        // Z limiting: constrain(vel_sp.z, -lim_vel_up, lim_vel_down)
        self.vel_sp[2] = clamp(self.vel_sp[2], -self.lim_vel_up, self.lim_vel_down);
    }

    fn velocity_control(&mut self, dt: f64) {
        self.vel_int[2] = clamp(self.vel_int[2], -GRAVITY, GRAVITY);
        let mut vel_error = [
            self.vel_sp[0] - self.vel[0],
            self.vel_sp[1] - self.vel[1],
            self.vel_sp[2] - self.vel[2],
        ];
        let mut acc_sp_velocity = [0.0; 3];
        for i in 0..3 {
            acc_sp_velocity[i] = vel_error[i] * self.gain_vel_p[i] + self.vel_int[i]
                - self.vel_dot[i] * self.gain_vel_d[i];
        }
        // addIfNotNanVector3f(_acc_sp, acc_sp_velocity)
        for i in 0..3 {
            if self.acc_sp[i].is_finite() && acc_sp_velocity[i].is_finite() {
                self.acc_sp[i] += acc_sp_velocity[i];
            } else if !self.acc_sp[i].is_finite() {
                self.acc_sp[i] = acc_sp_velocity[i];
            }
        }
        self.acceleration_control();

        // Integrator anti-windup in vertical direction
        if (self.thr_sp[2] >= -self.lim_thr_min && vel_error[2] >= 0.0)
            || (self.thr_sp[2] <= -self.lim_thr_max && vel_error[2] <= 0.0)
        {
            vel_error[2] = 0.0;
        }

        // Prioritize vertical control while keeping a horizontal margin
        let thrust_sp_xy = [self.thr_sp[0], self.thr_sp[1]];
        let thrust_sp_xy_norm = v2_norm(thrust_sp_xy);
        let thrust_max_squared = self.lim_thr_max * self.lim_thr_max;
        let allocated_horizontal_thrust = thrust_sp_xy_norm.min(self.lim_thr_xy_margin);
        let thrust_z_max_squared =
            (thrust_max_squared - allocated_horizontal_thrust * allocated_horizontal_thrust).max(0.0);
        self.thr_sp[2] = self.thr_sp[2].max(-thrust_z_max_squared.sqrt());

        let thrust_max_xy_squared = (thrust_max_squared - self.thr_sp[2] * self.thr_sp[2]).max(0.0);
        let thrust_max_xy = thrust_max_xy_squared.sqrt();
        if thrust_sp_xy_norm > thrust_max_xy && thrust_sp_xy_norm > 1e-9 {
            let s = thrust_max_xy / thrust_sp_xy_norm;
            self.thr_sp[0] = thrust_sp_xy[0] * s;
            self.thr_sp[1] = thrust_sp_xy[1] * s;
        }

        // Tracking anti-windup in horizontal direction
        let acc_sp_xy = [self.acc_sp[0], self.acc_sp[1]];
        let acc_sp_xy_produced = [
            self.thr_sp[0] * (GRAVITY / self.hover_thrust),
            self.thr_sp[1] * (GRAVITY / self.hover_thrust),
        ];
        if v_dot([acc_sp_xy[0], acc_sp_xy[1], 0.0], [acc_sp_xy[0], acc_sp_xy[1], 0.0])
            > v_dot(
                [acc_sp_xy_produced[0], acc_sp_xy_produced[1], 0.0],
                [acc_sp_xy_produced[0], acc_sp_xy_produced[1], 0.0],
            )
        {
            let arw_gain = 2.0 / self.gain_vel_p[0].max(1e-6);
            for i in 0..2 {
                vel_error[i] -= arw_gain * (acc_sp_xy[i] - acc_sp_xy_produced[i]);
            }
        }
        for e in vel_error.iter_mut() {
            if !e.is_finite() {
                *e = 0.0;
            }
        }
        for i in 0..3 {
            self.vel_int[i] += vel_error[i] * self.gain_vel_i[i] * dt;
        }
    }

    fn acceleration_control(&mut self) {
        let mut z_specific_force = -GRAVITY;
        if !self.decouple_horizontal_vertical {
            z_specific_force += self.acc_sp[2];
        }
        let mut body_z = [-self.acc_sp[0], -self.acc_sp[1], -z_specific_force];
        let bn = v_norm(body_z);
        if bn > 1e-9 {
            body_z = v_scale(body_z, 1.0 / bn);
        } else {
            body_z = [0.0, 0.0, -1.0];
        }
        ControlMath::limit_tilt(&mut body_z, [0.0, 0.0, 1.0], self.lim_tilt);
        let thrust_ned_z = self.acc_sp[2] * (self.hover_thrust / GRAVITY) - self.hover_thrust;
        let cos_ned_body = body_z[2];
        let collective_thrust = (thrust_ned_z / cos_ned_body.max(1e-6)).min(-self.lim_thr_min);
        self.thr_sp = v_scale(body_z, collective_thrust);
    }

    fn get_thrust_sp(&self) -> Vec3 {
        self.thr_sp
    }

    fn get_yaw_sp(&self) -> f64 {
        self.yaw_sp
    }

    fn get_yawspeed_sp(&self) -> f64 {
        self.yawspeed_sp
    }
}

// ---------------------------------------------------------------------------
// ControlMath
// ---------------------------------------------------------------------------

struct ControlMath;

impl ControlMath {
    fn limit_tilt(body_unit: &mut Vec3, world_unit: Vec3, max_angle: f64) {
        let dot = v_dot(*body_unit, world_unit);
        let angle = dot.clamp(-1.0, 1.0).acos().min(max_angle);
        let rejection = v_sub(*body_unit, v_scale(world_unit, dot));
        let mut rejection = rejection;
        if v_dot(rejection, rejection) < f64::EPSILON {
            rejection = [1.0, 0.0, 0.0];
        }
        let rn = v_norm(rejection);
        let unit = if rn > 1e-9 {
            v_scale(rejection, 1.0 / rn)
        } else {
            [1.0, 0.0, 0.0]
        };
        *body_unit = v_add(
            v_scale(world_unit, angle.cos()),
            v_scale(unit, angle.sin()),
        );
    }

    fn bodyz_to_attitude(mut body_z: Vec3, yaw_sp: f64) -> Quat {
        if v_dot(body_z, body_z) < f64::EPSILON {
            body_z[2] = 1.0;
        }
        let n = v_norm(body_z);
        if n > 1e-9 {
            body_z = v_scale(body_z, 1.0 / n);
        } else {
            body_z = [0.0, 0.0, 1.0];
        }
        let y_c = [-yaw_sp.sin(), yaw_sp.cos(), 0.0];
        let mut body_x = v_cross(y_c, body_z);
        if body_z[2] < 0.0 {
            body_x = v_scale(body_x, -1.0);
        }
        if body_z[2].abs() < 1e-6 {
            body_x = [0.0, 0.0, 1.0];
        }
        let xn = v_norm(body_x);
        if xn > 1e-9 {
            body_x = v_scale(body_x, 1.0 / xn);
        } else {
            body_x = [1.0, 0.0, 0.0];
        }
        let body_y = v_cross(body_z, body_x);
        quat_from_axes(body_x, body_y, body_z)
    }

    fn thrust_to_attitude(thr_sp: Vec3, yaw_sp: f64) -> Quat {
        Self::bodyz_to_attitude(v_scale(thr_sp, -1.0), yaw_sp)
    }

    /// PX4 `ControlMath::constrainXY`.
    fn constrain_xy(v0: [f64; 2], v1: [f64; 2], max: f64) -> [f64; 2] {
        let sum = v2_add(v0, v1);
        if v2_norm(sum) <= max {
            return sum;
        }
        let n0 = v2_norm(v0);
        if n0 >= max {
            return v2_scale(v2_unit(v0), max);
        }
        if v2_norm(v2_sub(v1, v0)).abs() < 0.001 {
            return v2_scale(v2_unit(v0), max);
        }
        if n0 < 0.001 {
            return v2_scale(v2_unit(v1), max);
        }
        let u1 = v2_unit(v1);
        let m = u1[0] * v0[0] + u1[1] * v0[1];
        let c = v0[0] * v0[0] + v0[1] * v0[1] - max * max;
        let disc = (m * m - c).max(0.0).sqrt();
        let s = -m + disc;
        v2_add(v0, v2_scale(u1, s))
    }
}

// ---------------------------------------------------------------------------
// VelocitySmoothing + PositionSmoothing (jerk-limited trajectory)
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, Default)]
struct TrajState {
    j: f64,
    a: f64,
    v: f64,
    x: f64,
}

#[derive(Clone, Copy, Debug, Default)]
struct VelocitySmoothing {
    max_jerk: f64,
    max_accel: f64,
    max_vel: f64,
    vel_sp: f64,
    state: TrajState,
    state_init: TrajState,
    direction: f64,
    t1: f64,
    t2: f64,
    t3: f64,
    local_time: f64,
}

impl VelocitySmoothing {
    fn reset(&mut self, accel: f64, vel: f64, pos: f64) {
        self.state = TrajState { j: 0.0, a: accel, v: vel, x: pos };
        self.state_init = self.state;
    }

    fn get_total_time(&self) -> f64 {
        self.t1 + self.t2 + self.t3
    }

    fn saturate_t1_for_accel(a0: f64, j_max: f64, t1: f64, a_max: f64) -> f64 {
        let accel_t1 = a0 + j_max * t1;
        if accel_t1 > a_max {
            (a_max - a0) / j_max
        } else if accel_t1 < -a_max {
            (-a_max - a0) / j_max
        } else {
            t1
        }
    }

    fn compute_t1(&self, a0: f64, v3: f64, j_max: f64, a_max: f64) -> f64 {
        let delta = 2.0 * a0 * a0 + 4.0 * j_max * v3;
        if delta < 0.0 {
            return 0.0;
        }
        let sd = delta.sqrt();
        let t1_plus = (-a0 + 0.5 * sd) / j_max;
        let t1_minus = (-a0 - 0.5 * sd) / j_max;
        let t3_plus = a0 / j_max + t1_plus;
        let t3_minus = a0 / j_max + t1_minus;
        let t1 = if t1_plus >= 0.0 && t3_plus >= 0.0 {
            t1_plus
        } else if t1_minus >= 0.0 && t3_minus >= 0.0 {
            t1_minus
        } else {
            0.0
        };
        let t1 = Self::saturate_t1_for_accel(a0, j_max, t1, a_max);
        t1.max(0.0)
    }

    fn compute_t1_given_total(&self, t123: f64, a0: f64, v3: f64, j_max: f64, a_max: f64) -> f64 {
        let a = -j_max;
        let b = j_max * t123 - a0;
        let delta = t123 * t123 * j_max * j_max
            + 2.0 * t123 * a0 * j_max
            - a0 * a0
            - 4.0 * j_max * v3;
        if delta < 0.0 {
            return 0.0;
        }
        let sd = delta.sqrt();
        let inv = 1.0 / (2.0 * a);
        let t1_plus = ((-b + sd) * inv).max(0.0);
        let t1_minus = ((-b - sd) * inv).max(0.0);
        let t3_plus = a0 / j_max + t1_plus;
        let t3_minus = a0 / j_max + t1_minus;
        let t1 = if t1_plus >= 0.0 && t3_plus >= 0.0 && (t1_plus + t3_plus) <= t123 {
            t1_plus
        } else if t1_minus >= 0.0 && t3_minus >= 0.0 && (t1_minus + t3_minus) <= t123 {
            t1_minus
        } else {
            0.0
        };
        Self::saturate_t1_for_accel(a0, j_max, t1, a_max)
    }

    fn compute_t2(&self, t1: f64, t3: f64, a0: f64, v3: f64, j_max: f64) -> f64 {
        let den = a0 + j_max * t1;
        let t2 = if den.abs() > f64::EPSILON {
            (-0.5 * t1 * t1 * j_max - t1 * t3 * j_max - t1 * a0 + 0.5 * t3 * t3 * j_max
                - t3 * a0
                + v3)
                / den
        } else {
            0.0
        };
        t2.max(0.0)
    }

    fn compute_t3(t1: f64, a0: f64, j_max: f64) -> f64 {
        (a0 / j_max + t1).max(0.0)
    }

    fn compute_vel_at_zero_acc(&self) -> f64 {
        let mut vel_zero_acc = self.state.v;
        if self.state.a.abs() > f64::EPSILON {
            let j_zero_acc = -sign(self.state.a) * self.max_jerk;
            let t_zero_acc = -self.state.a / j_zero_acc;
            vel_zero_acc += self.state.a * t_zero_acc + 0.5 * j_zero_acc * t_zero_acc * t_zero_acc;
        }
        vel_zero_acc
    }

    fn compute_direction(&self) -> f64 {
        let vel_zero_acc = self.compute_vel_at_zero_acc();
        let mut dir = sign(self.vel_sp - vel_zero_acc);
        if dir == 0.0 {
            dir = sign(self.state.a);
        }
        dir
    }

    fn update_durations_minimize_total_time(&mut self) {
        let jerk_max_t1 = self.direction * self.max_jerk;
        let delta_v = self.vel_sp - self.state.v;
        if jerk_max_t1.abs() > f64::EPSILON {
            self.t1 = self.compute_t1(self.state.a, delta_v, jerk_max_t1, self.max_accel);
            self.t3 = Self::compute_t3(self.t1, self.state.a, jerk_max_t1);
            self.t2 = self.compute_t2(self.t1, self.t3, self.state.a, delta_v, jerk_max_t1);
        } else {
            self.t1 = 0.0;
            self.t2 = 0.0;
            self.t3 = 0.0;
        }
    }

    fn update_durations_given_total_time(&mut self, t123: f64) {
        let jerk_max_t1 = self.direction * self.max_jerk;
        let delta_v = self.vel_sp - self.state.v;
        if jerk_max_t1.abs() > f64::EPSILON {
            self.t1 = self.compute_t1_given_total(t123, self.state.a, delta_v, jerk_max_t1, self.max_accel);
            self.t3 = Self::compute_t3(self.t1, self.state.a, jerk_max_t1);
            self.t2 = (t123 - self.t1 - self.t3).max(0.0);
        } else {
            self.t1 = 0.0;
            self.t2 = 0.0;
            self.t3 = 0.0;
        }
    }

    fn update_durations(&mut self, vel_setpoint: f64) {
        self.vel_sp = clamp(vel_setpoint, -self.max_vel, self.max_vel);
        self.local_time = 0.0;
        self.state_init = self.state;
        self.direction = self.compute_direction();
        self.update_durations_minimize_total_time();
    }

    fn evaluate_poly(j: f64, a0: f64, v0: f64, x0: f64, t: f64, d: f64) -> TrajState {
        let jt = d * j;
        let t2 = t * t;
        let t3 = t2 * t;
        TrajState {
            j: jt,
            a: a0 + jt * t,
            v: v0 + a0 * t + 0.5 * jt * t2,
            x: x0 + v0 * t + 0.5 * a0 * t2 + (1.0 / 6.0) * jt * t3,
        }
    }

    fn update_traj(&mut self, dt: f64, time_stretch: f64) {
        self.local_time += dt * time_stretch;
        let mut t_remain = self.local_time;
        let t1 = t_remain.min(self.t1);
        self.state = Self::evaluate_poly(
            self.max_jerk,
            self.state_init.a,
            self.state_init.v,
            self.state_init.x,
            t1,
            self.direction,
        );
        t_remain -= t1;
        if t_remain > 0.0 {
            let t2 = t_remain.min(self.t2);
            self.state = Self::evaluate_poly(0.0, self.state.a, self.state.v, self.state.x, t2, 0.0);
            t_remain -= t2;
        }
        if t_remain > 0.0 {
            let t3 = t_remain.min(self.t3);
            self.state = Self::evaluate_poly(
                self.max_jerk,
                self.state.a,
                self.state.v,
                self.state.x,
                t3,
                -self.direction,
            );
            t_remain -= t3;
        }
        if t_remain > 0.0 {
            self.state = Self::evaluate_poly(0.0, 0.0, self.state.v, self.state.x, t_remain, 0.0);
        }
    }

    fn time_synchronization(traj: &mut [VelocitySmoothing; 3]) {
        let mut desired_time = 0.0;
        let mut longest = 0usize;
        for i in 0..3 {
            let t = traj[i].get_total_time();
            if t > desired_time {
                desired_time = t;
                longest = i;
            }
        }
        if desired_time > f64::EPSILON {
            for i in 0..3 {
                if i != longest && traj[i].get_total_time() < desired_time {
                    traj[i].update_durations_given_total_time(desired_time);
                }
            }
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct PositionSmoothing {
    traj: [VelocitySmoothing; 3],
    cruise_speed: f64,
    target_acceptance_radius: f64,
    vertical_acceptance_radius: f64,
    max_allowed_horizontal_error: f64,
    max_allowed_vertical_error: f64,
    horizontal_trajectory_gain: f64,
    max_speed_previous: f64,
    initialized: bool,
}

impl PositionSmoothing {
    fn new() -> Self {
        let mut v = VelocitySmoothing::default();
        v.max_jerk = 4.0;
        v.max_accel = 3.0;
        v.max_vel = 5.0;
        Self {
            traj: [v; 3],
            cruise_speed: 5.0,
            target_acceptance_radius: 0.5,
            vertical_acceptance_radius: 0.5,
            max_allowed_horizontal_error: 2.0,
            max_allowed_vertical_error: 1.0,
            horizontal_trajectory_gain: 0.5,
            max_speed_previous: 0.0,
            initialized: false,
        }
    }

    fn reset(&mut self, accel: Vec3, vel: Vec3, pos: Vec3) {
        for i in 0..3 {
            self.traj[i].reset(accel[i], vel[i], pos[i]);
        }
        self.initialized = true;
    }

    fn set_max_acceleration_xy(&mut self, a: f64) {
        self.traj[0].max_accel = a;
        self.traj[1].max_accel = a;
    }

    fn set_max_acceleration_z(&mut self, a: f64) {
        self.traj[2].max_accel = a;
    }

    fn set_max_jerk(&mut self, j: f64) {
        for t in self.traj.iter_mut() {
            t.max_jerk = j;
        }
    }

    fn set_max_velocity_xy(&mut self, v: f64) {
        self.traj[0].max_vel = v;
        self.traj[1].max_vel = v;
    }

    fn set_max_velocity_z(&mut self, v: f64) {
        self.traj[2].max_vel = v;
    }

    fn force_set_position(&mut self, pos: Vec3) {
        for i in 0..3 {
            if pos[i].is_finite() {
                self.traj[i].state.x = pos[i];
                self.traj[i].state_init.x = pos[i];
            }
        }
    }

    fn force_set_velocity(&mut self, vel: Vec3) {
        for i in 0..3 {
            if vel[i].is_finite() {
                self.traj[i].state.v = vel[i];
                self.traj[i].state_init.v = vel[i];
            }
        }
    }

    fn current_position(&self) -> Vec3 {
        [
            self.traj[0].state.x,
            self.traj[1].state.x,
            self.traj[2].state.x,
        ]
    }

    fn current_velocity(&self) -> Vec3 {
        [
            self.traj[0].state.v,
            self.traj[1].state.v,
            self.traj[2].state.v,
        ]
    }

    fn current_velocity_xy(&self) -> [f64; 2] {
        [self.traj[0].state.v, self.traj[1].state.v]
    }

    fn current_velocity_z(&self) -> f64 {
        self.traj[2].state.v
    }

    fn is_turning(&self, target: Vec3) -> bool {
        let vel_traj = self.current_velocity_xy();
        let pos_traj = [self.traj[0].state.x, self.traj[1].state.x];
        let pos_to_target = [target[0] - pos_traj[0], target[1] - pos_traj[1]];
        let cos_align = v_dot3([vel_traj[0], vel_traj[1], 0.0], v2_unit3(pos_to_target));
        v2_norm(vel_traj) > 0.2
            && cos_align < 0.98
            && v2_norm(pos_to_target) > self.target_acceptance_radius
    }

    fn get_l1_point(&self, waypoints: &[Vec3; 3]) -> Vec3 {
        let pos_traj = self.current_position();
        let u_prev_to_target = {
            let d = v_sub(waypoints[1], waypoints[0]);
            let n = v_norm(d);
            if n > 1e-9 {
                v_scale(d, 1.0 / n)
            } else {
                [0.0; 3]
            }
        };
        let prev_to_pos = v_sub(pos_traj, waypoints[0]);
        let prev_to_closest = v_scale(u_prev_to_target, v_dot(prev_to_pos, u_prev_to_target));
        let closest_pt = v_add(waypoints[0], prev_to_closest);
        let crosstrack_error = v_norm(v_sub(closest_pt, pos_traj));
        let l1 = self.target_acceptance_radius.max(5.0);
        let alongtrack_error = if l1 > crosstrack_error {
            (l1 * l1 - crosstrack_error * crosstrack_error).sqrt()
        } else {
            0.0
        };
        v_add(closest_pt, v_scale(u_prev_to_target, alongtrack_error))
    }

    fn get_crossing_point(&self, waypoints: &[Vec3; 3]) -> Vec3 {
        if !self.is_turning(waypoints[1]) {
            return waypoints[1];
        }
        self.get_l1_point(waypoints)
    }

    fn get_max_xy_speed(&self, waypoints: &[Vec3; 3]) -> f64 {
        // PX4 math::trajectory::computeXYSpeedFromWaypoints<3> with
        // pos_to_waypoints = {pos_traj, waypoints[1], waypoints[2]}.
        let pos_traj = self.current_position();
        let target = waypoints[1];
        let next = waypoints[2];
        let acc = self.traj[0].max_accel;
        let jerk = self.traj[0].max_jerk;
        let cruise = self.cruise_speed.max(0.0);
        let distance_target_next = v2_norm([target[0] - next[0], target[1] - next[1]]);
        let mut speed_at_target = 0.0;
        if distance_target_next > 0.001 && distance_target_next >= self.target_acceptance_radius {
            let a = v2_unit([target[0] - pos_traj[0], target[1] - pos_traj[1]]);
            let b = v2_unit([target[0] - next[0], target[1] - next[1]]);
            let alpha = (a[0] * b[0] + a[1] * b[1]).clamp(-1.0, 1.0).acos();
            let alpha = alpha.clamp(0.0, PI - 1e-6);
            let accel_tmp = self.horizontal_trajectory_gain * acc;
            let max_speed_in_turn = (accel_tmp * self.target_acceptance_radius * (alpha / 2.0).tan()).sqrt();
            speed_at_target = max_speed_in_turn.min(cruise);
        }
        let start_to_target = v2_norm([pos_traj[0] - target[0], pos_traj[1] - target[1]]);
        let max_speed = compute_max_speed_from_distance(jerk, acc, start_to_target, speed_at_target);
        cruise.min(max_speed)
    }

    fn get_max_z_speed(&self, waypoints: &[Vec3; 3]) -> f64 {
        // PX4 PositionSmoothing::_getMaxZSpeed.
        let target = waypoints[1];
        let next = waypoints[2];
        let start = self.current_position();
        let mut arrival_z_speed = 0.0;
        if (target[2] - next[2]).abs() > 0.001 {
            let start_xy_z = [v2_norm([start[0], start[1]]), start[2]];
            let target_xy_z = [v2_norm([target[0], target[1]]), target[2]];
            let next_xy_z = [v2_norm([next[0], next[1]]), next[2]];
            let a = v2_sub(target_xy_z, start_xy_z);
            let b = v2_sub(target_xy_z, next_xy_z);
            let ua = v2_unit(a);
            let ub = v2_unit(b);
            let alpha = (ua[0] * ub[0] + ua[1] * ub[1]).clamp(-1.0, 1.0).acos();
            let alpha = alpha.clamp(0.0, PI - 1e-6);
            let max_speed_in_turn =
                (self.traj[2].max_accel * self.vertical_acceptance_radius * (alpha / 2.0).tan()).sqrt();
            arrival_z_speed = max_speed_in_turn.min(self.traj[2].max_vel);
        }
        let distance = (target[2] - start[2]).abs();
        self.traj[2].max_vel.min(compute_max_speed_from_distance(
            self.traj[2].max_jerk,
            self.traj[2].max_accel,
            distance,
            arrival_z_speed,
        ))
    }

    fn generate_velocity_setpoint(&mut self, waypoints: &[Vec3; 3]) -> [f64; 3] {
        let target = waypoints[1];
        let pos_traj = self.current_position();
        let crossing = if self.is_turning(target) {
            self.get_crossing_point(waypoints)
        } else {
            target
        };
        let mut xy_speed = self.get_max_xy_speed(waypoints);
        let z_speed = self.get_max_z_speed(waypoints);
        if self.is_turning(target) {
            xy_speed = xy_speed.min(self.max_speed_previous);
        } else {
            self.max_speed_previous = xy_speed;
        }
        let pos_to_dest = v_sub(crossing, pos_traj);
        let u_xy = v2_unit([pos_to_dest[0], pos_to_dest[1]]);
        let z_sign = sign(pos_to_dest[2]);
        [u_xy[0] * xy_speed, u_xy[1] * xy_speed, z_sign * z_speed]
    }

    fn generate_setpoints(
        &mut self,
        position: Vec3,
        waypoints: &[Vec3; 3],
        feedforward_velocity: Option<Vec3>,
        dt: f64,
        force_zero_velocity: bool,
    ) -> TrajSetpoint {
        if !self.initialized {
            self.reset([0.0; 3], [0.0; 3], position);
        }
        let vel_sp = if force_zero_velocity {
            [0.0; 3]
        } else {
            let ff = feedforward_velocity.unwrap_or([f64::NAN; 3]);
            let v = self.generate_velocity_setpoint(waypoints);
            let mut out = [0.0; 3];
            for i in 0..3 {
                out[i] = if ff[i].is_finite() { ff[i] + v[i] } else { v[i] };
            }
            out
        };
        self.generate_trajectory(position, vel_sp, dt)
    }

    fn generate_trajectory(
        &mut self,
        position: Vec3,
        vel_setpoint: Vec3,
        dt: f64,
    ) -> TrajSetpoint {
        // Position-error time stretching (bypass distance-to-trajectory errors
        // are simplified to the PX4 per-axis logic).
        let pos_traj_xy = [
            self.traj[0].state.x,
            self.traj[1].state.x,
        ];
        let pos_xy = [position[0], position[1]];
        let vel_traj_xy = [self.traj[0].state.v, self.traj[1].state.v];
        let drone_to_traj = v2_sub(pos_traj_xy, pos_xy);
        let position_error_xy = v2_norm(drone_to_traj);
        let mut time_stretch_xy = 1.0;
        if self.max_allowed_horizontal_error > f64::EPSILON
            && (drone_to_traj[0] * vel_traj_xy[0] + drone_to_traj[1] * vel_traj_xy[1]) >= 0.0
        {
            time_stretch_xy =
                1.0 - clamp(position_error_xy / self.max_allowed_horizontal_error, 0.0, 1.0);
        }
        if (drone_to_traj[0] * vel_traj_xy[0] + drone_to_traj[1] * vel_traj_xy[1]) < 0.0 {
            time_stretch_xy = 1.0;
        }
        let drone_to_traj_z = self.traj[2].state.x - position[2];
        let vel_traj_z = self.traj[2].state.v;
        let mut time_stretch_z = 1.0;
        if self.max_allowed_vertical_error > f64::EPSILON && drone_to_traj_z * vel_traj_z >= 0.0 {
            time_stretch_z =
                1.0 - clamp(drone_to_traj_z.abs() / self.max_allowed_vertical_error, 0.0, 1.0);
        }
        let stretch = [time_stretch_xy, time_stretch_xy, time_stretch_z];
        for i in 0..3 {
            self.traj[i].update_traj(dt, stretch[i]);
        }
        for i in 0..3 {
            self.traj[i].update_durations(vel_setpoint[i]);
        }
        VelocitySmoothing::time_synchronization(&mut self.traj);
        TrajSetpoint {
            pos: Some([
                self.traj[0].state.x,
                self.traj[1].state.x,
                self.traj[2].state.x,
            ]),
            vel: Some([
                self.traj[0].state.v,
                self.traj[1].state.v,
                self.traj[2].state.v,
            ]),
            acc: Some([
                self.traj[0].state.a,
                self.traj[1].state.a,
                self.traj[2].state.a,
            ]),
            yaw: None,
            yawspeed: None,
        }
    }
}

/// PX4 `math::trajectory::computeMaxSpeedFromDistance` (TrajMath.hpp).
fn compute_max_speed_from_distance(jerk: f64, accel: f64, braking_distance: f64, final_speed: f64) -> f64 {
    if jerk <= f64::EPSILON || accel <= f64::EPSILON {
        return final_speed.max(0.0);
    }
    let b = 4.0 * accel * accel / jerk;
    let c = -2.0 * accel * braking_distance - final_speed * final_speed;
    let max_speed = 0.5 * (-b + (b * b - 4.0 * c).max(0.0).sqrt());
    max_speed.max(final_speed)
}

fn v_dot3(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn v2_unit3(a: [f64; 2]) -> Vec3 {
    let u = v2_unit(a);
    [u[0], u[1], 0.0]
}

// ---------------------------------------------------------------------------
// AttitudeControl (PX4 AttitudeControl.cpp)
// ---------------------------------------------------------------------------

struct AttitudeControl {
    prop_gain: Vec3, // roll, pitch, yaw gain (yaw divided by yaw_weight)
    rate_limit: Vec3,
    yaw_w: f64,
    q_ref: Quat,
    omega_correction: Vec3,
    omega_command: Vec3,
    ref_initialized: bool,
    omega_n: f64,
    kq: f64,
    ff_gain: f64,
    ff_max: f64,
    // setpoint state
    last_qd: Option<Quat>,
}

impl AttitudeControl {
    fn new() -> Self {
        Self {
            prop_gain: [4.0, 4.0, 2.8 / 0.4],
            rate_limit: [220.0_f64.to_radians(), 220.0_f64.to_radians(), 200.0_f64.to_radians()],
            yaw_w: 0.4,
            q_ref: [1.0, 0.0, 0.0, 0.0],
            omega_correction: [0.0; 3],
            omega_command: [0.0; 3],
            ref_initialized: false,
            omega_n: 50.0,
            kq: 2500.0,
            ff_gain: 0.0,
            ff_max: 100.0_f64.to_radians(),
            last_qd: None,
        }
    }

    fn set_proportional_gain(&mut self, gain: Vec3, yaw_weight: f64) {
        self.prop_gain = gain;
        self.yaw_w = clamp(yaw_weight, 0.0, 1.0);
        if self.yaw_w > 1e-4 {
            self.prop_gain[2] /= self.yaw_w;
        }
    }

    fn set_ref_model_frequency(&mut self, omega_n: f64) {
        self.omega_n = omega_n.max(0.1);
        self.kq = self.omega_n * self.omega_n;
    }

    fn set_ff_gain(&mut self, gain: f64) {
        self.ff_gain = clamp(gain, 0.0, 1.0);
    }

    fn set_ff_limit(&mut self, limit: f64) {
        self.ff_max = limit.max(0.0);
    }

    fn set_rate_limit(&mut self, limit: Vec3) {
        self.rate_limit = limit;
    }

    fn set_attitude_setpoint(
        &mut self,
        qd: Quat,
        yawspeed_setpoint: f64,
        dt: Option<f64>,
    ) -> bool {
        let norm = (qd[0] * qd[0] + qd[1] * qd[1] + qd[2] * qd[2] + qd[3] * qd[3]).sqrt();
        if !norm.is_finite() || norm < 1e-3 {
            return false;
        }
        let qd = [qd[0] / norm, qd[1] / norm, qd[2] / norm, qd[3] / norm];
        if self.ref_initialized && dt.map(|d| d > 0.0).unwrap_or(false) {
            self.propagate_reference_model(qd, yawspeed_setpoint, dt.unwrap());
        } else {
            self.q_ref = qd;
            self.omega_correction = [0.0; 3];
            self.omega_command = [0.0; 3];
            self.ref_initialized = true;
        }
        self.last_qd = Some(qd);
        true
    }

    fn propagate_reference_model(&mut self, qd: Quat, yawspeed_setpoint: f64, dt: f64) {
        let q_ref_inv = quat_conj(self.q_ref);
        let yaw_axis_body = quat_dcm_z(q_ref_inv);
        let omega_command = if yawspeed_setpoint.is_finite() {
            v_scale(yaw_axis_body, yawspeed_setpoint)
        } else {
            [0.0; 3]
        };
        let q_err = quat_canonical(quat_mul(q_ref_inv, qd));
        let e = [2.0 * q_err[1], 2.0 * q_err[2], 2.0 * q_err[3]];
        let w_dt = self.omega_n * dt;
        let emt = (-w_dt).exp();
        let a = (1.0 + w_dt) * emt;
        let b = dt * emt;
        let gamma = self.kq * dt * emt;
        let delta = (1.0 - w_dt) * emt;
        let delta_phi = v_add(
            v_add(v_scale(e, 1.0 - a), v_scale(self.omega_correction, b)),
            v_scale(omega_command, dt),
        );
        self.omega_correction = v_add(v_scale(e, gamma), v_scale(self.omega_correction, delta));
        if yawspeed_setpoint.is_finite() && yawspeed_setpoint.abs() > f64::EPSILON {
            let proj = v_dot(self.omega_correction, yaw_axis_body);
            self.omega_correction = v_sub(self.omega_correction, v_scale(yaw_axis_body, proj));
        }
        self.omega_command = omega_command;
        let (axis, angle) = if v_norm(delta_phi) < 1e-12 {
            ([1.0, 0.0, 0.0], 0.0)
        } else {
            let n = v_norm(delta_phi);
            (v_scale(delta_phi, 1.0 / n), n)
        };
        self.q_ref = quat_normalize(quat_mul(self.q_ref, quat_from_axis_angle(axis, angle)));
    }

    fn update(&self, q: Quat) -> Vec3 {
        // qd = q_ref
        let mut qd = self.q_ref;
        // reduced desired attitude: rotate current attitude's z to desired qd z
        let e_z = quat_dcm_z(q);
        let e_z_d = quat_dcm_z(qd);
        let mut qd_red = quat_from_two_vectors(e_z, e_z_d);
        if qd_red[1].abs() > (1.0 - 1e-5) || qd_red[2].abs() > (1.0 - 1e-5) {
            qd_red = qd;
        } else {
            qd_red = quat_mul(qd_red, q);
        }
        // extract yaw error quaternion
        let mut qd_dyaw = quat_canonical(quat_mul(quat_conj(qd_red), qd));
        qd_dyaw[0] = clamp(qd_dyaw[0], -1.0, 1.0);
        qd_dyaw[3] = clamp(qd_dyaw[3], -1.0, 1.0);
        let yaw_half = self.yaw_w * qd_dyaw[0].clamp(-1.0, 1.0).acos();
        let yaw_sin = self.yaw_w * qd_dyaw[3].clamp(-1.0, 1.0).asin();
        let qd_dyaw_scaled = [
            yaw_half.cos(),
            0.0,
            0.0,
            yaw_sin.sin(),
        ];
        qd = quat_mul(qd_red, qd_dyaw_scaled);
        // quaternion attitude error
        let mut qe = quat_mul(quat_conj(q), qd);
        qe = quat_canonical(qe);
        let eq = [2.0 * qe[1], 2.0 * qe[2], 2.0 * qe[3]];
        let mut rate_setpoint = [
            eq[0] * self.prop_gain[0],
            eq[1] * self.prop_gain[1],
            eq[2] * self.prop_gain[2],
        ];
        // map reference-frame rates into current body frame
        let q_rel = quat_mul(quat_conj(q), self.q_ref);
        rate_setpoint = v_add(rate_setpoint, quat_rot(q_rel, self.omega_command));
        let mut omega_ff = v_scale(quat_rot(q_rel, self.omega_correction), self.ff_gain);
        if self.ff_max > 0.0 {
            for v in omega_ff.iter_mut() {
                *v = clamp(*v, -self.ff_max, self.ff_max);
            }
        }
        rate_setpoint = v_add(rate_setpoint, omega_ff);
        for i in 0..3 {
            rate_setpoint[i] = clamp(rate_setpoint[i], -self.rate_limit[i], self.rate_limit[i]);
        }
        rate_setpoint
    }

    fn reset(&mut self) {
        self.ref_initialized = false;
        self.omega_correction = [0.0; 3];
        self.omega_command = [0.0; 3];
        self.q_ref = [1.0, 0.0, 0.0, 0.0];
        self.last_qd = None;
    }
}

// ---------------------------------------------------------------------------
// RateControl (PX4 rate_control.cpp)
// ---------------------------------------------------------------------------

struct RateControl {
    gain_p: Vec3,
    gain_i: Vec3,
    gain_d: Vec3,
    lim_int: Vec3,
    gain_ff: Vec3,
    rate_int: Vec3,
    sat_pos: [bool; 3],
    sat_neg: [bool; 3],
}

impl RateControl {
    fn new() -> Self {
        Self {
            gain_p: [0.15, 0.15, 0.2],
            gain_i: [0.2, 0.2, 0.1],
            gain_d: [0.003, 0.003, 0.0],
            lim_int: [0.3, 0.3, 0.3],
            gain_ff: [0.0; 3],
            rate_int: [0.0; 3],
            sat_pos: [false; 3],
            sat_neg: [false; 3],
        }
    }

    fn reset_integral(&mut self) {
        self.rate_int = [0.0; 3];
    }

    fn update(&mut self, rate: Vec3, rate_sp: Vec3, angular_accel: Vec3, dt: f64, landed: bool) -> Vec3 {
        let mut rate_error = [
            rate_sp[0] - rate[0],
            rate_sp[1] - rate[1],
            rate_sp[2] - rate[2],
        ];
        let torque = [
            self.gain_p[0] * rate_error[0] + self.rate_int[0]
                - self.gain_d[0] * angular_accel[0]
                + self.gain_ff[0] * rate_sp[0],
            self.gain_p[1] * rate_error[1] + self.rate_int[1]
                - self.gain_d[1] * angular_accel[1]
                + self.gain_ff[1] * rate_sp[1],
            self.gain_p[2] * rate_error[2] + self.rate_int[2]
                - self.gain_d[2] * angular_accel[2]
                + self.gain_ff[2] * rate_sp[2],
        ];
        if !landed {
            for i in 0..3 {
                if self.sat_pos[i] && rate_error[i] > 0.0 {
                    rate_error[i] = 0.0;
                }
                if self.sat_neg[i] && rate_error[i] < 0.0 {
                    rate_error[i] = 0.0;
                }
                let i_factor = rate_error[i] / 400.0_f64.to_radians();
                let i_factor = (1.0 - i_factor * i_factor).max(0.0);
                let rate_i = self.rate_int[i] + i_factor * self.gain_i[i] * rate_error[i] * dt;
                if rate_i.is_finite() {
                    self.rate_int[i] = clamp(rate_i, -self.lim_int[i], self.lim_int[i]);
                }
            }
        }
        torque
    }
}

// ---------------------------------------------------------------------------
// ControlAllocation (PX4 pseudo-inverse + sequential desaturation)
// ---------------------------------------------------------------------------

const NUM_ACTUATORS: usize = 4;
const NUM_AXES: usize = 6;
const AXIS_ROLL: usize = 0;
const AXIS_PITCH: usize = 1;
const AXIS_YAW: usize = 2;
const AXIS_THRUST_Z: usize = 5;

struct ControlAllocation {
    effectiveness: [[f64; NUM_ACTUATORS]; NUM_AXES],
    mix: [[f64; NUM_AXES]; NUM_ACTUATORS],
    actuator_trim: [f64; NUM_ACTUATORS],
    actuator_min: [f64; NUM_ACTUATORS],
    actuator_max: [f64; NUM_ACTUATORS],
    actuator_sp: [f64; NUM_ACTUATORS],
    prev_actuator_sp: [f64; NUM_ACTUATORS],
    control_sp: [f64; NUM_AXES],
    control_trim: [f64; NUM_AXES],
    control_allocation_scale: [f64; NUM_AXES],
    slew_rate_limit: [f64; NUM_ACTUATORS],
    num_actuators: usize,
    airmode: u8,
    linearization_point: [f64; NUM_ACTUATORS],
}

impl ControlAllocation {
    fn new() -> Self {
        let mut a = Self {
            effectiveness: [[0.0; NUM_ACTUATORS]; NUM_AXES],
            mix: [[0.0; NUM_AXES]; NUM_ACTUATORS],
            actuator_trim: [0.0; NUM_ACTUATORS],
            actuator_min: [0.0; NUM_ACTUATORS],
            actuator_max: [1.0; NUM_ACTUATORS],
            actuator_sp: [0.0; NUM_ACTUATORS],
            prev_actuator_sp: [0.0; NUM_ACTUATORS],
            control_sp: [0.0; NUM_AXES],
            control_trim: [0.0; NUM_AXES],
            control_allocation_scale: [1.0; NUM_AXES],
            slew_rate_limit: [0.0; NUM_ACTUATORS],
            num_actuators: NUM_ACTUATORS,
            airmode: 0,
            linearization_point: [0.0; NUM_ACTUATORS],
        };
        a.setup_quad_x();
        a
    }

    /// PX4 `4001_quad_x` rotor layout: positions (m) from F450 diagonal
    /// (0.1651, 0.1651, 0.025), axes (0,0,-1), CT=6.5, KM=±0.05.
    fn setup_quad_x(&mut self) {
        // Rotor order matches `ActuatorCommand.channels[i]` (JSBSim F450
        // Effectors order): 0 = front right, 1 = aft left, 2 = front left,
        // 3 = aft right. Positions below are in body FRD (x forward,
        // y right, z down) -- the JSBSim Propulsion.xml coordinates use a
        // different axis convention, so they are converted here. Senses:
        // FR/AL rotate CCW (+1), FL/AR CW (-1), matching PX4 4001_quad_x
        // where rotors 2/3 carry KM=-0.05. Verified against JSBSim channel
        // probes: a +thrust step on FR gives (dp,dq,dr)=(-,+ ,+), AL (+,-,+),
        // FL (+,+,-), AR (-,-,-) -- exactly the signs produced below by
        // PX4 `moment = ct * (pos x axis) - ct * km * axis`.
        let a = 0.1651;
        let pos = [
            [a, a, 0.025],   // FR (+x front, +y right)
            [-a, -a, 0.025], // AL (aft left)
            [a, -a, 0.025],  // FL (front left)
            [-a, a, 0.025],  // AR (aft right)
        ];
        let axis = [0.0, 0.0, -1.0];
        let ct = 6.5;
        let km = [0.05, 0.05, -0.05, -0.05]; // CA_ROTOR*_KM: CCW +, CW -
        for i in 0..4 {
            let moment = v_sub(
                v_scale(v_cross(pos[i], axis), ct),
                v_scale(axis, ct * km[i]),
            );
            self.effectiveness[AXIS_ROLL][i] = moment[0];
            self.effectiveness[AXIS_PITCH][i] = moment[1];
            self.effectiveness[AXIS_YAW][i] = moment[2];
            self.effectiveness[3][i] = ct * axis[0];
            self.effectiveness[4][i] = ct * axis[1];
            self.effectiveness[5][i] = ct * axis[2];
        }
        self.compute_pseudoinverse();
    }

    fn compute_pseudoinverse(&mut self) {
        // matrix::geninv on the 6x4 effectiveness matrix (SVD/QR). Since the
        // matrix has full column rank, B^+ = (B^T B)^-1 B^T via 4x4 solve.
        let mut btb = [[0.0; NUM_ACTUATORS]; NUM_ACTUATORS];
        for r in 0..NUM_AXES {
            for i in 0..NUM_ACTUATORS {
                for j in 0..NUM_ACTUATORS {
                    btb[i][j] += self.effectiveness[r][i] * self.effectiveness[r][j];
                }
            }
        }
        let mut btb_inv = [[0.0; NUM_ACTUATORS]; NUM_ACTUATORS];
        if let Some(inv) = invert_matrix(btb) {
            btb_inv = inv;
        }
        for i in 0..NUM_ACTUATORS {
            for r in 0..NUM_AXES {
                let mut s = 0.0;
                for j in 0..NUM_ACTUATORS {
                    s += btb_inv[i][j] * self.effectiveness[r][j];
                }
                self.mix[i][r] = s;
            }
        }
        // updateControlAllocationMatrixScale (normalize_rpy = true)
        let num_r = (0..NUM_ACTUATORS).filter(|&i| self.mix[i][0].abs() > 1e-3).count();
        let num_p = (0..NUM_ACTUATORS).filter(|&i| self.mix[i][1].abs() > 1e-3).count();
        let mut roll_scale = 1.0;
        if num_r > 0 {
            let ns: f64 = (0..NUM_ACTUATORS).map(|i| self.mix[i][0] * self.mix[i][0]).sum();
            roll_scale = (ns / (num_r as f64 / 2.0)).sqrt();
        }
        let mut pitch_scale = 1.0;
        if num_p > 0 {
            let ns: f64 = (0..NUM_ACTUATORS).map(|i| self.mix[i][1] * self.mix[i][1]).sum();
            pitch_scale = (ns / (num_p as f64 / 2.0)).sqrt();
        }
        self.control_allocation_scale[0] = roll_scale.max(pitch_scale);
        self.control_allocation_scale[1] = self.control_allocation_scale[0];
        self.control_allocation_scale[2] = (0..NUM_ACTUATORS)
            .map(|i| self.mix[i][2])
            .fold(f64::NEG_INFINITY, f64::max);
        self.control_allocation_scale[5] = 1.0;
        for axis_idx in (0..=2).rev() {
            let col = 3 + axis_idx;
            let mut nz = 0;
            let mut norm_sum = 0.0;
            for i in 0..NUM_ACTUATORS {
                let n = self.mix[i][col].abs();
                norm_sum += n;
                if n > f64::EPSILON {
                    nz += 1;
                }
            }
            self.control_allocation_scale[col] = if nz > 0 {
                norm_sum / nz as f64
            } else {
                self.control_allocation_scale[5]
            };
        }
        // normalizeControlAllocationMatrix
        if self.control_allocation_scale[0] > f64::EPSILON {
            for i in 0..NUM_ACTUATORS {
                self.mix[i][0] /= self.control_allocation_scale[0];
                self.mix[i][1] /= self.control_allocation_scale[1];
            }
        }
        if self.control_allocation_scale[2] > f64::EPSILON {
            for i in 0..NUM_ACTUATORS {
                self.mix[i][2] /= self.control_allocation_scale[2];
            }
        }
        if self.control_allocation_scale[3] > f64::EPSILON {
            for i in 0..NUM_ACTUATORS {
                for c in 3..=5 {
                    self.mix[i][c] /= self.control_allocation_scale[c];
                }
            }
        }
        for row in self.mix.iter_mut() {
            for v in row.iter_mut() {
                if v.abs() < 1e-3 {
                    *v = 0.0;
                }
            }
        }
    }

    fn set_control_setpoint(&mut self, control: [f64; NUM_AXES]) {
        self.control_sp = control;
    }

    fn set_actuator_limits(&mut self, min: [f64; NUM_ACTUATORS], max: [f64; NUM_ACTUATORS]) {
        self.actuator_min = min;
        self.actuator_max = max;
    }

    fn set_slew_rate_limit(&mut self, slew: [f64; NUM_ACTUATORS]) {
        self.slew_rate_limit = slew;
    }

    fn set_linearization_point(&mut self, lp: [f64; NUM_ACTUATORS]) {
        self.linearization_point = lp;
        self.actuator_trim = lp;
        for r in 0..NUM_AXES {
            let mut s = 0.0;
            for i in 0..NUM_ACTUATORS {
                s += self.effectiveness[r][i] * lp[i];
            }
            self.control_trim[r] = s;
        }
    }

    fn clip_actuator_setpoint(&mut self) {
        for i in 0..self.num_actuators {
            if self.actuator_max[i] < self.actuator_min[i] {
                self.actuator_sp[i] = self.actuator_trim[i];
            } else if self.actuator_sp[i] < self.actuator_min[i] {
                self.actuator_sp[i] = self.actuator_min[i];
            } else if self.actuator_sp[i] > self.actuator_max[i] {
                self.actuator_sp[i] = self.actuator_max[i];
            }
        }
    }

    fn apply_slew_rate_limit(&mut self, dt: f64) {
        for i in 0..self.num_actuators {
            if self.slew_rate_limit[i] > f64::EPSILON {
                let input = self.actuator_sp[i];
                let prev = self.prev_actuator_sp[i];
                let max_delta =
                    dt * (self.actuator_max[i] - self.actuator_min[i]) / self.slew_rate_limit[i];
                let delta = input - prev;
                let out = if delta > max_delta {
                    prev + max_delta
                } else if delta < -max_delta {
                    prev - max_delta
                } else {
                    input
                };
                self.actuator_sp[i] = out;
            }
        }
    }

    fn compute_desaturation_gain(&self, desat: &[f64; NUM_ACTUATORS], sp: &[f64; NUM_ACTUATORS]) -> f64 {
        let mut k_min = 0.0;
        let mut k_max = 0.0;
        for i in 0..self.num_actuators {
            if desat[i].abs() < 0.2 {
                continue;
            }
            if sp[i] < self.actuator_min[i] {
                let k = (self.actuator_min[i] - sp[i]) / desat[i];
                if k < k_min {
                    k_min = k;
                }
                if k > k_max {
                    k_max = k;
                }
            }
            if sp[i] > self.actuator_max[i] {
                let k = (self.actuator_max[i] - sp[i]) / desat[i];
                if k < k_min {
                    k_min = k;
                }
                if k > k_max {
                    k_max = k;
                }
            }
        }
        k_min + k_max
    }

    fn desaturate(
        &self,
        sp: &mut [f64; NUM_ACTUATORS],
        desat: &[f64; NUM_ACTUATORS],
        increase_only: bool,
    ) {
        let mut gain = self.compute_desaturation_gain(desat, sp);
        if increase_only && gain < 0.0 {
            return;
        }
        for i in 0..self.num_actuators {
            sp[i] += gain * desat[i];
        }
        gain = 0.5 * self.compute_desaturation_gain(desat, sp);
        for i in 0..self.num_actuators {
            sp[i] += gain * desat[i];
        }
    }

    fn mix_airmode_disabled(&mut self) {
        let mut thrust_z = [0.0; NUM_ACTUATORS];
        let mut roll = [0.0; NUM_ACTUATORS];
        let mut pitch = [0.0; NUM_ACTUATORS];
        for i in 0..self.num_actuators {
            let mut s = self.actuator_trim[i];
            s += self.mix[i][AXIS_ROLL] * (self.control_sp[AXIS_ROLL] - self.control_trim[AXIS_ROLL]);
            s += self.mix[i][AXIS_PITCH] * (self.control_sp[AXIS_PITCH] - self.control_trim[AXIS_PITCH]);
            s += self.mix[i][3] * (self.control_sp[3] - self.control_trim[3]);
            s += self.mix[i][4] * (self.control_sp[4] - self.control_trim[4]);
            s += self.mix[i][5] * (self.control_sp[5] - self.control_trim[5]);
            self.actuator_sp[i] = s;
            thrust_z[i] = self.mix[i][5];
            roll[i] = self.mix[i][AXIS_ROLL];
            pitch[i] = self.mix[i][AXIS_PITCH];
        }
        let mut sp = self.actuator_sp;
        self.desaturate(&mut sp, &thrust_z, true);
        self.desaturate(&mut sp, &roll, false);
        self.desaturate(&mut sp, &pitch, false);
        self.actuator_sp = sp;
        self.mix_yaw();
    }

    fn mix_airmode_rp(&mut self) {
        let mut thrust_z = [0.0; NUM_ACTUATORS];
        for i in 0..self.num_actuators {
            let mut s = self.actuator_trim[i];
            s += self.mix[i][AXIS_ROLL] * (self.control_sp[AXIS_ROLL] - self.control_trim[AXIS_ROLL]);
            s += self.mix[i][AXIS_PITCH] * (self.control_sp[AXIS_PITCH] - self.control_trim[AXIS_PITCH]);
            s += self.mix[i][3] * (self.control_sp[3] - self.control_trim[3]);
            s += self.mix[i][4] * (self.control_sp[4] - self.control_trim[4]);
            s += self.mix[i][5] * (self.control_sp[5] - self.control_trim[5]);
            self.actuator_sp[i] = s;
            thrust_z[i] = self.mix[i][5];
        }
        let mut sp = self.actuator_sp;
        self.desaturate(&mut sp, &thrust_z, false);
        self.actuator_sp = sp;
        self.mix_yaw();
    }

    fn mix_airmode_rpy(&mut self) {
        let mut thrust_z = [0.0; NUM_ACTUATORS];
        let mut yaw = [0.0; NUM_ACTUATORS];
        for i in 0..self.num_actuators {
            let mut s = self.actuator_trim[i];
            s += self.mix[i][AXIS_ROLL] * (self.control_sp[AXIS_ROLL] - self.control_trim[AXIS_ROLL]);
            s += self.mix[i][AXIS_PITCH] * (self.control_sp[AXIS_PITCH] - self.control_trim[AXIS_PITCH]);
            s += self.mix[i][AXIS_YAW] * (self.control_sp[AXIS_YAW] - self.control_trim[AXIS_YAW]);
            s += self.mix[i][3] * (self.control_sp[3] - self.control_trim[3]);
            s += self.mix[i][4] * (self.control_sp[4] - self.control_trim[4]);
            s += self.mix[i][5] * (self.control_sp[5] - self.control_trim[5]);
            self.actuator_sp[i] = s;
            thrust_z[i] = self.mix[i][5];
            yaw[i] = self.mix[i][AXIS_YAW];
        }
        let mut sp = self.actuator_sp;
        self.desaturate(&mut sp, &thrust_z, false);
        self.desaturate(&mut sp, &yaw, false);
        self.actuator_sp = sp;
    }

    fn mix_yaw(&mut self) {
        let mut yaw = [0.0; NUM_ACTUATORS];
        let mut thrust_z = [0.0; NUM_ACTUATORS];
        for i in 0..self.num_actuators {
            self.actuator_sp[i] +=
                self.mix[i][AXIS_YAW] * (self.control_sp[AXIS_YAW] - self.control_trim[AXIS_YAW]);
            yaw[i] = self.mix[i][AXIS_YAW];
            thrust_z[i] = self.mix[i][5];
        }
        let max_prev = self.actuator_max;
        for i in 0..self.num_actuators {
            self.actuator_max[i] +=
                (self.actuator_max[i] - self.actuator_min[i]) * 0.15;
        }
        let mut sp = self.actuator_sp;
        self.desaturate(&mut sp, &yaw, false);
        self.actuator_max = max_prev;
        self.desaturate(&mut sp, &thrust_z, true);
        self.actuator_sp = sp;
    }

    fn allocate(&mut self, control_sp: [f64; NUM_AXES]) {
        self.set_control_setpoint(control_sp);
        self.prev_actuator_sp = self.actuator_sp;
        self.actuator_sp = self.actuator_trim;
        match self.airmode {
            1 => self.mix_airmode_rp(),
            2 => self.mix_airmode_rpy(),
            _ => self.mix_airmode_disabled(),
        }
    }

    fn set_saturation_status(&self) -> ([bool; 3], [bool; 3]) {
        let mut pos = [false; 3];
        let mut neg = [false; 3];
        let allocated = self.allocated_control();
        for i in 0..3 {
            let unalloc = self.control_sp[i] - allocated[i];
            if unalloc > f64::EPSILON {
                pos[i] = true;
            } else if unalloc < -f64::EPSILON {
                neg[i] = true;
            }
        }
        (pos, neg)
    }

    fn allocated_control(&self) -> [f64; NUM_AXES] {
        let mut out = [0.0; NUM_AXES];
        for r in 0..NUM_AXES {
            let mut s = 0.0;
            for i in 0..self.num_actuators {
                s += self.effectiveness[r][i] * (self.actuator_sp[i] - self.actuator_trim[i]);
            }
            out[r] = s * self.control_allocation_scale[r];
        }
        out
    }
}

/// Small 4x4 matrix inversion via Gauss-Jordan with partial pivoting.
fn invert_matrix(m: [[f64; NUM_ACTUATORS]; NUM_ACTUATORS]) -> Option<[[f64; NUM_ACTUATORS]; NUM_ACTUATORS]> {
    let n = NUM_ACTUATORS;
    let mut a = m;
    let mut inv = [[0.0; NUM_ACTUATORS]; NUM_ACTUATORS];
    for i in 0..n {
        inv[i][i] = 1.0;
    }
    for col in 0..n {
        let mut pivot = col;
        let mut best = a[col][col].abs();
        for r in (col + 1)..n {
            if a[r][col].abs() > best {
                best = a[r][col].abs();
                pivot = r;
            }
        }
        if best < 1e-12 {
            return None;
        }
        if pivot != col {
            a.swap(pivot, col);
            inv.swap(pivot, col);
        }
        let p = a[col][col];
        for j in 0..n {
            a[col][j] /= p;
            inv[col][j] /= p;
        }
        for r in 0..n {
            if r == col {
                continue;
            }
            let f = a[r][col];
            if f != 0.0 {
                for j in 0..n {
                    a[r][j] -= f * a[col][j];
                    inv[r][j] -= f * inv[col][j];
                }
            }
        }
    }
    Some(inv)
}

// ---------------------------------------------------------------------------
// First-order filter (PX4 AlphaFilter)
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, Default)]
struct AlphaFilter {
    time_constant: f64,
    alpha: f64,
    state: f64,
    initialized: bool,
}

impl AlphaFilter {
    fn set_cutoff(&mut self, cutoff_hz: f64) {
        self.time_constant = if cutoff_hz > 0.0 {
            1.0 / (2.0 * PI * cutoff_hz)
        } else {
            0.0
        };
    }

    fn reset(&mut self, value: f64) {
        self.state = value;
        self.initialized = true;
    }

    fn update(&mut self, sample: f64, dt: f64) -> f64 {
        if !self.initialized {
            self.reset(sample);
            return sample;
        }
        let denom = self.time_constant + dt;
        if denom > f64::EPSILON {
            self.alpha = dt / denom;
        }
        self.state += self.alpha * (sample - self.state);
        self.state
    }
}

// ---------------------------------------------------------------------------
// Multirotor controller bundle & state machine
// ---------------------------------------------------------------------------

pub(super) struct MulticopterController {
    p: Px4MultirotorParams,
    pos: PositionControl,
    att: AttitudeControl,
    rate: RateControl,
    alloc: ControlAllocation,
    takeoff: TakeoffHandling,
    smoothing: PositionSmoothing,
    yaw_lpf: AlphaFilter,
    // runtime state
    landed: bool,
    last_time: Option<f64>,
    clock: f64,
    auto_active: bool,
    prev_rates: Vec3,
    ang_accel: Vec3,
    tilt_limit_rad: f64,
    initialized: bool,
}

impl MulticopterController {
    pub(super) fn new(p: Px4MultirotorParams) -> Self {
        let mut att = AttitudeControl::new();
        att.set_proportional_gain([p.mc_roll_p, p.mc_pitch_p, p.mc_yaw_p], p.mc_yaw_weight);
        att.set_rate_limit([p.mc_rollrate_max, p.mc_pitchrate_max, p.mc_yawrate_max]);
        att.set_ref_model_frequency(p.mc_ref_w_n);
        att.set_ff_gain(p.mc_ref_ff);
        att.set_ff_limit(p.mc_ref_ff_max);
        let mut rate = RateControl::new();
        let k = [p.mc_rollrate_k, p.mc_pitchrate_k, p.mc_yawrate_k];
        rate.gain_p = [p.mc_rollrate_p * k[0], p.mc_pitchrate_p * k[1], p.mc_yawrate_p * k[2]];
        rate.gain_i = [p.mc_rollrate_i * k[0], p.mc_pitchrate_i * k[1], p.mc_yawrate_i * k[2]];
        rate.gain_d = [p.mc_rollrate_d * k[0], p.mc_pitchrate_d * k[1], p.mc_yawrate_d * k[2]];
        rate.lim_int = [p.mc_rr_int_lim, p.mc_pr_int_lim, p.mc_yr_int_lim];
        let mut alloc = ControlAllocation::new();
        alloc.airmode = p.mc_airmode;
        alloc.set_actuator_limits([0.0; NUM_ACTUATORS], [1.0; NUM_ACTUATORS]);
        alloc.set_slew_rate_limit([p.mc_slew_rate_s; NUM_ACTUATORS]);
        alloc.set_linearization_point([0.0; NUM_ACTUATORS]);
        let mut yaw_lpf = AlphaFilter::default();
        yaw_lpf.set_cutoff(p.mc_yaw_tq_cutoff);
        let mut takeoff = TakeoffHandling::new();
        takeoff.configure(
            p.com_spoolup_time,
            p.mpc_tko_ramp_t,
            p.mpc_z_vel_p_acc,
        );
        let mut pos = PositionControl::new(p.mpc_thr_hover);
        pos.gain_pos_p = [p.mpc_xy_p, p.mpc_xy_p, p.mpc_z_p];
        pos.gain_vel_p = [p.mpc_xy_vel_p_acc, p.mpc_xy_vel_p_acc, p.mpc_z_vel_p_acc];
        pos.gain_vel_i = [p.mpc_xy_vel_i_acc, p.mpc_xy_vel_i_acc, p.mpc_z_vel_i_acc];
        pos.gain_vel_d = [p.mpc_xy_vel_d_acc, p.mpc_xy_vel_d_acc, p.mpc_z_vel_d_acc];
        pos.lim_vel_horizontal = p.mpc_xy_vel_max;
        pos.lim_vel_up = p.mpc_z_vel_max_up;
        pos.lim_vel_down = p.mpc_z_vel_max_dn;
        pos.lim_thr_min = p.mpc_thr_min;
        pos.lim_thr_max = p.mpc_thr_max;
        pos.lim_thr_xy_margin = p.mpc_thr_xy_marg;
        pos.decouple_horizontal_vertical = p.mpc_acc_decouple;
        pos.lim_tilt = p.mpc_tiltmax_lnd_rad;
        let mut smoothing = PositionSmoothing::new();
        smoothing.cruise_speed = p.mpc_xy_cruise;
        smoothing.target_acceptance_radius = 0.5;
        smoothing.vertical_acceptance_radius = p.nav_mc_alt_rad;
        smoothing.max_allowed_horizontal_error = p.mpc_xy_err_max;
        smoothing.max_allowed_vertical_error = p.mpc_z_err_max;
        smoothing.horizontal_trajectory_gain = p.mpc_xy_traj_p;
        smoothing.set_max_jerk(p.mpc_jerk_auto);
        smoothing.set_max_acceleration_xy(p.mpc_acc_hor);
        smoothing.set_max_velocity_xy(p.mpc_xy_vel_max);
        let tilt_lnd = p.mpc_tiltmax_lnd_rad;
        Self {
            p,
            pos,
            att,
            rate,
            alloc,
            takeoff,
            smoothing,
            yaw_lpf,
            landed: true,
            last_time: None,
            clock: 0.0,
            auto_active: false,
            prev_rates: [0.0; 3],
            ang_accel: [0.0; 3],
            tilt_limit_rad: tilt_lnd,
            initialized: false,
        }
    }

    fn reset_runtime(&mut self) {
        self.pos.reset_integral();
        self.rate.reset_integral();
        self.att.reset();
        self.last_time = None;
        self.prev_rates = [0.0; 3];
        self.ang_accel = [0.0; 3];
    }

    /// Called while disarmed: clear integrators, takeoff state and the
    /// smoothing trajectory so the next arm starts from the parked state.
    pub(super) fn on_disarmed(&mut self, state: &VehicleState) {
        self.reset_runtime();
        self.takeoff.reset_state();
        self.smoothing.reset([0.0; 3], state.vel_ned, state.pos_ned);
        self.auto_active = false;
        self.tilt_limit_rad = self.p.mpc_tiltmax_lnd_rad;
        self.pos.lim_tilt = self.p.mpc_tiltmax_lnd_rad;
    }

    /// Run the PX4 control stack for a **position/velocity/attitude setpoint**
    /// target (used by Guided/Loiter/legacy modes).
    pub(super) fn update_position_target(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        target: &PosTarget,
        yaw: f64,
        yaw_rate: Option<f64>,
        dt: f64,
        armed: bool,
        max_xy_speed: Option<f64>,
    ) -> ActuatorCommand {
        if !armed {
            self.reset_runtime();
            return ActuatorCommand::zero(4);
        }
        self.auto_active = false;
        self.update_mc_timing(state, telemetry, dt);
        if let Some(max_xy_speed) = max_xy_speed {
            self.pos.lim_vel_horizontal = max_xy_speed.max(0.05);
        } else {
            self.pos.lim_vel_horizontal = self.p.mpc_xy_vel_max;
        }
        self.pos.lim_vel_up = self.p.mpc_z_vel_max_up;
        self.pos.lim_vel_down = self.p.mpc_z_vel_max_dn;
        self.pos.lim_thr_min = self.p.mpc_thr_min;
        let sp = TrajSetpoint {
            pos: if target.use_pos[0] || target.use_pos[1] || target.use_pos[2] {
                Some([
                    if target.use_pos[0] { target.pos[0] } else { f64::NAN },
                    if target.use_pos[1] { target.pos[1] } else { f64::NAN },
                    if target.use_pos[2] { target.pos[2] } else { f64::NAN },
                ])
            } else {
                None
            },
            vel: if target.use_vel[0] || target.use_vel[1] || target.use_vel[2] {
                Some([
                    if target.use_vel[0] { target.vel[0] } else { f64::NAN },
                    if target.use_vel[1] { target.vel[1] } else { f64::NAN },
                    if target.use_vel[2] { target.vel[2] } else { f64::NAN },
                ])
            } else {
                None
            },
            acc: if target.use_acc[0] || target.use_acc[1] || target.use_acc[2] {
                Some([
                    if target.use_acc[0] { target.acc[0] } else { f64::NAN },
                    if target.use_acc[1] { target.acc[1] } else { f64::NAN },
                    if target.use_acc[2] { target.acc[2] } else { f64::NAN },
                ])
            } else {
                None
            },
            yaw: Some(yaw),
            yawspeed: yaw_rate,
        };
        self.run_stack(state, telemetry, &sp, dt)
    }

    /// Run the PX4 control stack from an attitude/rate target
    /// (`SET_ATTITUDE_TARGET`, `GUIDED` attitude).
    pub(super) fn update_attitude_target(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        target: &AttTarget,
        armed: bool,
        dt: f64,
    ) -> ActuatorCommand {
        if !armed {
            self.reset_runtime();
            return ActuatorCommand::zero(4);
        }
        self.auto_active = false;
        self.update_mc_timing(state, telemetry, dt);
        // Attitude target is applied directly to the attitude/rate loops;
        // collective thrust maps to body-z thrust normalized to hover thrust.
        let thrust_z = if target.ignore_thrust {
            -self.p.mpc_thr_hover
        } else {
            -clamp(target.thrust, 0.0, 1.0)
        };
        if target.ignore_attitude {
            let rates = target.rates;
            let torque = self.rate.update(
                state.omega_body,
                rates,
                self.ang_accel,
                dt,
                self.landed,
            );
            let mut torque = torque;
            torque[2] = self.yaw_lpf.update(torque[2], dt);
            return self.allocate_and_actuate(torque, [0.0, 0.0, thrust_z], dt);
        }
        let q_target = quat_normalize(target.quat);
        let yawspeed = if target.ignore_rates[2] { 0.0 } else { target.rates[2] };
        self.att.set_attitude_setpoint(q_target, yawspeed, self.last_time.map(|_| dt));
        let rate_sp = self.att.update(state.quat);
        let torque = self.rate.update(
            state.omega_body,
            rate_sp,
            self.ang_accel,
            dt,
            self.landed,
        );
        let mut torque = torque;
        torque[2] = self.yaw_lpf.update(torque[2], dt);
        self.allocate_and_actuate(torque, [0.0, 0.0, thrust_z], dt)
    }

    /// Full PX4 AUTO mission stack: position smoothing trajectory -> position
    /// controller -> attitude controller -> rate controller -> allocation.
    pub(super) fn update_auto(
        &mut self,
        state: &VehicleState,
        telemetry: &FdmTelemetry,
        dt: f64,
        armed: bool,
        waypoints: &[Vec3; 3],
        acceptance_radius: f64,
        want_takeoff: bool,
        yaw_sp: f64,
        yaw_rate_sp: Option<f64>,
        cruise_speed: f64,
    ) -> ActuatorCommand {
        if !armed {
            self.reset_runtime();
            return ActuatorCommand::zero(4);
        }
        self.update_mc_timing(state, telemetry, dt);
        if !self.auto_active {
            // FlightTaskAuto activation: restart the smoothing trajectory
            // from the current vehicle state (PX4 `_position_smoothing.reset`).
            self.smoothing.reset([0.0; 3], state.vel_ned, state.pos_ned);
            self.reset_runtime();
            self.auto_active = true;
        }
        self.smoothing.target_acceptance_radius = acceptance_radius;
        self.smoothing.vertical_acceptance_radius = self.p.nav_mc_alt_rad;
        self.smoothing.cruise_speed = cruise_speed.max(0.05);
        self.takeoff.update_state(
            armed,
            state.on_ground,
            want_takeoff,
            self.clock,
            dt,
            false,
        );
        let not_taken_off = self.takeoff.state < TakeoffState::Rampup;
        let flying = self.takeoff.state >= TakeoffState::Flight;
        let speed_up_ramp = self.takeoff.update_ramp(dt, self.p.mpc_z_vel_max_up);
        let tilt_limit_deg;
        if self.takeoff.state < TakeoffState::Flight {
            tilt_limit_deg = self.p.mpc_tiltmax_lnd_rad;
        } else {
            tilt_limit_deg = self.p.mpc_tiltmax_air_rad;
        }
        // Tilt limit slew rate (0.2 rad/s)
        let diff = tilt_limit_deg - self.tilt_limit_rad;
        let max_step = 0.2 * dt;
        self.tilt_limit_rad += clamp(diff, -max_step, max_step);
        self.pos.lim_tilt = self.tilt_limit_rad;
        if not_taken_off {
            // Not flying yet: keep thrust zero (PX4's 100 m/s^2 down accel
            // failsafe setpoint) and reset integrators.
            let empty = TrajSetpoint {
                pos: None,
                vel: None,
                acc: Some([0.0, 0.0, 100.0]),
                yaw: Some(yaw_sp),
                yawspeed: yaw_rate_sp,
            };
            self.pos.set_state(&self.control_states(state));
            self.pos.set_input_setpoint(&empty);
            self.pos.reset_integral();
            let _ = self.pos.update(dt);
            // During takeoff ramp, thrust is produced by the ramp controller
            // once the takeoff state reaches Rampup; let the smoothing model
            // build the vertical setpoint.
        }
        // Build the smoothed setpoint from waypoints. PX4 passes the task
        // velocity setpoint as feedforward; for a position waypoint task it
        // is NaN, so no feedforward is added here.
        let mut smoothed = self.smoothing.generate_setpoints(
            state.pos_ned,
            waypoints,
            None,
            dt,
            false,
        );
        // Takeoff constraints: limit Z velocity and acceleration while ramping.
        if want_takeoff && self.takeoff.state < TakeoffState::Flight {
            let ramp = speed_up_ramp.max(0.05);
            self.smoothing.set_max_velocity_z(ramp.min(self.p.mpc_z_vel_max_up));
            self.smoothing.set_max_acceleration_z((self.p.mpc_tko_speed / self.p.mpc_tko_ramp_t.max(0.1)).min(2.0));
            self.smoothing.force_set_position([f64::NAN, f64::NAN, state.pos_ned[2]]);
            smoothed.yaw = Some(yaw_sp);
            smoothed.yawspeed = yaw_rate_sp;
        } else {
            if self.smoothing.current_velocity_z() < 0.0 {
                self.smoothing.set_max_velocity_z(self.p.mpc_z_v_auto_up);
                self.smoothing.set_max_acceleration_z(self.p.mpc_acc_up_max);
            } else {
                self.smoothing.set_max_velocity_z(self.p.mpc_z_v_auto_dn);
                self.smoothing.set_max_acceleration_z(self.p.mpc_acc_down_max);
            }
            smoothed.yaw = Some(yaw_sp);
            smoothed.yawspeed = yaw_rate_sp;
        }
        // Takeoff ramp may still be active while the state has not yet reached
        // Flight; in that case we let the normal stack run with the smoothed
        // setpoint (the vel limit was already clamped).
        let _ = flying;
        if not_taken_off {
            // Allow ramp-up branch: once state is Rampup, fall through to run stack.
            if self.takeoff.state < TakeoffState::Rampup {
                // PX4 spoolup: spin the motors up to idle thrust over
                // COM_SPOOLUP_TIME instead of jumping straight to hover.
                let frac = if self.takeoff.spoolup_time > f64::EPSILON {
                    ((self.clock - self.takeoff.armed_time) / self.takeoff.spoolup_time)
                        .clamp(0.0, 1.0)
                } else {
                    1.0
                };
                let idle = self.p.mpc_thr_min * frac;
                return ActuatorCommand::from_channels([idle; NUM_ACTUATORS]);
            }
        }
        // PX4 MulticopterPositionControl: during the takeoff ramp the
        // upward velocity limit starts negative (ramping from zero thrust)
        // and the minimum thrust is 0 until flying; the vertical accel
        // feedforward is dropped while ramping.
        self.pos.lim_vel_up = speed_up_ramp.min(self.p.mpc_z_vel_max_up);
        self.pos.lim_thr_min = if flying {
            self.p.mpc_thr_min
        } else {
            0.0
        };
        let mut sp = smoothed;
        if self.takeoff.state == TakeoffState::Rampup {
            if let Some(acc) = sp.acc {
                sp.acc = Some([acc[0], acc[1], f64::NAN]);
            }
        }
        self.run_stack(state, telemetry, &sp, dt)
    }

    fn control_states(&self, state: &VehicleState) -> ControlStates {
        ControlStates {
            pos: state.pos_ned,
            vel: state.vel_ned,
            accel: state.accel_ned,
            yaw: state.heading_rad(),
        }
    }

    fn update_mc_timing(&mut self, state: &VehicleState, _telemetry: &FdmTelemetry, dt: f64) {
        self.clock += dt.max(0.0);
        self.landed = state.on_ground;
        // Angular acceleration estimate via filtered derivative of gyro.
        if self.last_time.is_some() && dt > 1e-6 {
            let raw = [
                (state.omega_body[0] - self.prev_rates[0]) / dt,
                (state.omega_body[1] - self.prev_rates[1]) / dt,
                (state.omega_body[2] - self.prev_rates[2]) / dt,
            ];
            // low-pass ~20 Hz (IMU_DGYRO_CUTOFF)
            let alpha = dt / (dt + 1.0 / (2.0 * PI * 20.0));
            for i in 0..3 {
                self.ang_accel[i] += alpha * (raw[i] - self.ang_accel[i]);
            }
        }
        self.prev_rates = state.omega_body;
        self.last_time = Some(0.0);
    }

    fn run_stack(
        &mut self,
        state: &VehicleState,
        _telemetry: &FdmTelemetry,
        sp: &TrajSetpoint,
        dt: f64,
    ) -> ActuatorCommand {
        // Tilt-limit slew (PX4 MPC_TILTMAX_* ground/air blend, 0.2 rad/s).
        let tilt_target = if state.on_ground {
            self.p.mpc_tiltmax_lnd_rad
        } else {
            self.p.mpc_tiltmax_air_rad
        };
        let max_step = 0.2 * dt.max(0.0);
        if (tilt_target - self.tilt_limit_rad).abs() <= max_step {
            self.tilt_limit_rad = tilt_target;
        } else {
            self.tilt_limit_rad += if tilt_target > self.tilt_limit_rad { max_step } else { -max_step };
        }
        if !self.auto_active {
            self.pos.lim_tilt = self.tilt_limit_rad;
        }
        self.pos.set_state(&self.control_states(state));
        self.pos.set_input_setpoint(sp);
        let yaw_sp = sp.yaw.unwrap_or(state.heading_rad());
        let yaw_rate = sp.yawspeed;
        let valid = self.pos.update(dt);
        if !valid {
            self.pos.reset_integral();
        }
        let thr_sp = self.pos.get_thrust_sp();
        let yaw = if yaw_sp.is_finite() { yaw_sp } else { state.heading_rad() };
        let q_des = ControlMath::thrust_to_attitude(thr_sp, yaw);
        let yawspeed = yaw_rate.unwrap_or(0.0);
        if self.att.set_attitude_setpoint(q_des, yawspeed, Some(dt)) {
            // ok
        }
        let rate_sp = self.att.update(state.quat);
        let mut torque = self
            .rate
            .update(state.omega_body, rate_sp, self.ang_accel, dt, self.landed);
        torque[2] = self.yaw_lpf.update(torque[2], dt);
        // vehicle_thrust_setpoint body z = -thrust vector magnitude (norm is
        // encoded in |-thr_sp|), with x/y = 0 for multirotor.
        let thrust_z = -v_norm(thr_sp);
        self.allocate_and_actuate(torque, [0.0, 0.0, thrust_z], dt)
    }

    fn allocate_and_actuate(
        &mut self,
        torque: Vec3,
        thrust: Vec3,
        dt: f64,
    ) -> ActuatorCommand {
        let mut control = [0.0; NUM_AXES];
        control[0] = torque[0];
        control[1] = torque[1];
        control[2] = torque[2];
        control[3] = thrust[0];
        control[4] = thrust[1];
        control[5] = thrust[2];
        self.alloc.allocate(control);
        let (sat_pos, sat_neg) = self.alloc.set_saturation_status();
        self.rate.sat_pos = sat_pos;
        self.rate.sat_neg = sat_neg;
        self.alloc.apply_slew_rate_limit(dt);
        self.alloc.clip_actuator_setpoint();
        let mut ch = [0.0; 4];
        for i in 0..4 {
            ch[i] = self.alloc.actuator_sp[i];
        }
        ActuatorCommand::from_channels(ch)
    }
}
#[cfg(test)]
mod tests {
    use super::*;

    // ---- pure numeric helpers ----

    #[test]
    fn invert_matrix_identity() {
        let identity = [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ];
        let inv = invert_matrix(identity).expect("identity is invertible");
        for i in 0..4 {
            for j in 0..4 {
                let expected = if i == j { 1.0 } else { 0.0 };
                assert!((inv[i][j] - expected).abs() < 1e-9, "inv[{i}][{j}] = {}", inv[i][j]);
            }
        }
    }

    #[test]
    fn invert_matrix_singular_returns_none() {
        let zero = [[0.0; 4]; 4];
        assert!(invert_matrix(zero).is_none());
    }

    #[test]
    fn constrain_xy_within_limit_is_unchanged() {
        // v0 + v1 already inside the circle of radius `max`: ControlMath::constrainXY
        // returns the sum untouched.
        let v0 = [1.0, 0.0];
        let v1 = [0.5, 0.0];
        let out = ControlMath::constrain_xy(v0, v1, 5.0);
        assert!((out[0] - 1.5).abs() < 1e-9);
        assert!((out[1] - 0.0).abs() < 1e-9);
    }

    #[test]
    fn constrain_xy_exceeding_limit_is_clamped_to_the_circle() {
        let v0 = [4.0, 0.0];
        let v1 = [4.0, 0.0];
        let out = ControlMath::constrain_xy(v0, v1, 5.0);
        let norm = (out[0] * out[0] + out[1] * out[1]).sqrt();
        assert!((norm - 5.0).abs() < 1e-6, "expected norm 5.0, got {norm}");
    }

    #[test]
    fn compute_max_speed_from_distance_degenerates_without_jerk_or_accel() {
        // PX4's formula divides by jerk/accel; with either at zero this must fall
        // back to the final speed rather than panicking or returning NaN/inf.
        assert_eq!(compute_max_speed_from_distance(0.0, 3.0, 10.0, 2.0), 2.0);
        assert_eq!(compute_max_speed_from_distance(4.0, 0.0, 10.0, 2.0), 2.0);
    }

    #[test]
    fn compute_max_speed_from_distance_is_monotonic_in_distance() {
        let near = compute_max_speed_from_distance(4.0, 3.0, 2.0, 0.0);
        let far = compute_max_speed_from_distance(4.0, 3.0, 20.0, 0.0);
        assert!(far > near, "more braking distance should allow a higher max speed");
    }

    #[test]
    fn quat_from_two_vectors_identical_axes_is_identity() {
        let q = quat_from_two_vectors([0.0, 0.0, -1.0], [0.0, 0.0, -1.0]);
        // No rotation needed: w ~= 1, vector part ~= 0 (up to normalization sign).
        assert!((q[0].abs() - 1.0).abs() < 1e-6, "q = {q:?}");
        assert!(q[1].abs() < 1e-6 && q[2].abs() < 1e-6 && q[3].abs() < 1e-6, "q = {q:?}");
    }

    #[test]
    fn alpha_filter_first_sample_passes_through() {
        let mut f = AlphaFilter::default();
        f.set_cutoff(10.0);
        let out = f.update(5.0, 0.004);
        // Not yet initialized: the first call seeds the state with the sample
        // itself rather than filtering towards it from zero.
        assert_eq!(out, 5.0);
    }

    #[test]
    fn alpha_filter_converges_towards_a_held_input() {
        let mut f = AlphaFilter::default();
        f.set_cutoff(50.0);
        let mut last = f.update(0.0, 0.004);
        for _ in 0..200 {
            last = f.update(1.0, 0.004);
        }
        assert!((last - 1.0).abs() < 0.05, "expected convergence close to 1.0, got {last}");
    }

    // ---- quad-X control allocation sanity checks ----

    #[test]
    fn quad_x_pure_thrust_mixes_evenly_across_all_four_rotors() {
        // Zero roll/pitch/yaw torque demand, pure +thrust: the symmetric quad-X
        // layout must split the command equally across all four motors. A
        // regression in the effectiveness matrix or its pseudo-inverse (e.g. a
        // sign or indexing error in one rotor's position/KM) would break this
        // symmetry even if the controller otherwise "looks" like it flies.
        let mut alloc = ControlAllocation::new();
        let mut control_sp = [0.0; NUM_AXES];
        control_sp[AXIS_THRUST_Z] = -0.5; // NED: thrust command is negative-z (up)
        alloc.allocate(control_sp);
        let sp = alloc.actuator_sp;
        for i in 1..4 {
            assert!(
                (sp[i] - sp[0]).abs() < 1e-6,
                "expected all 4 actuators equal for pure thrust, got {sp:?}"
            );
        }
    }

    #[test]
    fn quad_x_actuator_setpoint_stays_within_limits_after_clipping() {
        let mut alloc = ControlAllocation::new();
        let mut control_sp = [0.0; NUM_AXES];
        // Deliberately over-demand roll together with near-max thrust so the
        // allocator has to desaturate rather than just scale linearly.
        control_sp[AXIS_ROLL] = 5.0;
        control_sp[AXIS_THRUST_Z] = -0.95;
        alloc.allocate(control_sp);
        alloc.clip_actuator_setpoint();
        for (i, &v) in alloc.actuator_sp.iter().enumerate() {
            assert!(
                (0.0..=1.0).contains(&v),
                "actuator {i} out of [0,1] after clipping: {v}"
            );
        }
    }
}

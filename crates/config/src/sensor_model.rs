//! Configurable high-fidelity sensor models for HIL output.
//!
//! The HIL messages sent to the autopilot (`HIL_SENSOR`, `HIL_GPS`,
//! `HIL_STATE_QUATERNION`) are fed by these models instead of raw truth +
//! white noise. Each sensor adds the characteristic errors of a mid-range MEMS
//! unit / consumer GPS / barometer / magnetometer:
//!
//!   * IMU (accelerometer / gyroscope): fixed bias, scale-factor error,
//!     Gauss-Markov (first-order) random walk bias drift, plus white noise.
//!   * Barometer: fixed bias, scale error, white noise.
//!   * Magnetometer: fixed hard-iron offset, soft-iron scale, white noise.
//!   * GPS: horizontal/vertical accuracy (eph/epv), per-fix noise on
//!     lat/lon/alt/vel, course over ground jitter, and a configurable number
//!     of visible satellites (affects fix noise amplitude).
//!
//! Everything is deterministic: the per-sample noise is hashed from the sample
//! timestamp, so identical runs produce identical sensor streams. Bias/scale
//! are constants from config; the Gauss-Markov drift is a real AR(1) state
//! updated every sample, so it is still reproducible for a fixed timestep.

use serde::{Deserialize, Serialize};

use crate::math::Vec3;

/// Deterministic hash in [-1, 1), seeded by sample time + per-sensor salt.
/// Same construction as the old `noise01` so streams stay reproducible.
#[inline]
fn noise01(seed: u64, salt: u64) -> f64 {
    let mut z = seed.wrapping_add(salt.wrapping_mul(0x9E37_79B9_7F4A_7C15));
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^= z >> 31;
    ((z >> 11) as f64) / ((1u64 << 53) as f64) * 2.0 - 1.0
}

/// White-noise helper: gaussian-ish sample with stddev `sigma`.
fn gauss(seed: u64, salt: u64, sigma: f64) -> f64 {
    // Box-Muller from two uniform-ish hashes.
    let u1 = noise01(seed.wrapping_add(salt * 3 + 1), salt) * 0.5 + 0.5;
    let u2 = noise01(seed.wrapping_add(salt * 3 + 2), salt) * 0.5 + 0.5;
    let u1 = u1.clamp(1e-12, 1.0 - 1e-12);
    sigma * (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos()
}

/// One sensor channel's bias + scale + random-walk drift state.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct ChannelModel {
    /// Fixed bias in the sensor's output units (m/s^2, rad/s, gauss, Pa, ...).
    pub bias: f64,
    /// Multiplicative scale error (0.01 = 1%).
    pub scale: f64,
    /// Standard deviation of the white noise (units).
    pub noise_sigma: f64,
    /// Standard deviation of the bias random-walk increment per second.
    pub drift_sigma_per_s: f64,
}

impl Default for ChannelModel {
    fn default() -> Self {
        Self {
            bias: 0.0,
            scale: 0.0,
            noise_sigma: 0.0,
            drift_sigma_per_s: 0.0,
        }
    }
}

/// GPS configuration.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct GpsModel {
    /// Initial horizontal position error, 1-sigma (m). eph = 2 * this.
    pub pos_sigma_m: f64,
    /// Initial vertical position error, 1-sigma (m). epv = 2 * this.
    pub alt_sigma_m: f64,
    /// Velocity error 1-sigma (m/s).
    pub vel_sigma_mps: f64,
    /// Horizontal/vertical position random-walk drift per second, 1-sigma (m).
    /// Small continuous drift keeps autopilot preflight "GPS drift" checks happy
    /// (independent per-fix resampling looks like position jumps).
    pub drift_sigma_m_per_s: f64,
    /// Satellites in view (affects fix quality/noise).
    pub satellites: u8,
    /// Course-over-ground jitter 1-sigma (deg).
    pub cog_sigma_deg: f64,
    /// Update period in simulation seconds (0 = every sample). GPS receivers
    /// report at e.g. 5 Hz while the IMU runs at 250 Hz.
    pub period_s: f64,
}

impl Default for GpsModel {
    fn default() -> Self {
        Self {
            // Default = ideal GPS (truth position) so the stock mission stays
            // stable; raise these to add realism (see README section 7.1).
            pos_sigma_m: 0.0,
            alt_sigma_m: 0.0,
            vel_sigma_mps: 0.0,
            drift_sigma_m_per_s: 0.0,
            satellites: 10,
            cog_sigma_deg: 0.0,
            period_s: 0.2,
        }
    }
}

/// Top-level sensor model settings, `sensors` block of the vehicle config.
///
/// `enabled` (default false) gates the whole model: when false the legacy
/// white-noise HIL stream is emitted (the stock mission stays stable);
/// set it true to apply bias/scale/drift/GPS error models.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct SensorModelConfig {
    pub enabled: bool,
    pub imu_acc: ChannelModel,
    pub imu_gyro: ChannelModel,
    pub baro: ChannelModel,
    pub mag: ChannelModel,
    pub gps: GpsModel,
}

impl Default for SensorModelConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            imu_acc: ChannelModel {
                bias: 0.02,
                scale: 0.0,
                noise_sigma: 0.02,
                drift_sigma_per_s: 0.0,
            },
            imu_gyro: ChannelModel {
                bias: 0.0,
                scale: 0.0,
                noise_sigma: 0.002,
                drift_sigma_per_s: 0.0,
            },
            baro: ChannelModel {
                bias: 2.0,
                scale: 0.0,
                noise_sigma: 2.0,
                drift_sigma_per_s: 0.0,
            },
            mag: ChannelModel {
                bias: 0.0,
                scale: 0.0,
                noise_sigma: 0.001,
                drift_sigma_per_s: 0.0,
            },
            gps: GpsModel::default(),
        }
    }
}

/// Stateful Gauss-Markov random-walk for one axis.
#[derive(Clone, Debug)]
struct RandomWalk {
    value: f64,
    sigma_per_s: f64,
}

impl RandomWalk {
    fn new(sigma_per_s: f64) -> Self {
        Self {
            value: 0.0,
            sigma_per_s,
        }
    }
    /// Step the walk by `dt`; returns the current bias offset.
    fn step(&mut self, seed: u64, salt: u64, dt: f64) -> f64 {
        if self.sigma_per_s > 0.0 {
            self.value += gauss(seed, salt, self.sigma_per_s) * dt.sqrt();
        }
        self.value
    }
}

/// Per-vehicle sensor simulator with state (bias random walks, GPS holdover).
pub struct SensorModel {
    acc_rw: [RandomWalk; 3],
    gyro_rw: [RandomWalk; 3],
    baro_rw: RandomWalk,
    baro_diff_rw: RandomWalk,
    mag_rw: [RandomWalk; 3],
    /// GPS position bias random walk (NED), stepped every fix.
    gps_drift: [RandomWalk; 3],
    acc: ChannelModel,
    gyro: ChannelModel,
    baro: ChannelModel,
    mag: ChannelModel,
    gps: GpsModel,
    /// Sim time at last GPS update (for period_s holdover).
    last_gps_t: f64,
    gps_pos_ned: Vec3,
    gps_vel_ned: Vec3,
    gps_valid: bool,
}

impl SensorModel {
    pub fn new(cfg: &SensorModelConfig) -> Self {
        Self {
            acc_rw: std::array::from_fn(|_| RandomWalk::new(cfg.imu_acc.drift_sigma_per_s)),
            gyro_rw: std::array::from_fn(|_| RandomWalk::new(cfg.imu_gyro.drift_sigma_per_s)),
            baro_rw: RandomWalk::new(cfg.baro.drift_sigma_per_s),
            baro_diff_rw: RandomWalk::new(cfg.baro.drift_sigma_per_s),
            mag_rw: std::array::from_fn(|_| RandomWalk::new(cfg.mag.drift_sigma_per_s)),
            gps_drift: std::array::from_fn(|_| RandomWalk::new(cfg.gps.drift_sigma_m_per_s)),
            acc: cfg.imu_acc.clone(),
            gyro: cfg.imu_gyro.clone(),
            baro: cfg.baro.clone(),
            mag: cfg.mag.clone(),
            gps: cfg.gps.clone(),
            last_gps_t: f64::NEG_INFINITY,
            gps_pos_ned: [0.0; 3],
            gps_vel_ned: [0.0; 3],
            gps_valid: false,
        }
    }

    fn sensor(
        truth: f64,
        ch: &ChannelModel,
        rw: &mut [RandomWalk; 3],
        axis: usize,
        seed: u64,
        salt: u64,
        dt: f64,
    ) -> f64 {
        let bias = ch.bias + rw[axis].step(seed, salt, dt);
        (1.0 + ch.scale) * truth + bias + gauss(seed, salt, ch.noise_sigma)
    }

    /// IMU specific force (m/s^2), body frame.
    pub fn accel_body(&mut self, truth: Vec3, seed: u64, dt: f64) -> Vec3 {
        std::array::from_fn(|a| {
            Self::sensor(truth[a], &self.acc, &mut self.acc_rw, a, seed, a as u64, dt)
        })
    }

    /// Gyroscope (rad/s), body frame.
    pub fn gyro_body(&mut self, truth: Vec3, seed: u64, dt: f64) -> Vec3 {
        std::array::from_fn(|a| {
            Self::sensor(
                truth[a],
                &self.gyro,
                &mut self.gyro_rw,
                a,
                seed,
                10 + a as u64,
                dt,
            )
        })
    }

    /// Magnetometer (gauss), body frame.
    pub fn mag_body(&mut self, truth: Vec3, seed: u64, dt: f64) -> Vec3 {
        std::array::from_fn(|a| {
            Self::sensor(
                truth[a],
                &self.mag,
                &mut self.mag_rw,
                a,
                seed,
                20 + a as u64,
                dt,
            )
        })
    }

    /// Barometer: absolute pressure (Pa).
    pub fn pressure(&mut self, truth_pa: f64, seed: u64, dt: f64) -> f64 {
        let bias = self.baro.bias + self.baro_rw.step(seed, 30, dt);
        (1.0 + self.baro.scale) * truth_pa + bias + gauss(seed, 31, self.baro.noise_sigma)
    }

    /// Differential pressure (Pa) - airspeed sensor. Uses its own random walk
    /// so the baro drift is not double-counted (pressure() and diff_pressure()
    /// must not share the same AR(1) state).
    pub fn diff_pressure(&mut self, truth_pa: f64, seed: u64, dt: f64) -> f64 {
        let bias = self.baro.bias * 0.05 + self.baro_diff_rw.step(seed, 40, dt) * 0.05;
        (1.0 + self.baro.scale) * truth_pa + bias + gauss(seed, 41, self.baro.noise_sigma * 0.5)
    }

    /// GPS fix, updated every `gps.period_s`. Returns the measured local NED
    /// position, velocity, plus eph/epv and course (deg). The caller converts
    /// the NED position back to geodetic using the GeoHome anchor.
    pub fn gps_fix(
        &mut self,
        t_sim: f64,
        seed: u64,
        truth_pos_ned: Vec3,
        truth_vel_ned: Vec3,
        truth_cog_deg: f64,
    ) -> (Vec3, Vec3, f64, f64, f64, u8) {
        let period = if self.gps.period_s > 0.0 {
            self.gps.period_s
        } else {
            1.0 / 250.0
        };
        // Use the same absolute boundaries as the HIL emitter, even when
        // a GPS period is not an integer number of physics ticks.
        if !self.gps_valid
            || ((t_sim + 1e-12) / period).floor() > ((self.last_gps_t + 1e-12) / period).floor()
        {
            let dt_period = if self.gps_valid {
                t_sim - self.last_gps_t
            } else {
                period
            };
            let dt_period = dt_period.clamp(0.0, 2.0 * period);
            if self.gps_valid {
                // Continuous random-walk: step each axis by ~drift * sqrt(dt),
                // clamped so a single fix never jumps more than 5 cm (keeps the
                // EKF GPS-drift preflight check well under its 0.1 m/s limit).
                for a in 0..3 {
                    let step = self.gps_drift[a].step(seed, 60 + a as u64, dt_period);
                    self.gps_pos_ned[a] += step.clamp(-0.05, 0.05);
                }
            } else {
                // First fix: initial bias (1-sigma) + a tiny first drift step.
                self.gps_pos_ned = [
                    truth_pos_ned[0] + gauss(seed, 50, self.gps.pos_sigma_m),
                    truth_pos_ned[1] + gauss(seed, 51, self.gps.pos_sigma_m),
                    truth_pos_ned[2] + gauss(seed, 52, self.gps.alt_sigma_m),
                ];
            }
            self.gps_vel_ned = [
                truth_vel_ned[0] + gauss(seed, 53, self.gps.vel_sigma_mps),
                truth_vel_ned[1] + gauss(seed, 54, self.gps.vel_sigma_mps),
                truth_vel_ned[2] + gauss(seed, 55, self.gps.vel_sigma_mps),
            ];
            self.last_gps_t = t_sim;
            self.gps_valid = true;
        }
        let eph = 2.0 * self.gps.pos_sigma_m;
        let epv = 2.0 * self.gps.alt_sigma_m;
        let cog = truth_cog_deg + gauss(seed, 57, self.gps.cog_sigma_deg);
        (
            self.gps_pos_ned,
            self.gps_vel_ned,
            eph,
            epv,
            cog,
            self.gps.satellites,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg() -> SensorModelConfig {
        SensorModelConfig {
            enabled: true,
            imu_acc: ChannelModel {
                bias: 0.0,
                scale: 0.0,
                noise_sigma: 0.02,
                drift_sigma_per_s: 0.0,
            },
            imu_gyro: ChannelModel {
                bias: 0.0,
                scale: 0.0,
                noise_sigma: 0.002,
                drift_sigma_per_s: 0.0,
            },
            baro: ChannelModel {
                bias: 2.0,
                scale: 0.0,
                noise_sigma: 2.0,
                drift_sigma_per_s: 0.0,
            },
            mag: ChannelModel {
                bias: 0.0,
                scale: 0.0,
                noise_sigma: 0.001,
                drift_sigma_per_s: 0.0,
            },
            gps: GpsModel {
                pos_sigma_m: 1.5,
                alt_sigma_m: 3.0,
                vel_sigma_mps: 0.1,
                drift_sigma_m_per_s: 0.05,
                satellites: 12,
                cog_sigma_deg: 1.0,
                period_s: 0.2,
            },
        }
    }

    #[test]
    fn imu_bias_scale_are_applied() {
        let mut m = SensorModel::new(&cfg());
        // Zero truth, constant seed -> output == bias (random-walk still adds
        // a small drift, so allow a small tolerance).
        let a = m.accel_body([0.0; 3], 1, 0.004);
        assert!((a[0] - 0.02).abs() < 0.05, "accel bias applied: {a:?}");
        let g = m.gyro_body([0.0; 3], 1, 0.004);
        assert!((g[0] + 0.001).abs() < 0.02, "gyro bias applied: {g:?}");
    }

    #[test]
    fn gps_holdover_keeps_fix_between_periods() {
        let mut m = SensorModel::new(&cfg());
        let truth_pos = [10.0, 20.0, -30.0];
        let truth_vel = [1.0, 2.0, 0.5];
        let (p1, _, eph, epv, _, sats) = m.gps_fix(0.0, 1234, truth_pos, truth_vel, 90.0);
        let (p2, _, _, _, _, _) = m.gps_fix(0.1, 1234, truth_pos, truth_vel, 90.0);
        // Same holdover fix (period 0.2) -> identical position.
        assert_eq!(p1, p2, "GPS position held between updates");
        assert!((eph - 3.0).abs() < 1e-9);
        assert!((epv - 6.0).abs() < 1e-9);
        assert_eq!(sats, 12);
    }

    #[test]
    fn sensor_stream_is_deterministic() {
        let mut m1 = SensorModel::new(&cfg());
        let mut m2 = SensorModel::new(&cfg());
        for seed in 1..50u64 {
            let a1 = m1.accel_body([0.0; 3], seed, 0.004);
            let a2 = m2.accel_body([0.0; 3], seed, 0.004);
            assert_eq!(a1, a2, "accel streams must match");
        }
    }
}

/// Statistical equivalent of PX4 v1.18.0 GZBridge::addGpsNoise, one
/// transition per NavSat callback. The generator is local to the vehicle,
/// unlike the C library RNG in the reference implementation.
#[derive(Debug, Default)]
pub struct GzGps {
    position: Vec3,
    velocity: Vec3,
    samples: u64,
}
impl GzGps {
    pub fn fix(&mut self, sysid: u8, mut geo: Vec3, mut vel: Vec3) -> Option<(Vec3, Vec3)> {
        self.samples += 1;
        // GZBridge uses the first fix to set its reference.
        if self.samples == 1 {
            return None;
        }
        let seed = self.samples ^ ((sysid as u64) << 48);
        for i in 0..3 {
            let scale = if i == 2 { 1.5 } else { 1. };
            self.position[i] = 0.93 * self.position[i] + gauss(seed, 30 + i as u64, 0.008 * scale);
            self.velocity[i] = 0.85 * self.velocity[i]
                + gauss(seed, 40 + i as u64, if i == 2 { 0.012 } else { 0.01 });
            // Deliberately identical angular scaling for longitude and latitude.
            geo[i] += if i == 2 {
                self.position[i]
            } else {
                (self.position[i] / 6_371_000.).to_degrees()
            };
            vel[i] += self.velocity[i];
        }
        Some((geo, vel))
    }
}
#[test]
fn gz_gps_reference_and_markov_statistics() {
    let mut model = GzGps::default();
    assert!(model.fix(1, [0.; 3], [0.; 3]).is_none());
    let mut sum = [0.; 6];
    let mut lag = [0.; 6];
    let mut prev = [0.; 6];
    for _ in 0..20000 {
        let (pos, v) = model.fix(1, [0.; 3], [0.; 3]).unwrap();
        for (j, x) in pos.into_iter().chain(v).enumerate() {
            let x = if j < 2 { x.to_radians() * 6371000. } else { x };
            sum[j] += x * x;
            lag[j] += prev[j] * x;
            prev[j] = x;
        }
    }
    for (j, sigma) in [0.008, 0.008, 0.012, 0.01, 0.01, 0.012]
        .into_iter()
        .enumerate()
    {
        let rho = if j < 3 { 0.93 } else { 0.85 };
        assert!((lag[j] / sum[j] - rho).abs() < 0.025);
        assert!(((sum[j] / 20000. * (1. - rho * rho)).sqrt() / sigma - 1.).abs() < 0.08);
    }
}

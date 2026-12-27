//! Small dependency-free linear algebra / quaternion / geodesy helpers.
//!
//! Conventions used everywhere in the simulator:
//! * World frame: NED (x = North, y = East, z = Down), meters.
//! * Body frame: FRD (x = Forward, y = Right, z = Down), meters.
//! * Quaternions are `[w, x, y, z]` and rotate **body -> NED**.
//! * Euler angles are intrinsic ZYX: yaw (about Down), pitch (about Right),
//!   roll (about Forward). Positive pitch = nose up, positive roll = right
//!   wing down, positive yaw = nose right.

pub type Vec3 = [f64; 3];
pub type Quat = [f64; 4];

pub const GRAVITY: f64 = 9.80665;
/// WGS84 mean earth radius, adequate for local tangent-plane conversions.
const EARTH_RADIUS_M: f64 = 6_378_137.0;

#[inline]
pub fn v_add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
pub fn v_sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
pub fn v_scale(a: Vec3, s: f64) -> Vec3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

#[inline]
pub fn v_dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
pub fn v_cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
pub fn v_norm(a: Vec3) -> f64 {
    v_dot(a, a).sqrt()
}

pub fn v_normalize(a: Vec3) -> Vec3 {
    let n = v_norm(a);
    if n > 1e-12 {
        v_scale(a, 1.0 / n)
    } else {
        [0.0, 0.0, 0.0]
    }
}

pub fn v_clamp_norm(a: Vec3, max_norm: f64) -> Vec3 {
    let n = v_norm(a);
    if n > max_norm && n > 1e-12 {
        v_scale(a, max_norm / n)
    } else {
        a
    }
}

pub fn clamp(v: f64, lo: f64, hi: f64) -> f64 {
    if v < lo {
        lo
    } else if v > hi {
        hi
    } else {
        v
    }
}

/// Wrap an angle in radians to `(-pi, pi]`.
pub fn wrap_pi(angle: f64) -> f64 {
    let mut a = angle;
    while a > std::f64::consts::PI {
        a -= std::f64::consts::TAU;
    }
    while a <= -std::f64::consts::PI {
        a += std::f64::consts::TAU;
    }
    a
}

// ---------------------------------------------------------------------------
// Quaternions
// ---------------------------------------------------------------------------

#[inline]
pub fn quat_mul(a: Quat, b: Quat) -> Quat {
    [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ]
}

#[inline]
pub fn quat_conj(q: Quat) -> Quat {
    [q[0], -q[1], -q[2], -q[3]]
}

pub fn quat_normalize(q: Quat) -> Quat {
    let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    if n > 1e-12 {
        [q[0] / n, q[1] / n, q[2] / n, q[3] / n]
    } else {
        [1.0, 0.0, 0.0, 0.0]
    }
}

/// Rotate a vector from body to world with a body->NED quaternion.
pub fn quat_rotate(q: Quat, v: Vec3) -> Vec3 {
    let u: Vec3 = [q[1], q[2], q[3]];
    let t = v_scale(v_cross(u, v), 2.0);
    v_add(v_add(v, v_scale(t, q[0])), v_cross(u, t))
}

/// Rotate a vector from world to body.
pub fn quat_inverse_rotate(q: Quat, v: Vec3) -> Vec3 {
    quat_rotate(quat_conj(q), v)
}

/// ZYX Euler (roll, pitch, yaw) -> body->NED quaternion.
pub fn quat_from_euler(roll: f64, pitch: f64, yaw: f64) -> Quat {
    let (sr, cr) = (roll * 0.5).sin_cos();
    let (sp, cp) = (pitch * 0.5).sin_cos();
    let (sy, cy) = (yaw * 0.5).sin_cos();
    quat_normalize([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ])
}

/// body->NED quaternion -> ZYX Euler (roll, pitch, yaw).
pub fn quat_to_euler(q: Quat) -> (f64, f64, f64) {
    let [w, x, y, z] = quat_normalize(q);
    let roll = (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y));
    let sinp = clamp(2.0 * (w * y - z * x), -1.0, 1.0);
    let pitch = sinp.asin();
    let yaw = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z));
    (roll, pitch, yaw)
}

/// Quaternion from orthonormal body axes expressed in NED.
pub fn quat_from_axes(x_b: Vec3, y_b: Vec3, z_b: Vec3) -> Quat {
    let r00 = x_b[0];
    let r10 = x_b[1];
    let r20 = x_b[2];
    let r01 = y_b[0];
    let r11 = y_b[1];
    let r21 = y_b[2];
    let r02 = z_b[0];
    let r12 = z_b[1];
    let r22 = z_b[2];
    let trace = r00 + r11 + r22;
    let q = if trace > 0.0 {
        let s = (trace + 1.0).sqrt() * 2.0;
        [0.25 * s, (r21 - r12) / s, (r02 - r20) / s, (r10 - r01) / s]
    } else if r00 > r11 && r00 > r22 {
        let s = (1.0 + r00 - r11 - r22).sqrt() * 2.0;
        [(r21 - r12) / s, 0.25 * s, (r01 + r10) / s, (r02 + r20) / s]
    } else if r11 > r22 {
        let s = (1.0 + r11 - r00 - r22).sqrt() * 2.0;
        [(r02 - r20) / s, (r01 + r10) / s, 0.25 * s, (r12 + r21) / s]
    } else {
        let s = (1.0 + r22 - r00 - r11).sqrt() * 2.0;
        [(r10 - r01) / s, (r02 + r20) / s, (r12 + r21) / s, 0.25 * s]
    };
    quat_normalize(q)
}

/// Attitude whose body `-z` axis points along `thrust_ned` (a force-like
/// vector, e.g. `m * (a_des - g)`), with the nose pointing to `yaw`.
pub fn quat_from_thrust_and_yaw(thrust_ned: Vec3, yaw: f64) -> Quat {
    let len = v_norm(thrust_ned);
    if len < 1e-6 {
        return quat_from_euler(0.0, 0.0, yaw);
    }
    // Required body z (down) axis: opposite to the thrust direction.
    let z_b = v_scale(thrust_ned, -1.0 / len);
    let (zx, zy, zz) = (z_b[0], z_b[1], z_b[2]);
    let (sy, cy) = yaw.sin_cos();
    // Solve R_z(yaw) R_y(pitch) R_x(roll) e_z = z_b for (roll, pitch).
    // This reproduces the thrust direction exactly while keeping the ZYX
    // Euler yaw equal to `yaw` (instead of only approximately, as with the
    // common `z_b x heading_reference` construction).
    let a = zx * cy + zy * sy; // = sin(pitch) * cos(roll)
    let b = zx * sy - zy * cy; // = sin(roll)
    let roll = clamp(b, -1.0, 1.0).asin();
    let cr = roll.cos();
    let pitch = if cr > 1e-6 {
        a.atan2(zz / cr)
    } else {
        // Thrust is horizontal (90 degrees tilt): yaw/roll are degenerate.
        0.0
    };
    quat_from_euler(roll, pitch, yaw)
}

/// Shortest-path rotation vector (axis * angle, expressed in the body frame of
/// `q_current`) that takes `q_current` to `q_desired`.
pub fn quat_error_body(q_current: Quat, q_desired: Quat) -> Vec3 {
    let mut qe = quat_mul(
        quat_conj(quat_normalize(q_current)),
        quat_normalize(q_desired),
    );
    if qe[0] < 0.0 {
        qe = [-qe[0], -qe[1], -qe[2], -qe[3]];
    }
    let v: Vec3 = [qe[1], qe[2], qe[3]];
    let vn = v_norm(v);
    if vn < 1e-9 {
        return [2.0 * v[0], 2.0 * v[1], 2.0 * v[2]];
    }
    let angle = 2.0 * vn.atan2(qe[0]);
    v_scale(v, angle / vn)
}

/// Integrate a body->NED quaternion with body angular rates (FRD, rad/s).
pub fn quat_integrate(q: Quat, omega_body: Vec3, dt: f64) -> Quat {
    let qw: Quat = [0.0, omega_body[0], omega_body[1], omega_body[2]];
    let qd = quat_mul(q, qw);
    quat_normalize([
        q[0] + 0.5 * dt * qd[0],
        q[1] + 0.5 * dt * qd[1],
        q[2] + 0.5 * dt * qd[2],
        q[3] + 0.5 * dt * qd[3],
    ])
}

// ---------------------------------------------------------------------------
// 4x4 linear solver (used for motor allocation)
// ---------------------------------------------------------------------------

/// Solve `A x = b` with partial pivoting. Returns `None` for a singular matrix.
pub fn solve4(mut a: [[f64; 4]; 4], mut b: [f64; 4]) -> Option<[f64; 4]> {
    for col in 0..4 {
        let mut pivot = col;
        for row in (col + 1)..4 {
            if a[row][col].abs() > a[pivot][col].abs() {
                pivot = row;
            }
        }
        if a[pivot][col].abs() < 1e-12 {
            return None;
        }
        if pivot != col {
            a.swap(pivot, col);
            b.swap(pivot, col);
        }
        let diag = a[col][col];
        for cell in a[col].iter_mut().skip(col) {
            *cell /= diag;
        }
        b[col] /= diag;
        for row in 0..4 {
            if row == col {
                continue;
            }
            let factor = a[row][col];
            if factor != 0.0 {
                let pivot_row = a[col];
                for c in col..4 {
                    a[row][c] -= factor * pivot_row[c];
                }
                b[row] -= factor * b[col];
            }
        }
    }
    Some(b)
}

// ---------------------------------------------------------------------------
// Local tangent-plane geodesy
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct GeoHome {
    pub lat_deg: f64,
    pub lon_deg: f64,
    /// Home altitude above mean sea level, meters.
    pub alt_msl: f64,
}

impl Default for GeoHome {
    fn default() -> Self {
        Self {
            lat_deg: 47.397742,
            lon_deg: 8.545594,
            alt_msl: 488.0,
        }
    }
}

impl GeoHome {
    /// NED local position (meters) -> (lat deg, lon deg, altitude MSL meters).
    pub fn ned_to_geo(&self, pos_ned: Vec3) -> (f64, f64, f64) {
        let lat = self.lat_deg + (pos_ned[0] / EARTH_RADIUS_M).to_degrees();
        let cos_lat = self.lat_deg.to_radians().cos().abs().max(1e-6);
        let lon = self.lon_deg + (pos_ned[1] / (EARTH_RADIUS_M * cos_lat)).to_degrees();
        let alt = self.alt_msl - pos_ned[2];
        (lat, lon, alt)
    }

    /// (lat deg, lon deg, altitude MSL meters) -> NED local position (meters).
    pub fn geo_to_ned(&self, lat_deg: f64, lon_deg: f64, alt_msl: f64) -> Vec3 {
        let cos_lat = self.lat_deg.to_radians().cos().abs().max(1e-6);
        let north = (lat_deg - self.lat_deg).to_radians() * EARTH_RADIUS_M;
        let east = (lon_deg - self.lon_deg).to_radians() * EARTH_RADIUS_M * cos_lat;
        let down = self.alt_msl - alt_msl;
        [north, east, down]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn assert_close(a: f64, b: f64, tol: f64) {
        assert!((a - b).abs() <= tol, "{a} vs {b} (tol {tol})");
    }

    #[test]
    fn euler_quat_roundtrip() {
        for &(r, p, y) in &[
            (0.0, 0.0, 0.0),
            (0.3, -0.2, 1.1),
            (-0.5, 0.4, -2.5),
            (0.05, 0.02, std::f64::consts::PI - 0.1),
        ] {
            let q = quat_from_euler(r, p, y);
            let (r2, p2, y2) = quat_to_euler(q);
            assert_close(r2, r, 1e-9);
            assert_close(p2, p, 1e-9);
            assert_close(y2, y, 1e-9);
        }
    }

    #[test]
    fn quat_rotates_body_axes() {
        let q = quat_from_euler(0.0, 0.0, std::f64::consts::FRAC_PI_2);
        // Yaw 90 deg right: body forward points East.
        let fwd = quat_rotate(q, [1.0, 0.0, 0.0]);
        assert_close(fwd[0], 0.0, 1e-9);
        assert_close(fwd[1], 1.0, 1e-9);
        assert_close(fwd[2], 0.0, 1e-9);
        let back = quat_inverse_rotate(q, fwd);
        assert_close(back[0], 1.0, 1e-9);
    }

    #[test]
    fn thrust_and_yaw_attitude() {
        // Hover: thrust points up (-z), zero yaw -> identity.
        let q = quat_from_thrust_and_yaw([0.0, 0.0, -9.81], 0.0);
        let (r, p, y) = quat_to_euler(q);
        assert_close(r, 0.0, 1e-6);
        assert_close(p, 0.0, 1e-6);
        assert_close(y, 0.0, 1e-6);
        // Thrust tilted toward +x (north) means nose pitches down (negative pitch).
        let q = quat_from_thrust_and_yaw([2.0, 0.0, -9.0], 0.6);
        let (_, p, y) = quat_to_euler(q);
        assert!(
            p < 0.0,
            "pitch should be nose-down when accelerating north: {p}"
        );
        assert_close(y, 0.6, 1e-6);
    }

    #[test]
    fn quat_error_is_shortest_path() {
        let q0 = quat_from_euler(0.0, 0.0, 0.0);
        let q1 = quat_from_euler(0.0, 0.2, 0.0);
        let e = quat_error_body(q0, q1);
        assert_close(e[1], 0.2, 1e-9);
        let e_back = quat_error_body(q1, q0);
        assert_close(e_back[1], -0.2, 1e-9);
    }

    #[test]
    fn integrate_yaw_rate() {
        let q = quat_from_euler(0.0, 0.0, 0.0);
        let mut cur = q;
        let rate = 0.5;
        for _ in 0..1000 {
            cur = quat_integrate(cur, [0.0, 0.0, rate], 0.002);
        }
        let (_, _, yaw) = quat_to_euler(cur);
        assert_close(yaw, rate * 2.0, 1e-3);
    }

    #[test]
    fn solve4_identity_and_general() {
        let identity = [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ];
        assert_eq!(
            solve4(identity, [1.0, 2.0, 3.0, 4.0]).unwrap(),
            [1.0, 2.0, 3.0, 4.0]
        );
        let a = [
            [2.0, 1.0, 0.0, 0.0],
            [1.0, 3.0, 1.0, 0.0],
            [0.0, 1.0, 4.0, 1.0],
            [0.0, 0.0, 1.0, 5.0],
        ];
        let x = [1.0, -2.0, 0.5, 3.0];
        let mut b = [0.0; 4];
        for r in 0..4 {
            for c in 0..4 {
                b[r] += a[r][c] * x[c];
            }
        }
        let sol = solve4(a, b).unwrap();
        for i in 0..4 {
            assert_close(sol[i], x[i], 1e-9);
        }
        assert!(solve4([[0.0; 4]; 4], [1.0; 4]).is_none());
    }

    #[test]
    fn geo_roundtrip() {
        let home = GeoHome::default();
        let pos = [123.0, -45.0, -30.0];
        let (lat, lon, alt) = home.ned_to_geo(pos);
        let back = home.geo_to_ned(lat, lon, alt);
        for i in 0..3 {
            assert_close(back[i], pos[i], 1e-6);
        }
        assert_close(alt, home.alt_msl + 30.0, 1e-9);
    }
}

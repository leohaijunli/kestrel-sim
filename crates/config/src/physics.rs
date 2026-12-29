//! SI units. Body FRD, measured from the nominal airframe datum.
//! Inertia stores the six actual symmetric matrix entries, not products.
use serde::{Deserialize, Serialize};
pub type Vec3 = [f64; 3];
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Load {
    pub mass: f64,
    pub pos: Vec3,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Motor {
    pub pos: Vec3,
    pub ccw: bool,
    pub omega: f64,
    pub k: f64,
    pub arm: f64,
    pub rise: f64,
    pub fall: f64,
    /// Physical propeller polar inertia in kg m². Zero uses the profile.
    #[serde(default)]
    pub prop_izz: f64,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct Power {
    pub enabled: bool,
    pub cells: u8,
    pub capacity_ah: f64,
    pub resistance: f64,
    pub efficiency: f64,
    pub aux_w: f64,
    pub initial_soc: f64,
    pub kv: f64,
    pub diameter_in: f64,
    pub ct: f64,
    pub cq: f64,
    pub px4_port: u16,
}
impl Default for Power {
    fn default() -> Self {
        Self {
            enabled: false,
            cells: 6,
            capacity_ah: 8.,
            resistance: 0.024,
            efficiency: 0.82,
            aux_w: 8.,
            initial_soc: 1.,
            kv: 420.,
            diameter_in: 12.,
            ct: 0.071,
            cq: 0.0044,
            px4_port: 0,
        }
    }
}
impl Power {
    pub fn coefficients(&self) -> Result<(f64, f64, f64), String> {
        if !(2..=10).contains(&self.cells)
            || !(0.1..=200.).contains(&self.capacity_ah)
            || !(0.0..=1.).contains(&self.resistance)
            || !(0.1..=1.).contains(&self.efficiency)
            || !(0.0..=1000.).contains(&self.aux_w)
            || !(0.0..=1.).contains(&self.initial_soc)
            || !(50.0..=3000.).contains(&self.kv)
            || !(2.0..=40.).contains(&self.diameter_in)
            || !(0.001..=0.5).contains(&self.ct)
            || !(0.00001..=0.1).contains(&self.cq)
        {
            return Err("请检查电机、桨叶和电池参数".into());
        }
        let d = self.diameter_in * 0.0254;
        let tau = std::f64::consts::TAU;
        Ok((
            self.kv * 3.7 * self.cells as f64 * 0.87 * tau / 60.,
            1.225 * self.ct * d.powi(4) / tau.powi(2),
            d * self.cq / self.ct,
        ))
    }
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Physics {
    #[serde(default)]
    pub power: Power,
    pub model: String,
    pub mass: f64,
    pub cg: Vec3,
    pub inertia: [f64; 6],
    pub motors: [Motor; 4],
    pub loads: [Load; 3],
}
#[derive(Debug, Serialize)]
pub struct Assembly {
    pub mass: f64,
    pub cg: Vec3,
    pub inertia: [f64; 6],
    pub thrust: f64,
    pub axes: [Vec3; 3],
}

pub fn matrix([a, b, c, d, e, f]: [f64; 6]) -> [Vec3; 3] {
    [[a, d, e], [d, b, f], [e, f, c]]
}

// Jacobi rotations preserve orthonormality, including repeated moments.
fn principal(i: [f64; 6]) -> (Vec3, [Vec3; 3]) {
    let mut a = matrix(i);
    let mut axes = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
    for _ in 0..12 {
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            if a[p][q].abs() < 1e-14 {
                continue;
            }
            let (s, c) = (0.5 * (2. * a[p][q]).atan2(a[q][q] - a[p][p])).sin_cos();
            for r in &mut a {
                (r[p], r[q]) = (c * r[p] - s * r[q], s * r[p] + c * r[q]);
            }
            for m in [&mut a, &mut axes] {
                for j in 0..3 {
                    (m[p][j], m[q][j]) = (c * m[p][j] - s * m[q][j], s * m[p][j] + c * m[q][j]);
                }
            }
        }
    }
    ([a[0][0], a[1][1], a[2][2]], axes)
}
impl Physics {
    pub fn preset(name: &str) -> Option<Self> {
        let (mass, diag, x, y, z, omega, k, arm, rise, fall) = match name {
            "IronMan650" => (
                2.6,
                [0.057, 0.061, 0.106],
                0.22564,
                0.23391,
                -0.142,
                850.,
                1.9e-5,
                0.019,
                0.035,
                0.06,
            ),
            "X500" => {
                let r = 0.016076923076923075;
                let mass = 2. + 4. * r;
                let cg = 4. * r * 0.06 / mass;
                let d = 2. * cg * cg + 4. * r * (0.174 * 0.174 + (0.06 - cg) * (0.06 - cg));
                (
                    mass,
                    [
                        0.02166666666667 + d + 4. * 3.8464910484e-7,
                        0.02166666666667 + d + 4. * 2.611585169e-5,
                        0.04 + 4. * (2. * r * 0.174 * 0.174 + 2.649858235e-5),
                    ],
                    0.174,
                    0.174,
                    cg - 0.06,
                    1000.,
                    8.54858e-6,
                    0.016,
                    0.0125,
                    0.025,
                )
            }
            "F450" => (
                1.4,
                [0.019, 0.019, 0.0252],
                0.1591,
                0.1591,
                -0.04,
                1000.,
                2.01e-5,
                0.016,
                0.02,
                0.04,
            ),
            _ => return None,
        };
        Some(Self {
            model: name.into(),
            power: Power::default(),
            mass,
            cg: [0.; 3],
            inertia: [diag[0], diag[1], diag[2], 0., 0., 0.],
            motors: std::array::from_fn(|i| Motor {
                pos: [
                    if i % 2 == 0 { x } else { -x },
                    if i == 0 || i == 3 { y } else { -y },
                    z,
                ],
                ccw: i < 2,
                omega,
                k,
                arm,
                rise,
                fall,
                prop_izz: 0.,
            }),
            loads: std::array::from_fn(|_| Load {
                mass: 0.,
                pos: [0.; 3],
            }),
        })
    }
    pub fn resolved_motors(&self) -> Result<[Motor; 4], String> {
        let mut motors = self.motors.clone();
        if self.power.enabled {
            let (omega, k, arm) = self.power.coefficients()?;
            for m in &mut motors {
                m.omega = omega;
                m.k = k;
                m.arm = arm;
            }
        }
        Ok(motors)
    }
    pub fn assemble(&self) -> Result<Assembly, String> {
        let valid = |x: Vec3| x.iter().all(|v| v.abs() <= 100.);
        if !(1e-5..=10000.).contains(&self.mass)
            || !valid(self.cg)
            || self
                .loads
                .iter()
                .any(|l| !(0.0..=10000.).contains(&l.mass) || !valid(l.pos))
        {
            return Err("请检查机体与载荷的质量、位置".into());
        }
        if !self.inertia.iter().all(|x| x.abs() <= 1e8) {
            return Err("惯量超出范围".into());
        }
        let (moments, _) = principal(self.inertia);
        if moments
            .iter()
            .any(|m| *m <= 1e-10 || 2. * m > moments.iter().sum::<f64>() + 1e-12)
        {
            return Err("惯量矩阵须正定，且主惯量须满足三角不等式".into());
        }
        let mut thrust = 0.;
        for m in &self.resolved_motors()? {
            if !valid(m.pos) || !(0.0..=1.0).contains(&m.prop_izz)
                || ![m.omega, m.k, m.arm, m.rise, m.fall]
                    .into_iter()
                    .all(|v| v > 0. && v <= 1e5)
            {
                return Err("电机位置无效或动力参数非正".into());
            }
            thrust += m.k * m.omega * m.omega;
        }
        let mass = self.mass + self.loads.iter().map(|l| l.mass).sum::<f64>();
        let cg: Vec3 = std::array::from_fn(|i| {
            (self.mass * self.cg[i] + self.loads.iter().map(|l| l.mass * l.pos[i]).sum::<f64>())
                / mass
        });
        let mut inertia = self.inertia;
        let base = Load {
            mass: self.mass,
            pos: self.cg,
        };
        for l in self.loads.iter().chain([&base]) {
            let [x, y, z] = std::array::from_fn(|i| l.pos[i] - cg[i]);
            for (v, delta) in inertia.iter_mut().zip([
                y * y + z * z,
                x * x + z * z,
                x * x + y * y,
                -x * y,
                -x * z,
                -y * z,
            ]) {
                *v += l.mass * delta;
            }
        }
        Ok(Assembly {
            mass,
            cg,
            inertia,
            thrust,
            axes: principal(inertia).1,
        })
    }
}
#[test]
fn shifted_point_mass() {
    let mut p = Physics::preset("X500").unwrap();
    p.mass = 1.;
    p.loads[0] = Load {
        mass: 1.,
        pos: [1., 2., 0.],
    };
    let a = p.assemble().unwrap();
    assert_eq!(a.cg, [0.5, 1., 0.]);
    assert_eq!(a.inertia[3], -1.);
    assert!((a.inertia[2] - p.inertia[2] - 2.5).abs() < 1e-9);
    for v in a.axes {
        let w = matrix(a.inertia).map(|r| r.iter().zip(v).map(|(i, j)| i * j).sum::<f64>());
        assert!((w[0] * v[1] - w[1] * v[0]).abs() < 1e-8);
    }
    p.inertia[3] = 1.;
    assert!(p.assemble().is_err());
    p.inertia = [1., 1., 3., 0., 0., 0.];
    assert!(p.assemble().is_err());
}

#[test]
fn selected_motor_kit_and_validation() {
    let mut p = Physics::preset("IronMan650").unwrap();
    assert_eq!(p.resolved_motors().unwrap()[0].omega, 850.);
    p.power.enabled = true;
    let m = p.resolved_motors().unwrap();
    assert!((m[0].omega * 60. / std::f64::consts::TAU - 8111.88).abs() < 0.01);
    let base = p.assemble().unwrap();
    p.power.diameter_in *= 2.;
    assert!((p.assemble().unwrap().thrust / base.thrust - 16.).abs() < 1e-8);
    p.power.cells = 11;
    assert!(p.assemble().is_err());
}

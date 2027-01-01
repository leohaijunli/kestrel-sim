use crate::project::Project;
use serde_json::{json, Value};
use std::{
    io::Write,
    process::{Command, Stdio},
};

pub struct Property {
    pub name: String,
    pub access: String,
    pub value: Option<f64>,
}

pub fn load(p: &Project, index: usize) -> Result<Vec<Property>, String> {
    let (_, cfg) = p.draft()?;
    let mut init = kestrel_config::config::jsbsim_request(&cfg);
    let mut spec = init["vehicles"][index].take();
    spec["init_properties"] = json!({});
    query(json!({"dt":cfg.dt,"vehicles":[spec],"catalog":true}))
}

fn query(request: Value) -> Result<Vec<Property>, String> {
    let mut proc = Command::new(crate::python())
        .arg(crate::root().join("python/jsbsim_bridge.py"))
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .map_err(|e| e.to_string())?;
    writeln!(proc.stdin.take().unwrap(), "{request}").map_err(|e| e.to_string())?;
    let output = proc.wait_with_output().map_err(|e| e.to_string())?;
    let result: Value = serde_json::from_slice(&output.stdout).map_err(|_| {
        crate::i18n::tr(
            "无法读取 JSBSim，请检查 Python 环境及模型路径",
            "Check the Python environment and JSBSim model path",
        )
    })?;
    if let Some(e) = result["error"].as_str() {
        return Err(e.into());
    }
    let mut rows: Vec<_> = result["catalog"]
        .as_array()
        .ok_or(crate::i18n::tr(
            "模型属性读取失败",
            "Could not read properties",
        ))?
        .iter()
        .map(|r| Property {
            name: r[0].as_str().unwrap_or_default().into(),
            access: r[1].as_str().unwrap_or_default().into(),
            value: r[2].as_f64(),
        })
        .collect();
    rows.sort_by(|a, b| a.name.cmp(&b.name));
    Ok(rows)
}
pub fn apply(p: &mut Project, index: usize, key: &str, s: Option<&str>) -> Result<(), String> {
    let path = format!("/vehicles/{index}/fdm/init_properties");
    let mut values: std::collections::BTreeMap<String, f64> =
        serde_json::from_str(&p.value(&path)).map_err(|e| e.to_string())?;
    if let Some(s) = s {
        values.insert(
            key.into(),
            s.trim()
                .parse::<f64>()
                .ok()
                .filter(|v| v.is_finite())
                .ok_or(crate::i18n::tr("请输入有限数值", "Enter a finite number"))?,
        );
    } else {
        values.remove(key);
    }
    p.edits.insert(
        path,
        serde_json::to_string(&values).map_err(|e| e.to_string())?,
    );
    Ok(())
}

pub struct Report {
    pub count: usize,
    pub writable: usize,
    pub checked: usize,
    pub issues: Vec<String>,
    pub initial: Vec<(&'static str, String)>,
    pub metrics: Vec<(&'static str, String)>,
}

pub fn check(p: &Project, index: usize) -> Result<Report, String> {
    let (_, cfg) = p.draft()?;
    let mut init = kestrel_config::config::jsbsim_request(&cfg);
    let mut spec = init["vehicles"][index].take();
    let overrides = &cfg.vehicles[index].jsbsim().init_properties;
    let baseline = load(p, index)?;
    let mut issues = vec![];
    // Check names against the original catalog first. JSBSim may create
    // arbitrary unknown nodes when setting a property by name.
    let mut accepted = serde_json::Map::new();
    for (key, value) in overrides {
        match baseline.iter().find(|x| x.name == *key) {
            None => issues.push(tr_format!("{key} · 未在模型中找到", "{key} · not found")),
            Some(x) if !x.access.contains('W') => {
                issues.push(tr_format!("{key} · 只读", "{key} · read-only"))
            }
            Some(x) if !x.access.contains('R') => issues.push(tr_format!(
                "{key} · 只写，无法回读",
                "{key} · write-only, cannot verify"
            )),
            _ => {
                accepted.insert(key.clone(), json!(value));
            }
        }
    }
    let count = baseline.len();
    let writable = baseline.iter().filter(|x| x.access.contains('W')).count();
    let rows = if accepted.is_empty() {
        baseline
    } else {
        spec["init_properties"] = Value::Object(accepted.clone());
        query(json!({"dt":cfg.dt,"vehicles":[spec],"catalog":true}))?
    };
    let read = |name: &str| rows.iter().find(|x| x.name == name).and_then(|x| x.value);
    let mut checked = 0;
    for (key, value) in accepted {
        let want = value.as_f64().unwrap();
        match read(&key) {
            Some(v) if (v - want).abs() <= 1e-7 * want.abs().max(1.) => checked += 1,
            Some(v) => issues.push(tr_format!(
                "{key} · 请求 {want}，回读 {v}",
                "{key} · requested {want}, read {v}"
            )),
            None => issues.push(tr_format!("{key} · 回读失败", "{key} · readback failed")),
        }
    }
    let initial = [
        (
            crate::i18n::tr("纬度 / 经度 ° · 海拔 m", "Lat / lon ° · MSL m"),
            [
                "position/lat-geod-deg",
                "position/long-gc-deg",
                "position/h-sl-ft",
            ],
            [1., 1., 0.3048],
        ),
        (
            "Vn / Ve / Vd   m/s",
            [
                "velocities/v-north-fps",
                "velocities/v-east-fps",
                "velocities/v-down-fps",
            ],
            [0.3048; 3],
        ),
        (
            crate::i18n::tr("横滚 / 俯仰 / 航向 °", "Roll / pitch / heading °"),
            ["attitude/phi-deg", "attitude/theta-deg", "attitude/psi-deg"],
            [1.; 3],
        ),
    ]
    .into_iter()
    .map(|(label, keys, scales)| {
        let values = keys
            .into_iter()
            .zip(scales)
            .map(|(key, factor)| {
                let digits = if key.ends_with("geod-deg") || key.ends_with("gc-deg") {
                    7
                } else {
                    3
                };
                read(key)
                    .map(|v| format!("{:.*}", digits, v * factor))
                    .unwrap_or_else(|| "—".into())
            })
            .collect::<Vec<_>>()
            .join("      ");
        (label, values)
    })
    .collect();
    let fields = [
        (
            crate::i18n::tr("质量   kg", "Mass · kg"),
            "mass-slugs",
            14.59390294,
        ),
        (
            crate::i18n::tr("重心 X   m", "CG X · m"),
            "cg-x-in",
            -0.0254,
        ),
        (crate::i18n::tr("重心 Y   m", "CG Y · m"), "cg-y-in", 0.0254),
        (
            crate::i18n::tr("重心 Z   m", "CG Z · m"),
            "cg-z-in",
            -0.0254,
        ),
        ("Ixx   kg·m²", "ixx-slugs_ft2", 1.355817948),
        ("Iyy   kg·m²", "iyy-slugs_ft2", 1.355817948),
        ("Izz   kg·m²", "izz-slugs_ft2", 1.355817948),
        ("Ixy   kg·m²", "ixy-slugs_ft2", -1.355817948),
        ("Ixz   kg·m²", "ixz-slugs_ft2", 1.355817948),
        ("Iyz   kg·m²", "iyz-slugs_ft2", -1.355817948),
    ];
    if let Some(p) = &cfg.vehicles[index].jsbsim().physics {
        let a = p.assemble()?;
        for ((label, key, scale), expected) in fields
            .into_iter()
            .zip([a.mass].into_iter().chain(a.cg).chain(a.inertia))
        {
            if read(&format!("inertia/{key}"))
                .is_none_or(|v| (v * scale - expected).abs() > 1e-7 + expected.abs() * 0.0002)
            {
                issues.push(tr_format!(
                    "{label} 回读不一致",
                    "{label} readback mismatch"
                ));
            }
        }
    }
    let metrics = fields
        .into_iter()
        .map(|(label, key, scale)| {
            (
                label,
                read(&format!("inertia/{key}"))
                    .map(|x| format!("{:.5}", x * scale))
                    .unwrap_or_else(|| "—".into()),
            )
        })
        .collect();
    Ok(Report {
        count,
        writable,
        checked,
        issues,
        initial,
        metrics,
    })
}

#[test]
#[ignore = "requires Python with JSBSim and F450"]
fn verify_real_initial_state_and_access() {
    let mut p = Project::open(crate::root().join("config/box60.json")).unwrap();
    crate::snapshot::Sample {
        pos: [85.716, 0., -60.],
        vel: [5., -1.2, 0.3],
        angles: [2., -3., 12.],
        skew: 0,
        reference: "test",
    }
    .apply(&mut p, 0);
    let rows = load(&p, 0).unwrap();
    for (key, want) in [
        ("position/h-sl-ft", 79. / 0.3048),
        ("position/lat-geod-deg", 48.55691),
        ("position/long-gc-deg", -123.38194),
        ("velocities/v-north-fps", 5. / 0.3048),
        ("velocities/v-east-fps", -1.2 / 0.3048),
        ("velocities/v-down-fps", 0.3 / 0.3048),
        ("attitude/phi-deg", 2.),
        ("attitude/theta-deg", -3.),
        ("attitude/psi-deg", 12.),
    ] {
        let v = rows
            .iter()
            .find(|r| r.name == key)
            .and_then(|r| r.value)
            .expect(key);
        assert!((v - want).abs() < 1e-5, "{key} {v} != {want}");
    }
    for key in ["metrics/Sw-sqft", "inertia/mass-slugs", "missing/test"] {
        apply(&mut p, 0, key, Some("0.25")).unwrap();
    }
    let r = check(&p, 0).unwrap();
    assert_eq!(r.checked, 1, "{:?}", r.issues);
    assert_eq!(r.issues.len(), 2);
}

#[test]
#[ignore = "real JSBSim physical model round trip"]
fn physical_draft_round_trip() {
    use kestrel_config::physics::Physics;
    let temp = tempfile::tempdir().unwrap();
    for model in ["IronMan650", "X500", "F450"] {
        let file = temp.path().join(format!("{model}.json"));
        std::fs::copy(crate::root().join("config/box60.json"), &file).unwrap();
        let mut p = Project::open(file.clone()).unwrap();
        let root = "/vehicles/0/fdm";
        p.edits.insert(format!("{root}/model"), model.into());
        p.edits.insert(
            format!("{root}/physics"),
            serde_json::to_string(&Physics::preset(model).unwrap()).unwrap(),
        );
        for (k, v) in [
            ("cg/0", "0.018"),
            ("cg/1", "0.002"),
            ("cg/2", "0.007"),
            ("inertia/3", "-0.001"),
            ("loads/1/mass", "0.34"),
            ("loads/1/pos/0", "0.16"),
            ("loads/1/pos/1", "0.053"),
            ("loads/1/pos/2", "0.07"),
            ("motors/0/omega", "905"),
            ("motors/0/prop_izz", "0.000031"),
            ("motors/1/ccw", "false"),
        ] {
            p.edits.insert(format!("{root}/physics/{k}"), v.into());
        }
        p.save().unwrap();
        let p = Project::open(file).unwrap();
        let cfg = p.draft().unwrap().1;
        let phy = cfg.vehicles[0].jsbsim().physics.as_ref().unwrap();
        assert_eq!(phy.motors[0].omega, 905.);
        assert_eq!(phy.motors[0].prop_izz, 0.000031);
        assert!(!phy.motors[1].ccw);
        let r = check(&p, 0).unwrap();
        assert!(r.issues.is_empty(), "{:?} {:?}", r.issues, r.metrics);
    }
}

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
    let data = serde_json::to_value(cfg).map_err(|e| e.to_string())?;
    let mut spec = data["vehicles"][index]["fdm"].clone();
    spec["init_properties"] = json!({});
    spec["weather"] = data["weather"].clone();
    spec["terrain_elev_m"] = data["home"]["alt_msl"].clone();
    spec["clearance_m"] = spec["ground_clearance_m"].as_f64().unwrap_or(0.2).into();
    let request = json!({"dt":data["dt"],"vehicles":[spec],"catalog":true});
    let mut proc = Command::new(crate::python())
        .arg(crate::root().join("python/jsbsim_bridge.py"))
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .map_err(|e| e.to_string())?;
    writeln!(proc.stdin.take().unwrap(), "{request}").map_err(|e| e.to_string())?;
    let output = proc.wait_with_output().map_err(|e| e.to_string())?;
    let result: Value = serde_json::from_slice(&output.stdout).map_err(|e| e.to_string())?;
    if let Some(e) = result["error"].as_str() {
        return Err(e.into());
    }
    let mut rows: Vec<_> = result["catalog"]
        .as_array()
        .ok_or("模型属性读取失败")?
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
                .ok_or("请输入有限数值")?,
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

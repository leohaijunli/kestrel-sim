use kestrel_config::config::SimConfig;
use serde_json::Value;
use std::{collections::BTreeMap, fs, io::Write, path::PathBuf};

pub struct Project {
    pub path: PathBuf,
    original: String,
    last_save_error: Option<String>,
    pub data: Value,
    pub edits: BTreeMap<String, String>,
}

impl Project {
    pub fn open(path: PathBuf) -> Result<Self, String> {
        let path = path
            .canonicalize()
            .map_err(|e| format!("{}: {e}", path.display()))?;
        let original = fs::read_to_string(&path).map_err(|e| e.to_string())?;
        let cfg = SimConfig::from_json(&original)?;
        let raw: Value = serde_json::from_str(original.trim_start_matches('\u{feff}'))
            .map_err(|e| e.to_string())?;
        let mut data = serde_json::to_value(cfg).map_err(|e| e.to_string())?;
        if let Some(a) = raw.get("powered") {
            data["powered"] = a.clone();
        }
        Ok(Self {
            path,
            original,
            last_save_error: None,
            data,
            edits: BTreeMap::new(),
        })
    }
    pub fn value(&self, key: &str) -> String {
        if let Some(s) = self.edits.get(key) {
            return s.clone();
        }
        if let Some((base, k)) = key.split_once("/physics/") {
            if let Some(raw) = self.edits.get(&format!("{base}/physics")) {
                if let Some(value) = serde_json::from_str::<Value>(raw)
                    .ok()
                    .and_then(|v| v.pointer(&format!("/{k}")).map(Value::to_string))
                {
                    return value;
                }
            }
        }
        match self.data.pointer(key) {
            Some(Value::String(s)) => s.clone(),
            Some(Value::Null) | None => String::new(),
            Some(v) => v.to_string(),
        }
    }
    pub fn field_home(&mut self) {
        // Keep this stable even when the user changes the bundled example project.
        for (key, value) in [
            ("lat_deg", "48.55614"),
            ("lon_deg", "-123.38194"),
            ("alt_msl", "19.11"),
        ] {
            self.edits.insert(format!("/home/{key}"), value.into());
        }
    }

    pub fn draft(&self) -> Result<(Value, SimConfig), String> {
        // Patch only edited paths in the source document, keeping extensions and sparse defaults.
        let mut raw: Value = serde_json::from_str(self.original.trim_start_matches('\u{feff}'))
            .map_err(|e| e.to_string())?;
        for (path, s) in &self.edits {
            if path.contains("/fdm/physics/") {
                if let Some((base, _)) = path.split_once("/physics/power/") {
                    let body = raw
                        .pointer_mut(&format!("{base}/physics"))
                        .ok_or(crate::i18n::tr("请先启用工作台", "Enable workbench first"))?;
                    let mut power =
                        serde_json::to_value(kestrel_config::physics::Power::default()).unwrap();
                    if let Some(set) = body["power"].as_object() {
                        power.as_object_mut().unwrap().extend(set.clone());
                    }
                    body["power"] = power;
                }
                let dst = raw
                    .pointer_mut(path)
                    .ok_or(crate::i18n::tr("请先启用物理参数", "Enable physics first"))?;
                *dst = if path.ends_with("/cells") || path.ends_with("/px4_port") {
                    Value::from(s.parse::<u16>().map_err(|_| {
                        crate::i18n::tr(
                            "电池串数和端口需为整数",
                            "Battery cell count and port must be integers",
                        )
                    })?)
                } else if dst.is_boolean() {
                    Value::Bool(
                        s.parse()
                            .map_err(|_| crate::i18n::tr("旋向无效", "Invalid spin direction"))?,
                    )
                } else {
                    let x = s.trim().parse::<f64>().map_err(|_| {
                        crate::i18n::tr("请输入完整数值", "Enter a complete number")
                    })?;
                    if !x.is_finite() {
                        return Err(
                            crate::i18n::tr("请输入有限数值", "Enter a finite number").into()
                        );
                    }
                    Value::from(x)
                };
                continue;
            }
            let mut dst = &mut raw;
            let mut schema = &self.data;
            for token in path[1..].split('/') {
                if schema.is_array() {
                    let i = token.parse::<usize>().map_err(|e| e.to_string())?;
                    schema = &schema[i];
                    dst = &mut dst[i];
                } else {
                    schema = &schema[token];
                    dst = &mut dst[token];
                }
                if dst.is_null() && schema.is_array() {
                    *dst = schema.clone()
                }
            }
            let key = path.rsplit('/').next().unwrap();
            *dst = if s.is_empty()
                && matches!(
                    key,
                    "ground_clearance_m"
                        | "root_dir"
                        | "aircraft_path"
                        | "systems_path"
                        | "engine_path"
                        | "log_csv"
                        | "snapshot_udp"
                        | "script_path"
                        | "demo_mission"
                        | "hil_tcp"
                        | "hil_channels"
                        | "hil_encoding"
                        | "vel_ned"
                ) {
                Value::Null
            } else if schema.is_string()
                || matches!(
                    key,
                    "root_dir"
                        | "aircraft_path"
                        | "systems_path"
                        | "engine_path"
                        | "log_csv"
                        | "snapshot_udp"
                        | "script_path"
                        | "demo_mission"
                        | "hil_encoding"
                )
            {
                Value::String(s.clone())
            } else {
                serde_json::from_str(s)
                    .map_err(|_| tr_format!("{path} 输入无效", "Invalid input for {path}"))?
            };
        }
        let cfg = SimConfig::from_json(&raw.to_string())?;
        crate::wing::check(&raw)?;
        Ok((raw, cfg))
    }
    pub fn matches_disk(&self) -> bool {
        fs::read_to_string(&self.path).is_ok_and(|s| s == self.original)
    }
    pub fn last_save_error(&self) -> Option<&str> {
        self.last_save_error.as_deref()
    }
    pub fn save(&mut self) -> Result<(), String> {
        let result = self.try_save();
        self.last_save_error = result.as_ref().err().cloned();
        result
    }
    fn try_save(&mut self) -> Result<(), String> {
        let (raw, cfg) = self.draft()?;
        if fs::read_to_string(&self.path).map_err(|e| e.to_string())? != self.original {
            return Err(crate::i18n::tr(
                "磁盘文件已更改，请重新打开项目",
                "File changed on disk. Reopen the project.",
            )
            .into());
        }
        if self.edits.is_empty() {
            return Ok(());
        }
        let content = serde_json::to_string_pretty(&raw).unwrap() + "\n";
        let mut f = tempfile::NamedTempFile::new_in(self.path.parent().unwrap())
            .map_err(|e| e.to_string())?;
        f.as_file()
            .set_permissions(
                fs::metadata(&self.path)
                    .map_err(|e| e.to_string())?
                    .permissions(),
            )
            .map_err(|e| e.to_string())?;
        f.write_all(content.as_bytes())
            .and_then(|_| f.as_file().sync_all())
            .map_err(|e| e.to_string())?;
        f.persist(&self.path).map_err(|e| e.to_string())?;
        self.original = content;
        self.data = serde_json::to_value(cfg).unwrap();
        if let Some(a) = raw.get("powered") {
            self.data["powered"] = a.clone();
        }
        self.edits.clear();
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn sample() -> (tempfile::TempDir, Project) {
        let d = tempfile::tempdir().unwrap();
        let p = d.path().join("test.json");
        let mut v: Value =
            serde_json::from_str(include_str!("../../../config/kestrel_sim.json")).unwrap();
        v["custom"] = Value::from(42);
        fs::write(&p, v.to_string()).unwrap();
        (d, Project::open(p).unwrap())
    }
    #[test]
    fn field_home_persists_and_rejects_invalid_latitude() {
        let (_dir, mut p) = sample();
        p.field_home();
        p.save().unwrap();
        let mut p = Project::open(p.path).unwrap();
        let home = p.draft().unwrap().1.home;
        assert_eq!(
            (home.lat_deg, home.lon_deg, home.alt_msl),
            (48.55614, -123.38194, 19.11)
        );
        p.edits.insert("/home/lat_deg".into(), "91".into());
        assert!(p.draft().is_err());
    }

    #[test]
    fn sparse_scene_persists_independent_camera_slots() {
        let (_dir, mut project) = sample();
        project
            .edits
            .insert("/director/enabled".into(), "true".into());
        project
            .edits
            .insert("/director/names/1".into(), "East".into());
        project
            .edits
            .insert("/director/cameras/1/mode".into(), "locked".into());
        project
            .edits
            .insert("/director/cameras/1/east_m".into(), "12.5".into());
        project.edits.insert(
            "/director/cuts".into(),
            r#"[{"time_s":0,"slot":0},{"time_s":8,"slot":1}]"#.into(),
        );
        project.save().unwrap();
        let (_, cfg) = Project::open(project.path).unwrap().draft().unwrap();
        assert!(cfg.director.enabled);
        assert_eq!(cfg.director.names[1], "East");
        assert_eq!(cfg.director.cameras[0].mode, "chase");
        assert_eq!(cfg.director.cameras[1].east_m, 12.5);
        assert_eq!(cfg.director.active(8.), 1);
    }
    #[test]
    fn camera_and_weather_survive_archiving() {
        let (_dir, mut project) = sample();
        project.edits.insert("/camera/mode".into(), "follow".into());
        project
            .edits
            .insert("/weather/rain_mm_h".into(), "12".into());
        project.save().unwrap();
        let archived = Project::open(crate::runs::prepare(&project).unwrap()).unwrap();
        let (_, cfg) = archived.draft().unwrap();
        assert_eq!(cfg.camera.mode, "follow");
        assert_eq!(cfg.weather.rain_mm_h, 12.);
        project.edits.insert("/camera/fov_deg".into(), "0".into());
        assert!(project.save().is_err());
    }
    #[test]
    fn round_trip() {
        let (_d, mut p) = sample();
        p.edits
            .insert("/vehicles/0/initial/pos_ned/2".into(), "-12".into());
        p.edits.insert("/dt".into(), "0.005".into());
        p.save().unwrap();
        let (v, c) = Project::open(p.path).unwrap().draft().unwrap();
        assert_eq!(v["custom"], 42);
        assert_eq!(c.dt, 0.005);
        assert_eq!(c.vehicles[0].initial.pos_ned[2], -12.);
    }
    #[test]
    fn appearance_is_per_vehicle_and_independent_of_dynamics() {
        let (_d, p) = sample();
        let (mut v, _) = p.draft().unwrap();
        let mut second = v["vehicles"][0].clone();
        second["name"] = Value::from("second");
        second["sysid"] = Value::from(2);
        second["udp_bind"] = Value::from("127.0.0.1:14561");
        second.as_object_mut().unwrap().remove("visual_model");
        v["vehicles"].as_array_mut().unwrap().push(second);
        fs::write(&p.path, v.to_string()).unwrap();
        let mut p = Project::open(p.path).unwrap();
        assert_eq!(p.value("/vehicles/1/visual_model"), "iris");
        p.edits
            .insert("/vehicles/0/visual_model".into(), "iris".into());
        p.edits
            .insert("/vehicles/1/visual_model".into(), "tarot650".into());
        p.save().unwrap();
        let saved = Project::open(p.path).unwrap();
        assert_eq!(saved.value("/vehicles/0/visual_model"), "iris");
        assert_eq!(saved.value("/vehicles/1/visual_model"), "tarot650");
        assert_eq!(saved.value("/vehicles/1/fdm/model"), "F450");
    }
    #[test]
    fn save_error_survives_without_edits_until_successful_retry() {
        let (_dir, mut p) = sample();
        assert!(p.edits.is_empty());
        fs::write(&p.path, "changed").unwrap();
        let reason = p.save().unwrap_err();
        assert_eq!(p.last_save_error(), Some(reason.as_str()));
        assert_eq!(fs::read_to_string(&p.path).unwrap(), "changed");
        fs::write(&p.path, &p.original).unwrap();
        p.save().unwrap();
        assert_eq!(p.last_save_error(), None);
    }
    #[test]
    fn protect_file() {
        let (_d, mut p) = sample();
        p.edits.insert("/dt".into(), "0".into());
        assert!(p.save().is_err());
        assert_eq!(fs::read_to_string(&p.path).unwrap(), p.original);
        p.edits.insert("/dt".into(), "0.005".into());
        fs::write(&p.path, "changed").unwrap();
        assert!(p.save().is_err());
    }
}

#[test]
fn legacy_physics_accepts_new_power_fields() {
    let tmp = tempfile::tempdir().unwrap();
    let file = tmp.path().join("power.json");
    std::fs::copy(crate::root().join("config/ironman650_payload.json"), &file).unwrap();
    let mut project = Project::open(file.clone()).unwrap();
    let base = "/vehicles/0/fdm/physics/power";
    for (key, val) in [
        ("enabled", "true"),
        ("cells", "5"),
        ("px4_port", "14280"),
        ("kv", "380"),
    ] {
        project.edits.insert(format!("{base}/{key}"), val.into());
    }
    project.save().unwrap();
    let loaded = Project::open(file).unwrap();
    assert_eq!(loaded.value(&format!("{base}/cells")), "5");
    assert_eq!(loaded.value(&format!("{base}/enabled")), "true");
    assert_eq!(loaded.value(&format!("{base}/px4_port")), "14280");
}

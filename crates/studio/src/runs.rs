use crate::project::Project;
use std::{fs, path::PathBuf};

pub fn root(project: &Project) -> PathBuf {
    project
        .path
        .parent()
        .unwrap()
        .join("logs")
        .join(project.path.file_stem().unwrap())
}
pub fn list(p: &Project) -> Vec<String> {
    let mut entries: Vec<_> = fs::read_dir(root(p))
        .into_iter()
        .flatten()
        .flatten()
        .filter(|e| e.path().join("config.json").is_file() && e.path().join("flight.csv").is_file())
        .filter_map(|e| e.file_name().into_string().ok())
        .collect();
    entries.sort_by(|a, b| b.cmp(a));
    entries
}
pub fn stamp() -> String {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis()
        .to_string()
}
pub fn prepare(project: &Project) -> Result<PathBuf, String> {
    let (mut doc, cfg) = project.draft()?;
    let dir = root(project).join(stamp());
    fs::create_dir_all(dir.parent().unwrap()).map_err(|e| e.to_string())?;
    fs::create_dir(&dir).map_err(|e| e.to_string())?;
    for (i, v) in cfg.vehicles.iter().enumerate() {
        if !v.cad_stl.is_empty() {
            let file = format!("vehicle-{i}.stl");
            fs::copy(
                project.path.parent().unwrap().join(&v.cad_stl),
                dir.join(&file),
            )
            .map_err(|e| e.to_string())?;
            doc["vehicles"][i]["cad_stl"] = file.into();
        }
    }
    doc["log_csv"] = dir.join("flight.csv").to_string_lossy().to_string().into();
    let path = dir.join("config.json");
    fs::write(&path, doc.to_string()).map_err(|e| e.to_string())?;
    Ok(path)
}

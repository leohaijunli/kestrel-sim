//! Normalize dropped ASCII or binary STL files to binary STL in metres.
use std::{fs, path::Path};
use std::{path::PathBuf, process::Command};
pub fn import(source: &Path, project: &Path, unit: &str) -> Result<String, String> {
    let scale: f32 = match unit {
        "mm" => 0.001,
        "cm" => 0.01,
        _ => 1.,
    };
    if fs::metadata(source).map_err(|e| e.to_string())?.len() > 100_000_000 {
        return Err(crate::i18n::tr("模型超过 100 MB", "Model exceeds 100 MB").into());
    }
    let bytes = fs::read(source).map_err(|e| e.to_string())?;
    let mut out = vec![0u8; 84];
    let mut points = Vec::<[f32; 3]>::new();
    let binary = bytes.len() >= 84
        && u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize * 50 + 84 == bytes.len();
    if binary {
        for face in bytes[84..].chunks_exact(50) {
            for v in face[12..48].chunks_exact(12) {
                points.push(std::array::from_fn(|i| {
                    f32::from_le_bytes(v[i * 4..i * 4 + 4].try_into().unwrap()) * scale
                }));
            }
        }
    } else {
        for line in std::str::from_utf8(&bytes)
            .map_err(|_| crate::i18n::tr("无效 STL", "Invalid STL"))?
            .lines()
        {
            let mut fields = line.split_whitespace();
            if fields.next() != Some("vertex") {
                continue;
            }
            let mut point = [0.; 3];
            for x in &mut point {
                *x = fields
                    .next()
                    .ok_or(crate::i18n::tr("顶点不完整", "Incomplete vertex"))?
                    .parse::<f32>()
                    .map_err(|_| crate::i18n::tr("无效顶点", "Invalid vertex"))?
                    * scale;
            }
            points.push(point);
        }
    }
    if points.is_empty()
        || points.len() % 3 != 0
        || points
            .iter()
            .flatten()
            .any(|x| !x.is_finite() || x.abs() > 1000.)
    {
        return Err(crate::i18n::tr("请检查 STL 和导入单位", "Check STL and units").into());
    }
    for f in points.chunks_exact(3) {
        let a: [f32; 3] = std::array::from_fn(|i| f[1][i] - f[0][i]);
        let b: [f32; 3] = std::array::from_fn(|i| f[2][i] - f[0][i]);
        let n = [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ];
        let len = n.iter().map(|v| v * v).sum::<f32>().sqrt();
        if len <= 1e-12 {
            continue;
        }
        for v in n {
            out.extend((v / len).to_le_bytes());
        }
        for v in f.iter().flatten() {
            out.extend(v.to_le_bytes());
        }
        out.extend([0, 0]);
    }
    let count = ((out.len() - 84) / 50) as u32;
    if count == 0 {
        return Err(crate::i18n::tr("没有有效三角面", "No valid triangles").into());
    }
    out[80..84].copy_from_slice(&count.to_le_bytes());
    let name = format!("models/{}.stl", crate::runs::stamp());
    let dest = project.parent().unwrap().join(&name);
    fs::create_dir_all(dest.parent().unwrap()).map_err(|e| e.to_string())?;
    use std::io::Write;
    fs::File::create_new(dest)
        .and_then(|mut f| f.write_all(&out))
        .map_err(|e| e.to_string())?;
    Ok(name)
}

#[test]
fn ascii_mm_to_binary_metres() {
    let tmp = tempfile::tempdir().unwrap();
    let original = tmp.path().join("part.stl");
    fs::write(
        &original,
        "solid test\nvertex 0 0 0\nvertex 1000 0 0\nvertex 0 1000 0\nendsolid",
    )
    .unwrap();
    let model = import(&original, &tmp.path().join("scene.json"), "mm").unwrap();
    let data = fs::read(tmp.path().join(model)).unwrap();
    assert_eq!(data.len(), 134);
    assert_eq!(f32::from_le_bytes(data[108..112].try_into().unwrap()), 1.);
}
#[derive(Copy, Clone)]
pub enum FileKind {
    Stl,
    ULog,
    Csv,
    Json,
    Directory,
}
pub fn choose(kind: FileKind) -> Result<Option<PathBuf>, String> {
    let kind = match kind {
        FileKind::Stl => "stl",
        FileKind::ULog => "ulg",
        FileKind::Csv => "csv",
        FileKind::Json => "json",
        FileKind::Directory => "dir",
    };
    // Fixed scripts only. Paths are returned as UTF-8 data and never interpolated.
    #[cfg(windows)]
    let result = Command::new("powershell.exe").env("KESTREL_PICKER",kind)
        .args([
            "-NoProfile",
            "-STA",
            "-Command",
            r#"
    Add-Type -AssemblyName System.Windows.Forms
    [Console]::OutputEncoding = [System.Text.UTF8Encoding]::new($false)
    if ($env:KESTREL_PICKER -eq 'dir') {
        $d = New-Object System.Windows.Forms.FolderBrowserDialog
        if ($d.ShowDialog() -eq 'OK') { [Console]::Write($d.SelectedPath) }
    } else {
        $d = New-Object System.Windows.Forms.OpenFileDialog
        $d.Filter = if ($env:KESTREL_PICKER -eq 'ulg') {'PX4 ULog (*.ulg)|*.ulg'} elseif ($env:KESTREL_PICKER -eq 'csv') {'CSV (*.csv)|*.csv'} elseif ($env:KESTREL_PICKER -eq 'json') {'JSON (*.json)|*.json'} else {'STL (*.stl)|*.stl'}
        if ($d.ShowDialog() -eq 'OK') { [Console]::Write($d.FileName) }
    }
    "#,
        ])
        .output();
    #[cfg(not(windows))]
    let result = Command::new("python3").env("KESTREL_PICKER",kind)
        .args([
            "-c",
            r#"import tkinter as tk
from tkinter.filedialog import askopenfilename, askdirectory
import os
tk.Tk().withdraw()
kind=os.environ["KESTREL_PICKER"]
print(askdirectory() if kind=="dir" else askopenfilename(filetypes=[(kind.upper(),f"*.{kind} *.{kind.upper()}")]))"#,
        ])
        .output();
    let out = result.map_err(|e| tr_format!("可拖放导入 · {e}", "Drop the item here · {e}"))?;
    if !out.status.success() {
        return Err(crate::i18n::tr(
            "选择器不可用，请直接拖放",
            "Picker unavailable. Drop the item here.",
        )
        .into());
    }
    let path = String::from_utf8(out.stdout).map_err(|e| e.to_string())?;
    Ok((!path.trim().is_empty()).then(|| PathBuf::from(path.trim())))
}

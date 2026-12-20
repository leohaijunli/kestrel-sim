//! Load a binary STL file into a bevy `Mesh` at runtime.
//!
//! Vehicle models are shipped as STL (e.g. `iris.stl`). Bevy has no
//! built-in STL loader, so we parse the binary STL directly (80-byte header,
//! u32 triangle count, then 50 bytes per triangle: 12x f32 + u16 attribute) and
//! build a triangle mesh with per-vertex normals. This keeps aircraft assets as
//! plain swappable `.stl` files per the project requirement.

use bevy::asset::RenderAssetUsages;
use bevy::prelude::*;
use bevy::render::mesh::{Indices, PrimitiveTopology};

pub fn load_stl_mesh(path: &std::path::Path) -> Result<Mesh, String> {
    let bytes = std::fs::read(path).map_err(|e| format!("read {}: {e}", path.display()))?;
    if bytes.len() < 84 {
        return Err(format!("{}: file too small for STL", path.display()));
    }
    // ASCII STL? ("solid" at offset 0)
    if bytes.len() >= 5 && &bytes[..5] == b"solid" {
        return Err(format!(
            "{}: ASCII STL not supported (use binary STL)",
            path.display()
        ));
    }
    let n = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
    let expected = 84 + n * 50;
    if bytes.len() < expected {
        return Err(format!(
            "{}: truncated STL ({n} tris need {expected} bytes, got {})",
            path.display(),
            bytes.len()
        ));
    }

    let mut positions: Vec<[f32; 3]> = Vec::with_capacity(n * 3);
    let mut normals: Vec<[f32; 3]> = Vec::with_capacity(n * 3);
    let mut indices: Vec<u32> = Vec::with_capacity(n * 3);

    for t in 0..n {
        let off = 84 + t * 50;
        let tri = &bytes[off..off + 50];
        // 12 floats: normal(3), v0(3), v1(3), v2(3); then u16 attribute.
        let f32s: Vec<f32> = (0..12)
            .map(|k| {
                let b = &tri[k * 4..k * 4 + 4];
                f32::from_le_bytes([b[0], b[1], b[2], b[3]])
            })
            .collect();
        let nrm = [f32s[0], f32s[1], f32s[2]];
        let (v0, v1, v2) = ([f32s[3], f32s[4], f32s[5]], [f32s[6], f32s[7], f32s[8]], [f32s[9], f32s[10], f32s[11]]);
        let base = (t * 3) as u32;
        positions.extend([v0, v1, v2]);
        normals.extend([nrm, nrm, nrm]);
        indices.extend([base, base + 1, base + 2]);
    }

    let mut mesh = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::RENDER_WORLD);
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
    mesh.insert_indices(Indices::U32(indices));
    Ok(mesh)
}

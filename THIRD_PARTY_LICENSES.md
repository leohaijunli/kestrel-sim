# Third-party licences and data attribution

KestrelSim uses openly licensed elevation data and commercially licensed aerial
imagery. This file records every third-party source, its licence, and how to
reproduce the assets.

## Elevation - Copernicus GLO-30 DEM

* **Source**: ESA Copernicus Dem 30 m, AWS open data mirror
  <https://copernicus-dem-30m.s3.amazonaws.com/>
  Tile used: `Copernicus_DSM_COG_10_N48_00_W124_00_DEM`
* **Licence**: ESA/Copernicus open data (free use with attribution)
* **Use**: native ~30 m/px, window-read to a 3 km patch, resampled to 300x300
  and smoothed, then stored as a 16-bit PNG where
  `metres = value / 65535 * 1000 - 500`
* **Redistributable**: yes (committed to this repository)
* **Reproduce**: `python tools/fetch_scene.py --config config/kestrel_sim.json`

## Aerial imagery - Esri World Imagery

* **Source**: Esri, Maxar, Earthstar Geographics and the GIS User Community,
  served by the ArcGIS Online World Imagery tile service
  <https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer>
* **Licence**: (c) Esri and its licensors. **Use is permitted with attribution;
  the imagery itself may NOT be redistributed as a dataset.**
* **Consequence**: `assets/terrain/terrain_albedo*.png` and
  `assets/terrain/terrain_albedo*.jpg` (the full mosaic and every
  resolution/format derivative) are listed in `.gitignore` and are never
  committed. Raw tiles under `assets/_cache/` are gitignored as well. Anyone
  cloning this repository must generate the texture locally with
  `tools/fetch_scene.py`.
* **Reproduce**: `python tools/fetch_scene.py --config config/kestrel_sim.json`
  (fetches zoom-18 tiles, ~0.4 m/px at this latitude, and resamples a 3 km
  patch to 2048x2048, together with the DEM heightmap and meta)
* **Attribution text to show in the UI**:
  `Powered by Esri - World Imagery (Sources: Esri, Maxar, Earthstar Geographics, and the GIS User Community)`

## Sources evaluated and rejected

| Source | Resolution | Outcome |
| --- | --- | --- |
| Sentinel-2 Quarterly Cloudless Mosaics (ESA) | 10 m/px | Rejected: no road detail is recoverable at scene scale. CC-BY-4.0 would have been acceptable licence-wise. |
| OpenAerialMap / HOT OSM STAC | n/a | Rejected: no coverage within 20 km of the site (verified 2026-12-17 via `api.imagery.hotosm.org/stac/search`). Nearest scene is ~40 km away at 1 m/px under CC-BY-SA-4.0. |
| Bing Maps tiles | 0.3-0.6 m/px | Rejected: the public tile endpoints no longer work (TLS hostname mismatch on `r0.ortho.tiles.bing.com`, HTTP 400 from `virtualearth.net`); an API key is required and the terms forbid caching. |
| Google Static Maps | 0.3 m/px | Rejected: requires an API key and forbids offline caching or redistribution. |

## Vehicle visual assets

* `assets/aircraft/iris.stl` and `assets/aircraft/iris_prop_cw.dae` are the
  quadrotor visual meshes carried over from the PX4/Gazebo iris model
  (BSD-3-Clause, PX4 / Gazebo simulation assets).

## Engine and library credits

* [Bevy](https://bevyengine.org/) - MIT OR Apache-2.0
* [JSBSim](https://jsbsim.sourceforge.net/) - LGPL-2.1 (Python wheel `jsbsim`)
* [mavlink](https://github.com/ArduPilot/mavlink) Rust crates - MIT OR Apache-2.0

## Tarot 650 visual mesh

* Source [zahirmahammad/rotorSv1, CrazyS, commit 3fc1a27](https://github.com/zahirmahammad/rotorSv1/blob/3fc1a27d31cb45e77ba65802255087b882a794ab/CrazyS/rotors_description/meshes/tarot650.stl).
* The [CrazyS directory license](https://github.com/zahirmahammad/rotorSv1/blob/3fc1a27d31cb45e77ba65802255087b882a794ab/CrazyS/LICENSE) is Apache 2.0, reproduced in [LICENSE-APACHE](LICENSE-APACHE). The source mesh has no separate model-specific license statement.
* KestrelSim modified the mesh in `assets/aircraft/tarot650.stl`. It was centered, rescaled to a 650 mm diagonal, converted to metres and simplified. To reproduce, download the source STL above and run `python tools/prepare_tarot.py /path/to/tarot650.stl` with NumPy and fast-simplification 0.2.0.
* The upstream filename identifies the Tarot 650 family only. The exact Iron Man variant is unverified. The mesh represents the exterior only.

## Saanich elevation patch

Contains information licensed under the [Open Government Licence – Canada](https://open.canada.ca/en/open-government-licence-canada).
Source: Natural Resources Canada, [HRDEM Vancouver Island Sunshine Coast 2018, 1 m DTM](https://datacube.services.geo.ca/api/collections/hrdem-lidar/items/BC-Vancouver_Island_Sunshine_Coast_2018-1m).
The 3 km terrain_surface.png is cropped, reprojected and encoded by KestrelSim with Copernicus GLO-30 filling missing elevations.

## Saanich horizon

The 901 × 901 farm_horizon.png is an elevation grid at 60 m spacing
in an azimuthal equidistant projection centred at 48.55614, −123.38194.
Samples are unsigned decimetres, north up. Run
`python tools/build_horizon.py Copernicus_DSM_COG_10_N48_00_W124_00_DEM.tif`
with rasterio and numpy. The 54 km grid surrounds the local 3 km scene.
The horizon uses a 4096 × 4096 north-up true-colour satellite texture,
`farm_satellite.jpg`. Contains modified Copernicus Sentinel data (2024).
Sentinel-2A L2A TCI, acquired 2024-09-06, via the Element 84 public COG
mirror. Both source images are 10 m/pixel. The mosaic is 13.18 m/pixel.
The following links point to the exact inputs, in build order.

- [10UDU](https://sentinel-cogs.s3.us-west-2.amazonaws.com/sentinel-s2-l2a-cogs/10/U/DU/2024/9/S2A_10UDU_20240906_0_L2A/TCI.tif)
- [10UDV](https://sentinel-cogs.s3.us-west-2.amazonaws.com/sentinel-s2-l2a-cogs/10/U/DV/2024/9/S2A_10UDV_20240906_0_L2A/TCI.tif)

Save the two files as DU.tif and DV.tif. With rasterio, numpy and Pillow
installed, run `python tools/build_horizon_rgb.py DU.tif DV.tif` then
rebuild the native viewer. The script checks SHA-256 and full coverage.
Generate the detail level with the same inputs by adding `--tiles`.
The 81 north-up JPEGs in `assets/terrain/sentinel` use the same projection,
10 m spacing and an eight-pixel gutter on every edge. Each interior covers
6 × 6 km. Their colour lift is baked in. Contains modified Copernicus
Sentinel data (2024). Only the two Sentinel inputs contribute pixels to
the satellite textures.
The viewer adjusts its brightness and blends it with the local imagery
between 1060 and 1490 m from the centre along the longer horizontal axis.
The colour adjustment is calibrated for the existing farm mosaic. Detail
must be enabled for the blend. The high-resolution local imagery remains
subject to the separate Esri terms above.

Modified Copernicus DEM data. © DLR e.V. 2010–2014 and © Airbus Defence
and Space GmbH 2014–2018, provided under COPERNICUS by the European Union
and ESA. All rights reserved.

## Orchard / local 3D Tiles

The positions and estimated heights in assets/tiles/tileset.json derive from the 2018 NRCan HRDEM DSM and DTM linked above. Contains information licensed under the Open Government Licence – Canada. The estimates are not a surveyed tree inventory.

The four GLBs use original procedural branches and portions of the diffuse and opacity maps from Poly Haven [Fir Tree 01](https://polyhaven.com/a/fir_tree_01) and [Tree Small 02](https://polyhaven.com/a/tree_small_02) under [CC0](https://polyhaven.com/license). Tree species and crown shape are illustrative.

## Field detail

assets/field/grass.jpg is the 1K diffuse map from [Grass Ground](https://polyhaven.com/a/grass_ground), Poly Haven, [CC0](https://polyhaven.com/license). Farm structures are approximate visual models with original geometry, using the above NRCan elevation data for site reference.

## X500 base (assets/aircraft/x500.stl)

Derived from NXP-HGD-CF.dae in PX4/PX4-gazebo-models at d754381a1cecdd7f17050acd72bf5bf1327bced6.
Converted, rotated, translated and simplified with tools/prepare_x500.py.
The X500 equivalent model uses the SDF mass, rotor positions and motor constants.
BSD 3-Clause License

Copyright (c) 2022, Rudis Laboratories
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this
   list of conditions and the following disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice,
   this list of conditions and the following disclaimer in the documentation
   and/or other materials provided with the distribution.

3. Neither the name of the copyright holder nor the names of its
   contributors may be used to endorse or promote products derived from
   this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

## Optional Quixel Megascans for native rendering

The local farm scene (48.55614, −123.38194, 3001 × 3001 surface) can use
two separately licensed [Fab Standard License](https://www.fab.com/eula)
packs. Obtain the **medium glTF** ZIPs from the listing's download dialog.
Choose the filenames ending in `_ue_mid.zip`.

- [Grass Clumps](https://www.fab.com/listings/3818b256-85ec-4c6c-9dcd-596f9ae56bbd)
- [Nordic Mossy Ground](https://www.fab.com/listings/ec83e70d-1c43-4530-a541-cff3e621b96a)

From the project root with Python 3.9+ run

```
python tools/import_megascans.py --grass grass_clumps_rbptq_ue_mid.zip --moss nordic_mossy_ground_vi2ldcomw_ue_mid.zip
```

Either option can be omitted. Restart the viewer after installation.
The normal terrain setup including the local aerial mosaic is still required.
Set `KESTREL_NO_MEGASCANS=1` to compare with the procedural version.
Missing packs are skipped independently. The high-detail field also requires
tiles, detail and the high-resolution surface to be enabled. The video
resume manifest fingerprints both local packs and the override.

The installer selects the standard alpha-masked grass material and separates
the variants and levels of detail. Placement uses a fixed seed and distance
from the launch point, independent of replay time or camera. Decorative
meshes do not change collisions, the DEM, or JSBSim. Do not commit the
downloaded ZIPs, distribute the standalone files, or include the ignored
`assets/megascans/` directory in source archives.

### Optional field surfaces, trees and shrubs

These are additional **local** [Fab Standard License](https://www.fab.com/eula)
assets. Get the medium glTF downloads for the first three and the USD ZIP
for the fourth. Keep all ZIPs outside the repository.

- [Uncut Grass](https://www.fab.com/listings/69f0e5f2-0fce-43f5-b737-b3d18de2eb62) – 2 m repeat
- [Soil](https://www.fab.com/listings/cacb0763-0cc1-40e0-9f4b-2d3767e8027b) – 1 m repeat
- [Downy Willow](https://www.fab.com/listings/0e466407-d473-41e2-90ff-f6ff9275d73c) – three shrub variants
- [European Aspen](https://www.fab.com/listings/ffa90e1a-e420-43d6-ade3-daa4bc189a0a) – static A and B variants

Run in a separate Python 3.12 environment from the repository root, using
the paths to your own licensed copies.

```
python -m pip install numpy pillow usd-core==26.11 trimesh==5.2.6 fast-simplification==0.2.0
python tools/import_field.py --meadow uncut_grass_oilpt20_2k_ue_mid.zip --soil soil_pjut20_2k_ue_mid.zip --willow downy_willow_wknlfiuqx_ue_mid.zip --aspen tree_european_aspen_01_usd.zip
```

The importer packs tangent-space normal XY, occlusion and roughness into
linear data textures. Albedo stays sRGB. It bakes the USD point instancers,
simplifies the wood, approximates leaf clusters and uses vertex colors for
the aspens. Unreal materials and skeletal animation are omitted.
Tree models may only be updated at existing georeferenced canopy points.
The estimates are not a collision map. Shared primitive and material handles
enable Bevy automatic GPU instancing for compatible passes. Per-instance
rotation follows simulation time, horizontal wind and a visual approximation
of rotor wash near the first aircraft. Root positions never move. This does
not feed back into the dynamics.
The runtime requires both surface packs for blending, and both plant packs
for tree upgrades at existing locations. Missing packs retain the original field. Set
`KESTREL_NO_MEGASCANS=1` to disable all local Quixel content, including
the earlier moss and grass clumps. Never publish these standalone assets.

### Saanich extended coverage (v0.8.5)

The outer tree locations, joint surface coverage and LiDAR height estimates in
`assets/tiles/saanich.json` contain information licensed under the
[Open Government Licence – Canada](https://open.canada.ca/en/open-government-licence-canada).
They derive from Natural Resources Canada HRDEM, BC Vancouver Island Sunshine Coast 2018.
These canopy peaks are algorithmic estimates, not a field inventory.
Building outlines and fallback heights are adapted from
[Microsoft Global ML Building Footprints](https://github.com/microsoft/GlobalMLBuildingFootprints),
Canada quadkey 021230000, 2026-02-23 release, under
[CDLA Permissive 2.0](assets/tiles/CDLA-Permissive-2.0.txt).
Roof geometry, colours and facade openings are illustrative.
Esri World Imagery streaming uses the same local-only cache policy as the base imagery.

The optional Saanich sector loader uses the same NRCan HRDEM 2018, Microsoft
Canada 021230000, Esri World Imagery and modified Copernicus DEM sources.
Downloaded sectors are local caches. Do not redistribute imagery caches.
The Saanich base surface now samples the registered farm horizon DEM in
areas missing LiDAR ground data.

### Building surfaces

The 1K diffuse and OpenGL normal maps in `assets/architecture/` are from
[Poly Haven](https://polyhaven.com/license), licensed under CC0 1.0.
- [Brick Wall 005](https://polyhaven.com/a/brick_wall_005) — Dimitrios Savva and Dario Barresi
- [Painted Brick](https://polyhaven.com/a/painted_brick) — Amal Kumar
- [Grey Roof Tiles](https://polyhaven.com/a/grey_roof_tiles) — Rob Tuytel
- [Clay Roof Tiles](https://polyhaven.com/a/clay_roof_tiles) — Amal Kumar

The renderer adjusts diffuse tint and UV scale for aerial legibility.

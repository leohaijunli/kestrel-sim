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

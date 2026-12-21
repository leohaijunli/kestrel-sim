# 03 · Custom JSBSim models

*(中文版：[../03-custom-jsbsim-model.md](../03-custom-jsbsim-model.md))*

Each vehicle consists of two independent parts: the **dynamics model** (JSBSim,
specified in the config) and the **visual mesh** (STL, loaded from
`assets/aircraft/`). The mesh is purely cosmetic, but a sensible setup should
describe the same airframe with both.

## Dynamics model (`vehicles[].fdm`)

```json
"fdm": {
  "type": "jsbsim",
  "model": "F450",
  "control": "quad_x",
  "root_dir": null,
  "aircraft_path": null,
  "engine_path": null,
  "systems_path": null,
  "start_engines": true,
  "init_properties": { "fcs/throttle-cmd-norm": 0.0 },
  "ground_clearance_m": null
}
```

| Field | Meaning |
| --- | --- |
| `model` | JSBSim aircraft directory name (e.g. `F450`, `c172p`, `pa28`; the Python package ships roughly 60 model directories) |
| `control` | actuator mapping: `quad_x` (four motor commands) or `fixed_wing` (throttle + aileron/elevator/rudder) |
| `root_dir` | optional custom JSBSim root directory replacing the default data root |
| `aircraft_path` / `engine_path` / `systems_path` | optional overrides for the `aircraft` / `engine` / `systems` subdirectories; setting any of them loads the model through explicit paths (`load_model_with_paths`) |
| `start_engines` | start piston/jet engines after initialization (fixed-wing models) |
| `init_properties` | JSBSim properties set after initialization, e.g. idle throttle |
| `ground_clearance_m` | minimum initial height above ground (`quad_x` default 0.2 m, `fixed_wing` default 1.5 m) |

To use a model that is not in the Python package's default JSBSim data set:
put your aircraft directory (containing `<model>.xml` plus its system/engine
files) anywhere on disk, point `aircraft_path` at its parent directory, and set
`model` to the directory name. If you also have custom engine/system
directories, set `engine_path` / `systems_path`; anything omitted falls back to
the JSBSim defaults.

All of these fields can be edited directly in the web console
(`python tools/config_gui.py`, vehicle editor -> **JSBSim FDM** section):
`model` (free text with a suggestion list), the `control` dropdown,
`start_engines`, `ground_clearance_m`, the four optional path fields (blank =
package default), and the `init_properties` editor with add/remove rows (see
[04](04-web-console.md)).

## Interface contract a custom model must satisfy

For the built-in autopilot (direct mode) and the HIL actuator mapping to
actually drive a custom model, it must satisfy:

- The bridge drives a fixed set of JSBSim properties - if the model does not
  expose them, commands have no effect:
  - `quad_x` -> `fcs/cmdFR_ext_nd`, `fcs/cmdAL_ext_nd`, `fcs/cmdFL_ext_nd`,
    `fcs/cmdAR_ext_nd` (0..1, in the order front-right / aft-left / front-left /
    aft-right, i.e. channels 0..3 map to FR, AL, FL, AR);
  - `fixed_wing` -> `fcs/throttle-cmd-norm`, `fcs/aileron-cmd-norm`,
    `fcs/elevator-cmd-norm`, `fcs/rudder-cmd-norm`.
- The PX4-style defaults in `autopilot` are tuned for the stock F450, whose
  hover collective throttle `mpc_thr_hover` is 0.413. When switching to another
  multirotor, measure its hover throttle and set `mpc_thr_hover` accordingly,
  otherwise altitude control drifts; rate/attitude gains may need retuning too.
- `control` must match the vehicle type expected by the built-in autopilot (and
  the HIL encoding defaults): `quad_x` for multirotors, `fixed_wing` for
  fixed-wing aircraft.

## Visual mesh (STL)

Loaded from `assets/aircraft/iris.stl` (the path is the `AIRCRAFT_STL` constant
in `src/aircraft.rs`; replace that file, or point the constant at your own
`.stl` under `assets/`). The mesh is authored in the Gazebo convention - x
forward, y left, z up, metres, origin at the model center - and
`sync_aircraft_transform` assumes exactly that frame. Propeller hub positions
are hard-coded in `spawn_aircraft` for the iris layout (x ±0.124 m, y ±0.195 m,
z 0.05 m); if you switch to a very different airframe, adjust the hub positions
too, or the spinning props will float away from the motors. A missing STL falls
back to a placeholder box.

Note: the visual mesh path is not exposed in the GUI/config yet - it is a code
constant, and all vehicles share the same mesh (there is no per-vehicle mesh
field in the config).

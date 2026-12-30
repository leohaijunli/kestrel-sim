# Kestrel-E open-loop cross-check

Run from the repository root on Linux with Python 3.10+, jsbsim 1.3.3, NumPy,
Matplotlib, g++, pkg-config, Gazebo Harmonic (gz-sim8 and gz-plugin2 development
files, DART physics engine). Use a fresh output directory. Do not use python -O,
which disables validation assertions.

```sh
python3 tools/fw_vv/run.py /tmp/fw-new
python3 tools/fw_vv/analyze.py /tmp/fw-new
```

The runner compiles libWing.so, loads config/powered.json and creates a fresh
JSBSim aircraft and Gazebo server for each case. Kestrel-E.sdf is a snapshot of
the nominal free-air world, with a box for visualization only. Actual runs
generate world.sdf beside commands.txt in each case directory. Use this fixture
only with the specified home, zero wind, 60 m AGL and 19 m/s trim. No PX4 or
display is needed. The physics plugin reads commands in its working directory.

* 250 and 1000 use nominal SI parameters. matched uses 250 Hz with only the
  Gazebo principal moments changed to the JSBSim readback.
* commands.txt contains the one-based tick and normalized throttle, aileron,
  elevator and rudder targets. Each CSV row combines interval loads, density
  and filtered controls with the state at the end of that interval.
* Time is in seconds, position in m above ground and north/east from launch,
  velocity in m/s, body forces in N, moments in N m, angles in degrees,
  rates in degrees/s and density in kg/m³. Body coordinates use FRD.
* The runner checks DART and Wing loading, inertia, timing, shapes and controls.
  Analysis checks deterministic JSBSim traces across the inertia experiment and
  independently replays the Gazebo trajectory through powered.Pilot.step.
  replay.csv lists the maximum absolute residual for each load component.
  metrics.csv contains per-channel RMSE, worst absolute difference and its time,
  both values at that instant, and separate signed maxima.
* The results in reports/fw-vv-0.1 are a fixed baseline. Changes to the production
  force law require an independent update to aero.cc and a new audit.

## V&V 0.2 · 250 Hz external interface

Use a fresh directory. The three commands run the two engines, repeat JSBSim
with trim loads initialized, then analyze the recorded histories.

```sh
python3 tools/fw_vv/run.py /tmp/fw20 --sweep
python3 tools/fw_vv/run.py /tmp/fw20 --prime
python3 tools/fw_vv/sweep.py /tmp/fw20
```

Each engine consumes one command per 4 ms and reports one end state. Substeps
update actuators and loads from current state. Loads are from the final
substep, not interval averages. Open-loop independence allows crossing four
JSBSim and four Gazebo runs per maneuver to form 16 pairs. The prime folders
only contain reruns of JSBSim. The matrix compares state columns, not loads.
The last two columns show the same-engine maximum deviation from eight steps,
a numerical reference only.

Timing files are wall times in ns per external frame, excluding command parsing
and CSV logging. JSBSim covers Pilot.advance. Gazebo covers the first PreUpdate
after command parsing through the final PostUpdate velocity reads, including
intervening simulator scheduling. Excludes work outside these callbacks.
Compare costs within each engine. The warm sample drops the first 50 frames
per case. all_over4ms also counts startup. These are not SITL deadlines.

The optional top-level field `fw_substeps` in a powered rail configuration
accepts 1 (default), 2, 4 or 8. Set 4 for 1 ms physics. SITL observations,
external command changes and output remain on the 4 ms clock. The internal
pilot without SITL recalculates feedback on substeps. Trim priming applies
only to the separate air-start experiment, never to rail release.

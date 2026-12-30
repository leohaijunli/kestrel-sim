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

# Kestrel-E return to final · KestrelSim and Gazebo

[中文](README.zh.md) · [Studio guide](../../docs/studio.en.md) · [Project overview](../../README.md)

**Both simulators reproduced the same fading oscillation.** In the first 30 seconds after crossing the approach line, the two aircraft differed by less than a metre laterally and less than a degree in heading and bank on an RMS basis. The result supports using this setup to study the turn. It cannot establish real-world accuracy or isolate the controller as the sole cause.

![Lateral offset, heading, bank and heading difference during the approach](return.png)

| Quantity | RMS difference | Largest absolute difference |
| --- | ---: | ---: |
| Lateral position | 0.3712 m | 0.6613 m |
| Heading | 0.8311° | 1.6798° |
| Bank | 0.9717° | 2.1030° |

## What was compared

The [v0.9.1 Saanich archive](../sitl-091/README.md) supplies the KestrelSim reference flight `fwqgc02`. A separate Gazebo Harmonic run used the same eight-item plan, 5.02 kg airframe, 2.4384 m span, 19 m/s trim speed, calm air, 250 Hz step and 36 configured PX4 1.18 settings. The final leg was a westbound mission approach ending in LAND. These are archived results included in the v1.0 Alpha preview.

The Gazebo run used a Kestrel-E force plugin with the same aerodynamic assumptions as the JSBSim flight. The comparison changes the rigid-body solver while retaining the airframe model and flight controller. The first overshoots were 42.95 m and 42.64 m. The delay from the first wings-level command crossing to actual level flight was 1.544 s and 1.536 s respectively. These event measurements come from the full-rate logs.

## Reproduce the table

Run this from the repository root with Python 3. No third-party packages are required.

```sh
python reports/kestrel-e-return/recompute.py
```

The CSV uses `k_` for KestrelSim and `gz_` for Gazebo. Zero is the first northbound crossing of the final line 80 m south of the local origin, at 109.732 s and 109.760 s respectively. The plot extends beyond the scoring window. The script checks 301 pairs at 10 Hz from 0 through 30 s inclusive. It computes Gazebo minus KestrelSim, wraps angular differences to ±180° and takes the square root of the mean squared differences. This measures agreement between simulations. Neither trace is real aircraft truth.

## Evidence and limits

The original job failed a startup-log check after first contact. The world file selected DART, but the empty console log prevented runtime confirmation of the backend. The subsequent audit verified 43,929 control timestamps and matched 43,454 complete plugin records to the interface trace. The remaining flight interval lacks a complete independent plugin record. The downloadable CSV is a downsampled extract.

The [X500 Box60 benchmark](../x500-vv-0.3.2/README.md) measured tracking errors against its own route, a different metric. A [separate open-loop study](../fw-vv-0.4/README.md) found differences in pitching moment after stall. The approach result should not be extrapolated to stall, gusts or ground handling.

[CSV](return.csv) · [PNG](return.png) · [Python](recompute.py) · [Kestrel-E.plan](../sitl-091/traces/fwqgc02/Kestrel-E.plan) · [powered.json](../sitl-091/traces/fwqgc02/powered.json) · [Gazebo run](https://github.com/mxmotion-lab/kestrel-sim/actions/runs/53256013597) · [ULog audit](https://github.com/mxmotion-lab/kestrel-sim/actions/runs/53257415160)

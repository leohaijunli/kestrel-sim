# 06 · HIL mode and PX4 pairing

*(中文版：[../06-hil-px4.md](../06-hil-px4.md))*

With `input_mode = "hil"` the simulator no longer closes the loop with its
built-in autopilot. Instead it feeds sensors/state to an external autopilot
(PX4/ArduPilot etc.) over the MAVLink HIL protocol and executes the actuator
commands that autopilot returns.

## Links and ports

| Link | Endpoint | Purpose |
| --- | --- | --- |
| HIL TCP server | `hil_tcp.bind` (default `0.0.0.0:4560`) | the external autopilot connects as a TCP client; `HIL_SENSOR`, `HIL_GPS` and `HIL_STATE_QUATERNION` are sent only on this connection, and `HIL_ACTUATOR_CONTROLS` / `SET_ACTUATOR_CONTROL_TARGET` are received here to drive the dynamics |
| General MAVLink UDP | `udp_bind` (default `127.0.0.1:14560`) | regular telemetry/state channel (the primary link in direct mode; in HIL mode heartbeats and telemetry are still sent to ground-station-like clients) |

Note: a ground station should connect to the autopilot's own GCS link (e.g.
UDP 18570 for PX4 SITL), not directly to 4560.

The startup log prints the bind results, e.g.
`simulation bound: udp=[127.0.0.1:14560] hil_tcp=[Some(0.0.0.0:4560)]`.

## KestrelSim-side configuration essentials

```json
{
  "input_mode": "hil",
  "demo_mission": null,
  "hil_tcp": { "bind": "0.0.0.0:4560" },
  "sensors": { "enabled": false },
  "fdm": { "type": "jsbsim", "model": "F450", "control": "quad_x" }
}
```

- `hil_tcp` is only valid in `hil` mode; `demo_mission` is ignored under HIL.
- `sensors.enabled`: when on, the HIL output is overlaid with the
  IMU/barometer/magnetometer/GPS error models. PX4 v1.18 is sensitive to these
  errors (they can trigger `Attitude failure (roll)` / `Compass 0 fault`
  pre-arm checks or EKF rejection), so keep it off (the default) when pairing
  with PX4 and start with small magnitudes if you do need it.
- `hil_encoding` / `hil_channels` / `hil_failsafe_timeout_s` are described in
  [02](02-configuration.md).

## PX4 SITL pairing steps (using a local WSL build as the example)

1. Start KestrelSim first (windowed build, with the HIL config above; you can
   point `KESTREL_SIM_CONFIG` at a temporary config file) and confirm 4560 is
   listening.
2. Start PX4 inside WSL (same arguments as gazebo-rs's
   `docker/entrypoint.sh`):

```bash
cd /home/dev/px4/build/px4_sitl_default
PX4_SIM_HOST_ADDR=127.0.0.1 PX4_SYS_AUTOSTART=10016 PX4_SIM_MODEL=none PX4_INSTANCE=0 \
  ./bin/px4 -d -w . -s etc/init.d-posix/rcS
```

3. Wait for `Ready for takeoff!` in the PX4 log (a few seconds). That means the
   HIL sensor/GPS data has been accepted by the EKF and the link is up. How you
   take over from there depends on the autopilot configuration (arm, takeoff,
   offboard, or a mission); the link itself is shared with direct mode.

## Verified case (2026-12-21)

Environment: Windows host running the KestrelSim release build (HIL config,
F450/`quad_x`, sensors off) and WSL (Ubuntu) running PX4 SITL (autostart 10016,
connecting back over HIL to `127.0.0.1:4560`).

Flight sequence (`px4-commander` + offboard script): set `MIS_TAKEOFF_ALT=15` ->
arm and take off -> offboard position setpoints fly a 20 m-radius, 15 m-high
circle until the accumulated heading change reaches **3 laps** (~61 s) ->
return to the origin -> `NAV_LAND`.

Results: PX4 became ready in about 6 s; altitude held 15.0 m and radius held
20.0 m for the whole circle; `NAV_LAND` was acknowledged normally and the log
showed `Landing detected` / `Disarmed by landing`. On the KestrelSim side the
CSV shows a maximum of 15.34 m, a final altitude of 0.15 m and a resting
position of (−0.51, 0.32) m. Conclusion: the PX4 SITL <-> KestrelSim HIL link
works, and PX4 missions can fly directly on this JSBSim dynamics model. Details
are in section 4 of the [test record](../../test-report-2026-12-21.md).

## Telemetry rates

HIL sensor messages are throttled by the fixed simulation step (`dt`, a 250 Hz
cadence by default). The exact rates and message composition are in the root
`README.md` section "Current HIL telemetry rates" and in `src/link.rs`.

# X500 V&V 0.3

Run from repository root on Linux with Python 3.11+, numpy, pyulog, pymavlink,
matplotlib and a JSBSim Python interpreter. Use an isolated local SITL host with
no other PX4 instance or vehicle connections. The flight tool uploads and
arms the local SITL mission automatically. It expects the P0.6 instrumented
PX4 1.18 Release staging tree (including p06/x500-{kestrel,gazebo}.env,
probed.config, Gazebo probe, source stamps and stage logging). The base
repository preparation script alone does not build this instrumentation.
Use the staged environment paths and a fresh output folder per run.

    cargo build --locked --release --no-default-features --bin kestrel_headless
    export GZ_PARTITION=x500vv03
    python tools/x500_perf/flight.py kestrel "$OUT/ks200" "$STAGE" "$BIN" "$JSBSIM_PYTHON"
    python tools/x500_perf/flight.py gazebo "$OUT/gz1" "$STAGE" "$BIN" "$JSBSIM_PYTHON"

BIN points to the absolute path of kestrel_headless. Set STAGE to the
prepared tree and source its environment first. For offline analysis,
use either the new runs or the corresponding extracted run directories.

    python tools/x500_perf/measure.py "$OUT/ks200" "$OUT/gz1"
    python tools/x500_perf/truth.py "$OUT/ks200"
    python tools/x500_metrics.py "$OUT/ks200" "$OUT/gz1"
    python tools/x500_perf/chart.py "$OUT/ks200" "$OUT/gz1" --out "$OUT/flight200.png"
    python tools/x500_perf/bounds.py reports/x500-vv-0.2.2

The per-run performance.json files use milliseconds for the simulator and
PX4 stage statistics, microseconds for hil and detail_us. The truth verifier
checks the complete armed transmit grid. The uORB rate snapshot is sampled
during takeoff. ULog decimates ground truth independently.

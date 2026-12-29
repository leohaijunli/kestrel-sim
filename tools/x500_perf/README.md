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

## Restored P0.6 timing and five paired runs

Use tools/prepare_px4_118.py with --lockstep and --board px4_sitl_releaseks
on the instrumented PX4 tree. Set --output to "$STAGE/p06" and supply
"$STAGE/probed.config" with the Gazebo physics probe available on the plugin
path. See docs/x500-p04.md for the firmware patch and environment setup.
Strict same-frame waiting is always enabled when sync_actuators is true.
The historical KESTREL_HOLD_LOCKSTEP setting is redundant.

First verify local fault handling and freeze input hashes. Export OUT, BIN,
STAGE, and JSBSIM_PYTHON as absolute paths. The prepared paths should not
contain spaces. The loop starts and arms only the staged SITL instance.

    python tools/x500_perf/faults.py "$BIN" "$JSBSIM_PYTHON"
    mkdir -p "$OUT"
    sha256sum "$BIN" "$PX4_BUILD/bin/px4" python/{jsbsim_bridge,quad_profiles,rotor_dynamics}.py config/x500_px4_gps.json tools/px4_box60.py "$STAGE"/p06/{box60.json,x500-*.env} >"$OUT/hash.txt"
    bash tools/x500_perf/paired.sh

The runner alternates order across five pairs. To resume, supply the
remaining tags only (e.g. g4 k4 k5 g5). It will not replace run directories.
Use Python with numpy, matplotlib and a Chinese font for postprocessing.

    python tools/x500_perf/series.py "$OUT"
    python tools/x500_perf/stalls.py "$OUT"

Each run uses ULog for its armed window. A HIL round trip exceeding the
nominal budget and the receive loop explicitly entering its extra wait are
different observations. See runs.csv for both counts and each backend's
slowest rolling simulation second. No HIL metric applies to native Gazebo.

## Diagnosing latency on Linux

Use a cgroup v2 host with readable /proc/PID/task/TID/schedstat and
/sys/fs/cgroup/cpu.stat. Set X500_HOST_TRACE=1 before running flight.py.
The observer samples CPU assignment, runnable delays, CPU steal ticks and
cgroup throttling at about 10 ms using CLOCK_MONOTONIC. Its process is outside
the measured simulator group. The host counter is shared, not a per-thread
measure. Do not add steal across CPUs or infer a scheduling cause solely
from one overlapping interval.

After measure.py and (for Kestrel) truth.py, run:

    python tools/x500_perf/latency.py "$OUT/ks200" "$OUT/gz1"

For an optional placement trial append --lockstep-cpu N to the Kestrel
flight.py command. Repeat for each allowed CPU in the pool. Choose from
cpu_steal_ms of a recent unpinned run, reserving at least one CPU for other
work. The runner sets affinity for its own X500 processes just before arming
and records placement.json. Other programs keep their own scheduling policy.
The default leaves affinity unchanged. Failure to apply the requested
placement aborts before arming. Test the same workload unpinned as well.

latency.json includes the counts of gaps above 24 ms with at least half
that duration recorded as steal on one or more CPUs in the enclosing sample
interval. A control window is shifted one second earlier, or later for the
first second. These are coarse coincidences. Each outliers.csv row includes
the actual enclosing span. The three HIL intervals include software scheduling
and message processing, not just network latency.

Separately, run python tools/x500_perf/transport.py "$OUT" with SITL stopped
for a synthetic local round trip over TCP, UDP and Unix stream sockets.
No MAVLink parser, physics engine, flight controls or retransmission logic is
included. Each transport gets two runs of 3000 exchanges, sending 160 bytes
and replying with 93 bytes. The requested 4 ms spacing is a minimum.

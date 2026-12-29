#!/usr/bin/env bash
# Local instrumented PX4 SITL only. Each run uses a fresh directory.
set -euo pipefail
: "${OUT:?new results directory}" "${STAGE:?prepared PX4 stage}" "${BIN:?Release executable}" "${JSBSIM_PYTHON:?JSBSim interpreter}"
export PYTHONPATH="" OPENBLAS_NUM_THREADS=1 GZ_PARTITION=ksvv032
mkdir -p "$OUT"
if [ "$#" -eq 0 ]; then set -- k1 g1 g2 k2 k3 g3 g4 k4 k5 g5; fi
for tag in "$@"; do
    case "$tag" in
        k[1-5]) engine=kestrel ;;
        g[1-5]) engine=gazebo ;;
        *) exit 2 ;;
    esac
    d="$OUT/$tag"
    if test -e "$d"; then echo "Output already exists: $d"; exit 1; fi
    sha256sum -c "$OUT/hash.txt" >/dev/null
    echo "$(date -u) $tag start"
    python -u tools/x500_perf/flight.py "$engine" "$d" "$STAGE" "$BIN" "$JSBSIM_PYTHON" >"$d.log" 2>&1
    echo "$(date -u) $tag landed"
    python tools/x500_perf/measure.py "$d" >"$d.analysis"
    python tools/x500_stages.py "$d" >"$d/stages.json"
    if [ "$engine" = kestrel ]; then
        python tools/x500_perf/truth.py "$d" >"$d/truth.json"
        python tools/x500_pacing.py "$d" >"$d/pacing.json"
        python tools/x500_source_check.py "$d" >"$d/source.json"
    fi
    i=${tag:1}
    if test -f "$OUT/k$i/performance.json" && test -f "$OUT/g$i/performance.json"; then
        python tools/x500_metrics.py "$OUT/k$i" "$OUT/g$i" >"$OUT/pair$i.json"
    fi
done

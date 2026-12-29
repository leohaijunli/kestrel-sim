"""Verify 250 Hz phase acquisition, transmit cadence and wall-time lag."""
import argparse
import json
from pathlib import Path
import numpy as np
from x500_timing import trace_rows
from x500_stages import window


def analyze(folder):
    start, stop = window(folder)
    stamps = np.loadtxt(folder / 'matched.csv', delimiter=',', skiprows=1,
                        usecols=0, dtype=np.int64)
    if len(stamps) < 251 or not (np.diff(stamps) == 4000).all():
        raise ValueError('Expected contiguous X500 samples')
    tx = {}
    for row in trace_rows(folder / 'rust_hil.csv'):
        if row.startswith(b'S,0,'):
            _, _, stamp, _, ns = row.split(b',')
            tx[int(stamp)] = int(ns)
    ns = np.array([tx[t] for t in stamps])
    gaps = np.diff(ns)
    if (gaps <= 0).any():
        raise ValueError('Non-monotonic sensor emissions')
    drift = (ns - ns[0]) - (stamps - stamps[0])*1000
    one_second = 1e9 / (ns[250:] - ns[:-250])
    wall = float((folder/'end_time').read_text()) - float((folder/'arm_time').read_text())
    return dict(armed_us=start, disarmed_us=stop, samples=len(stamps),
                first_sync_us=int(stamps[0]), transition_us=int(stamps[0])-start,
                final_sync_us=int(stamps[-1]), final_gap_us=stop-int(stamps[-1]),
                rtf=(stop-start)*1e-6/wall,
                mean_interval_ms=float(gaps.mean()/1e6),
                min_interval_ms=float(gaps.min()/1e6),
                max_interval_ms=float(gaps.max()/1e6),
                intervals_under_3ms=int((gaps < 3000000).sum()),
                intervals_over_8ms=int((gaps > 8000000).sum()),
                peak_lag_ms=float(drift.max()/1e6),
                final_lag_ms=float(drift[-1]/1e6),
                one_sim_second_rtf_percentiles_0_1_50_99_100=np.percentile(
                    one_second,[0,1,50,99,100]).tolist())


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    print(json.dumps(analyze(parser.parse_args().folder), indent=2))

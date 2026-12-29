"""Check P0.4 armed motor sample attribution and P0.3 NED truth against velocity."""
import argparse
import json
from pathlib import Path
import numpy as np
from pyulog import ULog
from x500_stages import unique


def verify(folder):
    # The Rust window omits the first/last PX4 arming transition.
    stamps = np.loadtxt(folder / "matched.csv", delimiter=",", skiprows=1,
                        usecols=0, dtype=np.int64)
    if not len(stamps) or not (np.diff(stamps) == 4000).all():
        raise ValueError("Missing, out-of-order or repeated 250 Hz HIL stamps")
    prev = np.zeros_like(stamps)
    for name in ("imu_begin", "angular_pub", "rate_start", "motors_pub",
                 "output_begin", "control_source"):
        data = unique(np.fromfile(folder / f"stage_{name}.bin", dtype="<i8").reshape(-1, 4))
        indices = np.searchsorted(data[:, 0], stamps)
        if (indices >= len(data)).any() or not np.array_equal(data[indices, 0], stamps):
            raise ValueError(f"{name} missing or duplicated source stamps")
        wall = data[indices, 1]
        if np.any(wall < prev):
            raise ValueError(f"{name} reversed host-clock ordering")
        prev = wall
    tx = np.loadtxt(folder / "px_tx.csv", delimiter=",", dtype=np.int64)
    tx = tx[(tx[:, 0] >= stamps[0]) & (tx[:, 0] <= stamps[-1])]
    if not np.array_equal(tx[:, 0], stamps) or np.any(tx[:, 2] < prev):
        raise ValueError("Actuator transmissions do not follow their mixer source")
    result = dict(verified_samples=len(stamps), first_us=int(stamps[0]), last_us=int(stamps[-1]))
    log, = folder.glob("log/*/*.ulg")
    u = ULog(str(log), ["vehicle_local_position_groundtruth"])
    if not u.data_list:
        return dict(**result, acceleration="Ground truth topic not logged")
    g = u.get_dataset("vehicle_local_position_groundtruth").data
    t = g["timestamp_sample"].astype(float) * 1e-6
    if not np.all(np.diff(t) > 0):
        raise ValueError("Non-monotonic ground truth sample time")
    # Integrate over 0.2 s on each side. Suppress differentiation noise
    # from 1 cm/s velocity quantization. Exclude contact impulses.
    use = (t > stamps[0]*1e-6 + 3) & (t < stamps[-1]*1e-6 - 5) & (g["z"] < -3)
    if not use.any():
        raise ValueError("No airborne ground truth")
    center = t[use]
    result["airborne_samples"] = int(len(center))
    result["accel_rmse_mps2"] = {}
    for axis in "xyz":
        v, a = g["v"+axis].astype(float), g["a"+axis].astype(float)
        integrated = np.r_[0., np.cumsum((a[1:] + a[:-1]) * .5 * np.diff(t))]
        residual = v - integrated
        delta = np.interp(center+.2, t, residual) - np.interp(center-.2, t, residual)
        result["accel_rmse_mps2"][axis] = float(np.sqrt(np.mean((delta/.4)**2)))
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    print(json.dumps(verify(parser.parse_args().folder), indent=2))

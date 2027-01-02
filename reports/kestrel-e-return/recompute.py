"""Recompute the aligned Kestrel-E return comparison with the standard library."""
import csv
import math
from pathlib import Path


def main():
    with Path(__file__).with_name("return.csv").open(encoding="utf-8", newline="") as f:
        rows = [r for r in csv.DictReader(f) if 0 <= float(r["t_relative_s"]) <= 30]
    if len(rows) != 301:
        raise ValueError("Expected 301 paired samples")
    for i, row in enumerate(rows):
        for key, origin in (("t_relative_s", 0), ("k_time_s", 109.732), ("gz_time_s", 109.760)):
            if not math.isclose(float(row[key]), origin + i / 10, abs_tol=1e-6):
                raise ValueError(f"Unexpected timestamp at sample {i} in {key}")
    for field in ("north_offset_m", "yaw_minus_west_deg", "roll_deg"):
        delta = [float(r["gz_" + field]) - float(r["k_" + field]) for r in rows]
        if not all(map(math.isfinite, delta)):
            raise ValueError(f"Invalid {field} value")
        if field.endswith("_deg"):
            delta = [(x + 180) % 360 - 180 for x in delta]
        rms = math.sqrt(math.fsum(x * x for x in delta) / len(rows))
        print(f"{field}: RMS {rms:.4f}, peak absolute difference {max(map(abs, delta)):.4f}")


if __name__ == "__main__":
    main()

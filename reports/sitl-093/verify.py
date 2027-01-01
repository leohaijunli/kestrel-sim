"""Check the portable v0.9.3 evidence using Python 3.11+ standard library only."""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent
HOME = dict(lat_deg=48.55614, lon_deg=-123.38194, alt_msl=19.11)


def require(ok: bool, msg: str) -> None:
    if not ok:
        raise ValueError(msg)


def load(path: Path):
    return json.loads(path.read_text(encoding="utf-8"))


def check_files(index, include_images: bool) -> None:
    expected = {"results.json"} | {
        p.relative_to(ROOT).as_posix() for p in (ROOT / "traces").rglob("*") if p.is_file()
    }
    if include_images:
        expected.update(p.name for p in ROOT.iterdir() if p.suffix == ".png")
    listed = {k for k, v in index["files"].items() if include_images or v["kind"] in ("results", "trace")}
    require(listed == expected, f"Manifest mismatch: {listed ^ expected}")
    for name in sorted(expected):
        p = ROOT / name
        entry = index["files"][name]
        with p.open("rb") as f:
            digest = hashlib.file_digest(f, "sha256").hexdigest()
        require(entry["sha256"] == digest and entry["bytes"] == p.stat().st_size, f"Changed: {name}")
    print(f"SHA-256 and size verified: {len(expected)} files")


def check_paired(results) -> None:
    require(results["site"] == HOME, "Unexpected site")
    require(results["paired_abba_order"] == ["k1", "g1", "g2", "k2"], "Unexpected ABBA order")
    for tag, expected_backend in [("k1", "KestrelSim"), ("g1", "Gazebo"), ("g2", "Gazebo"), ("k2", "KestrelSim")]:
        rec = results["paired"][tag]
        a = rec["aligned"]
        p = rec["performance"]
        m = p["mission"]
        require(a["backend"] == m["backend"] == expected_backend, f"{tag}: backend mismatch")
        require(a["airframe"] == 4001 and a["ulog_dropouts"] == 0, f"{tag}: airframe/dropouts")
        require(m["mission_id"] == 3787699665, f"{tag}: expected Saanich Box60 mission_id")
        require(a["primary_window"]["failsafe_samples"] == 0 and a["primary_window"]["gcs_lost_samples"] == 0,
                f"{tag}: failsafe or GCS loss")
        require(a["primary_window"]["disarm_reason"] == 6, f"{tag}: expected landing disarm")
        phase_names = [ph["name"] for ph in a["phases"]]
        require(phase_names == ["takeoff_climb", "orbit_continuous", "box_pattern", "rtl_landing"],
                f"{tag}: unexpected phases {phase_names}")
        ev = load(ROOT / "traces" / tag / "orbit-evidence.json")
        ev_names = [e["event"] for e in ev["events"]]
        require(
            all(k in ev_names for k in ("orbit_trigger_seq", "do_orbit_send", "command_ack", "orbit_complete", "mission_resume_seq")),
            f"{tag}: incomplete orbit MAVLink evidence",
        )
        if expected_backend == "KestrelSim":
            h = p["hil"]
            require(h["no_matching_stamp"] == 0 and h["premature_steps"] == 0 and h["watchdog_misses"] == 0,
                    f"{tag}: HIL lockstep violation")
            truth = load(ROOT / "traces" / tag / "truth.json")
            require(truth["grid_verified"] and 199.9 < truth["tx_hz"] < 200.1, f"{tag}: 200 Hz truth grid")
        else:
            require(a["performance"]["hil_rtt"] == "not_applicable", f"{tag}: Gazebo HIL should be N/A")
    print("Paired ABBA Saanich continuous-Orbit runs verified: k1, g1, g2, k2")


def check_ci_and_fw(results) -> None:
    runs = results["ci_and_fixed_wing"]
    # X500 CI headless run
    x = runs["x500-ci"]
    require(x["vehicle"] == "x500" and x["airframe"] == 4001 and x["ulog_dropouts"] == 0
            and x["primary_window"]["disarm_reason"] == 6
            and [ph["name"] for ph in x["phases"]] == ["takeoff_climb", "orbit_continuous", "box_pattern", "rtl_landing"],
            "x500-ci verification failed")

    # Kestrel-E 8-item landing
    fw = runs["fw-landing"]
    require(fw["vehicle"] == "kestrel-e" and fw["airframe"] == 1032 and fw["ulog_dropouts"] == 0
            and fw["primary_window"]["disarm_reason"] == 6 and fw["post_disarm_tail_s"] >= 4.0 - 1e-6
            and len(fw["phases"]) == 8 and fw["fw_metrics"]["landing"]["bounces"] == 0,
            "fw-landing verification failed")

    # Kestrel-E 2-lap script orbit
    fw2 = runs["fw-local-2lap"]
    require(fw2["vehicle"] == "kestrel-e" and fw2["airframe"] == 1032 and fw2["ulog_dropouts"] == 0
            and fw2["fw_metrics"]["second_turn_s"] is not None and fw2["fw_metrics"]["repeat_gap_m"] is not None,
            "fw-local-2lap verification failed")

    # Kestrel-E 1-lap QGC orbit
    fw1 = runs["fw-local-1lap"]
    require(fw1["vehicle"] == "kestrel-e" and fw1["airframe"] == 1032 and fw1["ulog_dropouts"] == 0
            and fw1["fw_metrics"]["first_turn_s"] is not None and fw1["fw_metrics"]["second_turn_s"] is None,
            "fw-local-1lap verification failed")

    # Recompute aligned_50hz CSV consistency for k1 and fw-landing
    for tag, rec in [("k1", results["paired"]["k1"]["aligned"]), ("fw-landing", fw)]:
        with (ROOT / "traces" / tag / "aligned_50hz.csv").open(newline="") as f:
            rows = list(csv.DictReader(f))
        require(len(rows) > 1000, f"{tag}: aligned CSV too short")
        t0, t1 = float(rows[0]["elapsed_s"]), float(rows[-1]["elapsed_s"])
        max_start_offset = 1.5 if tag == "fw-landing" else 0.05
        require(0.0 <= t0 <= max_start_offset and abs(t1 - rec["primary_window"]["duration_s"]) < 0.5,
                f"{tag}: aligned span ({t0}..{t1} vs {rec['primary_window']['duration_s']})")
    print("CI X500, Kestrel-E landing, 2-lap script orbit, 1-lap QGC orbit, and aligned CSVs verified")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--no-images", action="store_true")
    args = parser.parse_args()
    idx = load(ROOT / "media.json")
    check_files(idx, not args.no_images)
    res = load(ROOT / "results.json")
    check_paired(res)
    check_ci_and_fw(res)

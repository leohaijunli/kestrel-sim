"""Run the Direct-mode simulator as a fixed-tick native frame exporter."""

import argparse
import csv
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument(
        "--binary", type=Path, default=Path("target/release/kestrel-sim")
    )
    parser.add_argument("--config", type=Path, default=Path("config/box60.json"))
    parser.add_argument("--replay", type=Path)
    parser.add_argument("--shot", choices="chase front side high top orbit auto follow fixed locked".split())
    parser.add_argument("--distance", type=float)
    parser.add_argument("--clean", action="store_true")
    parser.add_argument("--start", type=float, default=0)
    parser.add_argument("--seconds", type=float, help="simulated duration")
    parser.add_argument("--fps", type=int, default=24)
    parser.add_argument("--speed", type=float, default=4)
    parser.add_argument("--frames", type=Path, help="keep PNG files in this new folder")
    parser.add_argument(
        "--stall-timeout",
        type=int,
        default=600,
        help="abort after this many seconds without a frame",
    )
    args = parser.parse_args()
    if args.stall_timeout <= 0:
        parser.error("Expected a positive stall timeout")
    cfg = json.loads(args.config.read_text(encoding="utf-8"))
    if args.distance is not None and not 1.3 <= args.distance <= 6000:
        parser.error("Invalid camera distance")
    if args.replay:
        ends = {}
        with args.replay.open(encoding="utf-8-sig", newline="") as f:
            for row in csv.DictReader(f):
                ends[row["vehicle"]] = float(row["time_s"])
        end = min(ends.get(v["name"], 0) for v in cfg["vehicles"])
        if args.seconds is None:
            args.seconds = end - args.start
        if args.start + args.seconds > end + 1e-6:
            parser.error("Requested interval exceeds recorded flight")
    elif args.seconds is None:
        args.seconds = 202
    if not args.replay and not all(v.get("input_mode") == "direct" for v in cfg["vehicles"]):
        parser.error("Only Direct-mode aircraft support fixed-tick capture")
    if not args.binary.is_file() or not shutil.which("ffmpeg"):
        parser.error("Build kestrel-sim and install FFmpeg first")
    if args.output.exists() or args.output.suffix.lower() != ".mp4":
        parser.error("Choose a new .mp4 file")
    if not all(map(math.isfinite, (args.seconds, args.start, args.speed))) or (
        args.start < 0 or min(args.fps, args.seconds, args.speed) <= 0
    ):
        parser.error("Check duration, start, frame rate and speed")
    step = args.speed / args.fps
    if step < cfg.get("dt", 0.004):
        parser.error("Less than one simulation tick per frame")
    count = math.ceil(args.seconds / step)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=args.output.parent) as work:
        folder = args.frames or Path(work) / "frames"
        folder.mkdir(parents=True, exist_ok=False)
        # Never truncate the original flight log when exporting.
        for v in cfg["vehicles"]:
            if v.get("cad_stl"):
                v["cad_stl"] = str((args.config.resolve().parent / v["cad_stl"]).resolve())
        cfg["log_csv"] = str(Path(work).resolve() / "capture.csv")
        config = Path(work) / "config.json"
        config.write_text(json.dumps(cfg), encoding="utf-8")
        env = dict(
            os.environ,
            KESTREL_FRAMES=str(folder.resolve()),
            KESTREL_SIM_CONFIG=str(config.resolve()),
            KESTREL_START_SEC=str(args.start),
            KESTREL_FRAME_COUNT=str(count),
            KESTREL_FRAME_STEP=str(step),
        )
        env.pop("KESTREL_REPLAY_CSV", None)
        if args.replay:
            env["KESTREL_REPLAY_CSV"] = str(args.replay.resolve())
        if args.shot:
            env["KESTREL_SHOT"] = args.shot
        if args.distance is not None:
            env["KESTREL_CAMERA_DISTANCE"] = str(args.distance)
        if args.clean:
            env["KESTREL_CLEAN"] = "1"
        # A missing texture or invalid config must not leave a batch job hanging.
        process = subprocess.Popen([args.binary.resolve()], env=env)
        seen = 0
        last = time.monotonic()
        try:
            while process.poll() is None:
                if (folder / f"{seen:06}.png").exists():
                    while seen < count and (folder / f"{seen:06}.png").exists():
                        seen += 1
                    last = time.monotonic()
                if time.monotonic() - last > args.stall_timeout:
                    raise SystemExit(
                        f"No progress after {seen} frames. Check scene assets, ports and GPU."
                    )
                time.sleep(0.5)
            if process.returncode:
                raise SystemExit(f"Simulator exited with code {process.returncode}")
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
        if not all((folder / f"{i:06}.png").is_file() for i in range(count)):
            raise SystemExit("Interrupted render. Incomplete sequence was not encoded.")
        subprocess.run(
            [
                "ffmpeg",
                "-n",
                "-loglevel",
                "error",
                "-framerate",
                str(args.fps),
                "-i",
                folder / "%06d.png",
                "-c:v",
                "libx264",
                "-crf",
                "16",
                "-pix_fmt",
                "yuv420p",
                "-metadata",
                "comment=KestrelSim native render | Imagery © Esri and its licensors | NRCan HRDEM | Copernicus GLO-30 | Poly Haven",
                "-movflags",
                "+faststart",
                args.output,
            ],
            check=True,
        )


if __name__ == "__main__":
    main()

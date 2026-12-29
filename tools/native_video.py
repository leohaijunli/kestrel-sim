"""Run the Direct-mode simulator as a fixed-tick native frame exporter."""

import argparse
import csv
import hashlib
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
    parser.add_argument("--shot", choices="chase front side high top orbit auto follow fixed locked crane".split())
    parser.add_argument("--distance", type=float)
    parser.add_argument("--clean", action="store_true")
    parser.add_argument("--start", type=float, default=0)
    parser.add_argument("--seconds", type=float, help="simulated duration")
    parser.add_argument("--fps", type=int, default=24)
    parser.add_argument("--speed", type=float, default=4)
    parser.add_argument("--resume", action="store_true", help="resume an interrupted --frames replay")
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
        if args.resume and not (args.frames and args.replay):
            parser.error("--resume requires --frames and --replay")
        folder.mkdir(parents=True, exist_ok=args.resume)
        first = 0
        if args.frames and args.replay:
            manifest = folder / "capture.json"
            def digest(path):
                with path.open("rb") as source:
                    h = hashlib.sha256()
                    for block in iter(lambda: source.read(1024 * 1024), b""):
                        h.update(block)
                    return h.hexdigest()
            # Terrain and foliage can change independently of the executable.
            # Never splice frames from different imagery or shaders on resume.
            assets = Path(__file__).resolve().parents[1] / "assets"
            albedo = os.getenv("KESTREL_ALBEDO", os.getenv("GZ_ALBEDO", "terrain_albedo.png"))
            normal = os.getenv("KESTREL_NORMAL", "terrain_normal.png")
            terrain = assets / "terrain"
            files = [terrain / name for name in (
                albedo, normal, "terrain_meta.json", "terrain_height.png", "terrain_surface.png"
            )]
            files.extend([assets / "field/ground.wesl", assets / "tiles/tileset.json"])
            files.extend(sorted((assets / "tiles").glob("tree*.glb")))
            scene = {p.name: digest(p) for p in files if p.is_file()}
            if "KESTREL_NO_MEGASCANS" not in os.environ:
                # Both local packs use scene.gltf. Preserve subdirectories in keys.
                for path in sorted((assets / "megascans").rglob("*")):
                    if path.is_file():
                        scene[path.relative_to(assets).as_posix()] = digest(path)
            settings = dict(config=digest(args.config), csv=digest(args.replay), scene=scene,
                            binary=digest(args.binary), start=args.start, step=step,
                            count=count, shot=args.shot, distance=args.distance, clean=args.clean,
                            options={k:v for k,v in os.environ.items() if k in (
                                "KESTREL_CAMERA_JSON", "KESTREL_DIRECTOR_JSON", "KESTREL_MSAA",
                                "KESTREL_CLEAN", "KESTREL_RESOLUTION", "KESTREL_SHADOWS",
                                "KESTREL_NO_TILES", "KESTREL_NO_MEGASCANS", "KESTREL_BASE_DEM", "KESTREL_NO_DETAIL",
                                "KESTREL_SHOT", "KESTREL_CAMERA_DISTANCE", "KESTREL_GRID")})
            if args.resume:
                if not manifest.exists() or json.loads(manifest.read_text()) != settings:
                    parser.error("Capture settings changed. Choose a new frame directory.")
                while first < count and (folder / f"{first:06}.png").is_file():
                    first += 1
                if any((folder / f"{i:06}.png").exists() for i in range(first+1, count)):
                    parser.error("Frame sequence has gaps")
            else:
                manifest.write_text(json.dumps(settings))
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
            KESTREL_FIRST_FRAME=str(first),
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
        process = subprocess.Popen([args.binary.resolve()], env=env) if first < count else None
        seen = first
        last = time.monotonic()
        try:
            while process and process.poll() is None:
                if (folder / f"{seen:06}.png").exists():
                    while seen < count and (folder / f"{seen:06}.png").exists():
                        seen += 1
                    last = time.monotonic()
                if time.monotonic() - last > args.stall_timeout:
                    raise SystemExit(
                        f"No progress after {seen} frames. Check scene assets, ports and GPU."
                    )
                time.sleep(0.5)
            if process and process.returncode:
                raise SystemExit(f"Simulator exited with code {process.returncode}")
        finally:
            if process and process.poll() is None:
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
                "-frames:v", str(count),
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

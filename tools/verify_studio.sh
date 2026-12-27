set -eu
mkdir -p screenshots logs
export WGPU_BACKEND=vulkan
export XDG_RUNTIME_DIR="$(mktemp -d)"
python - <<'PY'
import json
from pathlib import Path
c=json.loads(Path("config/box60.json").read_text())
c["camera"]=dict(mode="follow",north_m=100,east_m=-7,height_m=62.5)
Path("logs/check.json").write_text(json.dumps(c))
PY
target/debug/kestrel_headless --config logs/check.json --duration 95
mkdir -p logs/logs/check/Box60
cp logs/box60.csv logs/logs/check/Box60/flight.csv
cp logs/check.json logs/logs/check/Box60/config.json
for page in 11 9 3 10; do
    KESTREL_STUDIO_PAGE=$page target/debug/kestrel-studio logs/check.json &
    pid=$!
    window=$(timeout 20 xdotool search --sync --onlyvisible --name 'KestrelSim Studio' | head -1)
    test -n "$window"
    sleep 2
    import -window "$window" "screenshots/Studio-$page.png"
    kill "$pid" || true
    wait "$pid" || true
done
head -2 logs/box60.csv
export KESTREL_MSAA=1
export KESTREL_SHADOWS=0
python tools/fetch_scene.py --imagery-only --zoom 16 --albedo-px 2048
python tools/native_video.py logs/angles.mp4 --binary target/debug/kestrel-sim --config logs/check.json --replay logs/box60.csv --shot auto --start 48 --fps 1 --speed 8 --seconds 41 --frames logs/angles
cp logs/angles/*.png screenshots/
python tools/native_video.py logs/tracking.mp4 --binary target/debug/kestrel-sim --config logs/check.json --replay logs/box60.csv --shot fixed --start 87 --fps 1 --speed 1 --seconds 1 --frames logs/tracking
cp logs/tracking/000000.png screenshots/Tracking.png

python - <<'PY'
from PIL import Image, ImageStat
from pathlib import Path
for path in Path("screenshots").glob("*.png"):
    with Image.open(path) as im:
        if max(ImageStat.Stat(im.convert("RGB")).stddev)<3:
            raise SystemExit(f"Empty render: {path}")
PY

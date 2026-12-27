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
for page in 9 12; do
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
export KESTREL_MSAA=4
export KESTREL_SHADOWS=1
python tools/fetch_scene.py --imagery-only --zoom 17 --albedo-px 4096
python - <<'PY'
import json
from pathlib import Path
c=json.loads(Path("logs/check.json").read_text())
for label,cloud,rain,km,angle in [
    ('Clear',10,0,30,32),('Sunset',27,0,18,9),('Rain',95,18,3,32)
]:
    c['weather']=dict(cloud_pct=cloud,rain_mm_h=rain,visibility_km=km,sun_elevation_deg=angle)
    Path(f'logs/{label}.json').write_text(json.dumps(c))
PY
for label in Clear Sunset Rain; do
    python tools/native_video.py "logs/$label.mp4" --binary target/debug/kestrel-sim --config "logs/$label.json" --replay logs/box60.csv --shot chase --start 48 --seconds 1 --fps 1 --speed 1 --frames "logs/$label"
    cp "logs/$label/000000.png" "screenshots/$label.png"
done

python - <<'PY'
from PIL import Image, ImageStat
from pathlib import Path
for path in Path("screenshots").glob("*.png"):
    with Image.open(path) as im:
        if max(ImageStat.Stat(im.convert("RGB")).stddev)<3:
            raise SystemExit(f"Empty render: {path}")
PY

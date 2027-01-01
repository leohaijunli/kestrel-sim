set -eu
mkdir -p screenshots logs
export WGPU_BACKEND=vulkan
export XDG_RUNTIME_DIR="$(mktemp -d)"
python - <<'PY'
import json
from pathlib import Path
c=json.loads(Path("config/box60.json").read_text())
c["camera"]=dict(mode="fixed",auto_frame=True,north_m=100,east_m=-7,height_m=62.5)
Path("logs/check.json").write_text(json.dumps(c))
PY
target/debug/kestrel_headless --config logs/check.json --duration 95
mkdir -p logs/logs/check/Box60
cp logs/box60.csv logs/logs/check/Box60/flight.csv
cp logs/check.json logs/logs/check/Box60/config.json
for language in zh en; do
    PX4_BUILD='' QGC_EXECUTABLE='' KESTREL_STUDIO_LANG=$language KESTREL_STUDIO_PAGE=15 target/debug/kestrel-studio logs/check.json &
    pid=$!
    window=$(timeout 20 xdotool search --sync --onlyvisible --name 'KestrelSim Studio' | head -1)
    if [ "$language" = en ]; then
        xdotool windowsize "$window" 960 600
        check_x=645
    else
        xdotool windowsize "$window" 1280 800
        check_x=935
    fi
    sleep 2
    import -window "$window" "screenshots/Panel-PX4-$language.png"
    # Exercise the application menu above a live page, then dismiss it outside.
    xdotool mousemove --window "$window" 306 30
    sleep 0.2
    xdotool click 1
    sleep 0.5
    import -window "$window" "screenshots/Panel-Menu-$language.png"
    xdotool mousemove --window "$window" 805 115
    sleep 0.2
    xdotool click 1
    sleep 0.3
    if [ "$language" = zh ]; then
        # Inspect the two vehicle choices without changing the selected airframe.
        xdotool mousemove --window "$window" 330 400
        sleep 0.2
        xdotool click 1
        sleep 1
        import -window "$window" screenshots/Panel-PX4-vehicles.png
        xdotool mousemove --window "$window" 330 330
        xdotool click 1
        sleep 0.3
    fi
    # With empty paths, Check setup must show a blocking issue before starting any process.
    xdotool mousemove --window "$window" "$check_x" 173
    sleep 0.2
    xdotool click 1
    xdotool mousemove --window "$window" 20 20
    sleep 1
    import -window "$window" "screenshots/Panel-PX4-blocked-$language.png"
    kill "$pid" || true
    wait "$pid" || true
done
for page in {0..14}; do
    KESTREL_STUDIO_PAGE=$page target/debug/kestrel-studio logs/check.json &
    pid=$!
    window=$(timeout 20 xdotool search --sync --onlyvisible --name 'KestrelSim Studio' | head -1)
    test -n "$window"
    sleep 1
    import -window "$window" "screenshots/Panel-$page.png"
    if [ "$page" = 10 ]; then
        # Navigate between existing offline tools without starting an analysis.
        for tab in "380 Loop" "510 Report"; do
            read -r x name <<< "$tab"
            xdotool mousemove --window "$window" "$x" 163
            sleep 0.2
            xdotool click 1
            sleep 0.5
            import -window "$window" "screenshots/Panel-$name.png"
        done
        if cmp -s screenshots/Panel-Loop.png screenshots/Panel-Report.png; then exit 1; fi
    fi
    kill "$pid" || true
    wait "$pid" || true
done
head -2 logs/box60.csv
if [ "${KESTREL_VERIFY_WEATHER:-0}" = 1 ]; then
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
else
    python tools/fetch_scene.py --imagery-only --zoom 16 --albedo-px 2048
fi
export KESTREL_MSAA=1
export KESTREL_SHADOWS=0
python - <<'PY'
import json
from pathlib import Path
p=Path('logs/check.json')
c=json.loads(p.read_text())
c['director']=dict(enabled=True,cuts=[dict(time_s=0,slot=0),dict(time_s=49,slot=1)])
p.write_text(json.dumps(c))
PY
KESTREL_GRID=1 python tools/native_video.py logs/grid.mp4 --binary target/debug/kestrel-sim --config logs/check.json --replay logs/box60.csv --start 48 --fps 1 --speed 1 --seconds 1 --frames logs/grid
cp logs/grid/000000.png screenshots/DirectorZoom.png
python tools/native_video.py logs/program.mp4 --binary target/debug/kestrel-sim --config logs/check.json --replay logs/box60.csv --start 48 --fps 1 --speed 1 --seconds 2 --frames logs/program --clean
cp logs/program/000000.png screenshots/Cut0.png
cp logs/program/000001.png screenshots/Cut1.png
test "$(ffprobe -v error -select_streams v:0 -show_entries stream=nb_frames -of csv=p=0 logs/program.mp4)" = "2"
if cmp -s screenshots/Cut0.png screenshots/Cut1.png; then exit 1; fi
python tools/native_video.py logs/resumed.mp4 --binary target/debug/kestrel-sim --config logs/check.json --replay logs/box60.csv --start 48 --fps 1 --speed 1 --seconds 2 --frames logs/program --clean --resume


python - <<'PY'
from PIL import Image, ImageStat
from pathlib import Path
for path in Path("screenshots").glob("*.png"):
    with Image.open(path) as im:
        if max(ImageStat.Stat(im.convert("RGB")).stddev)<3:
            raise SystemExit(f"Empty render: {path}")
PY

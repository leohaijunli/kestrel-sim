set -eu
mkdir -p screenshots
target/debug/kestrel-studio config/box60.json &
pid=$!
trap 'kill "$pid" 2>/dev/null || true' EXIT
window=$(timeout 30 xdotool search --sync --onlyvisible --name 'KestrelSim Studio' | head -1)
test -n "$window"
sleep 2
import -window "$window" screenshots/Studio.png

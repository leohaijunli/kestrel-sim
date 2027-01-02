# 04 · KestrelSim Studio

Studio is the desktop interface for editing projects, monitoring logs and comparing results. These commands open the same native application. Install the desktop build or build Studio and the simulator first.

```sh
cargo build --release --locked -p kestrel-studio -p kestrel-sim --bins
python tools/kestrel.py config-gui config/box60.json
python tools/kestrel.py monitor logs/kestrel_sim.csv --live
```

## Project files and aircraft

Use **File → Open project** or drop a JSON file. Ctrl+S saves the validated draft. A change on disk blocks saving. Use **Preview & export JSON** to copy or export the draft to a new file before choosing **Reload from disk**. Export keeps the current project open and does not copy external assets.

In **Overview**, select an aircraft to duplicate or remove. **Add F450** creates a fresh aircraft. Each project supports 1 to 16 aircraft. Rail and powered projects require one. Copies use distinct system IDs and network ports but retain their initial positions. Check for overlap and verify port assignments before launching.

Use **Simulation → Local environment** to check the installation. Source builds also offer setup for the virtual environment, terrain and build. This requires network access.

## Data analysis

**View → CSV monitor** accepts an individual CSV file. Use the selector to switch aircraft, and select channels for two time plots. Auto-refresh checks for newly completed rows every second while the monitor is visible. Track and summary statistics are calculated per aircraft. Curves use a bounded history for long recordings.

Use **Logs & replay → Open-loop comparison** for a quadrotor ULog or **Flight report** for a logged run with simulator truth. **View charts** opens the native viewer. Log and model or truth and EKF channels share a scale. Hover to inspect the nearest plotted sample. Use the wheel to zoom around the pointer, drag horizontally to pan and right-click to reset. Both charts use the same time range in seconds. The difference is orange minus blue.

## Older entry points

`tools/config_gui.py` and `monitor/monitor_gui.py` launch Studio. HTTP flags are obsolete. The editor flag `--check` validates without opening a window. Explicit `--out` or `--no-open` on the monitor script writes an offline report without launching a browser. The main Studio workflows do not need a browser or local HTTP service.

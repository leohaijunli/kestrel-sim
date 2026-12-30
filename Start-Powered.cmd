@echo off
setlocal
cd /d "%~dp0"
if not defined FLIGHT_SIM_PYTHON set "FLIGHT_SIM_PYTHON=python"
if exist ".venv\Scripts\python.exe" set "FLIGHT_SIM_PYTHON=%CD%\.venv\Scripts\python.exe"
"%FLIGHT_SIM_PYTHON%" -c "import jsbsim" || exit /b 1
cargo build --release --locked -p kestrel-studio -p kestrel-sim --bin kestrel-studio --bin kestrel-sim || exit /b 1
if not defined CARGO_TARGET_DIR set "CARGO_TARGET_DIR=target"
set "KESTREL_STUDIO_PAGE=14"
set "KESTREL_STUDIO_AUTOSTART=0"
"%CARGO_TARGET_DIR%\release\kestrel-studio.exe" config\powered.json
exit /b %errorlevel%

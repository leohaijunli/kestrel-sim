@echo off
setlocal
cd /d "%~dp0"
set "PY=python"
if exist ".venv\Scripts\python.exe" set "PY=.venv\Scripts\python.exe"
"%PY%" -c "import jsbsim" || exit /b 1
cargo build --locked --release --bin kestrel-sim || exit /b 1
if not defined CARGO_TARGET_DIR set "CARGO_TARGET_DIR=target"
echo Press SPACE after the field loads. J auto, K overview, B nose, G side, I exit, H chase, U wing, O recovery.
"%PY%" python\rail.py --viewer "%CARGO_TARGET_DIR%\release\kestrel-sim.exe"
exit /b %errorlevel%

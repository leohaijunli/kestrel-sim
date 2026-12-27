@echo off
setlocal EnableExtensions DisableDelayedExpansion
pushd "%~dp0" || exit /b 1
title KestrelSim - Windows Launcher
if not exist "crates\studio\Cargo.toml" goto :wrongdir
set "CONFIG=%CD%\config\box60.json"
set "AUTO=1"
if /i "%~1"=="gui" set "AUTO=0"
if /i "%~1"=="gui" set "CONFIG=%CD%\config\kestrel_sim.json"
if not "%~1"=="" if /i not "%~1"=="gui" set "CONFIG=%~f1"
if not exist "%CONFIG%" goto :badconfig
set "PATH=%USERPROFILE%\.cargo\bin;%PATH%"
set "CARGO_TARGET_DIR=%CD%\target"
set "CARGO_BUILD_TARGET=x86_64-pc-windows-msvc"
set "BIN=%CARGO_TARGET_DIR%\%CARGO_BUILD_TARGET%\release"
set "FLIGHT_SIM_PYTHON=%CD%\.venv\Scripts\python.exe"
set "PYTHONUTF8=1"
set "PYTHONHOME="
set "PYTHONPATH="
set "KESTREL_FRAMES="
set "KESTREL_STOP_TICK="
set "KESTREL_REPLAY_CACHE="
set "KESTREL_STUDIO_PIPE="
set "KESTREL_SIM_CONFIG=%CONFIG%"
set "KESTREL_STUDIO_AUTOSTART=%AUTO%"
echo [1/5] Checking Windows build tools...
cargo --version || goto :rust
rustc --version || goto :rust
if exist "%FLIGHT_SIM_PYTHON%" goto :packages
echo Creating local Python environment...
py -3.12 -m venv .venv 2>nul && goto :packages
py -3.11 -m venv .venv 2>nul && goto :packages
python -m venv .venv || goto :python
:packages
echo [2/5] Checking JSBSim and terrain packages...
"%FLIGHT_SIM_PYTHON%" -c "import sys,struct; sys.exit(0 if sys.version_info >= (3,10) and struct.calcsize('P') == 8 else 1)" || goto :python
"%FLIGHT_SIM_PYTHON%" -c "import jsbsim,numpy,rasterio,PIL,importlib.metadata as m; assert m.version('jsbsim')=='1.3.3'" >nul 2>&1 && goto :map
"%FLIGHT_SIM_PYTHON%" -m pip install --only-binary=:all: jsbsim==1.3.3 numpy pillow rasterio || goto :python
:map
echo [3/5] Checking local terrain imagery...
if not exist "assets\terrain\terrain_meta.json" goto :wrongdir
if exist "assets\terrain\terrain_albedo.png" goto :build
echo Downloading imagery. Cached tiles will be reused on retry.
"%FLIGHT_SIM_PYTHON%" tools\fetch_scene.py --imagery-only --zoom 18 --albedo-px 7570 || goto :failed
:build
echo [4/5] Building Studio and simulator. The first build may take a while.
cargo build --locked --release --target x86_64-pc-windows-msvc -p kestrel-sim -p kestrel-studio --bins || goto :rust
if not exist "%BIN%\kestrel-studio.exe" goto :failed
if not exist "%BIN%\kestrel-sim.exe" goto :failed
if not exist logs mkdir logs
echo [5/5] Opening KestrelSim...
echo Config: "%CONFIG%"
if "%AUTO%"=="0" goto :studio
findstr /L /C:"KESTREL_STUDIO_AUTOSTART" "crates\studio\src\main.rs" >nul && goto :studio
echo Older Studio detected. Separate 3D window: use Esc to close before restarting.
start "KestrelSim 3D" "%BIN%\kestrel-sim.exe" || goto :failed
:studio
"%BIN%\kestrel-studio.exe" "%CONFIG%" || goto :failed
popd
exit /b 0
:wrongdir
echo Place this CMD in the extracted kestrel-sim folder next to Cargo.toml.
goto :failed
:badconfig
echo Missing configuration: "%CONFIG%"
goto :failed
:python
echo Install Python 3.12 x64 with the Python Launcher and check pip connectivity.
goto :failed
:rust
echo Check Rust stable MSVC x64, Visual Studio 2022 C++ Build Tools and Windows SDK.
:failed
echo Launch failed. Check the first error above.
popd
pause
exit /b 1

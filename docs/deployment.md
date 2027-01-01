# KestrelSim 发布包与部署说明 · v0.9.4

本页说明如何在**无 KestrelSim 源码和 Rust 工具链**的环境中安装、换目录运行、升级预编译包并保留用户配置。

## 目录划分

预编译包将**只读程序资源**与**用户可写数据**彻底分离：

| 目录 / 环境变量 | 作用 | 默认位置 |
|---|---|---|
| `KESTREL_HOME` | 只读安装根目录（含 `bin/`、`lib/`、`config/`、`python/`、`tools/`、`assets/`） | 自动按可执行文件目录向上探测 |
| `KESTREL_USER_DIR` | 用户可写配置、日志、地景缓存根目录 | Linux: `~/.local/share/kestrel-sim`<br>Windows: `%LOCALAPPDATA%\KestrelSim` |
| `KESTREL_LOG_DIR` | 运行日志与飞行归档目录 | `$KESTREL_USER_DIR/logs` |
| `KESTREL_CACHE_DIR` | 地景瓦片与扇区缓存目录 | `$KESTREL_USER_DIR/cache` |
| `KESTREL_ASSETS_DIR` | 可选覆写 `assets/` 目录 | `$KESTREL_HOME/assets` |

运行期查找顺序：`KESTREL_HOME` → 当前可执行文件目录及其上级目录 → 当前工作目录 →（仅源码开发树兜底）编译期 `CARGO_MANIFEST_DIR`。换目录运行不依赖原编译路径。

## Linux 安装与升级

```bash
# 1. 解压并校验清单与 SHA-256
tar -xzf kestrel-sim-0.9.4-linux-headless.tar.gz
cd kestrel-sim-0.9.4-linux-headless
sha256sum -c SHA256SUMS.txt

# 2. 安装到目标目录（首次安装会初始化用户配置模板，升级安装保留已有配置与日志）
./install.sh "$HOME/.local/opt/kestrel-sim"

# 3. 准备 Python 依赖（固定 jsbsim==1.3.3 等版本）
python3 -m venv "$HOME/.local/share/kestrel-sim/.venv"
"$HOME/.local/share/kestrel-sim/.venv/bin/pip" install -r "$HOME/.local/opt/kestrel-sim/python/requirements-fw-sitl.txt"

# 4. 在任意目录运行（无需进入安装目录，也无需源码/Cargo）
cd /tmp
"$HOME/.local/opt/kestrel-sim/kestrel" doctor x500 --px4 "$PX4_BUILD"
"$HOME/.local/opt/kestrel-sim/kestrel" doctor kestrel-e --px4 "$PX4_BUILD"
```

Linux 桌面包（`linux-desktop`）额外包含 `bin/kestrel-studio`、`bin/kestrel-sim`、`assets/` 和启动脚本 `kestrel-studio.sh`。

## Windows + WSL2 安装与升级

```powershell
# 1. 解压便携包并校验
Expand-Archive kestrel-sim-0.9.4-windows-portable.zip -DestinationPath .\kestrel-portable
python .\kestrel-portable\kestrel-sim-0.9.4-windows-portable\tools\package_release.py --verify .\kestrel-portable\kestrel-sim-0.9.4-windows-portable

# 2. 安装或原地升级（保留 %LOCALAPPDATA%\KestrelSim\config 与 logs）
powershell -ExecutionPolicy Bypass -File .\kestrel-portable\kestrel-sim-0.9.4-windows-portable\install.ps1

# 3. 启动 Windows Studio 便携版，或通过 WSL2 入口执行 Linux 侧 PX4 SITL
.\Start-KestrelSim-Portable.cmd
.\Start-WSL-SITL.cmd doctor x500 --px4 /path/to/PX4-Autopilot/build/px4_sitl_default
```

`Start-WSL-SITL.cmd` 会通过 `wsl.exe` 把包内 `wsl/kestrel-sim-<版本>-linux-headless.tar.gz` 安装到 WSL 的 `~/.local/opt/kestrel-sim`（可用 `KESTREL_WSL_HOME` 指定其他前缀，可通过 Windows 环境变量设置并经由 `WSLENV` 传入 WSL，也可在 WSL 内设置）。版本或内嵌运行时校验值变化时自动执行包内 `install.sh` 升级并保留 `~/.local/share/kestrel-sim`（或 `KESTREL_USER_DIR`）下的用户配置与日志。可用 `set KESTREL_WSL_DISTRO=Ubuntu-24.04` 指定 WSL 发行版；`KESTREL_USER_DIR`、`KESTREL_LOG_DIR`、`KESTREL_WSL_TARBALL` 同样会经 `WSLENV` 转发。

双击时默认执行 `quickstart --check`，不会启动飞行。命令行使用 `quickstart --external-qgc` 接入已有地面站，使用 `quickstart --headless` 自动执行模拟任务。WSL 内使用 Linux 路径，可传递 `PX4_BUILD` 和 `QGC_EXECUTABLE`。Studio 顶栏可切换中英文。

- 高频 250 Hz 锁步通信留在 WSL2 内部执行；Windows 侧可独立运行 Studio、QGroundControl 与原生 Bevy 回放。
- `kestrel-sim-<版本>-windows-portable.zip` 内同时包含 Windows 可执行文件、`install.ps1` 与嵌入式 Linux 无界面运行时，不依赖源码或 Rust 工具链。
- 可选高分辨率地景影像不包含在安装包内，按需执行 `python tools/fetch_scene.py --imagery-only --zoom 18 --albedo-px 7570`。

## 从源码构建发布包

```bash
# Linux 无界面包
cargo build --locked --release --no-default-features -p kestrel-sim --bin kestrel_headless
cargo build --locked --release -p kestrel-wing-hil
python tools/package_release.py --kind linux-headless --version 0.9.4 --target-dir target/release --out dist

# Linux 桌面包（需额外编译 kestrel-studio 与 kestrel-sim）
python tools/package_release.py --kind linux-desktop --version 0.9.4 --target-dir target/release --out dist

# Windows 便携包（必须先有同版本的 Linux 无界面压缩包，Windows 包会将其内嵌为 WSL2 运行时）
python tools/package_release.py --kind windows-portable --version 0.9.4 --target-dir target/release --out dist --wsl-tarball dist/kestrel-sim-0.9.4-linux-headless.tar.gz
```

在 Linux/macOS 上交叉准备 Windows 包时同样使用 `--wsl-tarball` 指向 `kestrel-sim-<版本>-linux-headless.tar.gz`；缺少该参数或版本文件名不一致时脚本会直接报错。Windows 包内嵌 `wsl/kestrel-sim-<版本>-linux-headless.tar.gz` 与 `wsl/run.sh`，`install.ps1` 会把 `wsl/` 一并复制到安装目录，升级时替换内嵌运行时但保留用户目录。

同版本重新打包时选择新的 `--out` 目录，保留已有产物。Windows 打包前会检查 Linux 运行时中的脚本、配置等文件是否与当前源码一致。请从同一提交构建两个平台的产物。

GitHub Actions 工作流 [`.github/workflows/release.yml`](../.github/workflows/release.yml) 在推送 `v*` 标签或手动触发时自动构建并校验上述三类发布包。

//! Runtime path resolution separating read-only install resources from
//! user-writable configs, logs, and terrain caches.
//!
//! Lookup order for the install root (`install_root()`):
//! 1. `KESTREL_HOME` environment variable (if set and valid directory).
//! 2. Directory of the running executable (`current_exe()`), or its ancestors
//!    up to 4 levels (supports `bin/kestrel-sim`, `target/release/kestrel-sim`,
//!    `target/x86_64-.../release/kestrel-sim`, and flat portable archives).
//! 3. Current working directory (`current_dir()`).
//! 4. Optional compile-time `CARGO_MANIFEST_DIR` fallback (dev tree only,
//!    never required when running a relocated prebuilt release package).
//!
//! A directory qualifies as an install root when it contains `config/` or
//! `assets/` or `python/` or `tools/` (preferring one that has both `config/`
//! and either `assets/` or `python/`).

use std::env;
use std::path::{Path, PathBuf};

/// Return true if `dir` looks like a KestrelSim install or source root.
fn is_install_root(dir: &Path) -> bool {
    let has_config = dir.join("config").is_dir();
    let has_assets = dir.join("assets").is_dir();
    let has_python = dir.join("python").is_dir();
    let has_tools = dir.join("tools").is_dir();
    (has_config && (has_assets || has_python || has_tools))
        || (has_python && has_tools)
        || (has_assets && has_config)
}

/// Resolve the KestrelSim install root using runtime discovery first.
pub fn install_root_with_fallback(dev_fallback: Option<&Path>) -> PathBuf {
    if let Some(p) = env::var_os("KESTREL_HOME") {
        let pb = PathBuf::from(p);
        if pb.is_dir() {
            return pb;
        }
    }
    if let Ok(exe) = env::current_exe() {
        let mut cur = exe.parent();
        for _ in 0..5 {
            let Some(dir) = cur else { break };
            if is_install_root(dir) {
                return dir.to_path_buf();
            }
            cur = dir.parent();
        }
    }
    if let Ok(cwd) = env::current_dir() {
        if is_install_root(&cwd) {
            return cwd;
        }
    }
    if let Some(fb) = dev_fallback {
        if fb.is_dir() {
            return fb.to_path_buf();
        }
    }
    env::current_dir().unwrap_or_else(|_| PathBuf::from("."))
}

/// Resolve a file or directory relative to the install root (checking
/// `KESTREL_ASSETS_DIR` first when resolving under `assets/`).
pub fn resolve_install_path(rel: impl AsRef<Path>, dev_fallback: Option<&Path>) -> PathBuf {
    let rel = rel.as_ref();
    if rel.is_absolute() {
        return rel.to_path_buf();
    }
    if let Ok(stripped) = rel.strip_prefix("assets") {
        if let Some(assets_env) = env::var_os("KESTREL_ASSETS_DIR") {
            let candidate = PathBuf::from(assets_env).join(stripped);
            if candidate.exists() {
                return candidate;
            }
        }
    }
    install_root_with_fallback(dev_fallback).join(rel)
}

/// Resolve the `assets/` directory (`KESTREL_ASSETS_DIR` -> `<install_root>/assets`).
pub fn assets_dir(dev_fallback: Option<&Path>) -> PathBuf {
    if let Some(p) = env::var_os("KESTREL_ASSETS_DIR") {
        let pb = PathBuf::from(p);
        if pb.is_dir() {
            return pb;
        }
    }
    install_root_with_fallback(dev_fallback).join("assets")
}

/// Resolve the user-writable data directory for configs, logs, and caches.
///
/// Order:
/// 1. `KESTREL_USER_DIR` (explicit override; enables portable & upgrade tests).
/// 2. Platform standard directory (`%LOCALAPPDATA%/KestrelSim` on Windows,
///    `$XDG_DATA_HOME/kestrel-sim` or `$HOME/.local/share/kestrel-sim` on Unix).
/// 3. Fallback `<install_root>/user-data`.
pub fn user_data_dir(dev_fallback: Option<&Path>) -> PathBuf {
    if let Some(p) = env::var_os("KESTREL_USER_DIR") {
        let pb = PathBuf::from(p);
        if !pb.as_os_str().is_empty() {
            return pb;
        }
    }
    if cfg!(windows) {
        if let Some(base) = env::var_os("LOCALAPPDATA").or_else(|| env::var_os("APPDATA")) {
            return PathBuf::from(base).join("KestrelSim");
        }
    } else {
        if let Some(xdg) = env::var_os("XDG_DATA_HOME") {
            if !xdg.is_empty() {
                return PathBuf::from(xdg).join("kestrel-sim");
            }
        }
        if let Some(home) = env::var_os("HOME") {
            return PathBuf::from(home).join(".local/share/kestrel-sim");
        }
    }
    install_root_with_fallback(dev_fallback).join("user-data")
}

/// Resolve the user-writable logs directory (`KESTREL_LOG_DIR` -> `<user_data_dir>/logs`
/// when running outside a dev tree, or `<install_root>/logs` when `KESTREL_LOG_DIR` is unset
/// inside a writable source checkout).
pub fn logs_dir(dev_fallback: Option<&Path>) -> PathBuf {
    if let Some(p) = env::var_os("KESTREL_LOG_DIR") {
        let pb = PathBuf::from(p);
        if !pb.as_os_str().is_empty() {
            return pb;
        }
    }
    if env::var_os("KESTREL_USER_DIR").is_some() {
        return user_data_dir(dev_fallback).join("logs");
    }
    let root = install_root_with_fallback(dev_fallback);
    if root.join("Cargo.toml").is_file() {
        root.join("logs")
    } else {
        user_data_dir(dev_fallback).join("logs")
    }
}

/// Resolve the writable terrain/imagery cache directory (`KESTREL_CACHE_DIR` ->
/// `<user_data_dir>/cache` when installed, or `<install_root>/assets/_cache` in dev tree).
pub fn cache_dir(dev_fallback: Option<&Path>) -> PathBuf {
    if let Some(p) = env::var_os("KESTREL_CACHE_DIR") {
        let pb = PathBuf::from(p);
        if !pb.as_os_str().is_empty() {
            return pb;
        }
    }
    if env::var_os("KESTREL_USER_DIR").is_some() {
        return user_data_dir(dev_fallback).join("cache");
    }
    let root = install_root_with_fallback(dev_fallback);
    if root.join("Cargo.toml").is_file() {
        root.join("assets/_cache")
    } else {
        user_data_dir(dev_fallback).join("cache")
    }
}

/// Resolve a config file path: absolute/cwd-existing -> user configs dir -> install root.
pub fn resolve_config_path(candidate: &Path, dev_fallback: Option<&Path>) -> PathBuf {
    if candidate.is_absolute() || candidate.exists() {
        return candidate.to_path_buf();
    }
    let user_candidate = user_data_dir(dev_fallback).join(candidate);
    if user_candidate.exists() {
        return user_candidate;
    }
    let install_candidate = install_root_with_fallback(dev_fallback).join(candidate);
    if install_candidate.exists() {
        return install_candidate;
    }
    install_candidate
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;
    use std::sync::Mutex;

    static ENV_LOCK: Mutex<()> = Mutex::new(());

    #[test]
    fn install_root_prefers_kestrel_home_and_separates_user_dir() {
        let _guard = ENV_LOCK.lock().unwrap();
        let tmp = std::env::temp_dir().join(format!("kestrel_paths_test_{}", std::process::id()));
        let _ = fs::remove_dir_all(&tmp);
        let install = tmp.join("install");
        let user = tmp.join("user");
        fs::create_dir_all(install.join("config")).unwrap();
        fs::create_dir_all(install.join("python")).unwrap();
        fs::write(install.join("config/kestrel_sim.json"), "{}").unwrap();

        let prev_home = env::var_os("KESTREL_HOME");
        let prev_user = env::var_os("KESTREL_USER_DIR");
        let prev_logs = env::var_os("KESTREL_LOG_DIR");
        env::set_var("KESTREL_HOME", &install);
        env::set_var("KESTREL_USER_DIR", &user);
        env::remove_var("KESTREL_LOG_DIR");

        assert_eq!(install_root_with_fallback(None), install);
        assert_eq!(user_data_dir(None), user);
        assert_eq!(logs_dir(None), user.join("logs"));
        assert_eq!(cache_dir(None), user.join("cache"));
        assert_eq!(
            resolve_config_path(Path::new("config/kestrel_sim.json"), None),
            install.join("config/kestrel_sim.json")
        );

        // User config overrides install config when present
        fs::create_dir_all(user.join("config")).unwrap();
        fs::write(user.join("config/kestrel_sim.json"), r#"{"override":true}"#).unwrap();
        assert_eq!(
            resolve_config_path(Path::new("config/kestrel_sim.json"), None),
            user.join("config/kestrel_sim.json")
        );

        match prev_home {
            Some(v) => env::set_var("KESTREL_HOME", v),
            None => env::remove_var("KESTREL_HOME"),
        }
        match prev_user {
            Some(v) => env::set_var("KESTREL_USER_DIR", v),
            None => env::remove_var("KESTREL_USER_DIR"),
        }
        match prev_logs {
            Some(v) => env::set_var("KESTREL_LOG_DIR", v),
            None => env::remove_var("KESTREL_LOG_DIR"),
        }
        let _ = fs::remove_dir_all(&tmp);
    }
}

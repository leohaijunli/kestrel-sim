//! Localize presentation only. Project keys, telemetry and user text stay unchanged.
use std::{
    env, fs, io,
    path::PathBuf,
    sync::atomic::{AtomicBool, Ordering},
};

static ENGLISH: AtomicBool = AtomicBool::new(false);

fn preference() -> PathBuf {
    kestrel_config::paths::user_data_dir(None).join("studio-language.txt")
}

pub fn init() {
    let lang = env::var("KESTREL_STUDIO_LANG")
        .ok()
        .or_else(|| fs::read_to_string(preference()).ok())
        .unwrap_or_default();
    ENGLISH.store(lang.trim().eq_ignore_ascii_case("en"), Ordering::Relaxed);
}

pub fn english() -> bool {
    ENGLISH.load(Ordering::Relaxed)
}

pub fn toggle() -> io::Result<()> {
    ENGLISH.fetch_xor(true, Ordering::Relaxed);
    let file = preference();
    fs::create_dir_all(file.parent().unwrap())?;
    fs::write(file, tr("zh", "en"))
}

pub fn tr(zh: &'static str, en: &'static str) -> &'static str {
    if english() {
        en
    } else {
        zh
    }
}

// Check placeholders in both languages at compile time.
macro_rules! tr_format {
    ($zh:tt, $en:tt $(, $arg:expr)* $(,)?) => {
        if crate::i18n::english() {
            format!($en $(, $arg)*)
        } else {
            format!($zh $(, $arg)*)
        }
    };
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[ignore = "changes the process-wide UI language, run serially"]
    fn labels_and_values_follow_the_same_language() {
        let saved = ENGLISH.swap(true, Ordering::Relaxed);
        let en = (tr("a", "b"), tr_format!("a {}", "b {}", 3));
        ENGLISH.store(false, Ordering::Relaxed);
        let zh = (tr("a", "b"), tr_format!("a {}", "b {}", 3));
        ENGLISH.store(saved, Ordering::Relaxed);
        assert_eq!(en, ("b", "b 3".into()));
        assert_eq!(zh, ("a", "a 3".into()));
    }
}

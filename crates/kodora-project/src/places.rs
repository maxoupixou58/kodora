//! Where Kodora keeps things on this computer: its settings, and the folder
//! where new projects go.

use std::path::PathBuf;

/// Folder of Kodora's settings: `%APPDATA%\kodora` on Windows,
/// `$XDG_CONFIG_HOME/kodora` or `~/.config/kodora` elsewhere. `None` when
/// the system does not say where.
pub fn config_dir() -> Option<PathBuf> {
    let base = if cfg!(windows) {
        env_dir("APPDATA")?
    } else {
        env_dir("XDG_CONFIG_HOME").or_else(|| Some(home_dir()?.join(".config")))?
    };
    Some(base.join("kodora"))
}

/// Where new projects go by default: `Kodora` in the user's Documents
/// folder.
pub fn default_projects_dir() -> PathBuf {
    documents_dir()
        .or_else(home_dir)
        .unwrap_or_else(|| PathBuf::from("."))
        .join("Kodora")
}

/// The user's home folder.
pub fn home_dir() -> Option<PathBuf> {
    env_dir(if cfg!(windows) { "USERPROFILE" } else { "HOME" })
}

/// An environment variable holding a folder, if it is set.
fn env_dir(name: &str) -> Option<PathBuf> {
    std::env::var_os(name)
        .filter(|value| !value.is_empty())
        .map(PathBuf::from)
}

/// The user's Documents folder. On Windows, it is asked to Windows, since
/// it may have been moved (by OneDrive, for example).
#[cfg(windows)]
fn documents_dir() -> Option<PathBuf> {
    windows::documents_dir()
}

/// The user's Documents folder: `XDG_DOCUMENTS_DIR` from
/// `~/.config/user-dirs.dirs` (its name depends on the language of the
/// desktop), else `~/Documents` if it exists.
#[cfg(not(windows))]
fn documents_dir() -> Option<PathBuf> {
    let home = home_dir()?;
    let from_settings = std::fs::read_to_string(home.join(".config/user-dirs.dirs"))
        .ok()
        .and_then(|text| documents_from_user_dirs(&text, &home));
    from_settings.or_else(|| Some(home.join("Documents")).filter(|dir| dir.is_dir()))
}

/// Reads `XDG_DOCUMENTS_DIR="$HOME/Documents"` in the text of
/// `user-dirs.dirs`.
#[cfg(not(windows))]
fn documents_from_user_dirs(text: &str, home: &std::path::Path) -> Option<PathBuf> {
    let value = text
        .lines()
        .find_map(|line| line.trim().strip_prefix("XDG_DOCUMENTS_DIR="))?
        .trim()
        .trim_matches('"');
    let dir = match value.strip_prefix("$HOME") {
        Some(rest) => home.join(rest.trim_start_matches('/')),
        None => PathBuf::from(value),
    };
    // The desktop sets it to the home folder when there is no Documents.
    (dir.is_absolute() && dir != home).then_some(dir)
}

// Talking to Windows needs `unsafe` calls; each one says why it is sound.
#[cfg(windows)]
#[allow(unsafe_code)]
mod windows {
    use std::ffi::OsString;
    use std::os::windows::ffi::OsStringExt;
    use std::path::PathBuf;

    use windows_sys::Win32::System::Com::CoTaskMemFree;
    use windows_sys::Win32::UI::Shell::{FOLDERID_Documents, SHGetKnownFolderPath};

    pub fn documents_dir() -> Option<PathBuf> {
        let mut path: *mut u16 = std::ptr::null_mut();
        // SAFETY: the folder id is a valid GUID, no flags or token are
        // given, and `path` receives a string allocated by Windows.
        let result = unsafe {
            SHGetKnownFolderPath(&FOLDERID_Documents, 0, std::ptr::null_mut(), &mut path)
        };
        let found = if result == 0 && !path.is_null() {
            // SAFETY: Windows gives a string ending with a 0: count its
            // length, then copy it.
            let text = unsafe {
                let length = (0..).take_while(|&i| *path.add(i) != 0).count();
                std::slice::from_raw_parts(path, length)
            };
            Some(PathBuf::from(OsString::from_wide(text)))
        } else {
            None
        };
        // SAFETY: the string must be freed by the caller, even on failure;
        // freeing null does nothing.
        unsafe { CoTaskMemFree(path.cast()) };
        found
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn new_projects_go_in_a_kodora_folder() {
        assert!(default_projects_dir().ends_with("Kodora"));
    }

    #[cfg(not(windows))]
    #[test]
    fn the_documents_folder_follows_the_desktop_settings() {
        let home = std::path::Path::new("/home/ada");
        let text = "# written by xdg-user-dirs-update\nXDG_DESKTOP_DIR=\"$HOME/Bureau\"\n\
                    XDG_DOCUMENTS_DIR=\"$HOME/Documents de Ada\"\n";
        assert_eq!(
            documents_from_user_dirs(text, home),
            Some(PathBuf::from("/home/ada/Documents de Ada"))
        );
        let absolute = "XDG_DOCUMENTS_DIR=\"/data/docs\"\n";
        assert_eq!(
            documents_from_user_dirs(absolute, home),
            Some(PathBuf::from("/data/docs"))
        );
        assert_eq!(
            documents_from_user_dirs("XDG_DOCUMENTS_DIR=\"$HOME/\"", home),
            None
        );
        assert_eq!(documents_from_user_dirs("", home), None);
    }
}

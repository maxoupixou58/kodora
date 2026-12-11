//! The Python interpreter where Kodora is installed.
//!
//! The `kodora` package tells it to `kd` and the app in [`PYTHON_ENV`]
//! (see `python/kodora/_cli.py`): the app runs `kd run` with it, `kd run`
//! gives it to `uv sync` so that projects use it too, and the window checks
//! the syntax of Python files with it.

use std::path::PathBuf;

/// Where the `kodora` package tells which Python it runs on.
pub const PYTHON_ENV: &str = "KODORA_PYTHON";

/// The Python where Kodora is installed, as the `kodora` package tells it:
/// always known, except when `kd` was built from source and runs directly.
pub fn installed_python() -> Option<PathBuf> {
    std::env::var_os(PYTHON_ENV)
        .filter(|value| !value.is_empty())
        .map(PathBuf::from)
        .map(console_python)
}

/// The `python.exe` next to `pythonw.exe`, if `python` is the latter.
///
/// `pythonw.exe` (which runs the app without a console) prints nowhere, so
/// the programs Kodora starts run with `python.exe`; their console window is
/// hidden (see [`crate::children`]).
pub fn console_python(python: PathBuf) -> PathBuf {
    let windowless = python
        .file_name()
        .is_some_and(|name| name.eq_ignore_ascii_case("pythonw.exe"));
    let console = python.with_file_name("python.exe");
    if windowless && console.is_file() {
        console
    } else {
        python
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn programs_get_a_python_that_prints() {
        let tmp = tempfile::tempdir().unwrap();
        let pythonw = tmp.path().join("pythonw.exe");
        let python = tmp.path().join("python.exe");
        std::fs::write(&pythonw, "").unwrap();
        assert_eq!(console_python(pythonw.clone()), pythonw);
        std::fs::write(&python, "").unwrap();
        assert_eq!(console_python(pythonw), python);
        let linux = PathBuf::from("/usr/bin/python3");
        assert_eq!(console_python(linux.clone()), linux);
    }
}

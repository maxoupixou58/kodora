//! `kd app` (and `kodora-app`, its shortcut without a terminal): the
//! Kodora app, to create, open and run robot projects without typing
//! commands. See [`kodora_view::run_app`].

use std::ffi::OsString;
use std::path::{Path, PathBuf};
use std::time::Duration;

use kodora_project::config::FILE_NAME;
use kodora_project::python::{console_python, installed_python};
use kodora_view::{AppOptions, Automation, Launcher, Tab, ViewError};

use crate::error::CliError;
use crate::interrupt::Interrupts;
use crate::view::window_failed;

/// Options of `kd app`.
#[derive(Debug, Default)]
pub struct AppArgs {
    /// Open this project instead of the home screen.
    pub path: Option<PathBuf>,
    /// Start its robot at once (tests).
    pub start: bool,
    /// Run the nodes with this Python, given to `kd run` (tests).
    pub python: Option<PathBuf>,
    pub tab: Option<String>,
    /// Open the panel of this node (screenshots).
    pub node: Option<String>,
    /// Show the robot in 3D (screenshots).
    pub three_d: bool,
    /// Open this file in the Code tab: `PATH` or `PATH:LINE`, relative to
    /// the project (tests and screenshots).
    pub file: Option<String>,
    pub exit_after: Option<Duration>,
    pub screenshot: Option<PathBuf>,
    /// Show errors in a dialog box too.
    pub error_dialog: bool,
}

pub fn run(args: AppArgs) -> Result<i32, CliError> {
    let error_dialog = args.error_dialog;
    let result = open(args);
    // Started without a terminal (`kodora-app`, the Start menu shortcut),
    // an error would be seen nowhere: show it in a dialog box too.
    if let Err(err) = &result
        && error_dialog
    {
        kodora_view::show_error(&err.to_string());
    }
    result
}

fn open(args: AppArgs) -> Result<i32, CliError> {
    let project = args.path.as_deref().map(project_folder).transpose()?;
    let file = match (&project, &args.file) {
        (Some(root), Some(file)) => Some(file_and_line(root, file)),
        _ => None,
    };
    let mut run_args = Vec::new();
    if let Some(python) = args.python {
        run_args.push(OsString::from("--python"));
        run_args.push(python.into_os_string());
    }
    // Ctrl+C in the terminal that started the app closes it (the robot
    // stops first).
    let interrupts = Interrupts::watch()?;
    let options = AppOptions {
        project,
        start: args.start,
        tab: args.tab.as_deref().and_then(Tab::from_name),
        node: args.node,
        three_d: args.three_d,
        file,
        launcher: Launcher {
            python: kodora_python(),
            run_args,
        },
        automation: Automation {
            exit_after: args.exit_after,
            screenshot: args.screenshot,
        },
        interrupted: Some(Box::new(move || interrupts.count() > 0)),
    };
    match kodora_view::run_app(options) {
        Ok(()) => Ok(0),
        Err(ViewError::Connect(err)) => Err(err.into()),
        Err(ViewError::Window(reason)) => Err(window_failed(&reason)),
    }
}

/// The project folder of `path` (the folder, or its robot.yaml).
fn project_folder(path: &Path) -> Result<PathBuf, CliError> {
    let folder = if path.is_file() {
        path.parent().unwrap_or(Path::new("."))
    } else {
        path
    };
    let folder = std::path::absolute(folder).unwrap_or_else(|_| folder.to_path_buf());
    if folder.join(FILE_NAME).is_file() {
        Ok(folder)
    } else {
        Err(CliError::new(
            "KD0501",
            format!("no `{FILE_NAME}` in {}", folder.display()),
        )
        .with_fix("give the folder of a robot project, or run `kd app` alone to create one"))
    }
}

/// `PATH` or `PATH:LINE`, relative to the project in `root` (a drive
/// letter, `C:\…`, is not a line).
fn file_and_line(root: &Path, text: &str) -> (PathBuf, Option<usize>) {
    let (path, line) = match text.rsplit_once(':') {
        Some((path, line)) if !line.is_empty() && line.chars().all(|c| c.is_ascii_digit()) => {
            (path, line.parse().ok())
        }
        _ => (text, None),
    };
    (root.join(path), line)
}

/// The Python interpreter where Kodora is installed.
fn kodora_python() -> PathBuf {
    installed_python().unwrap_or_else(|| {
        let python = std::env::current_exe().unwrap_or_else(|_| PathBuf::from("python"));
        console_python(python)
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_project_must_have_a_robot_yaml() {
        let tmp = tempfile::tempdir().unwrap();
        assert_eq!(project_folder(tmp.path()).unwrap_err().code, "KD0501");
        std::fs::write(tmp.path().join(FILE_NAME), "name: rover\n").unwrap();
        let from_file = project_folder(&tmp.path().join(FILE_NAME)).unwrap();
        assert_eq!(from_file, project_folder(tmp.path()).unwrap());
    }

    #[test]
    fn files_are_given_with_a_line_or_not() {
        let root = Path::new("project");
        assert_eq!(
            file_and_line(root, "nodes/avoid.py:12"),
            (root.join("nodes/avoid.py"), Some(12))
        );
        assert_eq!(
            file_and_line(root, "robot.yaml"),
            (root.join("robot.yaml"), None)
        );
        assert_eq!(file_and_line(root, "C:\\x.py").1, None);
        assert_eq!(file_and_line(root, "C:\\x.py:3").1, Some(3));
    }
}

//! `kd view`: the window of a running robot. `kd run` starts it in its own
//! process, so a problem with the display never stops the robot.

use std::path::{Path, PathBuf};
use std::time::Duration;

use kodora_view::{Tab, ViewError, ViewOptions};

use crate::error::CliError;
use crate::live;
use crate::run::load_robot;

/// The names accepted by the hidden `--tab` option.
pub const TABS: [&str; 4] = ["robot", "graph", "topics", "logs"];

pub fn run(
    path: Option<&Path>,
    tab: Option<&str>,
    exit_after: Option<Duration>,
    screenshot: Option<PathBuf>,
) -> Result<i32, CliError> {
    // `path` may be the project folder or its robot.yaml.
    let folder = match path {
        Some(file) if file.is_file() => file
            .parent()
            .filter(|parent| !parent.as_os_str().is_empty())
            .unwrap_or(Path::new(".")),
        Some(folder) => folder,
        None => Path::new("."),
    };
    let endpoint = live::find_endpoint(folder)?;
    // Only the title comes from robot.yaml: the window gets everything else
    // from the running nodes.
    let title = load_robot(path).map_or_else(|_| "robot".to_owned(), |robot| robot.name);
    let options = ViewOptions {
        endpoint,
        title,
        tab: tab.and_then(Tab::from_name),
        exit_after,
        screenshot,
    };
    match kodora_view::run(options) {
        Ok(()) => Ok(0),
        Err(ViewError::Connect(err)) => Err(err.into()),
        Err(ViewError::Window(reason)) => Err(CliError::new(
            "KD0708",
            format!("the window failed: {reason}"),
        )
        .with_fix(WINDOW_FIX)),
    }
}

const WINDOW_FIX: &str = if cfg!(target_os = "linux") {
    "install the graphics libraries of your desktop (Ubuntu, Debian: \
     `sudo apt install libxkbcommon-x11-0 libegl1`); meanwhile, `kd run --headless` runs \
     the robot without the window"
} else {
    "update your graphics driver; meanwhile, `kd run --headless` runs the robot without \
     the window"
};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_tab_name_is_known() {
        for name in TABS {
            assert!(Tab::from_name(name).is_some(), "{name}");
        }
    }
}

//! `kd view`: the window of a running robot. `kd run` starts it in its own
//! process, so a problem with the display never stops the robot. With
//! `--robot`, it shows a robot of the network.

use std::path::{Path, PathBuf};
use std::time::Duration;

use kodora_view::{Tab, ViewError, ViewOptions};

use crate::error::CliError;
use crate::live;
use crate::run::load_robot;

/// The names accepted by the hidden `--tab` option.
pub const TABS: [&str; 6] = ["build", "robot", "graph", "code", "topics", "logs"];

/// What the window shows first, and when it closes (tests and
/// screenshots).
#[derive(Debug, Default)]
pub struct Automation {
    pub tab: Option<String>,
    pub node: Option<String>,
    pub three_d: bool,
    pub exit_after: Option<Duration>,
    pub screenshot: Option<PathBuf>,
}

/// Opens the window of the robot running in the project at `path`, or of
/// the robot of the network `robot` (`--robot`).
pub fn run(
    path: Option<&Path>,
    robot: Option<&str>,
    automation: Automation,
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
    let found = live::find(&live::Target::new(folder, robot.map(str::to_owned)))?;
    // The project, when the robot runs on this computer: the window then
    // says when its files change. Only the title comes from robot.yaml (or
    // from the robot of the network): the window gets everything else from
    // the running nodes.
    let local = robot.is_none().then(|| load_robot(path).ok()).flatten();
    let title = match (&local, found.name) {
        (Some(robot), _) => robot.name.clone(),
        (None, name) => name.unwrap_or_else(|| "robot".to_owned()),
    };
    let options = ViewOptions {
        endpoint: found.endpoint,
        title,
        project: local.map(|robot| robot.root),
        tab: automation.tab.as_deref().and_then(Tab::from_name),
        node: automation.node,
        three_d: automation.three_d,
        automation: kodora_view::Automation {
            exit_after: automation.exit_after,
            screenshot: automation.screenshot,
        },
    };
    match kodora_view::run(options) {
        Ok(()) => Ok(0),
        Err(ViewError::Connect(err)) => Err(err.into()),
        Err(ViewError::Window(reason)) => Err(window_failed(&reason)),
    }
}

/// The window could not open, or stopped unexpectedly.
pub fn window_failed(reason: &str) -> CliError {
    CliError::new("KD0708", format!("the window failed: {reason}")).with_fix(WINDOW_FIX)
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

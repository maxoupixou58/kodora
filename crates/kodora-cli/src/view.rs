//! `kd view`: the simulator window. `kd run` starts it in its own process,
//! so a problem with the display never stops the robot.

use std::path::{Path, PathBuf};
use std::time::Duration;

use kodora_sim::RobotConfig;
use kodora_view::{ViewError, ViewOptions};

use crate::config::FILE_NAME;
use crate::error::CliError;
use crate::run::load_robot;

pub fn run(
    path: Option<&Path>,
    exit_after: Option<Duration>,
    screenshot: Option<PathBuf>,
) -> Result<i32, CliError> {
    let robot = load_robot(path)?;
    let Some(simulator) = robot.simulator else {
        return Err(CliError::new(
            "KD0707",
            format!("{FILE_NAME} has no `simulator:` section: there is nothing to show"),
        )
        .with_fix("add `simulator: { world: <world file> }` to robot.yaml"));
    };
    let options = ViewOptions {
        endpoint: kodora_core::endpoint_from_env(),
        title: robot.name,
        world: simulator.world,
        robot_radius: RobotConfig::default().radius,
        exit_after,
        screenshot,
    };
    match kodora_view::run(options) {
        Ok(()) => Ok(0),
        Err(ViewError::Connect(err)) => Err(err.into()),
        Err(ViewError::Window(reason)) => Err(CliError::new(
            "KD0708",
            format!("the simulator window failed: {reason}"),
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

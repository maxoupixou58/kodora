//! `kd stop` and `kd restart`: ask the `kd run` of the running robot to
//! stop it, or to read robot.yaml again and restart it (see
//! [`kodora_core::lifecycle`]).

use std::time::Duration;

use kodora_core::lifecycle::{RESTART_REQUEST, RequestAnswer, STOP_REQUEST};

use crate::error::CliError;
use crate::live::{self, Found, Target};

/// How long `kd run` gets to answer.
const ANSWER_TIME: Duration = Duration::from_secs(5);

/// `kd stop`: stops the robot, as Ctrl+C in the terminal of `kd run`.
pub fn stop(target: &Target) -> Result<i32, CliError> {
    let robot = live::find(target)?;
    match ask(&robot, "stop", STOP_REQUEST)? {
        None => {
            println!("Stopping {}", robot_name(&robot));
            Ok(0)
        }
        Some(error) => {
            anstream::eprintln!("{error}");
            Ok(1)
        }
    }
}

/// `kd restart`: reads robot.yaml again, then restarts the nodes and the
/// simulator. The window and the tools stay connected.
pub fn restart(target: &Target) -> Result<i32, CliError> {
    let robot = live::find(target)?;
    match ask(&robot, "restart", RESTART_REQUEST)? {
        None => {
            println!("Restarting {} (robot.yaml read again)", robot_name(&robot));
            Ok(0)
        }
        Some(error) => {
            anstream::eprintln!("{error}");
            anstream::eprintln!(
                "The robot keeps running as it was: fix robot.yaml, then run `kd restart` again."
            );
            Ok(1)
        }
    }
}

/// Sends `request` to the `kd run` of `robot`. Returns why it was refused,
/// if it was.
fn ask(robot: &Found, command: &str, request: &str) -> Result<Option<String>, CliError> {
    let node = live::connect_to(command, robot)?;
    let reply = node.fetch(request, ANSWER_TIME)?;
    let Some(answer) = reply.and_then(|bytes| RequestAnswer::from_json(&bytes)) else {
        return Err(CliError::new(
            "KD0714",
            format!("{} did not answer `kd {command}`", robot_name(robot)),
        )
        .with_fix(
            "it may be stopping already, or run by an older Kodora: stop it with Ctrl+C \
             in the terminal of `kd run`",
        ));
    };
    Ok(answer.error)
}

fn robot_name(robot: &Found) -> String {
    match &robot.name {
        Some(name) => format!("robot `{name}`"),
        None => format!("the robot at {}", live::short_address(&robot.endpoint)),
    }
}

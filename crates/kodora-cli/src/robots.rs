//! `kd robots`: the robots of the local network (started with
//! `kd run --network`).

use kodora_core::discovery::{self, FoundRobot};
use kodora_core::graph::host_name;

use crate::error::CliError;
use crate::live::{self, LISTEN_TIME};
use crate::nodes::format_table;

/// Looks for the robots of the network and prints them.
pub fn list() -> Result<i32, CliError> {
    let robots = discovery::find_robots(LISTEN_TIME)?;
    if robots.is_empty() {
        return Err(live::no_robot_found());
    }
    anstream::print!("{}", table(&robots, &host_name()));
    Ok(0)
}

/// The robots as a table; the ones running on `this_host` are marked.
fn table(robots: &[FoundRobot], this_host: &str) -> String {
    let rows: Vec<Vec<String>> = robots
        .iter()
        .map(|robot| {
            let info = &robot.info;
            let mut nodes = format!("{} node(s)", info.nodes);
            if info.simulator {
                nodes.push_str(" + simulator");
            }
            let mut host = info.host.clone();
            if host == this_host {
                host.push_str(" (this computer)");
            }
            vec![
                info.name.clone(),
                live::short_address(&robot.address),
                format!("kodora {}", info.version),
                nodes,
                host,
            ]
        })
        .collect();
    format_table(&["ROBOT", "ADDRESS", "VERSION", "NODES", "COMPUTER"], &rows)
}

#[cfg(test)]
mod tests {
    use super::*;
    use kodora_core::discovery::RobotInfo;

    #[test]
    fn robots_are_shown_with_the_address_to_type() {
        let robot = |name: &str, address: &str, host: &str, simulator: bool| FoundRobot {
            info: RobotInfo {
                name: name.to_owned(),
                version: "0.3.0".to_owned(),
                host: host.to_owned(),
                nodes: 1,
                simulator,
            },
            address: address.to_owned(),
        };
        let text = table(
            &[
                robot("arm", "192.168.1.21:52113", "lab-pc", false),
                robot("rover", "192.168.1.20:7447", "pi", true),
            ],
            "lab-pc",
        );
        let text = anstream::adapter::strip_str(&text).to_string();
        let lines: Vec<&str> = text.lines().collect();
        assert_eq!(lines.len(), 3, "{text}");
        assert!(lines[0].starts_with("ROBOT"), "{text}");
        // The usual port is left out: `--robot 192.168.1.20` adds it.
        assert!(lines[2].contains("192.168.1.20 "), "{text}");
        assert!(lines[1].contains("192.168.1.21:52113"), "{text}");
        assert!(lines[2].contains("1 node(s) + simulator"), "{text}");
        assert!(lines[1].contains("lab-pc (this computer)"), "{text}");
    }
}

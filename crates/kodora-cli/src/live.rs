//! Finding the running robot, for the commands that look at it
//! (`kd node`, `kd topic`…).
//!
//! `kd run` writes `.kodora/run.json` in the project folder: the address of
//! its router. Commands started anywhere inside the project read it.
//!
//! With `--robot`, they look at a robot of the network instead, by name
//! (found by discovery, see [`kodora_core::discovery`]) or by address.

use std::net::{IpAddr, SocketAddr, TcpStream, ToSocketAddrs};
use std::path::{Path, PathBuf};
use std::time::Duration;

use kodora_core::Node;
use kodora_core::discovery::{self, FoundRobot, NETWORK_PORT};
use kodora_core::names::did_you_mean;
use serde::{Deserialize, Serialize};

use crate::error::CliError;
use kodora_project::config::FILE_NAME;

/// Folder of the project where `kd run` keeps what it shares with the
/// other commands. Not meant to be committed (see the template .gitignore).
const RUN_DIR: &str = ".kodora";
const RUN_FILE: &str = "run.json";

/// What `kd run` shares about the robot it runs.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RunInfo {
    /// Router address, for example `127.0.0.1:52113`.
    pub endpoint: String,
    /// Process id of `kd run`.
    pub pid: u32,
    /// Robot name from robot.yaml.
    pub robot: String,
}

fn run_file(root: &Path) -> PathBuf {
    root.join(RUN_DIR).join(RUN_FILE)
}

/// Removes `.kodora/run.json` when dropped, if it is still ours.
pub struct RunFile {
    path: PathBuf,
    pid: u32,
}

impl Drop for RunFile {
    fn drop(&mut self) {
        // Another `kd run` may have started in the same project since:
        // its file must stay.
        if read_run_file(&self.path).is_some_and(|info| info.pid == self.pid) {
            let _ = std::fs::remove_file(&self.path);
        }
    }
}

/// Writes `.kodora/run.json` in the project `root`. Returns `None` if it
/// cannot be written (read-only folder): the robot runs anyway, only the
/// other commands will not find it.
pub fn write_run_file(root: &Path, info: &RunInfo) -> Option<RunFile> {
    let path = run_file(root);
    std::fs::create_dir_all(path.parent()?).ok()?;
    let text = serde_json::to_string_pretty(info).ok()?;
    std::fs::write(&path, text).ok()?;
    Some(RunFile {
        path,
        pid: info.pid,
    })
}

fn read_run_file(path: &Path) -> Option<RunInfo> {
    let text = std::fs::read_to_string(path).ok()?;
    serde_json::from_str(&text).ok()
}

/// The project folder containing `start`: the closest folder, going up,
/// that holds a robot.yaml.
fn project_root(start: &Path) -> Option<PathBuf> {
    let start = std::path::absolute(start).ok()?;
    start
        .ancestors()
        .find(|dir| dir.join(FILE_NAME).is_file())
        .map(Path::to_path_buf)
}

/// Which robot a command looks at: by default the one `kd run` runs in
/// the project folder, or one of the network (`--robot`).
#[derive(Debug, Clone)]
pub struct Target {
    /// Folder the command runs in: anywhere inside the project.
    pub start: PathBuf,
    /// `--robot`: a robot of the network, by name or address.
    pub robot: Option<String>,
}

impl Target {
    pub fn new(start: impl Into<PathBuf>, robot: Option<String>) -> Self {
        Self {
            start: start.into(),
            robot,
        }
    }
}

/// A running robot, found.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Found {
    /// Router address, for example `127.0.0.1:52113`.
    pub endpoint: String,
    /// Robot name, when known.
    pub name: Option<String>,
}

/// How long `--robot NAME` and `kd robots` listen for the robots of the
/// network.
pub const LISTEN_TIME: Duration = Duration::from_secs(2);

/// How long a robot gets to say its name.
const ASK_TIME: Duration = Duration::from_secs(2);

/// Finds the robot a command looks at.
pub fn find(target: &Target) -> Result<Found, CliError> {
    match &target.robot {
        Some(robot) => find_on_network(robot),
        None => find_here(&target.start),
    }
}

/// The robot running in the project containing `start`.
///
/// `KODORA_ENDPOINT`, when set, wins: nodes started by `kd run` have it.
fn find_here(start: &Path) -> Result<Found, CliError> {
    if let Ok(endpoint) = std::env::var(kodora_core::ENDPOINT_ENV) {
        return Ok(Found {
            endpoint,
            name: None,
        });
    }
    let not_running = |message: String| {
        CliError::new("KD0709", message).with_fix(
            "start the robot with `kd run` in another terminal, then run this command again \
             (for a robot of the network, add `--robot NAME`: `kd robots` lists them)",
        )
    };
    let Some(root) = project_root(start) else {
        return Err(CliError::new(
            "KD0709",
            format!("no robot here: this folder is not in a robot project (no {FILE_NAME})"),
        )
        .with_fix(format!(
            "go to your project folder (the one with {FILE_NAME}), start the robot with \
             `kd run`, then run this command from another terminal; for a robot of the \
             network, add `--robot NAME` (`kd robots` lists them)"
        )));
    };
    let Some(info) = read_run_file(&run_file(&root)) else {
        return Err(not_running(format!(
            "no robot is running in {}",
            root.display()
        )));
    };
    // The file stays behind if `kd run` was killed: check that the router
    // really answers before connecting (which would take longer to fail).
    if !answers(&info.endpoint) {
        return Err(not_running(format!(
            "no robot is running in {} (the last `kd run` has stopped)",
            root.display()
        )));
    }
    Ok(Found {
        endpoint: info.endpoint,
        name: Some(info.robot),
    })
}

/// The robot of the network called `robot`, or at the address `robot`.
fn find_on_network(robot: &str) -> Result<Found, CliError> {
    if let Some(address) = as_address(robot) {
        return at_address(&address);
    }
    let robots = discovery::find_robots(LISTEN_TIME)?;
    if !robots.iter().any(|found| found.info.name == robot) {
        // The name of a computer, such as `raspberrypi.local`?
        let address = format!("{robot}:{NETWORK_PORT}");
        if answers(&address) {
            return at_address(&address);
        }
    }
    choose(robot, &robots)
}

/// `text` as a router address, when it is one: an IP address (on the
/// network port), or an address or computer name with a port.
fn as_address(text: &str) -> Option<String> {
    if let Ok(ip) = text.parse::<IpAddr>() {
        return Some(SocketAddr::new(ip, NETWORK_PORT).to_string());
    }
    if text.parse::<SocketAddr>().is_ok() {
        return Some(text.to_owned());
    }
    let (host, port) = text.rsplit_once(':')?;
    let is_host = !host.is_empty() && !host.contains(':');
    (is_host && port.parse::<u16>().is_ok()).then(|| text.to_owned())
}

/// The robot at `address`, which must be a Kodora robot.
fn at_address(address: &str) -> Result<Found, CliError> {
    if !answers(address) {
        return Err(
            CliError::new("KD1001", format!("no robot answers at {address}")).with_fix(
                "check that the robot runs with `kd run --network` (or `network: true` in \
                 robot.yaml), and that this is the address it prints when it starts; both \
                 computers must be on the same network; on Windows, allow Kodora when the \
                 firewall asks",
            ),
        );
    }
    match discovery::robot_at(address, ASK_TIME) {
        Ok(Some(info)) => Ok(Found {
            endpoint: address.to_owned(),
            name: Some(info.name),
        }),
        _ => Err(CliError::new(
            "KD1001",
            format!("a program answers at {address}, but it is not a Kodora robot"),
        )
        .with_fix("check the address and the port: `kd run --network` prints them when it starts")),
    }
}

/// What to check when a robot of the network cannot be found.
const NOT_FOUND_FIX: &str = "on the robot's computer, start it with `kd run --network` (or \
     `network: true` in robot.yaml). If it runs: both computers must be on the same network; \
     on Windows, allow Kodora when the firewall asks; some Wi-Fi networks (schools, hotels) \
     block discovery: then use the address that `kd run --network` prints, for example \
     `--robot 192.168.1.20`";

/// No robot at all was found on the network.
pub fn no_robot_found() -> CliError {
    CliError::new("KD1001", "no robot found on the local network").with_fix(NOT_FOUND_FIX)
}

/// The robot called `name` among the `robots` found.
fn choose(name: &str, robots: &[FoundRobot]) -> Result<Found, CliError> {
    let named: Vec<&FoundRobot> = robots
        .iter()
        .filter(|found| found.info.name == name)
        .collect();
    match named.as_slice() {
        [one] => Ok(Found {
            endpoint: one.address.clone(),
            name: Some(one.info.name.clone()),
        }),
        [] if robots.is_empty() => Err(no_robot_found()),
        [] => {
            let names = robots.iter().map(|found| found.info.name.as_str());
            let found = robots
                .iter()
                .map(|found| format!("{} ({})", found.info.name, short_address(&found.address)))
                .collect::<Vec<_>>()
                .join(", ");
            let fix = match did_you_mean(name, names) {
                Some(close) => format!("did you mean `{close}`? Robots found: {found}"),
                None => format!("the robots found are: {found}"),
            };
            Err(CliError::new(
                "KD1003",
                format!("no robot called `{name}` on the local network"),
            )
            .with_fix(fix))
        }
        several => {
            let addresses: Vec<String> = several
                .iter()
                .map(|found| short_address(&found.address))
                .collect();
            Err(CliError::new(
                "KD1002",
                format!(
                    "several robots are called `{name}`: {}",
                    addresses.join(", ")
                ),
            )
            .with_fix(format!(
                "choose one by its address, for example `--robot {}`, or give them \
                 different names in {FILE_NAME}",
                addresses[0]
            )))
        }
    }
}

/// `address` as the user can type it: without the network port, which
/// `--robot` adds.
pub fn short_address(address: &str) -> String {
    address
        .strip_suffix(&format!(":{NETWORK_PORT}"))
        .map(|ip| ip.trim_start_matches('[').trim_end_matches(']'))
        .unwrap_or(address)
        .to_owned()
}

/// Whether something accepts connections at `endpoint`.
fn answers(endpoint: &str) -> bool {
    let Ok(addresses) = endpoint.to_socket_addrs() else {
        return false;
    };
    addresses
        .into_iter()
        .any(|address| TcpStream::connect_timeout(&address, Duration::from_secs(1)).is_ok())
}

/// Connects a hidden tool node (`_kd_<command>_<pid>`) to the robot of
/// `target`.
pub fn connect(command: &str, target: &Target) -> Result<Node, CliError> {
    connect_to(command, &find(target)?)
}

/// Connects a hidden tool node (`_kd_<command>_<pid>`) to a robot already
/// found.
pub fn connect_to(command: &str, robot: &Found) -> Result<Node, CliError> {
    let name = format!("_kd_{command}_{}", std::process::id());
    let node = Node::connect(&name, &robot.endpoint)?;
    node.set_program(&format!("kd {command}"));
    Ok(node)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn info(pid: u32) -> RunInfo {
        RunInfo {
            endpoint: "127.0.0.1:1".to_owned(),
            pid,
            robot: "rover".to_owned(),
        }
    }

    #[test]
    fn the_run_file_is_removed_by_its_owner_only() {
        let dir = tempfile::tempdir().unwrap();
        let path = run_file(dir.path());

        let first = write_run_file(dir.path(), &info(1)).unwrap();
        assert_eq!(read_run_file(&path), Some(info(1)));
        // A second `kd run` in the same project replaces the file...
        let second = write_run_file(dir.path(), &info(2)).unwrap();
        // ...and the first one, when it stops, leaves it alone.
        drop(first);
        assert_eq!(read_run_file(&path), Some(info(2)));
        drop(second);
        assert!(!path.exists());
    }

    #[test]
    fn the_project_is_found_from_a_subfolder() {
        let dir = tempfile::tempdir().unwrap();
        std::fs::write(dir.path().join(FILE_NAME), "name: rover\n").unwrap();
        let nodes = dir.path().join("nodes");
        std::fs::create_dir(&nodes).unwrap();
        let root = project_root(&nodes).unwrap();
        assert_eq!(
            std::fs::canonicalize(root).unwrap(),
            std::fs::canonicalize(dir.path()).unwrap()
        );
    }

    #[test]
    fn a_stale_run_file_means_no_robot() {
        let dir = tempfile::tempdir().unwrap();
        std::fs::write(dir.path().join(FILE_NAME), "name: rover\n").unwrap();
        // Nothing listens on port 1.
        let _file = write_run_file(dir.path(), &info(1)).unwrap();
        if std::env::var_os(kodora_core::ENDPOINT_ENV).is_none() {
            let err = find(&Target::new(dir.path(), None)).unwrap_err();
            assert_eq!(err.code, "KD0709");
            assert!(err.message.contains("has stopped"), "{}", err.message);
        }
    }

    fn found(name: &str, address: &str) -> FoundRobot {
        FoundRobot {
            info: kodora_core::discovery::RobotInfo {
                name: name.to_owned(),
                ..Default::default()
            },
            address: address.to_owned(),
        }
    }

    #[test]
    fn addresses_are_told_from_names() {
        assert_eq!(
            as_address("192.168.1.20").as_deref(),
            Some("192.168.1.20:7447")
        );
        assert_eq!(
            as_address("192.168.1.20:52113").as_deref(),
            Some("192.168.1.20:52113")
        );
        assert_eq!(as_address("::1").as_deref(), Some("[::1]:7447"));
        assert_eq!(as_address("[::1]:9000").as_deref(), Some("[::1]:9000"));
        assert_eq!(
            as_address("raspberrypi.local:7447").as_deref(),
            Some("raspberrypi.local:7447")
        );
        // Names: looked for on the network (then tried as a computer name).
        assert_eq!(as_address("rover"), None);
        assert_eq!(as_address("raspberrypi.local"), None);
        assert_eq!(as_address("rover:fast"), None);
    }

    #[test]
    fn the_usual_port_is_left_out() {
        assert_eq!(short_address("192.168.1.20:7447"), "192.168.1.20");
        assert_eq!(short_address("192.168.1.20:52113"), "192.168.1.20:52113");
        assert_eq!(short_address("[fe80::1]:7447"), "fe80::1");
    }

    #[test]
    fn a_robot_is_chosen_by_its_name() {
        let robots = [
            found("arm", "10.0.0.3:7447"),
            found("rover", "10.0.0.2:7447"),
            found("rover", "10.0.0.4:52113"),
            found("scout", "10.0.0.5:7447"),
        ];
        let chosen = choose("arm", &robots).unwrap();
        assert_eq!(chosen.endpoint, "10.0.0.3:7447");
        assert_eq!(chosen.name.as_deref(), Some("arm"));

        let several = choose("rover", &robots).unwrap_err();
        assert_eq!(several.code, "KD1002");
        assert!(
            several.message.contains("10.0.0.2, 10.0.0.4:52113"),
            "{}",
            several.message
        );
        assert!(several.fix.unwrap().contains("--robot 10.0.0.2"));

        let typo = choose("scuot", &robots).unwrap_err();
        assert_eq!(typo.code, "KD1003");
        let fix = typo.fix.unwrap();
        assert!(fix.contains("did you mean `scout`?"), "{fix}");
        assert!(fix.contains("arm (10.0.0.3)"), "{fix}");

        let unknown = choose("drone", &robots).unwrap_err();
        assert_eq!(unknown.code, "KD1003");
        assert!(!unknown.fix.unwrap().contains("did you mean"));

        let none = choose("rover", &[]).unwrap_err();
        assert_eq!(none.code, "KD1001");
        assert!(none.fix.unwrap().contains("kd run --network"));
    }
}

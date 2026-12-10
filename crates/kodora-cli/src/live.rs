//! Finding the running robot, for the commands that look at it
//! (`kd node`, `kd topic`…).
//!
//! `kd run` writes `.kodora/run.json` in the project folder: the address of
//! its router. Commands started anywhere inside the project read it.

use std::net::{TcpStream, ToSocketAddrs};
use std::path::{Path, PathBuf};
use std::time::Duration;

use kodora_core::Node;
use serde::{Deserialize, Serialize};

use crate::config::FILE_NAME;
use crate::error::CliError;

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

/// The router address of the robot running in the project containing
/// `start`.
///
/// `KODORA_ENDPOINT`, when set, wins: nodes started by `kd run` have it.
pub fn find_endpoint(start: &Path) -> Result<String, CliError> {
    if let Ok(endpoint) = std::env::var(kodora_core::ENDPOINT_ENV) {
        return Ok(endpoint);
    }
    let not_running = |message: String| {
        CliError::new("KD0709", message).with_fix(
            "start the robot with `kd run` in another terminal, then run this command again",
        )
    };
    let Some(root) = project_root(start) else {
        return Err(CliError::new(
            "KD0709",
            format!("no robot here: this folder is not in a robot project (no {FILE_NAME})"),
        )
        .with_fix(format!(
            "go to your project folder (the one with {FILE_NAME}), start the robot with \
             `kd run`, then run this command from another terminal"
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
    Ok(info.endpoint)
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

/// Connects a hidden tool node (`_kd_<command>_<pid>`) to the robot running
/// in the project containing `start`.
pub fn connect(command: &str, start: &Path) -> Result<Node, CliError> {
    let endpoint = find_endpoint(start)?;
    let name = format!("_kd_{command}_{}", std::process::id());
    let node = Node::connect(&name, &endpoint)?;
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
            let err = find_endpoint(dir.path()).unwrap_err();
            assert_eq!(err.code, "KD0709");
            assert!(err.message.contains("has stopped"), "{}", err.message);
        }
    }
}

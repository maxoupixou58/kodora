//! `.kodora/run.json`: how `kd run` tells the other commands and the app
//! where the router of the robot it runs is.

use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

/// Folder of the project where `kd run` keeps what it shares with the
/// other commands. Not meant to be committed (see the template .gitignore).
const RUN_DIR: &str = ".kodora";
const RUN_FILE: &str = "run.json";

/// Environment variable: an identifier that `kd run` copies into
/// run.json, so that the program that started it (the app) recognizes
/// its file.
pub const RUN_ID_ENV: &str = "KODORA_RUN_ID";

/// What `kd run` shares about the robot it runs. Unknown and missing
/// fields are tolerated, so that versions of Kodora read each other's
/// files.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct RunInfo {
    /// Router address, for example `127.0.0.1:52113`.
    pub endpoint: String,
    /// Process id of `kd run`.
    pub pid: u32,
    /// Robot name from robot.yaml.
    pub robot: String,
    /// [`RUN_ID_ENV`], when `kd run` was given one.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub id: Option<String>,
}

fn path(root: &Path) -> PathBuf {
    root.join(RUN_DIR).join(RUN_FILE)
}

/// Removes `.kodora/run.json` when dropped, if it is still ours.
pub struct RunFile {
    root: PathBuf,
    pid: u32,
}

impl Drop for RunFile {
    fn drop(&mut self) {
        // Another `kd run` may have started in the same project since:
        // its file must stay.
        if read(&self.root).is_some_and(|info| info.pid == self.pid) {
            let _ = std::fs::remove_file(path(&self.root));
        }
    }
}

/// Writes `.kodora/run.json` in the project `root`. Returns `None` if it
/// cannot be written (read-only folder): the robot runs anyway, only the
/// other commands will not find it.
pub fn write(root: &Path, info: &RunInfo) -> Option<RunFile> {
    let path = path(root);
    std::fs::create_dir_all(path.parent()?).ok()?;
    let text = serde_json::to_string_pretty(info).ok()?;
    std::fs::write(&path, text).ok()?;
    Some(RunFile {
        root: root.to_path_buf(),
        pid: info.pid,
    })
}

/// What `.kodora/run.json` of the project `root` says, if it exists. It
/// stays behind when `kd run` is killed: the robot may have stopped.
pub fn read(root: &Path) -> Option<RunInfo> {
    let text = std::fs::read_to_string(path(root)).ok()?;
    serde_json::from_str(&text).ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn info(pid: u32) -> RunInfo {
        RunInfo {
            endpoint: "127.0.0.1:1".to_owned(),
            pid,
            robot: "rover".to_owned(),
            id: None,
        }
    }

    #[test]
    fn the_run_file_is_removed_by_its_owner_only() {
        let dir = tempfile::tempdir().unwrap();

        let first = write(dir.path(), &info(1)).unwrap();
        assert_eq!(read(dir.path()), Some(info(1)));
        // A second `kd run` in the same project replaces the file...
        let second = write(dir.path(), &info(2)).unwrap();
        // ...and the first one, when it stops, leaves it alone.
        drop(first);
        assert_eq!(read(dir.path()), Some(info(2)));
        drop(second);
        assert!(!path(dir.path()).exists());
    }

    #[test]
    fn the_file_of_older_versions_is_read() {
        let dir = tempfile::tempdir().unwrap();
        std::fs::create_dir(dir.path().join(RUN_DIR)).unwrap();
        let old = r#"{"endpoint": "127.0.0.1:1", "pid": 1, "robot": "rover"}"#;
        std::fs::write(path(dir.path()), old).unwrap();
        assert_eq!(read(dir.path()), Some(info(1)));

        let ours = RunInfo {
            id: Some("app-1".to_owned()),
            ..info(1)
        };
        let _file = write(dir.path(), &ours).unwrap();
        assert_eq!(read(dir.path()), Some(ours));
    }
}

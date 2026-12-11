//! The projects opened recently, shown on the home screen of the app. The
//! list is kept in `recent.json`, in the settings folder
//! ([`places::config_dir`]).

use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

use crate::config::FILE_NAME;
use crate::places;

const FILE: &str = "recent.json";

/// How many projects the list keeps.
pub const MAX_RECENT: usize = 10;

/// What `recent.json` holds. Unknown and missing fields are tolerated, so
/// that versions of Kodora share it.
#[derive(Debug, Default, Serialize, Deserialize)]
#[serde(default)]
struct Saved {
    /// Project folders, most recent first.
    projects: Vec<PathBuf>,
}

/// The projects opened recently, most recent first.
#[derive(Debug)]
pub struct Recent {
    /// Where the list is saved; `None` when the system has no settings
    /// folder (the list then lasts as long as the app).
    file: Option<PathBuf>,
    projects: Vec<PathBuf>,
}

impl Recent {
    /// The list of this computer (empty at first).
    pub fn load() -> Self {
        Self::load_from(places::config_dir().map(|dir| dir.join(FILE)))
    }

    /// The list saved in `file`.
    pub fn load_from(file: Option<PathBuf>) -> Self {
        let projects = file
            .as_deref()
            .and_then(|file| std::fs::read_to_string(file).ok())
            .and_then(|text| serde_json::from_str::<Saved>(&text).ok())
            .map(|saved| saved.projects)
            .unwrap_or_default();
        Self { file, projects }
    }

    /// The projects that still exist (a folder with a robot.yaml).
    pub fn projects(&self) -> Vec<PathBuf> {
        self.projects
            .iter()
            .filter(|project| project.join(FILE_NAME).is_file())
            .cloned()
            .collect()
    }

    /// Puts `project` first, and saves the list.
    pub fn add(&mut self, project: &Path) {
        let project = std::path::absolute(project).unwrap_or_else(|_| project.to_path_buf());
        self.projects.retain(|known| known != &project);
        self.projects.insert(0, project);
        self.projects.truncate(MAX_RECENT);
        self.save();
    }

    /// Takes `project` out of the list, and saves it.
    pub fn remove(&mut self, project: &Path) {
        self.projects.retain(|known| known != project);
        self.save();
    }

    /// Saves the list. If it cannot be saved (read-only folder), it is only
    /// forgotten when the app closes: not worth an error.
    fn save(&self) {
        let Some(file) = &self.file else {
            return;
        };
        let saved = Saved {
            projects: self.projects.clone(),
        };
        if let (Some(dir), Ok(text)) = (file.parent(), serde_json::to_string_pretty(&saved)) {
            let _ = std::fs::create_dir_all(dir);
            let _ = std::fs::write(file, text);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn project(root: &Path, name: &str) -> PathBuf {
        let dir = root.join(name);
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join(FILE_NAME), "nodes: {}\n").unwrap();
        dir
    }

    #[test]
    fn the_latest_project_comes_first_and_the_list_is_kept() {
        let tmp = tempfile::tempdir().unwrap();
        let file = tmp.path().join("settings").join(FILE);
        let rover = project(tmp.path(), "rover");
        let hello = project(tmp.path(), "hello");

        let mut recent = Recent::load_from(Some(file.clone()));
        assert!(recent.projects().is_empty());
        recent.add(&rover);
        recent.add(&hello);
        recent.add(&rover);
        assert_eq!(recent.projects(), [rover.clone(), hello.clone()]);

        // Saved for the next time the app opens.
        assert_eq!(
            Recent::load_from(Some(file.clone())).projects(),
            [rover.clone(), hello]
        );

        // A deleted project is not shown.
        std::fs::remove_dir_all(&rover).unwrap();
        assert_eq!(Recent::load_from(Some(file)).projects().len(), 1);
    }

    #[test]
    fn the_list_is_short() {
        let tmp = tempfile::tempdir().unwrap();
        let mut recent = Recent::load_from(None);
        for i in 0..MAX_RECENT + 3 {
            recent.add(&project(tmp.path(), &format!("robot{i}")));
        }
        let projects = recent.projects();
        assert_eq!(projects.len(), MAX_RECENT);
        assert!(projects[0].ends_with(format!("robot{}", MAX_RECENT + 2)));
    }

    #[test]
    fn a_damaged_file_gives_an_empty_list() {
        let tmp = tempfile::tempdir().unwrap();
        let file = tmp.path().join(FILE);
        std::fs::write(&file, "not json").unwrap();
        assert!(Recent::load_from(Some(file)).projects().is_empty());
    }
}

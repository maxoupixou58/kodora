//! `kd new`: create a project from the built-in template.

use std::path::{Path, PathBuf};

use crate::error::CliError;

/// Files of the template, embedded in the binary: (path, content).
const TEMPLATE: &[(&str, &str)] = &[
    ("robot.yaml", include_str!("../templates/hello/robot.yaml")),
    (
        "pyproject.toml",
        include_str!("../templates/hello/pyproject.toml"),
    ),
    ("README.md", include_str!("../templates/hello/README.md")),
    (".gitignore", include_str!("../templates/hello/gitignore")),
    (
        "nodes/messages.py",
        include_str!("../templates/hello/nodes/messages.py"),
    ),
    (
        "nodes/talker.py",
        include_str!("../templates/hello/nodes/talker.py"),
    ),
    (
        "nodes/listener.py",
        include_str!("../templates/hello/nodes/listener.py"),
    ),
];

/// Creates a project in `dir`; its name is the last component of `dir`.
///
/// `kodora_source`, when set, makes the project use that local copy of the
/// `kodora` package (a wheel or a source folder) instead of the one from
/// PyPI. It is meant for developing Kodora itself.
pub fn create(dir: &Path, kodora_source: Option<&Path>) -> Result<String, CliError> {
    let name = project_name(dir)?;
    if dir.exists() && !is_empty_dir(dir) {
        return Err(CliError::new(
            "KD0602",
            format!("folder `{}` already exists and is not empty", dir.display()),
        )
        .with_fix("choose another name, or delete or empty that folder"));
    }
    for (path, content) in TEMPLATE {
        let mut content = content
            .replace("{{name}}", &name)
            .replace("{{kodora_version}}", kodora_core::VERSION);
        if *path == "pyproject.toml"
            && let Some(source) = kodora_source
        {
            content.push_str(&local_source(source)?);
        }
        write(&dir.join(path), &content)?;
    }
    Ok(name)
}

fn project_name(dir: &Path) -> Result<String, CliError> {
    let name = dir
        .file_name()
        .and_then(|name| name.to_str())
        .unwrap_or_default()
        .to_owned();
    let mut chars = name.chars();
    let valid = matches!(chars.next(), Some(c) if c.is_ascii_alphabetic())
        && chars.all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-');
    if valid {
        Ok(name)
    } else {
        Err(CliError::new(
            "KD0601",
            format!("`{}` is not a valid project name", dir.display()),
        )
        .with_fix(
            "use letters, digits, `_` and `-`, starting with a letter \
             (for example `kd new my_robot`)",
        ))
    }
}

fn is_empty_dir(dir: &Path) -> bool {
    std::fs::read_dir(dir)
        .map(|mut entries| entries.next().is_none())
        .unwrap_or(false)
}

/// `[tool.uv.sources]` section pointing to a local copy of `kodora`.
fn local_source(source: &Path) -> Result<String, CliError> {
    let source: PathBuf = std::path::absolute(source).map_err(|err| {
        CliError::new(
            "KD0603",
            format!("invalid path `{}`: {err}", source.display()),
        )
    })?;
    if !source.exists() {
        return Err(CliError::new(
            "KD0603",
            format!("`{}` does not exist", source.display()),
        ));
    }
    // A TOML literal string ('...') keeps Windows backslashes as they are.
    Ok(format!(
        "\n[tool.uv.sources]\n# Development: use a local copy of Kodora instead of PyPI.\n\
         kodora = {{ path = '{}' }}\n",
        source.display()
    ))
}

fn write(path: &Path, content: &str) -> Result<(), CliError> {
    let fail = |err: std::io::Error| {
        CliError::new(
            "KD0604",
            format!("cannot write `{}`: {err}", path.display()),
        )
    };
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).map_err(fail)?;
    }
    std::fs::write(path, content).map_err(fail)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::Robot;

    #[test]
    fn creates_a_valid_project() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path().join("my_robot");
        assert_eq!(create(&dir, None).unwrap(), "my_robot");

        let robot = Robot::load_from_dir(&dir).unwrap();
        assert_eq!(robot.name, "my_robot");
        let names: Vec<&str> = robot.nodes.iter().map(|n| n.name.as_str()).collect();
        assert_eq!(names, ["talker", "listener"]);

        let pyproject = std::fs::read_to_string(dir.join("pyproject.toml")).unwrap();
        assert!(pyproject.contains(&format!("kodora=={}", kodora_core::VERSION)));
        assert!(!pyproject.contains("tool.uv.sources"));
        assert!(dir.join(".gitignore").is_file());
    }

    #[test]
    fn local_source_is_written_as_a_literal_string() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path().join("dev_robot");
        create(&dir, Some(tmp.path())).unwrap();
        let pyproject = std::fs::read_to_string(dir.join("pyproject.toml")).unwrap();
        assert!(pyproject.contains(&format!("kodora = {{ path = '{}' }}", tmp.path().display())));
    }

    #[test]
    fn refuses_a_non_empty_folder() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path().join("robot");
        std::fs::create_dir(&dir).unwrap();
        std::fs::write(dir.join("keep.txt"), "important").unwrap();
        let err = create(&dir, None).unwrap_err();
        assert_eq!(err.code, "KD0602");
        assert_eq!(
            std::fs::read_to_string(dir.join("keep.txt")).unwrap(),
            "important"
        );
    }

    #[test]
    fn accepts_an_existing_empty_folder() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path().join("empty");
        std::fs::create_dir(&dir).unwrap();
        create(&dir, None).unwrap();
        assert!(dir.join("robot.yaml").is_file());
    }

    #[test]
    fn rejects_invalid_names() {
        let tmp = tempfile::tempdir().unwrap();
        for name in ["2robot", "my robot", "robot!", "_x"] {
            let err = create(&tmp.path().join(name), None).unwrap_err();
            assert_eq!(err.code, "KD0601", "{name}");
        }
    }
}

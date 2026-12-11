//! The syntax of a project's files, checked as the window saves them:
//!
//! - Python files are compiled (not run) by the Python where Kodora is
//!   installed ([`check_python`]): the same Python runs the nodes.
//! - `robot.yaml` and the worlds are read as `kd run` reads them, so their
//!   other mistakes show too (an unknown field, a missing script); other
//!   YAML files are only parsed ([`check_yaml`]).

use std::io::Write;
use std::path::Path;
use std::process::{Command, Stdio};

use serde::Deserialize;

use crate::children;
use crate::config::{FILE_NAME, Robot};

/// What is wrong in a file.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Problem {
    /// Where, counted from 1, when known.
    pub line: Option<usize>,
    pub column: Option<usize>,
    /// What is wrong, on one line.
    pub message: String,
    /// How to fix it, when known.
    pub fix: Option<String>,
}

/// Compiles the Python code `text` of `path`, without running it.
/// `python` is the interpreter to use. `Err` says why the check could not
/// be made.
pub fn check_python(python: &Path, path: &Path, text: &str) -> Result<Option<Problem>, String> {
    // `-I`: nothing of the user's environment or of the current folder is
    // imported. The code comes on the standard input; the file name is only
    // used in messages.
    let mut command = Command::new(python);
    command
        .args(["-I", "-c", COMPILE_SCRIPT])
        .arg(path)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    children::hide_console(&mut command);
    let mut child = command
        .spawn()
        .map_err(|err| format!("cannot run {}: {err}", python.display()))?;
    if let Some(mut stdin) = child.stdin.take() {
        stdin
            .write_all(text.as_bytes())
            .map_err(|err| format!("cannot send the code to Python: {err}"))?;
        // Dropped here: Python then reads the end of the code.
    }
    let output = child
        .wait_with_output()
        .map_err(|err| format!("Python did not answer: {err}"))?;
    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        let last = stderr.lines().last().unwrap_or("no message");
        return Err(format!("Python could not check the code: {last}"));
    }
    let stdout = String::from_utf8_lossy(&output.stdout);
    let Some(answer) = stdout.lines().find(|line| !line.trim().is_empty()) else {
        return Ok(None);
    };
    let found: Found = serde_json::from_str(answer)
        .map_err(|err| format!("unexpected answer from Python ({err}): {answer}"))?;
    Ok(Some(Problem {
        line: found.line.filter(|line| *line > 0),
        column: found.column.filter(|column| *column > 0),
        message: found.message,
        fix: None,
    }))
}

/// Compiles the code read on the standard input; prints the syntax error as
/// JSON, or nothing.
const COMPILE_SCRIPT: &str = r#"
import json, sys
source = sys.stdin.buffer.read()
try:
    compile(source, sys.argv[1], "exec", dont_inherit=True)
except SyntaxError as err:
    print(json.dumps({"line": err.lineno, "column": err.offset,
                      "message": f"{type(err).__name__}: {err.msg}"}))
except ValueError as err:
    print(json.dumps({"line": None, "column": None,
                      "message": f"{type(err).__name__}: {err}"}))
"#;

/// The answer of [`COMPILE_SCRIPT`].
#[derive(Deserialize)]
struct Found {
    line: Option<usize>,
    column: Option<usize>,
    message: String,
}

/// Checks the YAML file `path` of the project in `root`, whose content is
/// `text`: `robot.yaml` and the files of a `worlds` folder as `kd run`
/// reads them, other files as YAML.
pub fn check_yaml(root: &Path, path: &Path, text: &str) -> Option<Problem> {
    let is_robot_yaml =
        path.file_name().is_some_and(|name| name == FILE_NAME) && path.parent() == Some(root);
    if is_robot_yaml {
        let err = Robot::parse(text, root).err()?;
        // Other errors (a broken world file, for example) are not about a
        // line of robot.yaml.
        let located = err.code == "KD0502";
        return Some(problem(err.code, &err.message, err.fix, located));
    }
    if in_worlds_folder(root, path) {
        let folder = path.parent().unwrap_or(root);
        let err = kodora_sim::World::parse(text, path, folder).err()?;
        let located = err.code() == "KD0802";
        return Some(problem(
            err.code(),
            &err.to_string(),
            Some(err.fix()).filter(|fix| !fix.is_empty()),
            located,
        ));
    }
    let err = serde_saphyr::from_str::<serde_json::Value>(text).err()?;
    let message = err.to_string();
    let message = message.strip_prefix("error: ").unwrap_or(&message);
    Some(problem("", message, None, true))
}

/// Whether `path` is in a `worlds` folder of the project.
fn in_worlds_folder(root: &Path, path: &Path) -> bool {
    path.strip_prefix(root)
        .ok()
        .and_then(Path::parent)
        .is_some_and(|folder| folder.components().any(|part| part.as_os_str() == "worlds"))
}

/// A problem from an error message of the parser, whose first line may say
/// "line L column C: …".
fn problem(code: &str, message: &str, fix: Option<String>, located: bool) -> Problem {
    let first_line = message.lines().next().unwrap_or_default();
    let (location, rest) = if located {
        split_location(first_line)
    } else {
        (None, first_line.to_owned())
    };
    // The parser's advice to programmers means nothing to the user.
    let rest = match rest.split_once(", set DuplicateKeyPolicy") {
        Some((before, _)) => before.to_owned(),
        None => rest,
    };
    let message = if code.is_empty() {
        rest
    } else {
        format!("error[{code}]: {rest}")
    };
    Problem {
        line: location.map(|(line, _)| line),
        column: location.map(|(_, column)| column),
        message,
        fix,
    }
}

/// Takes "line L column C: " out of `text`, and returns where it says.
fn split_location(text: &str) -> (Option<(usize, usize)>, String) {
    let mut from = 0;
    while let Some(found) = text[from..].find("line ") {
        let start = from + found;
        let after = &text[start + "line ".len()..];
        let line_digits = after.chars().take_while(char::is_ascii_digit).count();
        let rest = &after[line_digits..];
        if line_digits > 0
            && let Some(rest) = rest.strip_prefix(" column ")
        {
            let column_digits = rest.chars().take_while(char::is_ascii_digit).count();
            if column_digits > 0 {
                let line = after[..line_digits].parse().ok();
                let column = rest[..column_digits].parse().ok();
                let tail = &rest[column_digits..];
                let tail = tail.strip_prefix(": ").unwrap_or(tail);
                if let (Some(line), Some(column)) = (line, column) {
                    return (Some((line, column)), format!("{}{tail}", &text[..start]));
                }
            }
        }
        from = start + "line ".len();
    }
    (None, text.to_owned())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn project() -> tempfile::TempDir {
        let tmp = tempfile::tempdir().unwrap();
        std::fs::create_dir_all(tmp.path().join("nodes")).unwrap();
        std::fs::create_dir_all(tmp.path().join("worlds")).unwrap();
        std::fs::write(tmp.path().join("nodes/talker.py"), "pass\n").unwrap();
        tmp
    }

    #[test]
    fn locations_are_taken_out_of_messages() {
        assert_eq!(
            split_location("robot.yaml is not valid: line 5 column 4: did not find expected key"),
            (
                Some((5, 4)),
                "robot.yaml is not valid: did not find expected key".to_owned()
            )
        );
        assert_eq!(
            split_location("the first line of the file"),
            (None, "the first line of the file".to_owned())
        );
        assert_eq!(split_location("line 3 column 7: x").0, Some((3, 7)));
    }

    #[test]
    fn robot_yaml_is_checked_as_kd_run_reads_it() {
        let tmp = project();
        let root = tmp.path();
        let path = root.join(FILE_NAME);
        let good = "name: rover\nnodes:\n  talker:\n    run: nodes/talker.py\n";
        assert_eq!(check_yaml(root, &path, good), None);

        let bad_indent =
            "name: rover\nnodes:\n  talker:\n    run: nodes/talker.py\n   params: {a: 1}\n";
        let problem = check_yaml(root, &path, bad_indent).unwrap();
        assert_eq!(problem.line, Some(5));
        assert!(
            problem.message.starts_with("error[KD0502]: "),
            "{problem:?}"
        );
        assert!(!problem.message.contains("line 5"), "{problem:?}");

        let typo = "name: rover\nnodes:\n  talker:\n    run: nodes/talker.py\n    parms: {}\n";
        let problem = check_yaml(root, &path, typo).unwrap();
        assert_eq!(problem.line, Some(5));
        assert!(
            problem.message.contains("unknown field `parms`"),
            "{problem:?}"
        );

        // Not a syntax error, but `kd run` would refuse it: no line.
        let missing = "name: rover\nnodes:\n  talker:\n    run: nodes/nope.py\n";
        let problem = check_yaml(root, &path, missing).unwrap();
        assert_eq!(problem.line, None);
        assert!(
            problem.message.starts_with("error[KD0504]: "),
            "{problem:?}"
        );
        assert!(problem.fix.is_some());
    }

    #[test]
    fn worlds_are_checked_as_the_simulator_reads_them() {
        let tmp = project();
        let root = tmp.path();
        let path = root.join("worlds/room.yaml");
        assert_eq!(check_yaml(root, &path, "size: [4, 3]\n"), None);
        let problem = check_yaml(root, &path, "size: [4, 3]\nobstacles: []\n").unwrap();
        assert_eq!(problem.line, Some(2));
        assert!(
            problem.message.starts_with("error[KD0802]: "),
            "{problem:?}"
        );
        let problem = check_yaml(root, &path, "walls: []\n").unwrap();
        assert_eq!(problem.line, None);
    }

    #[test]
    fn other_yaml_files_are_parsed() {
        let tmp = project();
        let root = tmp.path();
        let path = root.join("notes.yaml");
        assert_eq!(check_yaml(root, &path, "anything: [1, 2]\n"), None);
        let problem = check_yaml(root, &path, "a: 1\n b: [2\n").unwrap();
        assert_eq!((problem.line, problem.column), (Some(2), Some(3)));
        assert_eq!(
            problem.message,
            "mapping values are not allowed in this context"
        );
        let problem = check_yaml(root, &path, "a: 1\na: 2\n").unwrap();
        assert_eq!(problem.message, "duplicate mapping key: a");
    }

    /// A Python to check code with, if this computer has one.
    fn some_python() -> Option<std::path::PathBuf> {
        ["python3", "python"]
            .into_iter()
            .map(std::path::PathBuf::from)
            .find(|python| {
                Command::new(python)
                    .arg("--version")
                    .output()
                    .is_ok_and(|output| output.status.success())
            })
    }

    #[test]
    fn python_files_are_compiled_without_running() {
        let Some(python) = some_python() else {
            eprintln!("no Python on this computer: not checked");
            return;
        };
        let path = Path::new("nodes/avoid.py");
        let good = "import os\nos.remove('never-removed')  # compiled, not run\n";
        assert_eq!(check_python(&python, path, good), Ok(None));

        let bad = "def on_scan(scan):\n    if scan:\n        print('x'\n\nx = 1\n";
        let problem = check_python(&python, path, bad).unwrap().unwrap();
        assert_eq!(problem.line, Some(3), "{problem:?}");
        assert!(problem.message.starts_with("SyntaxError: "), "{problem:?}");

        let indent = "def f():\nreturn 1\n";
        let problem = check_python(&python, path, indent).unwrap().unwrap();
        assert_eq!(problem.line, Some(2));
        assert!(
            problem.message.starts_with("IndentationError: "),
            "{problem:?}"
        );

        // Not ASCII.
        let text = "print('héhé ✓')\n";
        assert_eq!(check_python(&python, path, text), Ok(None));
    }

    #[test]
    fn a_missing_python_is_reported() {
        let err = check_python(
            Path::new("no-such-python-here"),
            Path::new("a.py"),
            "x = 1\n",
        );
        assert!(
            err.unwrap_err()
                .starts_with("cannot run no-such-python-here")
        );
    }
}

//! `kd doctor`: check that everything needed to run a robot is in place,
//! and say how to fix what is not.

use std::path::Path;
use std::process::Command;
use std::sync::Arc;
use std::time::{Duration, Instant};

use anstyle::{AnsiColor, Style};
use kodora_core::{Field, FieldType, Inbox, Node, Router, Schema, Value};

use crate::config::{FILE_NAME, Robot};

/// Result of one check.
#[derive(Debug, Clone, PartialEq)]
pub enum Status {
    Ok,
    /// Not a problem yet, but worth knowing.
    Warning,
    Failed,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Check {
    pub status: Status,
    pub message: String,
    pub fix: Option<String>,
}

impl Check {
    fn ok(message: impl Into<String>) -> Self {
        Self {
            status: Status::Ok,
            message: message.into(),
            fix: None,
        }
    }

    fn warning(message: impl Into<String>, fix: impl Into<String>) -> Self {
        Self {
            status: Status::Warning,
            message: message.into(),
            fix: Some(fix.into()),
        }
    }

    fn failed(message: impl Into<String>, fix: impl Into<String>) -> Self {
        Self {
            status: Status::Failed,
            message: message.into(),
            fix: Some(fix.into()),
        }
    }
}

/// Runs every check for the project in `dir`, prints the report and
/// returns the exit code (1 if a check failed).
pub fn run(dir: &Path) -> i32 {
    let bold = Style::new().bold();
    anstream::println!("{bold}kodora {} doctor{bold:#}", kodora_core::VERSION);

    let mut checks = vec![check_uv()];
    match check_project(dir) {
        (check, Some(robot)) => {
            checks.push(check);
            checks.push(check_python(&robot.root));
        }
        (check, None) => checks.push(check),
    }
    checks.push(check_messaging());

    for check in &checks {
        print_check(check);
    }
    let failed = checks.iter().filter(|c| c.status == Status::Failed).count();
    if failed == 0 {
        anstream::println!("All good! Start your robot with `kd run`.");
        0
    } else {
        anstream::println!("{failed} problem(s) found: see the `fix:` lines above.");
        1
    }
}

fn print_check(check: &Check) {
    let (mark, color) = match check.status {
        Status::Ok => ("✓", AnsiColor::Green),
        Status::Warning => ("!", AnsiColor::Yellow),
        Status::Failed => ("✗", AnsiColor::Red),
    };
    let style = Style::new().fg_color(Some(color.into())).bold();
    anstream::println!("  {style}{mark}{style:#} {}", check.message);
    if let Some(fix) = &check.fix {
        anstream::println!("      fix: {fix}");
    }
}

/// Is uv installed?
pub fn check_uv() -> Check {
    match Command::new("uv").arg("--version").output() {
        Ok(output) if output.status.success() => {
            Check::ok(String::from_utf8_lossy(&output.stdout).trim().to_owned())
        }
        _ => Check::failed(
            "uv is not installed (Kodora uses it to manage Python environments)",
            "install it with `winget install --id astral-sh.uv -e` (Windows) or see \
             https://docs.astral.sh/uv/getting-started/installation/",
        ),
    }
}

/// Is there a valid `robot.yaml` in `dir`?
pub fn check_project(dir: &Path) -> (Check, Option<Robot>) {
    if !dir.join(FILE_NAME).is_file() {
        let check = Check::warning(
            format!("no {FILE_NAME} here: project checks skipped"),
            "run `kd doctor` from your project folder, or create one with `kd new <name>`",
        );
        return (check, None);
    }
    match Robot::load_from_dir(dir) {
        Ok(robot) => {
            let simulator = robot.simulator.as_ref().map_or_else(String::new, |sim| {
                format!(" + simulator (world {})", sim.world_file)
            });
            let check = Check::ok(format!(
                "{FILE_NAME}: robot `{}`, {} node(s){simulator}",
                robot.name,
                robot.nodes.len()
            ));
            (check, Some(robot))
        }
        Err(err) => {
            let fix = err
                .fix
                .clone()
                .unwrap_or_else(|| format!("correct {FILE_NAME}"));
            (
                Check::failed(format!("[{}] {}", err.code, err.message), fix),
                None,
            )
        }
    }
}

/// Does the project's Python environment exist, with a recent Python and
/// the same kodora version as this CLI?
pub fn check_python(root: &Path) -> Check {
    if !root.join(".venv").is_dir() {
        return Check::warning(
            "the project's Python environment is not created yet",
            "`kd run` creates it automatically (or run `uv sync`)",
        );
    }
    let script = "import sys, kodora; \
                  print(f'{sys.version_info[0]}.{sys.version_info[1]} {kodora.__version__}')";
    let output = Command::new("uv")
        .args(["run", "--no-sync", "python", "-c", script])
        .current_dir(root)
        .output();
    let output = match output {
        Ok(output) if output.status.success() => output,
        Ok(output) => {
            return Check::failed(
                format!(
                    "the project's Python cannot import kodora: {}",
                    last_line(&String::from_utf8_lossy(&output.stderr))
                ),
                "run `uv sync` in the project folder",
            );
        }
        Err(_) => {
            return Check::failed(
                "cannot run the project's Python (uv is missing)",
                "install uv (see above)",
            );
        }
    };
    let text = String::from_utf8_lossy(&output.stdout);
    let mut parts = text.split_whitespace();
    let (python, kodora) = (
        parts.next().unwrap_or("?").to_owned(),
        parts.next().unwrap_or("?").to_owned(),
    );
    let recent = python
        .split_once('.')
        .and_then(|(major, minor)| Some((major.parse::<u32>().ok()?, minor.parse::<u32>().ok()?)))
        .is_some_and(|version| version >= (3, 11));
    if !recent {
        return Check::failed(
            format!("Python {python} is too old (3.11 or newer is needed)"),
            "run `uv python install 3.12`, then delete the project's .venv folder and run `kd run`",
        );
    }
    if kodora != kodora_core::VERSION {
        return Check::failed(
            format!(
                "the project uses kodora {kodora}, but this `kd` command is {}",
                kodora_core::VERSION
            ),
            format!(
                "use the same version: set `kodora=={}` in pyproject.toml and run `uv sync`, \
                 or upgrade the command with `uv tool upgrade kodora`",
                kodora_core::VERSION
            ),
        );
    }
    Check::ok(format!("Python {python} with kodora {kodora}"))
}

/// Can two nodes exchange a message through a local router?
pub fn check_messaging() -> Check {
    match messaging_roundtrip() {
        Ok(elapsed) => Check::ok(format!(
            "local messaging works (router + 2 nodes on 127.0.0.1, {} ms)",
            elapsed.as_millis()
        )),
        Err(problem) => Check::failed(
            format!("local messaging does not work: {problem}"),
            "a firewall or security tool may block connections to 127.0.0.1; \
             allow them for kodora / python",
        ),
    }
}

fn messaging_roundtrip() -> Result<Duration, String> {
    let start = Instant::now();
    let schema = Arc::new(
        Schema::new("Ping", vec![Field::new("id", FieldType::U32)]).map_err(|e| e.to_string())?,
    );
    let router = Router::start_on_free_port().map_err(|e| e.to_string())?;
    let a = Node::connect("doctor_a", router.endpoint()).map_err(|e| e.to_string())?;
    let b = Node::connect("doctor_b", router.endpoint()).map_err(|e| e.to_string())?;
    let inbox = Inbox::new();
    let _subscriber = b
        .subscriber("doctor/ping", schema.clone(), &inbox)
        .map_err(|e| e.to_string())?;
    let publisher = a
        .publisher("doctor/ping", schema)
        .map_err(|e| e.to_string())?;
    let ping = Value::Message(vec![Value::U32(1)]);
    while start.elapsed() < Duration::from_secs(5) {
        publisher.publish(&ping).map_err(|e| e.to_string())?;
        if let Some(received) = inbox.recv_timeout(Duration::from_millis(100)) {
            received.result.map_err(|e| e.to_string())?;
            return Ok(start.elapsed());
        }
    }
    Err("no message received within 5 s".into())
}

fn last_line(text: &str) -> &str {
    text.trim().lines().last().unwrap_or("")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn messaging_check_passes() {
        let check = check_messaging();
        assert_eq!(check.status, Status::Ok, "{check:?}");
    }

    #[test]
    fn missing_project_is_a_warning() {
        let tmp = tempfile::tempdir().unwrap();
        let (check, robot) = check_project(tmp.path());
        assert_eq!(check.status, Status::Warning);
        assert!(robot.is_none());
    }

    #[test]
    fn invalid_project_fails_with_the_fix() {
        let tmp = tempfile::tempdir().unwrap();
        std::fs::write(tmp.path().join(FILE_NAME), "name: x\n").unwrap();
        let (check, robot) = check_project(tmp.path());
        assert_eq!(check.status, Status::Failed);
        assert!(check.message.starts_with("[KD0505]"), "{check:?}");
        assert!(check.fix.unwrap().contains("nodes:"));
        assert!(robot.is_none());
    }

    #[test]
    fn missing_environment_is_a_warning() {
        let tmp = tempfile::tempdir().unwrap();
        assert_eq!(check_python(tmp.path()).status, Status::Warning);
    }
}

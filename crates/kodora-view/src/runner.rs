//! The app runs the robot itself: it starts `kd run --headless` for the
//! project (`kd run` stays the only program that runs robots), shows its
//! output in the Logs tab, and finds its router in `.kodora/run.json`.

use std::collections::VecDeque;
use std::ffi::OsString;
use std::io::{self, BufRead, BufReader, Read};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, ExitStatus, Stdio};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;
use std::time::{Duration, Instant};

use kodora_core::log::{Level, LogLine};
use kodora_project::{children, running};

use crate::logs_tab::LogSource;

/// How many lines of output the Logs tab keeps.
const KEPT_LINES: usize = 5000;
/// Who prints the lines that no node printed.
pub const RUN_LABEL: &str = "kd run";
/// How often `.kodora/run.json` is read while waiting for the router.
const RUN_FILE_EVERY: Duration = Duration::from_millis(100);

/// How the app starts `kd run`.
#[derive(Debug, Clone)]
pub struct Launcher {
    /// The Python interpreter where Kodora is installed: it runs
    /// `python -m kodora run`.
    pub python: PathBuf,
    /// More arguments for `kd run` (for example `--python` in tests).
    pub run_args: Vec<OsString>,
}

/// The output of `kd run`, as lines of the Logs tab. It lasts longer than
/// one run: after a crash, its traceback stays readable.
#[derive(Default)]
pub struct Output {
    state: Mutex<OutputState>,
}

#[derive(Default)]
struct OutputState {
    lines: VecDeque<LogLine>,
    next_seq: u64,
    changes: u64,
}

impl Output {
    /// Adds a line printed by `kd run`, on its standard output or error.
    pub fn add(&self, printed: &str, is_stderr: bool) {
        let (node, text) = split_prefix(printed);
        let mut state = lock(&self.state);
        let previous = state
            .lines
            .back()
            .filter(|last| last.node == node)
            .map(|last| last.level);
        let level = level_of(text, is_stderr, previous);
        let seq = state.next_seq;
        state.next_seq += 1;
        state.lines.push_back(LogLine {
            seq,
            node: node.to_owned(),
            text: text.to_owned(),
            level,
        });
        if state.lines.len() > KEPT_LINES {
            state.lines.pop_front();
        }
        state.changes += 1;
    }

    /// The last error printed, if any.
    pub fn last_error(&self) -> Option<String> {
        lock(&self.state)
            .lines
            .iter()
            .rev()
            .find(|line| line.level == Level::Error)
            .map(|line| line.text.clone())
    }
}

impl LogSource for Output {
    fn changes(&self) -> u64 {
        lock(&self.state).changes
    }

    fn lines(&self) -> Vec<LogLine> {
        lock(&self.state).lines.iter().cloned().collect()
    }
}

/// How bad a line is. `kd run` prints its warnings, and the end of a node
/// that crashed, on its standard output: they are recognized by their
/// text. `previous`: the level of the line before, from the same node.
fn level_of(text: &str, is_stderr: bool, previous: Option<Level>) -> Level {
    let crashed = text.starts_with("node `") && text.contains("` exited with ");
    if text.starts_with("warning[") {
        Level::Warning
    } else if is_stderr || crashed || text.starts_with("error[") {
        Level::Error
    } else if let Some(level) = previous
        && text.starts_with("  ")
    {
        // The next lines of a message: `  fix: …`.
        level
    } else {
        Level::Info
    }
}

/// `[talker  ] published 1` gives `("talker", "published 1")`; a line
/// without a prefix was printed by `kd run` itself.
fn split_prefix(printed: &str) -> (&str, &str) {
    printed
        .strip_prefix('[')
        .and_then(|rest| rest.split_once("] "))
        .map(|(node, text)| (node.trim_end(), text))
        .filter(|(node, _)| !node.is_empty() && !node.contains(' '))
        .unwrap_or((RUN_LABEL, printed))
}

/// Counts the runs started by this app, to recognize their run.json.
static RUNS: AtomicU64 = AtomicU64::new(0);

/// A `kd run` started by the app.
pub struct Runner {
    child: Child,
    /// Written by `kd run` in run.json (see [`running::RUN_ID_ENV`]).
    id: String,
    readers: Vec<thread::JoinHandle<()>>,
    status: Option<ExitStatus>,
    endpoint: Option<String>,
    run_file_read: Option<Instant>,
}

impl Runner {
    /// Starts `kd run --headless` in the project `root`. Its output goes to
    /// `output`, and to this program's output too (seen when the app was
    /// started from a terminal).
    pub fn start(launcher: &Launcher, root: &Path, output: &Arc<Output>) -> io::Result<Self> {
        let id = format!(
            "app-{}-{}",
            std::process::id(),
            RUNS.fetch_add(1, Ordering::SeqCst)
        );
        let mut command = Command::new(&launcher.python);
        command
            .args(["-m", "kodora", "run", "--headless"])
            .args(&launcher.run_args)
            .arg(root)
            .current_dir(root)
            .env(running::RUN_ID_ENV, &id)
            .env("PYTHONUNBUFFERED", "1")
            .env("PYTHONUTF8", "1")
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());
        let mut child = children::spawn(&mut command)?;
        let mut readers = Vec::new();
        if let Some(stdout) = child.stdout.take() {
            readers.push(forward(stdout, Arc::clone(output), false));
        }
        if let Some(stderr) = child.stderr.take() {
            readers.push(forward(stderr, Arc::clone(output), true));
        }
        Ok(Self {
            child,
            id,
            readers,
            status: None,
            endpoint: None,
            run_file_read: None,
        })
    }

    /// The address of the router, once `kd run` has started it.
    pub fn endpoint(&mut self, root: &Path) -> Option<String> {
        if self.endpoint.is_none()
            && self
                .run_file_read
                .is_none_or(|read| read.elapsed() >= RUN_FILE_EVERY)
        {
            self.run_file_read = Some(Instant::now());
            self.endpoint = running::read(root)
                .filter(|info| info.id.as_deref() == Some(self.id.as_str()))
                .map(|info| info.endpoint);
        }
        self.endpoint.clone()
    }

    /// How `kd run` ended, once it has.
    pub fn poll(&mut self) -> Option<ExitStatus> {
        if self.status.is_none()
            && let Ok(Some(status)) = self.child.try_wait()
        {
            // Every line is in the Logs before the end is reported.
            for reader in self.readers.drain(..) {
                let _ = reader.join();
            }
            self.status = Some(status);
        }
        self.status
    }

    /// Ends `kd run` at once (its nodes end with it).
    pub fn kill(&mut self) {
        if self.status.is_none() {
            let _ = self.child.kill();
        }
    }

    /// Waits up to `timeout` for `kd run` to end; kills it after that.
    pub fn wait_or_kill(&mut self, timeout: Duration) {
        let deadline = Instant::now() + timeout;
        while self.poll().is_none() {
            if Instant::now() >= deadline {
                self.kill();
                let _ = self.child.wait();
                self.poll();
                return;
            }
            thread::sleep(Duration::from_millis(20));
        }
    }
}

/// Copies every line of `stream` to `output`, and to this program's
/// output.
fn forward(
    stream: impl Read + Send + 'static,
    output: Arc<Output>,
    is_stderr: bool,
) -> thread::JoinHandle<()> {
    thread::spawn(move || {
        let mut reader = BufReader::new(stream);
        let mut line = Vec::new();
        loop {
            line.clear();
            match reader.read_until(b'\n', &mut line) {
                Ok(0) | Err(_) => break,
                Ok(_) => {
                    let text = String::from_utf8_lossy(&line);
                    let text = text.trim_end_matches(['\r', '\n']);
                    if is_stderr {
                        eprintln!("{text}");
                    } else {
                        println!("{text}");
                    }
                    output.add(text, is_stderr);
                }
            }
        }
    })
}

/// Locks a mutex, even if another thread panicked while holding it.
fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lines_are_given_to_their_node() {
        assert_eq!(
            split_prefix("[talker  ] published 1"),
            ("talker", "published 1")
        );
        assert_eq!(
            split_prefix("[sim] world (8 × 6 m)"),
            ("sim", "world (8 × 6 m)")
        );
        assert_eq!(
            split_prefix("kodora 0.0.1 · robot `rover`"),
            (RUN_LABEL, "kodora 0.0.1 · robot `rover`")
        );
        // Not a prefix: printed by `kd run` (or a node's own brackets).
        assert_eq!(split_prefix("[1, 2] list"), (RUN_LABEL, "[1, 2] list"));
        assert_eq!(split_prefix("[] empty"), (RUN_LABEL, "[] empty"));
    }

    #[test]
    fn errors_and_warnings_are_told_apart() {
        let output = Output::default();
        output.add("Preparing the Python environment (uv sync)…", false);
        output.add("[avoid] Traceback (most recent call last):", true);
        output.add("warning[KD1101]: nobody listens", true);
        let lines = output.lines();
        let levels: Vec<Level> = lines.iter().map(|line| line.level).collect();
        assert_eq!(levels, [Level::Info, Level::Error, Level::Warning]);
        assert_eq!(lines[1].node, "avoid");
        assert_eq!(
            output.last_error().as_deref(),
            Some("Traceback (most recent call last):")
        );
        assert_eq!(output.changes(), 3);
    }

    #[test]
    fn warnings_and_crashes_printed_as_text_are_recognized() {
        let output = Output::default();
        // What `kd run` prints on its standard output.
        output.add("warning[KD1101]: node `shouter` listens to /chater", false);
        output.add("  did you mean /chatter? (published by `talker`)", false);
        output.add(
            "[shouter ] node `shouter` exited with code 1 (the others…)",
            false,
        );
        output.add("[talker  ] published Chatter(text='hello', count=3)", false);
        output.add("[talker  ]   indented, but not the end of a message", false);
        let levels: Vec<Level> = output.lines().iter().map(|line| line.level).collect();
        assert_eq!(
            levels,
            [
                Level::Warning,
                Level::Warning,
                Level::Error,
                Level::Info,
                Level::Info
            ]
        );
    }

    #[test]
    fn old_lines_are_dropped() {
        let output = Output::default();
        for i in 0..KEPT_LINES + 5 {
            output.add(&format!("line {i}"), false);
        }
        let lines = output.lines();
        assert_eq!(lines.len(), KEPT_LINES);
        assert_eq!(lines[0].text, "line 5");
    }
}

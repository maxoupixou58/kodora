//! `kd run`: start the router and every node of `robot.yaml`.
//!
//! - The router listens on a free port of `127.0.0.1` only.
//! - `uv sync` prepares the project's Python environment, then each node is
//!   started with that environment's Python interpreter.
//! - Node output is shown line by line, prefixed with the node name.
//! - Ctrl+C stops everything: the nodes receive Ctrl+C from the terminal
//!   too, and any node still running after a grace period is killed.
//! - A node that crashes is reported; the other nodes keep running.
//! - With a `simulator:` section, the simulated robot runs in a thread of
//!   `kd run` (see [`crate::sim_node`]).

use std::io::{BufRead, BufReader, Read};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, ExitStatus, Stdio};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::thread;
use std::time::{Duration, Instant};

use anstyle::{AnsiColor, Style};
use kodora_core::Router;

use crate::config::{FILE_NAME, NodeConfig, Robot};
use crate::error::CliError;
use crate::sim_node::{self, SimNode};

/// How long nodes get to stop by themselves after Ctrl+C before being killed.
const GRACE_PERIOD: Duration = Duration::from_secs(3);

const COLORS: [AnsiColor; 6] = [
    AnsiColor::Cyan,
    AnsiColor::Magenta,
    AnsiColor::Yellow,
    AnsiColor::Green,
    AnsiColor::Blue,
    AnsiColor::BrightRed,
];

/// Options of `kd run`.
#[derive(Debug, Default)]
pub struct RunOptions {
    /// Project folder or `robot.yaml` path (default: current folder).
    pub path: Option<PathBuf>,
    /// Python interpreter to use instead of the project's uv environment.
    pub python: Option<PathBuf>,
    /// Stop everything after this time (used by tests).
    pub exit_after: Option<Duration>,
}

/// Number of Ctrl+C presses since `kd run` started. Shared with the
/// Ctrl+C handler, which can only be installed once per process.
static INTERRUPTS: AtomicUsize = AtomicUsize::new(0);
static HANDLER_INSTALLED: AtomicBool = AtomicBool::new(false);

pub fn run(options: RunOptions) -> Result<i32, CliError> {
    let robot = load_robot(options.path.as_deref())?;
    install_ctrlc_handler()?;
    let interrupts_at_start = INTERRUPTS.load(Ordering::SeqCst);
    let interrupted = || INTERRUPTS.load(Ordering::SeqCst) > interrupts_at_start;

    let python = match options.python {
        Some(python) => python,
        None => prepare_environment(&robot.root)?,
    };

    let router = Router::start_on_free_port().map_err(CliError::from)?;
    // Every name gets the same width, so that the output lines up.
    let names = robot.nodes.iter().map(|node| node.name.as_str());
    let width = names
        .chain(robot.simulator.as_ref().map(|_| sim_node::NAME))
        .map(str::len)
        .max()
        .unwrap_or(0);
    let prefix = |index: usize, name: &str| {
        let style = Style::new().fg_color(Some(COLORS[index % COLORS.len()].into()));
        format!("{style}[{name:<width$}]{style:#} ")
    };
    let bold = Style::new().bold();
    anstream::println!(
        "{bold}kodora {}{bold:#} · robot `{}` · {} node(s){} · router {}",
        kodora_core::VERSION,
        robot.name,
        robot.nodes.len(),
        if robot.simulator.is_some() {
            " + simulator"
        } else {
            ""
        },
        router.endpoint()
    );

    // The simulator starts first, so the nodes find its topics.
    let simulator = match &robot.simulator {
        None => None,
        Some(config) => {
            let sim_prefix = prefix(0, sim_node::NAME);
            let sim = SimNode::start(config, router.endpoint(), sim_prefix.clone())?;
            let world = &config.world;
            anstream::println!(
                "{sim_prefix}world {} ({} × {} m), robot at ({:.1}, {:.1}){}",
                config.world_file,
                world.width,
                world.height,
                world.start.x,
                world.start.y,
                if config.noise { "" } else { ", no noise" }
            );
            Some(sim)
        }
    };
    let first_color = usize::from(simulator.is_some());

    let mut nodes = Vec::with_capacity(robot.nodes.len());
    for (i, config) in robot.nodes.iter().enumerate() {
        let prefix = prefix(first_color + i, &config.name);
        let child = spawn_node(&python, &robot.root, config, router.endpoint())?;
        anstream::println!("{prefix}started ({})", config.run);
        nodes.push(RunningNode::new(config.name.clone(), prefix, child));
    }
    anstream::println!("Press Ctrl+C to stop.");

    let start = Instant::now();
    let mut stopping_since: Option<Instant> = None;
    loop {
        // Look for Ctrl+C *before* looking at the nodes: they receive Ctrl+C
        // too and may already have quit, and they must then be reported as
        // stopped, not as exited on their own.
        let time_is_up = options
            .exit_after
            .is_some_and(|limit| start.elapsed() >= limit);
        if stopping_since.is_none() && (interrupted() || time_is_up) {
            anstream::println!("Stopping…");
            stopping_since = Some(Instant::now());
            if time_is_up {
                // Nobody pressed Ctrl+C, so the nodes were not told to stop.
                for node in &mut nodes {
                    node.kill();
                }
            }
        }
        if let Some(since) = stopping_since {
            let force = since.elapsed() >= GRACE_PERIOD
                || INTERRUPTS.load(Ordering::SeqCst) > interrupts_at_start + 1;
            if force {
                for node in &mut nodes {
                    node.kill();
                }
            }
        }
        for node in &mut nodes {
            node.poll(stopping_since.is_some());
        }
        // Without nodes left, stop; but the simulator keeps running until
        // Ctrl+C (the robot can still be driven with the keyboard).
        let all_exited = nodes.iter().all(|node| node.status.is_some());
        if all_exited && (simulator.is_none() || stopping_since.is_some()) {
            break;
        }
        thread::sleep(Duration::from_millis(50));
    }

    for node in &mut nodes {
        node.finish();
    }
    if let Some(simulator) = simulator {
        simulator.stop();
    }
    // Nodes stopped by Ctrl+C or by kd run itself are not failures.
    let failed = nodes.iter().any(|node| node.crashed);
    Ok(if failed { 1 } else { 0 })
}

fn load_robot(path: Option<&Path>) -> Result<Robot, CliError> {
    match path {
        None => Robot::load_from_dir(Path::new(".")),
        Some(path) if path.is_dir() => Robot::load_from_dir(path),
        Some(path) => Robot::load(path),
    }
}

fn install_ctrlc_handler() -> Result<(), CliError> {
    if HANDLER_INSTALLED.swap(true, Ordering::SeqCst) {
        return Ok(());
    }
    ctrlc::set_handler(|| {
        INTERRUPTS.fetch_add(1, Ordering::SeqCst);
    })
    .map_err(|err| CliError::new("KD0705", format!("cannot handle Ctrl+C: {err}")))
}

/// Runs `uv sync` in the project, then returns the path of its Python.
fn prepare_environment(root: &Path) -> Result<PathBuf, CliError> {
    let uv_missing = |err: std::io::Error| {
        CliError::new("KD0701", format!("cannot run `uv`: {err}")).with_fix(
            "Kodora uses uv to manage Python environments. Install it with \
             `winget install --id astral-sh.uv -e` (Windows) or see \
             https://docs.astral.sh/uv/getting-started/installation/",
        )
    };
    println!("Preparing the Python environment (uv sync)…");
    let status = Command::new("uv")
        .args(["sync", "--quiet"])
        .current_dir(root)
        .status()
        .map_err(uv_missing)?;
    if !status.success() {
        return Err(
            CliError::new("KD0702", "`uv sync` failed (see the messages above)").with_fix(format!(
                "check `pyproject.toml` in {}; run `kd doctor` for a full check",
                root.display()
            )),
        );
    }
    let output = Command::new("uv")
        .args([
            "run",
            "--no-sync",
            "python",
            "-c",
            "import sys; print(sys.executable)",
        ])
        .current_dir(root)
        .output()
        .map_err(uv_missing)?;
    let python = String::from_utf8_lossy(&output.stdout).trim().to_owned();
    if !output.status.success() || python.is_empty() {
        return Err(CliError::new(
            "KD0703",
            format!(
                "cannot find the project's Python interpreter: {}",
                String::from_utf8_lossy(&output.stderr).trim()
            ),
        ));
    }
    Ok(PathBuf::from(python))
}

fn spawn_node(
    python: &Path,
    root: &Path,
    config: &NodeConfig,
    endpoint: &str,
) -> Result<Child, CliError> {
    Command::new(python)
        .arg("-u")
        .arg(&config.script)
        .current_dir(root)
        .env(kodora_core::ENDPOINT_ENV, endpoint)
        .env("KODORA_NODE_NAME", &config.name)
        .env("KODORA_PARAMS", config.params_json())
        // Show output immediately, and in UTF-8 even on Windows consoles.
        .env("PYTHONUNBUFFERED", "1")
        .env("PYTHONUTF8", "1")
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|err| {
            CliError::new(
                "KD0704",
                format!(
                    "cannot start node `{}` with {}: {err}",
                    config.name,
                    python.display()
                ),
            )
            .with_fix(format!(
                "run `kd doctor` in the folder containing {FILE_NAME}"
            ))
        })
}

struct RunningNode {
    name: String,
    prefix: Arc<String>,
    child: Child,
    readers: Vec<thread::JoinHandle<()>>,
    status: Option<ExitStatus>,
    killed: bool,
    /// Exited with an error before being asked to stop.
    crashed: bool,
}

impl RunningNode {
    fn new(name: String, prefix: String, mut child: Child) -> Self {
        let prefix = Arc::new(prefix);
        let mut readers = Vec::new();
        if let Some(stdout) = child.stdout.take() {
            readers.push(forward(stdout, prefix.clone(), false));
        }
        if let Some(stderr) = child.stderr.take() {
            readers.push(forward(stderr, prefix.clone(), true));
        }
        Self {
            name,
            prefix,
            child,
            readers,
            status: None,
            killed: false,
            crashed: false,
        }
    }

    /// Checks whether the node has exited, and reports it once.
    /// `stopping` tells whether the node was asked to stop.
    fn poll(&mut self, stopping: bool) {
        if self.status.is_some() {
            return;
        }
        if let Ok(Some(status)) = self.child.try_wait() {
            self.status = Some(status);
            self.crashed = !stopping && !status.success();
            // Let the last lines of output be printed before the exit line.
            for reader in self.readers.drain(..) {
                let _ = reader.join();
            }
            self.report(status, stopping);
        }
    }

    fn report(&self, status: ExitStatus, stopping: bool) {
        let prefix = &self.prefix;
        if self.killed || stopping {
            anstream::println!("{prefix}stopped");
        } else if status.success() {
            anstream::println!("{prefix}exited");
        } else {
            let red = Style::new().fg_color(Some(AnsiColor::Red.into())).bold();
            let code = status
                .code()
                .map_or_else(|| "a signal".to_owned(), |code| format!("code {code}"));
            anstream::println!(
                "{prefix}{red}node `{}` exited with {code}{red:#} (the other nodes keep running)",
                self.name
            );
        }
    }

    fn kill(&mut self) {
        if self.status.is_none() && !self.killed {
            self.killed = true;
            let _ = self.child.kill();
        }
    }

    fn finish(&mut self) {
        for reader in self.readers.drain(..) {
            let _ = reader.join();
        }
    }
}

/// Prints every line read from `stream`, prefixed with the node name.
fn forward(
    stream: impl Read + Send + 'static,
    prefix: Arc<String>,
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
                        anstream::eprintln!("{prefix}{text}");
                    } else {
                        anstream::println!("{prefix}{text}");
                    }
                }
            }
        }
    })
}

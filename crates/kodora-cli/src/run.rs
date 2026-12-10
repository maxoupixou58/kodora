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
//!   `kd run` (see [`crate::sim_node`]), and its window in a separate
//!   process (`kd view`). Closing the window stops everything.

use std::collections::HashSet;
use std::io::{BufRead, BufReader, Read};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, ExitStatus, Stdio};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use anstyle::{AnsiColor, Style};
use kodora_core::graph::Graph;
use kodora_core::{Node, Router};

use crate::children;
use crate::config::{FILE_NAME, NodeConfig, Robot};
use crate::diagnose::{self, Warning};
use crate::error::CliError;
use crate::interrupt::Interrupts;
use crate::live;
use crate::sim_node::{self, SimNode};

/// How long nodes get to stop by themselves after Ctrl+C before being killed.
const GRACE_PERIOD: Duration = Duration::from_secs(3);

/// Label of the window's lines in the output of `kd run`.
const WINDOW_LABEL: &str = "view";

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
    /// Do not open the simulator window.
    pub headless: bool,
}

pub fn run(options: RunOptions) -> Result<i32, CliError> {
    let robot = load_robot(options.path.as_deref())?;
    let interrupts = Interrupts::watch()?;

    let python = match options.python {
        Some(python) => python,
        None => prepare_environment(&robot.root)?,
    };

    let router = Router::start_on_free_port().map_err(CliError::from)?;
    // Lets `kd node list`, `kd topic echo`… find this robot. Removed when
    // `kd run` ends.
    let _run_file = live::write_run_file(
        &robot.root,
        &live::RunInfo {
            endpoint: router.endpoint().to_owned(),
            pid: std::process::id(),
            robot: robot.name.clone(),
        },
    );
    // Every name gets the same width, so that the output lines up.
    let mut names: Vec<&str> = robot.nodes.iter().map(|node| node.name.as_str()).collect();
    if robot.simulator.is_some() {
        names.push(sim_node::NAME);
        if !options.headless {
            names.push(WINDOW_LABEL);
        }
    }
    let width = names.iter().map(|name| name.len()).max().unwrap_or(0);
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
    let mut window = None;
    if robot.simulator.is_some() && !options.headless {
        let view_prefix = prefix(1, WINDOW_LABEL);
        if display_available() {
            let child = spawn_window(&python, &robot.root, router.endpoint())?;
            anstream::println!("{view_prefix}opening the window (drive: arrows / WASD / ZQSD)");
            window = Some(RunningNode::new(WINDOW_LABEL.to_owned(), view_prefix, child).window());
        } else {
            anstream::println!("{view_prefix}no screen found: running without the window");
        }
    }
    // The simulator and its window use the first two colors.
    let first_color = if simulator.is_some() { 2 } else { 0 };

    let mut nodes = Vec::with_capacity(robot.nodes.len());
    for (i, config) in robot.nodes.iter().enumerate() {
        let prefix = prefix(first_color + i, &config.name);
        let child = spawn_node(&python, &robot.root, config, router.endpoint())?;
        anstream::println!("{prefix}started ({})", config.run);
        nodes.push(RunningNode::new(config.name.clone(), prefix, child));
    }
    anstream::println!("Press Ctrl+C to stop.");
    let mut watcher = Watcher::start(router.endpoint());

    // The time limit counts from now, not from before `uv sync`.
    let interrupts = interrupts.with_limit(options.exit_after);
    let mut stopping_since: Option<Instant> = None;
    loop {
        // Look for Ctrl+C *before* looking at the nodes: they receive Ctrl+C
        // too and may already have quit, and they must then be reported as
        // stopped, not as exited on their own.
        let time_is_up = interrupts.time_is_up();
        let window_closed = window.as_ref().is_some_and(RunningNode::closed_by_user);
        if stopping_since.is_none() && (interrupts.count() > 0 || time_is_up || window_closed) {
            anstream::println!("Stopping…");
            stopping_since = Some(Instant::now());
            if time_is_up || window_closed {
                // Nobody pressed Ctrl+C, so the nodes were not told to stop.
                for node in &mut nodes {
                    node.kill();
                }
            }
        }
        if let Some(since) = stopping_since {
            let force = since.elapsed() >= GRACE_PERIOD || interrupts.count() > 1;
            if force {
                for node in &mut nodes {
                    node.kill();
                }
            }
        }
        for node in nodes.iter_mut().chain(window.as_mut()) {
            node.poll(stopping_since.is_some());
        }
        if stopping_since.is_none()
            && let Some(watcher) = &mut watcher
        {
            watcher.report_new_problems();
        }
        // Without nodes left, stop; but the simulator keeps running until
        // Ctrl+C (the robot can still be driven with the keyboard).
        let all_exited = nodes.iter().all(|node| node.status.is_some());
        if all_exited && (simulator.is_none() || stopping_since.is_some()) {
            break;
        }
        thread::sleep(Duration::from_millis(50));
    }

    if let Some(window) = &mut window {
        window.kill();
        while window.status.is_none() {
            window.poll(true);
            thread::sleep(Duration::from_millis(20));
        }
    }
    for node in nodes.iter_mut().chain(window.as_mut()) {
        node.finish();
    }
    if let Some(simulator) = simulator {
        simulator.stop();
    }
    // Nodes stopped by Ctrl+C or by kd run itself are not failures.
    let failed = nodes.iter().chain(window.as_ref()).any(|node| node.crashed);
    Ok(if failed { 1 } else { 0 })
}

pub(crate) fn load_robot(path: Option<&Path>) -> Result<Robot, CliError> {
    match path {
        None => Robot::load_from_dir(Path::new(".")),
        Some(path) if path.is_dir() => Robot::load_from_dir(path),
        Some(path) => Robot::load(path),
    }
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
    let mut command = Command::new(python);
    command
        .arg("-u")
        .arg(&config.script)
        .current_dir(root)
        .env(kodora_core::ENDPOINT_ENV, endpoint)
        .env("KODORA_NODE_NAME", &config.name)
        .env("KODORA_NODE_PROGRAM", &config.run)
        .env("KODORA_PARAMS", config.params_json())
        // Show output immediately, and in UTF-8 even on Windows consoles.
        .env("PYTHONUNBUFFERED", "1")
        .env("PYTHONUTF8", "1")
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    children::spawn(&mut command).map_err(|err| {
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

/// Whether a window can be opened: on Linux, only with a graphical session.
fn display_available() -> bool {
    if cfg!(any(windows, target_os = "macos")) {
        return true;
    }
    ["DISPLAY", "WAYLAND_DISPLAY"]
        .iter()
        .any(|name| std::env::var_os(name).is_some_and(|value| !value.is_empty()))
}

/// Watches the running nodes and reports problems (see [`diagnose`]), each
/// one once.
struct Watcher {
    // The graph follows the system through this node.
    _node: Node,
    graph: Graph,
    changes: u64,
    changed_at: Instant,
    checked: bool,
    reported: HashSet<Warning>,
}

impl Watcher {
    /// `None` if it cannot connect: the robot runs anyway, unwatched.
    fn start(endpoint: &str) -> Option<Self> {
        let node = Node::connect("_run", endpoint).ok()?;
        node.set_program("kd run");
        let graph = Graph::watch(&node).ok()?;
        Some(Self {
            changes: graph.changes(),
            _node: node,
            graph,
            changed_at: Instant::now(),
            checked: false,
            reported: HashSet::new(),
        })
    }

    /// Checks the system once it has been quiet for a moment.
    fn report_new_problems(&mut self) {
        let changes = self.graph.changes();
        if changes != self.changes {
            self.changes = changes;
            self.changed_at = Instant::now();
            self.checked = false;
        }
        if self.checked || self.changed_at.elapsed() < diagnose::QUIET_TIME {
            return;
        }
        self.checked = true;
        for warning in diagnose::check(&self.graph.nodes()) {
            if !self.reported.contains(&warning) {
                warning.print();
                self.reported.insert(warning);
            }
        }
    }
}

/// Starts `kd view` with the project's Python, like a node.
fn spawn_window(python: &Path, root: &Path, endpoint: &str) -> Result<Child, CliError> {
    let mut command = Command::new(python);
    command
        .args(["-m", "kodora", "view"])
        .arg(root)
        .current_dir(root)
        .env(kodora_core::ENDPOINT_ENV, endpoint)
        .env("PYTHONUTF8", "1")
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    children::spawn(&mut command).map_err(|err| {
        CliError::new("KD0708", format!("cannot open the simulator window: {err}"))
            .with_fix("`kd run --headless` runs the robot without the window")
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
    /// This is the simulator window, not a node.
    is_window: bool,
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
            is_window: false,
        }
    }

    /// Marks this process as the simulator window.
    fn window(mut self) -> Self {
        self.is_window = true;
        self
    }

    /// The window was closed by the user (it exited by itself, without error).
    fn closed_by_user(&self) -> bool {
        !self.killed && self.status.is_some_and(|status| status.success())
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
        if self.is_window {
            self.report_window(status, stopping);
        } else if self.killed || stopping {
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

    fn report_window(&self, status: ExitStatus, stopping: bool) {
        let prefix = &self.prefix;
        if self.killed || stopping {
            anstream::println!("{prefix}closed");
        } else if status.success() {
            anstream::println!("{prefix}window closed");
        } else {
            let red = Style::new().fg_color(Some(AnsiColor::Red.into())).bold();
            anstream::println!(
                "{prefix}{red}the window stopped with an error{red:#} (the robot keeps running; \
                 `kd run --headless` runs without the window)"
            );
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

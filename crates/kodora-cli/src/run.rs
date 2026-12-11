//! `kd run`: start the router and every node of `robot.yaml`.
//!
//! - The router listens on a free port of `127.0.0.1` only. With
//!   `--network` (or `network: true` in robot.yaml), it listens on every
//!   network interface and answers discovery, so that the tools of the
//!   other computers find the robot (see [`kodora_core::discovery`]).
//! - `uv sync` prepares the project's Python environment, then each node is
//!   started with that environment's Python interpreter.
//! - Node output is shown line by line, prefixed with the node name.
//! - Ctrl+C stops everything: the nodes receive Ctrl+C from the terminal
//!   too, and any node still running after a grace period is killed.
//! - A node that crashes is reported; the other nodes keep running.
//! - With a `simulator:` section, the simulated robot runs in a thread of
//!   `kd run` (see [`crate::sim_node`]).
//! - The window (`kd view`) runs in a separate process, unless
//!   `--headless`. Closing it stops everything.
//! - Every line of output is also published for the tools (the window's
//!   Logs tab): see [`kodora_core::log`].

use std::collections::HashSet;
use std::io::{BufRead, BufReader, Read};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, ExitStatus, Stdio};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use anstyle::{AnsiColor, Style};
use kodora_core::discovery::{self, NETWORK_PORT, ROBOT_DATA, RobotInfo};
use kodora_core::graph::{Graph, host_name};
use kodora_core::log::{Level, LogBook};
use kodora_core::{Node, Router};

use crate::children;
use crate::diagnose::{self, Warning};
use crate::error::CliError;
use crate::interrupt::Interrupts;
use crate::live;
use crate::sim_node::{self, SimNode};
use kodora_project::config::{FILE_NAME, NodeConfig, Robot};

/// How long nodes get to stop by themselves after Ctrl+C before being killed.
const GRACE_PERIOD: Duration = Duration::from_secs(3);

/// Label of the window's lines in the output of `kd run`.
const WINDOW_LABEL: &str = "view";
/// Name of `kd run` itself in the published logs.
const RUN_LABEL: &str = "kd run";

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
    /// Do not open the window.
    pub headless: bool,
    /// Visible from the local network (also `network: true` in robot.yaml).
    pub network: bool,
}

pub fn run(options: RunOptions) -> Result<i32, CliError> {
    let robot = load_robot(options.path.as_deref())?;
    let interrupts = Interrupts::watch()?;

    let python = match options.python {
        Some(python) => python,
        None => prepare_environment(&robot.root)?,
    };

    let network = options.network || robot.network;
    let router = start_router(network)?;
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
    }
    if !options.headless {
        names.push(WINDOW_LABEL);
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

    if network {
        print_network(&robot.name, router.port());
    }

    // `kd run`'s own connection: it publishes the output of the nodes,
    // watches them, and tells the tools which robot this is (`kd robots`,
    // `--robot`). The robot runs without it if it cannot connect.
    let run_node = Node::connect("_run", router.endpoint()).ok();
    if let Some(node) = &run_node {
        node.set_program(RUN_LABEL);
    }
    let info = RobotInfo {
        name: robot.name.clone(),
        version: kodora_core::VERSION.to_owned(),
        host: host_name(),
        nodes: robot.nodes.len(),
        simulator: robot.simulator.is_some(),
    };
    let _described = run_node
        .as_ref()
        .and_then(|node| node.offer(ROBOT_DATA, move || info.to_json()).ok());
    let log: Log = run_node
        .as_ref()
        .and_then(|node| LogBook::start(node).ok())
        .map(Arc::new);

    // Colors are given in order: the simulator, the window, the nodes.
    let mut colors = 0..;
    // The simulator starts first, so the nodes find its topics.
    let simulator = match &robot.simulator {
        None => None,
        Some(config) => {
            let sim_prefix = prefix(colors.next().unwrap_or(0), sim_node::NAME);
            let sim = SimNode::start(config, router.endpoint(), sim_prefix.clone(), log.clone())?;
            let world = &config.world;
            let text = format!(
                "world {} ({} × {} m), robot at ({:.1}, {:.1}){}",
                config.world_file,
                world.width,
                world.height,
                world.start.x,
                world.start.y,
                if config.noise { "" } else { ", no noise" }
            );
            anstream::println!("{sim_prefix}{text}");
            publish(&log, sim_node::NAME, &text, Level::Info);
            Some(sim)
        }
    };
    let mut window = None;
    if !options.headless {
        let view_prefix = prefix(colors.next().unwrap_or(0), WINDOW_LABEL);
        if display_available() {
            let child = spawn_window(&python, &robot.root, router.endpoint())?;
            let keys = if robot.simulator.is_some() {
                " (drive: arrows / WASD / ZQSD)"
            } else {
                ""
            };
            anstream::println!("{view_prefix}opening the window{keys}");
            let running = RunningNode::new(WINDOW_LABEL.to_owned(), view_prefix, child, &log);
            window = Some(running.window());
        } else {
            anstream::println!("{view_prefix}no screen found: running without the window");
        }
    }

    let mut nodes = Vec::with_capacity(robot.nodes.len());
    for config in &robot.nodes {
        let prefix = prefix(colors.next().unwrap_or(0), &config.name);
        let child = spawn_node(&python, &robot.root, config, router.endpoint())?;
        anstream::println!("{prefix}started ({})", config.run);
        publish(
            &log,
            &config.name,
            &format!("started ({})", config.run),
            Level::Info,
        );
        nodes.push(RunningNode::new(config.name.clone(), prefix, child, &log));
    }
    anstream::println!("Press Ctrl+C to stop.");
    let mut watcher = run_node
        .as_ref()
        .and_then(|node| Watcher::start(node, log.clone()));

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

/// Starts the router: on `127.0.0.1` only, or visible from the local
/// network.
fn start_router(network: bool) -> Result<Router, CliError> {
    if !network {
        return Router::start_on_free_port().map_err(CliError::from);
    }
    Router::start_network().map_err(|err| {
        let details = match err {
            kodora_core::Error::RouterStart { details, .. } => details,
            other => other.to_string(),
        };
        CliError::new(
            "KD1004",
            format!("cannot make the robot visible on the network: {details}"),
        )
        .with_fix(
            "check that this computer is connected to a network; on Windows, allow Kodora \
             when the firewall asks. Without `--network` (and `network: true` in robot.yaml), \
             the robot runs for this computer only",
        )
    })
}

/// Says that the robot can be seen from the local network, and how.
fn print_network(name: &str, port: u16) {
    let address = discovery::local_address().map(|ip| {
        if port == NETWORK_PORT {
            ip.to_string()
        } else {
            format!("{ip}:{port}")
        }
    });
    let yellow = Style::new().fg_color(Some(AnsiColor::Yellow.into()));
    anstream::println!(
        "{yellow}network:{yellow:#} anyone on the local network can see and control this robot{}",
        address
            .as_ref()
            .map(|address| format!(" (address {address})"))
            .unwrap_or_default()
    );
    let by_address = address
        .map(|address| format!(", or `--robot {address}`"))
        .unwrap_or_default();
    anstream::println!(
        "         from another computer: `kd robots`, `kd view --robot {name}`{by_address}"
    );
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
        .env("KODORA_TOPICS", config.topics_json())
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

/// Where lines of output are published for the tools, if `kd run` could
/// connect.
type Log = Option<Arc<LogBook>>;

/// Publishes a line of output (it is printed separately).
fn publish(log: &Log, node: &str, text: &str, level: Level) {
    if let Some(log) = log {
        log.add(node, text, level);
    }
}

/// Watches the running nodes and reports problems (see [`diagnose`]), each
/// one once.
struct Watcher {
    graph: Graph,
    log: Log,
    changes: u64,
    changed_at: Instant,
    checked: bool,
    reported: HashSet<Warning>,
}

impl Watcher {
    /// Follows the system through `node`. `None` if it cannot: the robot
    /// runs anyway, unwatched.
    fn start(node: &Node, log: Log) -> Option<Self> {
        let graph = Graph::watch(node).ok()?;
        Some(Self {
            changes: graph.changes(),
            graph,
            log,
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
                diagnose::print(&warning);
                publish(&self.log, RUN_LABEL, &warning.to_string(), Level::Warning);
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
        CliError::new("KD0708", format!("cannot open the window: {err}"))
            .with_fix("`kd run --headless` runs the robot without the window")
    })
}

struct RunningNode {
    name: String,
    prefix: Arc<String>,
    log: Log,
    child: Child,
    readers: Vec<thread::JoinHandle<()>>,
    status: Option<ExitStatus>,
    killed: bool,
    /// Exited with an error before being asked to stop.
    crashed: bool,
    /// This is the window, not a node.
    is_window: bool,
}

impl RunningNode {
    fn new(name: String, prefix: String, mut child: Child, log: &Log) -> Self {
        let prefix = Arc::new(prefix);
        let mut readers = Vec::new();
        let output = |is_stderr| Output {
            prefix: Arc::clone(&prefix),
            node: name.clone(),
            log: log.clone(),
            is_stderr,
        };
        if let Some(stdout) = child.stdout.take() {
            readers.push(forward(stdout, output(false)));
        }
        if let Some(stderr) = child.stderr.take() {
            readers.push(forward(stderr, output(true)));
        }
        Self {
            name,
            prefix,
            log: log.clone(),
            child,
            readers,
            status: None,
            killed: false,
            crashed: false,
            is_window: false,
        }
    }

    /// Marks this process as the window.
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
            publish(&self.log, &self.name, "stopped", Level::Info);
        } else if status.success() {
            anstream::println!("{prefix}exited");
            publish(&self.log, &self.name, "exited", Level::Info);
        } else {
            let red = Style::new().fg_color(Some(AnsiColor::Red.into())).bold();
            let code = status
                .code()
                .map_or_else(|| "a signal".to_owned(), |code| format!("code {code}"));
            let message = format!("node `{}` exited with {code}", self.name);
            anstream::println!("{prefix}{red}{message}{red:#} (the other nodes keep running)");
            publish(&self.log, &self.name, &message, Level::Error);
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

/// Where the output of a node goes.
struct Output {
    prefix: Arc<String>,
    node: String,
    log: Log,
    is_stderr: bool,
}

/// Prints every line read from `stream`, prefixed with the node name, and
/// publishes it.
fn forward(stream: impl Read + Send + 'static, output: Output) -> thread::JoinHandle<()> {
    let Output {
        prefix,
        node,
        log,
        is_stderr,
    } = output;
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
                    let level = if is_stderr { Level::Error } else { Level::Info };
                    publish(&log, &node, text, level);
                }
            }
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use kodora_core::log::LogFeed;

    #[test]
    fn the_output_of_nodes_is_published() {
        let router = Router::start_on_free_port().unwrap();
        let run = Node::connect("_run", router.endpoint()).unwrap();
        let log: Log = Some(Arc::new(LogBook::start(&run).unwrap()));
        let window = Node::connect("_view", router.endpoint()).unwrap();
        let feed = LogFeed::follow(&window, || {}).unwrap();

        let output = |is_stderr| Output {
            prefix: Arc::new(String::new()),
            node: "talker".to_owned(),
            log: log.clone(),
            is_stderr,
        };
        let stdout = std::io::Cursor::new(b"published 1\r\npublished 2\n".to_vec());
        forward(stdout, output(false)).join().unwrap();
        let stderr = std::io::Cursor::new(b"Traceback (most recent call last):\n".to_vec());
        forward(stderr, output(true)).join().unwrap();

        let deadline = Instant::now() + Duration::from_secs(5);
        while feed.lines().len() < 3 {
            assert!(
                Instant::now() < deadline,
                "lines missing: {:?}",
                feed.lines()
            );
            thread::sleep(Duration::from_millis(10));
        }
        let lines: Vec<(String, String, Level)> = feed
            .lines()
            .into_iter()
            .map(|line| (line.node, line.text, line.level))
            .collect();
        let line = |text: &str, level| ("talker".to_owned(), text.to_owned(), level);
        assert_eq!(
            lines,
            [
                line("published 1", Level::Info),
                line("published 2", Level::Info),
                line("Traceback (most recent call last):", Level::Error),
            ]
        );
    }
}

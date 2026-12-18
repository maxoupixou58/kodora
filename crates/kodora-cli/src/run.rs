//! `kd run`: start the router and every node of `robot.yaml`.
//!
//! - The router listens on a free port of `127.0.0.1` only. With
//!   `--network` (or `network: true` in robot.yaml), it listens on every
//!   network interface and answers discovery, so that the tools of the
//!   other computers find the robot (see [`kodora_core::discovery`]).
//! - `uv sync` prepares the project's Python environment, then each node is
//!   started with that environment's Python interpreter.
//! - Node output is shown line by line, prefixed with the node name.
//! - Ctrl+C stops everything, and so does `kd stop` (see
//!   [`kodora_core::lifecycle`]): the nodes are asked to end (they receive
//!   Ctrl+C from the terminal too), and any node still running after a
//!   grace period is killed.
//! - `kd restart` reads robot.yaml again, stops the nodes and the
//!   simulator, and starts them again on the same router: the window and
//!   the tools stay connected. If robot.yaml has an error, the restart is
//!   refused and the robot keeps running.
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
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;
use std::time::{Duration, Instant};

use anstyle::{AnsiColor, Style};
use kodora_core::discovery::{self, NETWORK_PORT, ROBOT_DATA, RobotInfo};
use kodora_core::graph::{Graph, host_name};
use kodora_core::lifecycle::{self, RequestAnswer};
use kodora_core::log::{Level, LogBook};
use kodora_core::{Node, Offer, Router};

use crate::diagnose::{self, Warning};
use crate::error::CliError;
use crate::interrupt::Interrupts;
use crate::ros_bridge::{self, RosBridge};
use crate::sim_node::{self, SimNode};
use kodora_project::children;
use kodora_project::config::{FILE_NAME, NodeConfig, Robot, RosConfig};
use kodora_project::running;

/// How long nodes get to stop by themselves before being killed.
const GRACE_PERIOD: Duration = Duration::from_secs(3);

/// How often the nodes are asked again to end, during [`GRACE_PERIOD`].
const ASK_AGAIN: Duration = Duration::from_millis(500);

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
    let mut robot = load_robot(options.path.as_deref())?;
    let interrupts = Interrupts::watch()?;

    let mut python = match &options.python {
        Some(python) => python.clone(),
        None => prepare_environment(&robot.root)?,
    };

    let network = options.network || robot.network;
    let router = start_router(network, ros_port(robot.ros.as_ref()))?;
    let endpoint = router.endpoint().to_owned();
    // Lets `kd node list`, `kd topic echo`… find this robot. Removed when
    // `kd run` ends.
    let mut run_file = write_run_file(&robot, &endpoint);
    let bold = Style::new().bold();
    anstream::println!(
        "{bold}kodora {}{bold:#} · {} · router {endpoint}",
        kodora_core::VERSION,
        summary(&robot),
    );
    if network {
        print_network(&robot.name, router.port());
        if let Some(port) = ros_port(robot.ros.as_ref()).filter(|&port| port == NETWORK_PORT) {
            anstream::println!(
                "         port {port} is left to ROS 2's router (`ros:` in {FILE_NAME})"
            );
        }
    }

    // `kd run`'s own connection: it publishes the output of the nodes,
    // watches them, tells the tools which robot this is (`kd robots`,
    // `--robot`) and answers their requests (`kd stop`, `kd restart`). The
    // robot runs without it if it cannot connect.
    let run_node = Node::connect("_run", &endpoint).ok();
    if let Some(node) = &run_node {
        node.set_program(RUN_LABEL);
    }
    // Shared with the answer to the tools, and updated when the robot
    // restarts.
    let info = Arc::new(Mutex::new(robot_info(&robot)));
    let _described = run_node.as_ref().and_then(|node| {
        let info = Arc::clone(&info);
        node.offer(ROBOT_DATA, move || lock(&info).to_json()).ok()
    });
    let log: Log = run_node
        .as_ref()
        .and_then(|node| LogBook::start(node).ok())
        .map(Arc::new);
    let requests = Arc::new(Requests::default());
    let _answers = run_node.as_ref().map(|node| {
        let path = options.path.clone();
        answer_requests(&requests, node, log.clone(), move || {
            load_robot(path.as_deref())
        })
    });

    // Colors are given in order: the simulator, the window, the nodes.
    let mut prefixes = Prefixes::new(&robot, !options.headless);
    // The simulator starts first, so the nodes find its topics.
    let simulator = start_simulator(&robot, &endpoint, &mut prefixes, &log)?;
    let mut window = None;
    if !options.headless {
        let view_prefix = prefixes.next(WINDOW_LABEL);
        if display_available() {
            let child = spawn_window(&python, &robot.root, &endpoint)?;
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
    let ros = start_ros(&robot, &endpoint, &mut prefixes, &log)?;
    let mut started = Started {
        simulator,
        ros,
        nodes: start_nodes(&robot, &python, &endpoint, &mut prefixes, &log)?,
    };
    // The app, which runs `kd run` for its buttons, has no Ctrl+C to press.
    if std::env::var_os(running::RUN_ID_ENV).is_none() {
        anstream::println!("Press Ctrl+C to stop.");
    }

    let control = Control {
        // The time limit counts from now, not from before `uv sync`.
        interrupts: interrupts.with_limit(options.exit_after),
        requests,
        run_node: run_node.as_ref(),
        log: log.clone(),
    };
    let mut failed = false;
    loop {
        let mut watcher = run_node
            .as_ref()
            .and_then(|node| Watcher::start(node, log.clone()));
        let ending = supervise(&mut started, &mut window, &control, watcher.as_mut());
        failed |= started.end();
        let Ending::Restart(new_robot) = ending else {
            break;
        };

        // Same router, same window: the tools stay connected.
        robot = *new_robot;
        if options.python.is_none() {
            match prepare_environment(&robot.root) {
                Ok(new_python) => python = new_python,
                Err(err) => {
                    close_window(&mut window);
                    return Err(err);
                }
            }
        }
        *lock(&info) = robot_info(&robot);
        // The robot's name may have changed. The old file goes first: it
        // removes the file when dropped.
        drop(run_file.take());
        run_file = write_run_file(&robot, &endpoint);
        anstream::println!("{bold}restarted{bold:#} · {}", summary(&robot));
        if robot.network != network && !options.network {
            anstream::println!(
                "note: `network:` changes when the robot starts again, not when it restarts"
            );
        }
        let mut prefixes = Prefixes::new(&robot, !options.headless);
        let simulator = start_simulator(&robot, &endpoint, &mut prefixes, &log)?;
        if !options.headless {
            // The window keeps running: skip its color, so that every
            // process keeps the color it had.
            prefixes.next(WINDOW_LABEL);
        }
        let ros = start_ros(&robot, &endpoint, &mut prefixes, &log)?;
        started = Started {
            simulator,
            ros,
            nodes: start_nodes(&robot, &python, &endpoint, &mut prefixes, &log)?,
        };
    }
    drop(run_file);

    close_window(&mut window);
    // Nodes stopped by Ctrl+C or by kd run itself are not failures.
    failed |= window.as_ref().is_some_and(|window| window.crashed);
    Ok(if failed { 1 } else { 0 })
}

/// `robot `rover` · 2 node(s) + simulator`
fn summary(robot: &Robot) -> String {
    format!(
        "robot `{}` · {} node(s){}",
        robot.name,
        robot.nodes.len(),
        if robot.simulator.is_some() {
            " + simulator"
        } else {
            ""
        }
    )
}

/// What `kd run` tells the tools about the robot (`kd robots`, `--robot`).
fn robot_info(robot: &Robot) -> RobotInfo {
    RobotInfo {
        name: robot.name.clone(),
        version: kodora_core::VERSION.to_owned(),
        host: host_name(),
        nodes: robot.nodes.len(),
        simulator: robot.simulator.is_some(),
    }
}

fn write_run_file(robot: &Robot, endpoint: &str) -> Option<running::RunFile> {
    running::write(
        &robot.root,
        &running::RunInfo {
            endpoint: endpoint.to_owned(),
            pid: std::process::id(),
            robot: robot.name.clone(),
            // The app recognizes the `kd run` it started.
            id: std::env::var(running::RUN_ID_ENV).ok(),
        },
    )
}

/// Locks `mutex`, even if a thread panicked while holding it (the data is
/// still usable here).
fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// The `[name]` prefixes of the output lines: one color per process, and
/// every name of the same width, so that the output lines up.
struct Prefixes {
    width: usize,
    colors: usize,
}

impl Prefixes {
    fn new(robot: &Robot, window: bool) -> Self {
        let mut names: Vec<&str> = robot.nodes.iter().map(|node| node.name.as_str()).collect();
        if robot.simulator.is_some() {
            names.push(sim_node::NAME);
        }
        if robot.ros.is_some() {
            names.push(ros_bridge::LABEL);
        }
        if window {
            names.push(WINDOW_LABEL);
        }
        Self {
            width: names.iter().map(|name| name.len()).max().unwrap_or(0),
            colors: 0,
        }
    }

    /// The prefix of the next process: colors are given in order.
    fn next(&mut self, name: &str) -> String {
        let style = Style::new().fg_color(Some(COLORS[self.colors % COLORS.len()].into()));
        self.colors += 1;
        let width = self.width;
        format!("{style}[{name:<width$}]{style:#} ")
    }
}

/// Starts the bridge to ROS 2, if robot.yaml has a `ros:` section.
fn start_ros(
    robot: &Robot,
    endpoint: &str,
    prefixes: &mut Prefixes,
    log: &Log,
) -> Result<Option<RosBridge>, CliError> {
    let Some(config) = &robot.ros else {
        return Ok(None);
    };
    let prefix = prefixes.next(ros_bridge::LABEL);
    let frames = (robot.parts.as_ref()).map_or_else(Vec::new, ros_bridge::sensor_frames);
    RosBridge::start(config, frames, endpoint, prefix, log.clone()).map(Some)
}

/// Starts the simulated robot, if robot.yaml has a `simulator:` section.
fn start_simulator(
    robot: &Robot,
    endpoint: &str,
    prefixes: &mut Prefixes,
    log: &Log,
) -> Result<Option<SimNode>, CliError> {
    let Some(config) = &robot.simulator else {
        return Ok(None);
    };
    let sim_prefix = prefixes.next(sim_node::NAME);
    let sim = SimNode::start(
        config,
        robot.parts.as_ref(),
        endpoint,
        sim_prefix.clone(),
        log.clone(),
    )?;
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
    let mut lines = vec![text];
    if let Some(parts) = &robot.parts {
        lines.extend(parts_lines(parts));
    }
    for text in &lines {
        anstream::println!("{sim_prefix}{text}");
        publish(log, sim_node::NAME, text, Level::Info);
    }
    // What would go wrong with the real robot: the simulated one runs.
    if let Some(parts) = &robot.parts {
        for warning in parts.checks() {
            diagnose::print_part(&warning);
            publish(log, RUN_LABEL, &warning.to_string(), Level::Warning);
        }
    }
    Ok(Some(sim))
}

/// What the simulator says of a robot made of parts: how fast it goes
/// and why, what its lidars are, and its notes.
fn parts_lines(parts: &kodora_parts::Assembly) -> Vec<String> {
    let mut lines = Vec::new();
    match &parts.drive {
        Some(drive) => {
            lines.push(format!(
                "{}: top speed {:.2} m/s, turns at up to {:.1} rad/s",
                drive.key, drive.max_speed, drive.max_turn
            ));
            lines.push(format!("  because {}", drive.explain()));
            if drive.encoder_step.is_none() {
                lines.push(format!(
                    "{}: its motors ({}) have no encoders: no {}",
                    drive.key,
                    drive.motors.id,
                    drive.topic("odom")
                ));
            }
        }
        None => lines.push(
            "the robot stays where it is: only wheels on motors, on both sides, drive it"
                .to_owned(),
        ),
    }
    for lidar in &parts.lidars {
        lines.push(format!(
            "{}: {} on {}, {:.1} Hz, {} rays, {} to {} m",
            lidar.key,
            lidar.part.name,
            lidar.topic("scan"),
            lidar.config.rate,
            lidar.config.rays,
            lidar.config.range_min,
            lidar.config.range_max
        ));
    }
    lines.push(format!("robot: {}", parts.budget().text()));
    // What the robot does not do as it may seem: wheels that do not
    // drive, a lidar that leans.
    lines.extend(parts.notes.iter().map(|note| format!("note: {note}")));
    lines
}

/// Starts every node of robot.yaml.
fn start_nodes(
    robot: &Robot,
    python: &Path,
    endpoint: &str,
    prefixes: &mut Prefixes,
    log: &Log,
) -> Result<Vec<RunningNode>, CliError> {
    let mut nodes = Vec::with_capacity(robot.nodes.len());
    for config in &robot.nodes {
        let prefix = prefixes.next(&config.name);
        let child = spawn_node(python, &robot.root, config, endpoint)?;
        let text = format!("started ({})", config.program.label());
        anstream::println!("{prefix}{text}");
        publish(log, &config.name, &text, Level::Info);
        nodes.push(RunningNode::new(config.name.clone(), prefix, child, log));
    }
    Ok(nodes)
}

/// The simulator and the nodes of one robot.yaml: replaced when the robot
/// restarts.
struct Started {
    simulator: Option<SimNode>,
    ros: Option<RosBridge>,
    nodes: Vec<RunningNode>,
}

impl Started {
    /// Stops the simulator once the nodes have stopped. Returns whether a
    /// node crashed.
    fn end(&mut self) -> bool {
        if let Some(ros) = self.ros.take() {
            ros.stop();
        }
        if let Some(simulator) = self.simulator.take() {
            simulator.stop();
        }
        for node in &mut self.nodes {
            node.finish();
        }
        self.nodes.iter().any(|node| node.crashed)
    }
}

/// Closes the window, if it is still open.
fn close_window(window: &mut Option<RunningNode>) {
    if let Some(window) = window {
        window.kill();
        while window.status.is_none() {
            window.poll(true);
            thread::sleep(Duration::from_millis(20));
        }
        window.finish();
    }
}

/// What the tools asked `kd run` (`kd stop`, `kd restart`, the window's
/// buttons): see [`lifecycle`].
#[derive(Default)]
struct Requests {
    stop: AtomicBool,
    /// robot.yaml, read again for a restart.
    restart: Mutex<Option<Robot>>,
}

/// Answers the requests of the tools. `reload` reads robot.yaml again: if
/// it has an error, the restart is refused and the robot keeps running as
/// it was.
fn answer_requests(
    requests: &Arc<Requests>,
    node: &Node,
    log: Log,
    reload: impl Fn() -> Result<Robot, CliError> + Send + Sync + 'static,
) -> Vec<Offer> {
    let mut answers = Vec::new();
    // Each answer runs on a Zenoh thread, and owns its handle on the
    // requests (an `Arc` is a shared pointer).
    let to_stop = Arc::clone(requests);
    let stop = node.offer(lifecycle::STOP_REQUEST, move || {
        to_stop.stop.store(true, Ordering::SeqCst);
        RequestAnswer::default().to_json()
    });
    let to_restart = Arc::clone(requests);
    let restart = node.offer(lifecycle::RESTART_REQUEST, move || {
        let answer = match reload() {
            Ok(robot) => {
                *lock(&to_restart.restart) = Some(robot);
                RequestAnswer::default()
            }
            Err(err) => {
                let text = format!("cannot restart: {err}\nThe robot keeps running as it was.");
                anstream::eprintln!("{text}");
                publish(&log, RUN_LABEL, &text, Level::Error);
                RequestAnswer {
                    error: Some(err.to_string()),
                }
            }
        };
        answer.to_json()
    });
    // Without them, the robot runs anyway: Ctrl+C still stops it.
    answers.extend(stop.ok());
    answers.extend(restart.ok());
    answers
}

/// Why the nodes of the robot stopped.
enum Ending {
    /// `kd run` ends.
    Stop,
    /// The robot restarts with this robot.yaml.
    Restart(Box<Robot>),
}

/// What makes the robot stop or restart.
struct Control<'a> {
    interrupts: Interrupts,
    requests: Arc<Requests>,
    run_node: Option<&'a Node>,
    log: Log,
}

impl Control<'_> {
    /// Says that the robot stops or restarts, and asks the nodes to end.
    /// Returns whether they could be asked.
    fn announce(&self, ending: &Ending) -> bool {
        let text = match ending {
            Ending::Stop => "Stopping…",
            Ending::Restart(_) => "Restarting…",
        };
        anstream::println!("{text}");
        publish(&self.log, RUN_LABEL, text, Level::Info);
        self.ask_nodes_to_end()
    }

    /// Asks the nodes to end (`kd/@shutdown`). Returns whether they could
    /// be asked.
    fn ask_nodes_to_end(&self) -> bool {
        self.run_node
            .is_some_and(|node| node.request_shutdown().is_ok())
    }
}

/// Watches the nodes of the robot until it stops or restarts. When it does,
/// the nodes are asked to end, and the ones still running after
/// [`GRACE_PERIOD`] are killed.
fn supervise(
    started: &mut Started,
    window: &mut Option<RunningNode>,
    control: &Control,
    mut watcher: Option<&mut Watcher>,
) -> Ending {
    let mut stopping: Option<(Instant, Ending)> = None;
    // When the nodes were last asked to end.
    let mut asked: Option<Instant> = None;
    loop {
        // Look for Ctrl+C *before* looking at the nodes: they receive Ctrl+C
        // too and may already have quit, and they must then be reported as
        // stopped, not as exited on their own.
        let presses = control.interrupts.count();
        let stop = presses > 0
            || control.interrupts.time_is_up()
            || window.as_ref().is_some_and(RunningNode::closed_by_user)
            || control.requests.stop.load(Ordering::SeqCst);
        let restart = if stop || stopping.is_some() {
            None
        } else {
            lock(&control.requests.restart).take()
        };
        match &mut stopping {
            None => {
                let ending = if stop {
                    Some(Ending::Stop)
                } else {
                    restart.map(|robot| Ending::Restart(Box::new(robot)))
                };
                if let Some(ending) = ending {
                    let told = control.announce(&ending);
                    if told {
                        asked = Some(Instant::now());
                    } else if presses == 0 {
                        // Nobody told the nodes to stop: no need to wait.
                        for node in &mut started.nodes {
                            node.kill();
                        }
                    }
                    stopping = Some((Instant::now(), ending));
                }
            }
            // Stopping wins over restarting.
            Some((_, ending @ Ending::Restart(_))) if stop => {
                anstream::println!("Stopping…");
                *ending = Ending::Stop;
            }
            Some(_) => {}
        }
        // A node that was just starting may have missed the request (its
        // listener was not known to the router yet): ask again.
        if let Some(at) = asked
            && at.elapsed() >= ASK_AGAIN
            && control.ask_nodes_to_end()
        {
            asked = Some(Instant::now());
        }
        if let Some((since, _)) = &stopping
            && (since.elapsed() >= GRACE_PERIOD || presses > 1)
        {
            for node in &mut started.nodes {
                node.kill();
            }
        }
        for node in started.nodes.iter_mut().chain(window.as_mut()) {
            node.poll(stopping.is_some());
        }
        if stopping.is_none()
            && let Some(watcher) = watcher.as_mut()
        {
            watcher.report_new_problems();
        }
        // Without nodes left, stop; but the simulator keeps running until
        // Ctrl+C (the robot can still be driven with the keyboard).
        let all_exited = started.nodes.iter().all(|node| node.status.is_some());
        if all_exited && (started.simulator.is_none() || stopping.is_some()) {
            return stopping.map_or(Ending::Stop, |(_, ending)| ending);
        }
        thread::sleep(Duration::from_millis(50));
    }
}

/// The port of ROS 2's router when it is on this computer (`ros:` in
/// robot.yaml). Kodora's router leaves it free: else, started first, it
/// would take it, and the bridge would find Kodora's router there instead
/// of ROS 2's.
fn ros_port(ros: Option<&RosConfig>) -> Option<u16> {
    let (host, port) = ros?.router.rsplit_once(':')?;
    let host = host.trim_start_matches('[').trim_end_matches(']');
    let here = host.eq_ignore_ascii_case("localhost")
        || host
            .parse::<std::net::IpAddr>()
            .is_ok_and(|ip| ip.is_loopback() || ip.is_unspecified());
    if here { port.parse().ok() } else { None }
}

/// Starts the router: on `127.0.0.1` only, or visible from the local
/// network, on another port than `ros` (ROS 2's router on this computer).
fn start_router(network: bool, ros: Option<u16>) -> Result<Router, CliError> {
    if !network {
        return Router::start_on_free_port().map_err(CliError::from);
    }
    Router::start_network_except(ros).map_err(|err| {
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
    let mut sync = sync_command(root, kodora_project::python::installed_python().as_deref());
    children::hide_console(&mut sync);
    let status = sync.status().map_err(uv_missing)?;
    if !status.success() {
        return Err(
            CliError::new("KD0702", "`uv sync` failed (see the messages above)").with_fix(format!(
                "check `pyproject.toml` in {}; run `kd doctor` for a full check",
                root.display()
            )),
        );
    }
    let mut find_python = Command::new("uv");
    find_python
        .args([
            "run",
            "--no-sync",
            "python",
            "-c",
            "import sys; print(sys.executable)",
        ])
        .current_dir(root);
    children::hide_console(&mut find_python);
    let output = find_python.output().map_err(uv_missing)?;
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

/// `uv sync` for the project in `root`. With `python` (the Python where
/// Kodora is installed), the project's environment uses the same one: it
/// takes the same Kodora wheels (a 32-bit Python first in the PATH would
/// refuse a 64-bit wheel), and nothing more is downloaded. uv recreates the
/// environment if it was made with another Python.
fn sync_command(root: &Path, python: Option<&Path>) -> Command {
    let mut sync = Command::new("uv");
    sync.args(["sync", "--quiet"]).current_dir(root);
    if let Some(python) = python {
        sync.arg("--python").arg(python);
    }
    sync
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
        .args(config.program.python_args())
        .current_dir(root)
        .env(kodora_core::ENDPOINT_ENV, endpoint)
        .env("KODORA_NODE_NAME", &config.name)
        .env("KODORA_NODE_PROGRAM", config.program.label())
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
    fn the_network_router_leaves_ros_2_s_port_on_this_computer() {
        let port = |router: &str| {
            ros_port(Some(&RosConfig {
                router: router.to_owned(),
                domain: 0,
            }))
        };
        assert_eq!(ros_port(None), None);
        assert_eq!(port("127.0.0.1:7447"), Some(7447));
        assert_eq!(port("localhost:7450"), Some(7450));
        assert_eq!(port("[::1]:7447"), Some(7447));
        // ROS 2 on another computer: this one's port 7447 is free for
        // Kodora.
        assert_eq!(port("192.168.1.20:7447"), None);
        assert_eq!(port("wsl:7447"), None);
    }

    #[test]
    fn the_project_uses_the_python_where_kodora_is_installed() {
        let args = |command: &Command| -> Vec<String> {
            command
                .get_args()
                .map(|arg| arg.to_string_lossy().into_owned())
                .collect()
        };
        let root = Path::new("project");
        let python = Path::new("kodora").join("python.exe");
        let sync = sync_command(root, Some(&python));
        assert_eq!(
            args(&sync),
            ["sync", "--quiet", "--python", &python.to_string_lossy()]
        );
        assert_eq!(sync.get_current_dir(), Some(root));
        // A `kd` built from source: uv chooses.
        assert_eq!(args(&sync_command(root, None)), ["sync", "--quiet"]);
    }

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

    #[test]
    fn the_simulator_explains_the_robot_made_of_parts() {
        let entries = |yaml: &str| serde_saphyr::from_str(yaml).unwrap();
        let library = kodora_parts::Library::builtin();
        let robot = kodora_parts::Assembly::build(
            &entries(
                "base: { part: chassis-2wd-acrylic }\n\
                 motor_left: { part: tt-motor-1-48, at: motor_left }\n\
                 motor_right: { part: tt-motor-1-48, at: motor_right }\n\
                 wheel_left: { part: wheel-65mm, on: motor_left }\n\
                 wheel_right: { part: wheel-65mm, on: motor_right }\n",
            ),
            library,
        )
        .unwrap();
        let lines = parts_lines(&robot);
        assert!(
            lines[0].starts_with("base: top speed 0.85 m/s"),
            "{lines:?}"
        );
        assert!(
            lines[1].starts_with("  because nothing powers `motor_left`"),
            "{lines:?}"
        );
        assert!(
            lines[2].ends_with("have no encoders: no /odom"),
            "{lines:?}"
        );

        // One wheel: it does not drive, and says why.
        let robot = kodora_parts::Assembly::build(
            &entries(
                "base: { part: chassis-2wd-acrylic }\n\
                 motor: { part: tt-motor-1-48, at: motor_left }\n\
                 wheel: { part: wheel-65mm, on: motor }\n",
            ),
            library,
        )
        .unwrap();
        let lines = parts_lines(&robot);
        assert_eq!(
            lines[0],
            "the robot stays where it is: only wheels on motors, on both sides, drive it"
        );
        // What it weighs and costs, then why.
        assert_eq!(lines[1], "robot: 0.15 kg, about 17 EUR");
        assert!(
            lines[2].starts_with("note: the wheels on motors (`wheel`) are on one side only"),
            "{lines:?}"
        );
    }
}

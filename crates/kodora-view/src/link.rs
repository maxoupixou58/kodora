//! The window's connection to the robot.
//!
//! - It follows the nodes ([`Graph`]) and the output of `kd run`
//!   ([`LogFeed`]).
//! - It measures the rate of every topic and keeps its latest message
//!   ([`TopicWatch`]).
//! - It finds the problems of the system, as `kd run` does
//!   ([`kodora_core::diagnose`]).
//! - When a simulator runs, it gets its world, listens to its topics in a
//!   background thread and sends keyboard commands. When the simulator
//!   starts again (the robot restarted), it gets its world again: it may
//!   have changed.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;
use std::time::{Duration, Instant};

use eframe::egui;
use kodora_core::diagnose::{self, Warning};
use kodora_core::graph::{Graph, NodeInfo, TopicSummary, topics};
use kodora_core::log::LogFeed;
use kodora_core::msgs::{JointState, LaserScan, Message, Odometry, Pose, Range, Twist};
use kodora_core::{Inbox, Node, Publisher, Subscriber};
use kodora_sim::SimInfo;
use kodora_sim::geometry::Point;

use crate::watch::TopicWatch;

/// Name of the window's node. It starts with `_`: the window is a tool,
/// hidden from `kd node list` (several windows may be open at once).
pub const NAME: &str = "_view";

/// Names of the simulator's node (see `kd run`): `sim`, or `_sim` beside
/// the nodes of a robot made of parts.
const SIMULATORS: [&str; 2] = [
    kodora_project::plan::SIMULATOR,
    kodora_project::plan::HIDDEN_SIMULATOR,
];

/// How many past positions are kept to draw the robot's path.
const TRAIL_LENGTH: usize = 2000;
/// A new point is added to the path after the robot moved this far (m).
const TRAIL_STEP: f64 = 0.02;
/// How long to wait for the simulator's world.
const WORLD_WAIT: Duration = Duration::from_secs(1);
/// The simulator thread looks at least this often whether the window
/// closed.
const LISTEN_STEP: Duration = Duration::from_millis(200);

/// The latest data received from the simulated robot.
#[derive(Debug, Default, Clone)]
pub struct Latest {
    pub pose: Option<Pose>,
    pub odometry: Option<Odometry>,
    /// The latest scan of each lidar (in the order of
    /// [`kodora_sim::RobotTopics::scans`]), and where the robot was when it
    /// was taken: the robot may have turned since, and the scan must be
    /// drawn from there.
    pub scans: Vec<Option<(Pose, LaserScan)>>,
    /// Where its servos are (`/joint_states`), if it has some.
    pub joints: Option<JointState>,
    /// The latest measure of each distance sensor (in the order of
    /// [`kodora_sim::RobotTopics::ranges`]).
    pub ranges: Vec<Option<Range>>,
    /// Where the robot went, oldest first.
    pub trail: VecDeque<Point>,
    pub last_message: Option<Instant>,
}

/// The simulator, once found.
struct SimLink {
    info: Arc<SimInfo>,
    teleop: Publisher,
    // Dropping them would end the subscriptions.
    _subscribers: Vec<Subscriber>,
}

/// Ids of the subscriptions to the simulator's topics.
struct SimTopics {
    pose: u64,
    /// `None`: the robot has no odometry.
    odom: Option<u64>,
    /// One per lidar.
    scans: Vec<u64>,
    /// `None`: the robot has no servos.
    joints: Option<u64>,
    /// One per distance sensor.
    ranges: Vec<u64>,
}

/// What the window and its simulator thread share.
#[derive(Default)]
struct Shared {
    sim: Mutex<Option<SimLink>>,
    latest: Mutex<Latest>,
    /// Counts the simulators seen: when it changes, the thread gets the
    /// world of the new one.
    simulators: AtomicU64,
    /// The link was dropped: the thread ends.
    closed: AtomicBool,
}

pub struct Link {
    node: Arc<Node>,
    graph: Graph,
    logs: LogFeed,
    topics: TopicWatch,
    shared: Arc<Shared>,
    /// Id of the simulator's node seen last.
    simulator_id: Option<String>,
    checks: Checks,
}

impl Drop for Link {
    fn drop(&mut self) {
        // The thread holds its own handle on `shared`: tell it to end.
        self.shared.closed.store(true, Ordering::SeqCst);
    }
}

/// When the system was last checked for problems.
struct Checks {
    warnings: Vec<Warning>,
    /// [`Graph::changes`] seen last, and when it changed.
    changes: u64,
    changed_at: Instant,
    checked: bool,
}

impl Link {
    /// Connects to the router. Fails early, with a clear error, when no
    /// robot is running.
    pub fn connect(endpoint: &str) -> kodora_core::Result<Self> {
        let node = Arc::new(Node::connect(NAME, endpoint)?);
        node.set_program("window");
        let graph = Graph::watch(&node)?;
        // The window repaints regularly: no need to be told of new lines.
        let logs = LogFeed::follow(&node, || {})?;
        Ok(Self {
            topics: TopicWatch::default(),
            checks: Checks {
                warnings: Vec::new(),
                changes: graph.changes(),
                changed_at: Instant::now(),
                checked: false,
            },
            node,
            graph,
            logs,
            shared: Arc::new(Shared::default()),
            simulator_id: None,
        })
    }

    /// Starts following the simulator in a background thread; `ctx` is
    /// asked to repaint the window when new data arrives. The thread ends
    /// when the link is dropped.
    pub fn start(&mut self, ctx: egui::Context) -> std::io::Result<()> {
        let node = Arc::clone(&self.node);
        let shared = Arc::clone(&self.shared);
        thread::Builder::new()
            .name("kodora-view-link".to_owned())
            .spawn(move || follow_simulator(&node, &shared, &ctx))?;
        Ok(())
    }

    /// Notices a simulator that (re)started; call it once per frame.
    pub fn refresh(&mut self) {
        let id = self
            .graph
            .nodes()
            .into_iter()
            .find(|node| SIMULATORS.contains(&node.name.as_str()))
            .map(|node| node.id);
        if id.is_some() && id != self.simulator_id {
            self.simulator_id = id;
            self.shared.simulators.fetch_add(1, Ordering::SeqCst);
        }
    }

    /// The window's own node, to set parameters and call services.
    pub fn node(&self) -> &Arc<Node> {
        &self.node
    }

    /// The problems of the system, as `kd run` reports them. The system is
    /// checked once it has not changed for a moment: nodes that are
    /// starting have not declared everything yet.
    pub fn warnings(&mut self) -> &[Warning] {
        let checks = &mut self.checks;
        let changes = self.graph.changes();
        if changes != checks.changes {
            checks.changes = changes;
            checks.changed_at = Instant::now();
            checks.checked = false;
        }
        if !checks.checked && checks.changed_at.elapsed() >= diagnose::QUIET_TIME {
            // With the hidden nodes: the window publishes `/cmd_vel/teleop`.
            checks.warnings = diagnose::check(&self.graph.nodes());
            checks.checked = true;
        }
        &checks.warnings
    }

    /// The running nodes, without the tools' hidden ones.
    pub fn nodes(&self) -> Vec<NodeInfo> {
        self.graph
            .nodes()
            .into_iter()
            .filter(|node| !node.is_hidden())
            .collect()
    }

    /// The topics of `nodes`; also keeps watching them.
    pub fn topics(&mut self, nodes: &[NodeInfo]) -> Vec<TopicSummary> {
        let summaries = topics(nodes);
        self.topics.follow(&self.node, &summaries);
        summaries
    }

    pub fn topic_watch(&self) -> &TopicWatch {
        &self.topics
    }

    pub fn logs(&self) -> &LogFeed {
        &self.logs
    }

    /// The simulator's world, once known.
    pub fn sim(&self) -> Option<Arc<SimInfo>> {
        lock(&self.shared.sim)
            .as_ref()
            .map(|sim| Arc::clone(&sim.info))
    }

    /// A copy of the latest data of the simulated robot.
    pub fn latest(&self) -> Latest {
        lock(&self.shared.latest).clone()
    }

    /// Sends a keyboard command to the simulator.
    pub fn drive(&self, command: Twist) {
        if let Some(sim) = lock(&self.shared.sim).as_ref() {
            // A lost keyboard command is not worth stopping the window for.
            let _ = sim.teleop.publish(&command.to_value());
        }
    }
}

/// Follows the simulator until the link is dropped: gets the world of
/// each new simulator, then receives its messages.
fn follow_simulator(node: &Node, shared: &Shared, ctx: &egui::Context) {
    // The simulator whose world is shown (0: none yet).
    let mut shown = 0;
    let mut topics: Option<(Inbox, SimTopics)> = None;
    while !shared.closed.load(Ordering::SeqCst) {
        let seen = shared.simulators.load(Ordering::SeqCst);
        if seen != shown {
            // A new simulator: its world may not be offered yet.
            match connect_simulator(node, shared) {
                Some(found) => {
                    topics = Some(found);
                    shown = seen;
                    ctx.request_repaint();
                }
                None => thread::sleep(LISTEN_STEP),
            }
            continue;
        }
        match &topics {
            Some((inbox, ids)) => receive(inbox, ids, &shared.latest, ctx),
            None => thread::sleep(LISTEN_STEP),
        }
    }
}

/// Gets the simulator's world, then subscribes to its topics. `None` if
/// it does not answer yet, or if the connection is gone.
fn connect_simulator(node: &Node, shared: &Shared) -> Option<(Inbox, SimTopics)> {
    let info = node
        .fetch("sim/world", WORLD_WAIT)
        .ok()
        .flatten()
        .and_then(|json| serde_json::from_slice::<SimInfo>(&json).ok())?;
    let inbox = Inbox::new();
    let pose = node.subscriber("sim/pose", Pose::schema(), &inbox).ok()?;
    let odom = match &info.topics.odom {
        Some(topic) => Some(node.subscriber(topic, Odometry::schema(), &inbox).ok()?),
        None => None,
    };
    let joints = match &info.topics.joints {
        Some(topic) => Some(node.subscriber(topic, JointState::schema(), &inbox).ok()?),
        None => None,
    };
    let mut scans = Vec::new();
    for scan in &info.topics.scans {
        scans.push(
            node.subscriber(&scan.topic, LaserScan::schema(), &inbox)
                .ok()?,
        );
    }
    let mut ranges = Vec::new();
    for range in &info.topics.ranges {
        ranges.push(
            node.subscriber(&range.topic, Range::schema(), &inbox)
                .ok()?,
        );
    }
    let ids = SimTopics {
        pose: pose.id(),
        odom: odom.as_ref().map(Subscriber::id),
        scans: scans.iter().map(Subscriber::id).collect(),
        joints: joints.as_ref().map(Subscriber::id),
        ranges: ranges.iter().map(Subscriber::id).collect(),
    };
    let mut subscribers = vec![pose];
    subscribers.extend(odom);
    subscribers.extend(joints);
    subscribers.extend(scans);
    subscribers.extend(ranges);
    let teleop = node.publisher("cmd_vel/teleop", Twist::schema()).ok()?;
    *lock(&shared.sim) = Some(SimLink {
        info: Arc::new(info),
        teleop,
        _subscribers: subscribers,
    });
    // The robot starts again from the start: forget its old path.
    *lock(&shared.latest) = Latest::default();
    Some((inbox, ids))
}

/// Receives one message of the simulator, if one comes soon.
fn receive(inbox: &Inbox, ids: &SimTopics, latest: &Mutex<Latest>, ctx: &egui::Context) {
    let Some(received) = inbox.recv_timeout(LISTEN_STEP) else {
        return;
    };
    let Ok(value) = received.result else {
        return;
    };
    let mut latest = lock(latest);
    if received.subscriber == ids.pose {
        if let Some(pose) = Pose::from_value(&value) {
            let here = Point::new(pose.position.x, pose.position.y);
            let moved = latest
                .trail
                .back()
                .is_none_or(|last| (here - *last).length() >= TRAIL_STEP);
            if moved {
                latest.trail.push_back(here);
                if latest.trail.len() > TRAIL_LENGTH {
                    latest.trail.pop_front();
                }
            }
            latest.pose = Some(pose);
        }
    } else if Some(received.subscriber) == ids.odom {
        latest.odometry = Odometry::from_value(&value);
    } else if Some(received.subscriber) == ids.joints {
        latest.joints = JointState::from_value(&value);
    } else if let Some(index) = ids.scans.iter().position(|id| *id == received.subscriber) {
        // The simulator publishes the pose just before each scan.
        let scan = LaserScan::from_value(&value);
        if latest.scans.len() < ids.scans.len() {
            latest.scans.resize(ids.scans.len(), None);
        }
        latest.scans[index] = latest.pose.zip(scan);
    } else if let Some(index) = ids.ranges.iter().position(|id| *id == received.subscriber) {
        if latest.ranges.len() < ids.ranges.len() {
            latest.ranges.resize(ids.ranges.len(), None);
        }
        latest.ranges[index] = Range::from_value(&value);
    }
    latest.last_message = Some(Instant::now());
    drop(latest);
    ctx.request_repaint();
}

/// Locks a mutex, even if another thread panicked while holding it.
fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

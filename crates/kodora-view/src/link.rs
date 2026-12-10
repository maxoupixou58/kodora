//! The window's connection to the robot.
//!
//! - It follows the nodes ([`Graph`]) and the output of `kd run`
//!   ([`LogFeed`]).
//! - It measures the rate of every topic and keeps its latest message
//!   ([`TopicWatch`]).
//! - It finds the problems of the system, as `kd run` does
//!   ([`kodora_core::diagnose`]).
//! - When a simulator runs, it gets its world, listens to its topics in a
//!   background thread and sends keyboard commands.

use std::collections::VecDeque;
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;
use std::time::{Duration, Instant};

use eframe::egui;
use kodora_core::diagnose::{self, Warning};
use kodora_core::graph::{Graph, NodeInfo, TopicSummary, topics};
use kodora_core::log::LogFeed;
use kodora_core::msgs::{LaserScan, Message, Odometry, Pose, Twist};
use kodora_core::{Inbox, Node, Publisher, Subscriber};
use kodora_sim::SimInfo;
use kodora_sim::geometry::Point;

use crate::watch::TopicWatch;

/// Name of the window's node. It starts with `_`: the window is a tool,
/// hidden from `kd node list` (several windows may be open at once).
pub const NAME: &str = "_view";

/// How many past positions are kept to draw the robot's path.
const TRAIL_LENGTH: usize = 2000;
/// A new point is added to the path after the robot moved this far (m).
const TRAIL_STEP: f64 = 0.02;
/// How often the window asks whether a simulator runs, until one does.
const SIM_POLL: Duration = Duration::from_secs(1);

/// The latest data received from the simulated robot.
#[derive(Debug, Default, Clone)]
pub struct Latest {
    pub pose: Option<Pose>,
    pub odometry: Option<Odometry>,
    /// The latest scan, and where the robot was when it was taken: the
    /// robot may have turned since, and the scan must be drawn from there.
    pub scan: Option<(Pose, LaserScan)>,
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
    odom: u64,
    scan: u64,
}

pub struct Link {
    node: Arc<Node>,
    graph: Graph,
    logs: LogFeed,
    topics: TopicWatch,
    sim: Arc<Mutex<Option<SimLink>>>,
    latest: Arc<Mutex<Latest>>,
    checks: Checks,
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
            sim: Arc::new(Mutex::new(None)),
            latest: Arc::new(Mutex::new(Latest::default())),
        })
    }

    /// Starts looking for a simulator in a background thread; `ctx` is
    /// asked to repaint the window when new data arrives.
    pub fn start(&mut self, ctx: egui::Context) -> std::io::Result<()> {
        let node = Arc::clone(&self.node);
        let sim = Arc::clone(&self.sim);
        let latest = Arc::clone(&self.latest);
        thread::Builder::new()
            .name("kodora-view-link".to_owned())
            .spawn(move || {
                let Some((inbox, ids)) = find_simulator(&node, &sim) else {
                    return;
                };
                ctx.request_repaint();
                listen(&inbox, &ids, &latest, &ctx);
            })?;
        Ok(())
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
        lock(&self.sim).as_ref().map(|sim| Arc::clone(&sim.info))
    }

    /// A copy of the latest data of the simulated robot.
    pub fn latest(&self) -> Latest {
        lock(&self.latest).clone()
    }

    /// Sends a keyboard command to the simulator.
    pub fn drive(&self, command: Twist) {
        if let Some(sim) = lock(&self.sim).as_ref() {
            // A lost keyboard command is not worth stopping the window for.
            let _ = sim.teleop.publish(&command.to_value());
        }
    }
}

/// Waits until a simulator runs, then subscribes to its topics. `None` if
/// the subscriptions fail (the connection is gone).
fn find_simulator(node: &Node, sim: &Mutex<Option<SimLink>>) -> Option<(Inbox, SimTopics)> {
    let info = loop {
        let started = Instant::now();
        let found = node
            .fetch("sim/world", SIM_POLL)
            .ok()
            .flatten()
            .and_then(|json| serde_json::from_slice::<SimInfo>(&json).ok());
        if let Some(info) = found {
            break info;
        }
        thread::sleep(SIM_POLL.saturating_sub(started.elapsed()));
    };
    let inbox = Inbox::new();
    let subscribers = vec![
        node.subscriber("sim/pose", Pose::schema(), &inbox).ok()?,
        node.subscriber("odom", Odometry::schema(), &inbox).ok()?,
        node.subscriber("scan", LaserScan::schema(), &inbox).ok()?,
    ];
    let ids = SimTopics {
        pose: subscribers[0].id(),
        odom: subscribers[1].id(),
        scan: subscribers[2].id(),
    };
    let teleop = node.publisher("cmd_vel/teleop", Twist::schema()).ok()?;
    *lock(sim) = Some(SimLink {
        info: Arc::new(info),
        teleop,
        _subscribers: subscribers,
    });
    Some((inbox, ids))
}

/// Receives the simulator's messages until the process ends (when the
/// window closes).
fn listen(inbox: &Inbox, ids: &SimTopics, latest: &Mutex<Latest>, ctx: &egui::Context) {
    loop {
        let Some(received) = inbox.recv_timeout(Duration::from_millis(200)) else {
            continue;
        };
        let Ok(value) = received.result else {
            continue;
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
        } else if received.subscriber == ids.odom {
            latest.odometry = Odometry::from_value(&value);
        } else if received.subscriber == ids.scan {
            // The simulator publishes the pose just before each scan.
            let scan = LaserScan::from_value(&value);
            latest.scan = latest.pose.zip(scan);
        }
        latest.last_message = Some(Instant::now());
        drop(latest);
        ctx.request_repaint();
    }
}

/// Locks a mutex, even if another thread panicked while holding it.
fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

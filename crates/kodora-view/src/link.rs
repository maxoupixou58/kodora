//! The window's connection to the robot: it listens to the simulator's
//! topics in a background thread and sends keyboard commands.

use std::collections::VecDeque;
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;
use std::time::{Duration, Instant};

use eframe::egui;
use kodora_core::msgs::{LaserScan, Message, Odometry, Pose, Twist};
use kodora_core::{Inbox, Node, Publisher, Subscriber};
use kodora_sim::geometry::Point;

/// Name of the window's node. It starts with `_`: the window is a tool,
/// hidden from `kd node list` (several windows may be open at once).
pub const NAME: &str = "_view";

/// How many past positions are kept to draw the robot's path.
const TRAIL_LENGTH: usize = 2000;
/// A new point is added to the path after the robot moved this far (m).
const TRAIL_STEP: f64 = 0.02;

/// The latest data received from the robot.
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

pub struct Link {
    node: Arc<Node>,
    latest: Arc<Mutex<Latest>>,
    teleop: Publisher,
    inbox: Option<Inbox>,
    subscribers: Vec<Subscriber>,
}

impl Link {
    /// Connects to the router. Fails early, with a clear error, when no
    /// robot is running.
    pub fn connect(endpoint: &str) -> kodora_core::Result<Self> {
        let node = Arc::new(Node::connect(NAME, endpoint)?);
        node.set_program("window");
        let inbox = Inbox::new();
        let subscribers = vec![
            node.subscriber("sim/pose", Pose::schema(), &inbox)?,
            node.subscriber("odom", Odometry::schema(), &inbox)?,
            node.subscriber("scan", LaserScan::schema(), &inbox)?,
        ];
        let teleop = node.publisher("cmd_vel/teleop", Twist::schema())?;
        Ok(Self {
            node,
            latest: Arc::new(Mutex::new(Latest::default())),
            teleop,
            inbox: Some(inbox),
            subscribers,
        })
    }

    /// Starts receiving in a background thread; `ctx` is asked to repaint
    /// the window when new data arrives.
    pub fn start(&mut self, ctx: egui::Context) -> std::io::Result<()> {
        let Some(inbox) = self.inbox.take() else {
            return Ok(()); // already started
        };
        let ids: Vec<u64> = self.subscribers.iter().map(Subscriber::id).collect();
        let latest = Arc::clone(&self.latest);
        // The thread keeps the node alive while it runs.
        let node = Arc::clone(&self.node);
        thread::Builder::new()
            .name("kodora-view-link".to_owned())
            .spawn(move || {
                let _node = node;
                listen(&inbox, &ids, &latest, &ctx);
            })?;
        Ok(())
    }

    /// A copy of the latest data.
    pub fn latest(&self) -> Latest {
        lock(&self.latest).clone()
    }

    /// Sends a keyboard command to the simulator.
    pub fn drive(&self, command: Twist) {
        // A lost keyboard command is not worth stopping the window for.
        let _ = self.teleop.publish(&command.to_value());
    }
}

/// Receives messages until the process ends (when the window closes).
fn listen(inbox: &Inbox, ids: &[u64], latest: &Mutex<Latest>, ctx: &egui::Context) {
    let &[pose_id, odom_id, scan_id] = ids else {
        return;
    };
    loop {
        let Some(received) = inbox.recv_timeout(Duration::from_millis(200)) else {
            continue;
        };
        let Ok(value) = received.result else {
            continue;
        };
        let mut latest = lock(latest);
        if received.subscriber == pose_id {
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
        } else if received.subscriber == odom_id {
            latest.odometry = Odometry::from_value(&value);
        } else if received.subscriber == scan_id {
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
fn lock(mutex: &Mutex<Latest>) -> MutexGuard<'_, Latest> {
    mutex
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

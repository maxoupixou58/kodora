//! The simulator node that `kd run` starts when `robot.yaml` has a
//! `simulator:` section.
//!
//! It runs in a thread of `kd run` and talks through the same router as the
//! Python nodes:
//!
//! | topic            | message     | rate  |                                   |
//! |------------------|-------------|-------|-----------------------------------|
//! | `/scan`          | `LaserScan` | 10 Hz | what the lidar sees               |
//! | `/odom`          | `Odometry`  | 25 Hz | where the wheels say the robot is |
//! | `/sim/pose`      | `Pose`      | 50 Hz | where the robot really is         |
//! | `/cmd_vel`       | `Twist`     | in    | speed commands from the nodes     |
//! | `/cmd_vel/teleop`| `Twist`     | in    | keyboard commands (they win)      |
//!
//! It also offers the service `/sim/reset` (`Empty` → `Empty`), which puts
//! the robot back at the start, and sends the world to the window on
//! request (`kd/@sim/world`, see [`SimInfo`]).

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant};

use kodora_core::log::{Level, LogBook};
use kodora_core::msgs::{Empty, LaserScan, Message, Odometry, Pose, Twist};
use kodora_core::{Inbox, Node, Offer, Publisher, Received, Service};
use kodora_sim::{SimConfig, SimInfo, Simulation};

use crate::error::CliError;
use kodora_project::config::SimulatorConfig;

/// Name of the simulator node.
pub const NAME: &str = kodora_project::plan::SIMULATOR;

/// Physics steps per second.
const RATE_HZ: u32 = 50;
/// Odometry is published every this many steps (25 Hz). The true pose is
/// published at every step, before the scan: so a scan always arrives right
/// after the pose it was taken from (the window draws them together).
const ODOM_EVERY: u64 = 2;
/// The lidar turns once every this many steps (10 Hz).
const SCAN_EVERY: u64 = 5;

/// The running simulator. Stop it with [`SimNode::stop`].
pub struct SimNode {
    stop: Arc<AtomicBool>,
    thread: Option<thread::JoinHandle<()>>,
}

/// Everything the simulator thread owns.
struct Running {
    sim: Simulation,
    // The node and the subscribers must stay alive while the thread runs.
    _node: Node,
    _subscribers: Vec<kodora_core::Subscriber>,
    _reset: Service,
    _world: Offer,
    inbox: Inbox,
    teleop: u64,
    scan: Publisher,
    odom: Publisher,
    pose: Publisher,
    prefix: String,
    log: Option<Arc<LogBook>>,
    reported_publish_error: bool,
}

impl SimNode {
    /// Creates the simulation, connects to the router and starts the
    /// simulator thread. `prefix` starts every line it prints; the lines
    /// are also published in `log`.
    pub fn start(
        config: &SimulatorConfig,
        endpoint: &str,
        prefix: String,
        log: Option<Arc<LogBook>>,
    ) -> Result<Self, CliError> {
        let sim = Simulation::new(
            config.world.clone(),
            SimConfig {
                noise: config.noise,
                ..SimConfig::default()
            },
        )?;
        let node = Node::connect(NAME, endpoint)?;
        node.set_program("simulator");
        let inbox = Inbox::new();
        let commands = node.subscriber("cmd_vel", Twist::schema(), &inbox)?;
        let teleop = node.subscriber("cmd_vel/teleop", Twist::schema(), &inbox)?;
        let reset = node.service("sim/reset", Empty::schema(), Empty::schema(), &inbox)?;
        let info = SimInfo {
            world: sim.world().clone(),
            robot_radius: sim.config().robot.radius,
        };
        // Serializing numbers and lists cannot fail.
        let world_json = serde_json::to_vec(&info).unwrap_or_default();
        let world = node.offer("sim/world", move || world_json.clone())?;
        let running = Running {
            sim,
            scan: node.publisher("scan", LaserScan::schema())?,
            odom: node.publisher("odom", Odometry::schema())?,
            pose: node.publisher("sim/pose", Pose::schema())?,
            teleop: teleop.id(),
            _subscribers: vec![commands, teleop],
            _reset: reset,
            _world: world,
            _node: node,
            inbox,
            prefix,
            log,
            reported_publish_error: false,
        };
        let stop = Arc::new(AtomicBool::new(false));
        let thread_stop = Arc::clone(&stop);
        let thread = thread::Builder::new()
            .name("kodora-sim".to_owned())
            .spawn(move || running.run(&thread_stop))
            .map_err(|err| CliError::new("KD0706", format!("cannot start the simulator: {err}")))?;
        Ok(Self {
            stop,
            thread: Some(thread),
        })
    }

    /// Stops the simulator and waits for its thread to end.
    pub fn stop(mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

impl Running {
    fn run(mut self, stop: &AtomicBool) {
        let step = Duration::from_secs(1) / RATE_HZ;
        let dt = step.as_secs_f64();
        let mut start = Instant::now();
        let mut steps: u64 = 0;
        while !stop.load(Ordering::SeqCst) {
            self.read_commands();
            let collisions = self.sim.collisions();
            self.sim.step(dt);
            steps += 1;
            if self.sim.collisions() > collisions {
                let pose = self.sim.pose();
                self.say(&format!(
                    "bump! the robot hit an obstacle at ({:.2}, {:.2})",
                    pose.position.x, pose.position.y
                ));
            }
            let pose = self.sim.pose();
            self.publish(Which::Pose, &pose.to_value());
            if steps.is_multiple_of(ODOM_EVERY) {
                let odometry = self.sim.odometry();
                self.publish(Which::Odom, &odometry.to_value());
            }
            if steps.is_multiple_of(SCAN_EVERY) {
                let scan = self.sim.scan();
                self.publish(Which::Scan, &scan.to_value());
            }
            // Keep pace with real time. After a long pause (computer
            // asleep...), start again from now instead of rushing.
            let target = start + step * (steps as u32);
            let now = Instant::now();
            if now > target + Duration::from_millis(500) {
                start = now;
                steps = 0;
            } else {
                thread::sleep(target.saturating_duration_since(now));
            }
        }
    }

    fn read_commands(&mut self) {
        while let Some(received) = self.inbox.try_recv() {
            if received.reply.is_some() {
                self.reset(received);
                continue;
            }
            match received.result {
                Ok(value) => {
                    if let Some(command) = Twist::from_value(&value) {
                        if received.subscriber == self.teleop {
                            self.sim.set_teleop(command);
                        } else {
                            self.sim.set_command(command);
                        }
                    }
                }
                Err(err) => self.say(&format!("error[{}]: {err}", err.code())),
            }
        }
    }

    /// Answers `/sim/reset`.
    fn reset(&mut self, received: Received) {
        let Some(responder) = received.reply else {
            return;
        };
        if let Err(err) = received.result {
            responder.fail(&err.to_string());
            return;
        }
        self.sim.reset();
        self.say("the robot is back at the start (/sim/reset)");
        if let Err(err) = responder.reply(&Empty.to_value()) {
            self.say(&format!("error[{}]: {err}", err.code()));
        }
    }

    fn publish(&mut self, which: Which, value: &kodora_core::Value) {
        let publisher = match which {
            Which::Scan => &self.scan,
            Which::Odom => &self.odom,
            Which::Pose => &self.pose,
        };
        let Err(err) = publisher.publish(value) else {
            return;
        };
        // Report the first problem only, not 25 times per second.
        if !self.reported_publish_error {
            self.reported_publish_error = true;
            self.say(&format!("error[{}]: {err}", err.code()));
        }
    }

    fn say(&self, line: &str) {
        anstream::println!("{}{line}", self.prefix);
        if let Some(log) = &self.log {
            let level = if line.starts_with("error[") {
                Level::Error
            } else {
                Level::Info
            };
            log.add(NAME, line, level);
        }
    }
}

#[derive(Clone, Copy)]
enum Which {
    Scan,
    Odom,
    Pose,
}

#[cfg(test)]
mod tests {
    use super::*;
    use kodora_core::Router;
    use kodora_core::graph::Graph;
    use std::path::Path;

    /// The window shows the simulator before it runs as it describes itself
    /// when it runs.
    #[test]
    fn the_planned_simulator_is_the_real_one() {
        let router = Router::start_on_free_port().unwrap();
        let world = kodora_sim::World::parse("size: [4, 3]\n", Path::new("w.yaml"), Path::new("."));
        let config = SimulatorConfig {
            world_file: "w.yaml".to_owned(),
            world: world.unwrap(),
            noise: false,
        };
        let sim = SimNode::start(&config, router.endpoint(), String::new(), None).unwrap();
        let viewer = Node::connect("_test", router.endpoint()).unwrap();
        let graph = Graph::watch(&viewer).unwrap();
        let deadline = Instant::now() + Duration::from_secs(10);
        let running = loop {
            let found = graph.nodes().into_iter().find(|node| node.name == NAME);
            if let Some(node) = found.filter(|node| !node.publishers.is_empty()) {
                break node;
            }
            assert!(Instant::now() < deadline, "the simulator did not show up");
            thread::sleep(Duration::from_millis(20));
        };
        sim.stop();
        let planned = kodora_project::plan::simulator();
        assert_eq!(running.program, planned.program);
        let sorted = |mut topics: Vec<kodora_core::graph::TopicInfo>| {
            topics.sort_by(|a, b| a.topic.cmp(&b.topic));
            topics
        };
        assert_eq!(sorted(running.publishers), sorted(planned.publishers));
        assert_eq!(sorted(running.subscribers), sorted(planned.subscribers));
        assert_eq!(running.services, planned.services);
    }
}

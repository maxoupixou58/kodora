//! The simulator that `kd run` starts when `robot.yaml` has a `simulator:`
//! section.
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
//!
//! Without `parts:`, one node `sim` does all of it. A robot made of parts
//! has one node per part instead, named as in `parts:`: each lidar
//! publishes its `/scan` at its own rate, the drive listens to `/cmd_vel`
//! and publishes `/odom` if its motors have encoders, with the topics
//! renamed by robot.yaml, each distance sensor publishes `/<sensor>/range`
//! (`Range`) and each IMU `/imu` (`Imu`) at their rates, and each servo
//! listens to `/<servo>/angle` (`Float64`, radians). The hidden node `_sim`
//! keeps `/sim/pose`,
//! `/sim/reset`, the world and the keyboard, and publishes where the servos
//! are on `/joint_states` (`JointState`, 25 Hz).

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant};

use kodora_core::log::{Level, LogBook};
use kodora_core::msgs::{
    Empty, Float64, Imu, JointState, LaserScan, Message, Odometry, Pose, Range, Twist,
};
use kodora_core::{Inbox, Node, Offer, Publisher, Received, Service};
use kodora_parts::Assembly;
use kodora_sim::{RobotTopics, SimConfig, SimInfo, Simulation};

use crate::error::CliError;
use kodora_project::config::SimulatorConfig;

/// Name of the simulator node.
pub const NAME: &str = kodora_project::plan::SIMULATOR;

/// Name of the simulator's own node beside the nodes of the parts: hidden,
/// so that the graph shows the parts.
pub const HIDDEN_NAME: &str = kodora_project::plan::HIDDEN_SIMULATOR;

/// Physics steps per second.
const RATE_HZ: u32 = 50;
/// Odometry is published every this many steps (25 Hz). The true pose is
/// published at every step, before the scans: so a scan always arrives
/// right after the pose it was taken from (the window draws them together).
const ODOM_EVERY: u64 = 2;

/// The running simulator. Stop it with [`SimNode::stop`].
pub struct SimNode {
    stop: Arc<AtomicBool>,
    thread: Option<thread::JoinHandle<()>>,
}

/// Everything the simulator thread owns.
struct Running {
    sim: Simulation,
    // The nodes and the subscribers must stay alive while the thread runs.
    _nodes: Vec<Node>,
    _subscribers: Vec<kodora_core::Subscriber>,
    _reset: Service,
    _world: Offer,
    inbox: Inbox,
    teleop: u64,
    pose: Publisher,
    /// `None`: the robot has no encoders.
    odom: Option<Publisher>,
    scans: Vec<Scan>,
    /// The distance sensors, and the IMUs (their `index` is unused: the
    /// simulator measures the robot's motion once for all).
    ranges: Vec<Scan>,
    imus: Vec<Scan>,
    /// The subscriber of each servo's angle, and the servo's index; where
    /// the servos are (`None`: the robot has none).
    servos: Vec<(u64, usize)>,
    joints: Option<Publisher>,
    /// The servos already told that they were asked too far.
    told: Vec<usize>,
    prefix: String,
    log: Option<Arc<LogBook>>,
    reported_publish_error: bool,
}

/// A sensor's publisher: it publishes the measures of the sensor `index`
/// of the simulation (a lidar's turns...), every `every` steps.
struct Scan {
    publisher: Publisher,
    index: usize,
    every: u64,
}

impl SimNode {
    /// Creates the simulation of the robot (made of `parts`, or a disc),
    /// connects to the router and starts the simulator thread. `prefix`
    /// starts every line it prints; the lines are also published in `log`.
    pub fn start(
        config: &SimulatorConfig,
        parts: Option<&Assembly>,
        endpoint: &str,
        prefix: String,
        log: Option<Arc<LogBook>>,
    ) -> Result<Self, CliError> {
        let sim_config = match parts {
            Some(parts) => parts.sim_config(config.noise),
            None => SimConfig {
                noise: config.noise,
                ..SimConfig::default()
            },
        };
        let sim = Simulation::new(config.world.clone(), sim_config)?;
        let info = SimInfo::new(
            sim.world().clone(),
            sim.config(),
            parts.map(Assembly::look),
            parts.map_or_else(RobotTopics::default, Assembly::topics),
        );
        let main = Node::connect(if parts.is_some() { HIDDEN_NAME } else { NAME }, endpoint)?;
        main.set_program("simulator");
        let inbox = Inbox::new();
        let reset = main.service("sim/reset", Empty::schema(), Empty::schema(), &inbox)?;
        // Serializing numbers and lists cannot fail.
        let world_json = serde_json::to_vec(&info).unwrap_or_default();
        let world = main.offer("sim/world", move || world_json.clone())?;
        let mut subscribers = vec![];
        let mut nodes = Vec::new();
        let mut scans = Vec::new();
        let mut ranges = Vec::new();
        let mut imus = Vec::new();
        let mut servos = Vec::new();
        let odom = match parts {
            None => {
                subscribers.push(main.subscriber("cmd_vel", Twist::schema(), &inbox)?);
                scans.push(Scan {
                    publisher: main.publisher("scan", LaserScan::schema())?,
                    index: 0,
                    every: steps(sim.config().lidars[0].config.rate),
                });
                Some(main.publisher("odom", Odometry::schema())?)
            }
            Some(parts) => {
                let connect = |name: &str| -> Result<Node, CliError> {
                    let node = Node::connect(name, endpoint)?;
                    if let Some(described) = parts.nodes.iter().find(|node| node.name == name) {
                        node.set_program(&described.program);
                    }
                    Ok(node)
                };
                let mut odom = None;
                if let Some(drive) = &parts.drive {
                    let node = connect(&drive.key)?;
                    subscribers.push(node.subscriber(
                        &drive.topic("cmd_vel"),
                        Twist::schema(),
                        &inbox,
                    )?);
                    if drive.encoder_step.is_some() {
                        odom = Some(node.publisher(&drive.topic("odom"), Odometry::schema())?);
                    }
                    nodes.push(node);
                }
                for (index, lidar) in parts.lidars.iter().enumerate() {
                    let node = connect(&lidar.key)?;
                    scans.push(Scan {
                        publisher: node.publisher(&lidar.topic("scan"), LaserScan::schema())?,
                        index,
                        every: steps(lidar.config.rate),
                    });
                    nodes.push(node);
                }
                for (index, ranger) in parts.rangers.iter().enumerate() {
                    let node = connect(&ranger.key)?;
                    ranges.push(Scan {
                        publisher: node.publisher(&ranger.topic("range"), Range::schema())?,
                        index,
                        every: steps(ranger.config.rate),
                    });
                    nodes.push(node);
                }
                for (index, imu) in parts.imus.iter().enumerate() {
                    let node = connect(&imu.key)?;
                    imus.push(Scan {
                        publisher: node.publisher(&imu.topic("imu"), Imu::schema())?,
                        index,
                        every: steps(imu.rate),
                    });
                    nodes.push(node);
                }
                for (index, servo) in parts.servos.servos.iter().enumerate() {
                    let Some(topic) = parts.servo_topic(&servo.name) else {
                        continue;
                    };
                    // A servo that is also the drive's reference talks
                    // through the same node.
                    let found = nodes.iter().position(|node| node.name() == servo.name);
                    let node = match found {
                        Some(at) => &nodes[at],
                        None => {
                            nodes.push(connect(&servo.name)?);
                            &nodes[nodes.len() - 1]
                        }
                    };
                    let subscriber = node.subscriber(&topic, Float64::schema(), &inbox)?;
                    servos.push((subscriber.id(), index));
                    subscribers.push(subscriber);
                }
                odom
            }
        };
        // Declared last: without parts, `kd node list` shows `sim`'s topics
        // in the order of earlier versions (`/scan /odom /sim/pose`).
        let pose = main.publisher("sim/pose", Pose::schema())?;
        let joints = match parts {
            Some(parts) if !parts.servos.is_empty() => {
                Some(main.publisher("joint_states", JointState::schema())?)
            }
            _ => None,
        };
        subscribers.push(main.subscriber("cmd_vel/teleop", Twist::schema(), &inbox)?);
        nodes.push(main);
        let running = Running {
            sim,
            pose,
            odom,
            scans,
            ranges,
            imus,
            servos,
            joints,
            told: Vec::new(),
            teleop: subscribers.last().map_or(0, |teleop| teleop.id()),
            _subscribers: subscribers,
            _reset: reset,
            _world: world,
            _nodes: nodes,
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
            if steps.is_multiple_of(ODOM_EVERY)
                && let Some(odometry) = self.sim.odometry()
            {
                self.publish(Which::Odom, &odometry.to_value());
            }
            if steps.is_multiple_of(ODOM_EVERY) && self.joints.is_some() {
                let state = JointState {
                    name: (self.sim.config().servos.servos.iter())
                        .map(|servo| servo.name.clone())
                        .collect(),
                    position: self.sim.servo_angles().to_vec(),
                };
                self.publish(Which::Joints, &state.to_value());
            }
            for scan in 0..self.scans.len() {
                let (index, every) = (self.scans[scan].index, self.scans[scan].every);
                if steps.is_multiple_of(every)
                    && let Some(measured) = self.sim.scan(index)
                {
                    self.publish(Which::Scan(scan), &measured.to_value());
                }
            }
            for range in 0..self.ranges.len() {
                let (index, every) = (self.ranges[range].index, self.ranges[range].every);
                if steps.is_multiple_of(every)
                    && let Some(measured) = self.sim.range(index)
                {
                    self.publish(Which::Range(range), &measured.to_value());
                }
            }
            for imu in 0..self.imus.len() {
                if steps.is_multiple_of(self.imus[imu].every) {
                    let measured = self.sim.imu();
                    self.publish(Which::Imu(imu), &measured.to_value());
                }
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
                    let servo = self
                        .servos
                        .iter()
                        .find(|(id, _)| *id == received.subscriber);
                    if let Some(&(_, index)) = servo {
                        if let Some(angle) = Float64::from_value(&value) {
                            self.set_servo(index, angle.data);
                        }
                    } else if let Some(command) = Twist::from_value(&value) {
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

    /// Turns the servo `index` to `angle` (radians); says once if it was
    /// asked beyond its travel.
    fn set_servo(&mut self, index: usize, angle: f64) {
        let Some(reached) = self.sim.set_servo(index, angle) else {
            return;
        };
        if (reached - angle).abs() > 1e-6 && !self.told.contains(&index) {
            self.told.push(index);
            let servo = &self.sim.config().servos.servos[index];
            let line = format!(
                "{}: asked {:.0}°, beyond its travel ({:.0}° to {:.0}°): it stops at {:.0}°",
                servo.name,
                angle.to_degrees(),
                servo.min.to_degrees(),
                servo.max.to_degrees(),
                reached.to_degrees()
            );
            self.say(&line);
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
            Which::Scan(scan) => self.scans.get(scan).map(|scan| &scan.publisher),
            Which::Range(range) => self.ranges.get(range).map(|range| &range.publisher),
            Which::Imu(imu) => self.imus.get(imu).map(|imu| &imu.publisher),
            Which::Odom => self.odom.as_ref(),
            Which::Pose => Some(&self.pose),
            Which::Joints => self.joints.as_ref(),
        };
        let Some(Err(err)) = publisher.map(|publisher| publisher.publish(value)) else {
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
    /// The publisher number `n` of `scans`, `ranges`, `imus`.
    Scan(usize),
    Range(usize),
    Imu(usize),
    Odom,
    Pose,
    Joints,
}

/// Every how many physics steps something of `rate` Hz is published (a
/// lidar of 5.5 Hz: every 9 steps, 5.56 Hz).
fn steps(rate: f64) -> u64 {
    (f64::from(RATE_HZ) / rate).round().max(1.0) as u64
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
        let sim = SimNode::start(&config, None, router.endpoint(), String::new(), None).unwrap();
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

    /// A robot made of parts: one node per part, as the window shows them
    /// before the robot runs, and the simulator hidden.
    #[test]
    fn the_planned_parts_are_the_real_ones() {
        let dir = tempfile::tempdir().unwrap();
        std::fs::write(dir.path().join("w.yaml"), "size: [4, 3]\n").unwrap();
        let robot = kodora_project::config::Robot::parse(
            "name: rover\nsimulator: { world: w.yaml, noise: false }\nparts:\n  \
             base: { part: chassis-2wd-acrylic }\n  \
             motor_left: { part: jga25-370-encoder, at: motor_left }\n  \
             motor_right: { part: jga25-370-encoder, at: motor_right }\n  \
             wheel_left: { part: wheel-65mm, on: motor_left }\n  \
             wheel_right: { part: wheel-65mm, on: motor_right }\n  \
             front: { part: ld19, at: [0.06, 0, 0], topics: { scan: front/scan } }\n  \
             sonar: { part: hc-sr04, at: [0.1, 0, 0] }\n  \
             imu: { part: mpu-6050, at: [-0.03, 0, 0] }\n",
            dir.path(),
        )
        .unwrap();
        let parts = robot.parts.as_ref().unwrap();
        let router = Router::start_on_free_port().unwrap();
        let config = robot.simulator.as_ref().unwrap();
        let sim =
            SimNode::start(config, Some(parts), router.endpoint(), String::new(), None).unwrap();
        let viewer = Node::connect("_test", router.endpoint()).unwrap();
        let graph = Graph::watch(&viewer).unwrap();
        let deadline = Instant::now() + Duration::from_secs(10);
        let running = loop {
            let nodes = graph.nodes();
            let ready = ["base", "front", "sonar", "imu", HIDDEN_NAME]
                .iter()
                .all(|name| {
                    nodes
                        .iter()
                        .any(|node| node.name == *name && !node.publishers.is_empty())
                });
            if ready {
                break nodes;
            }
            assert!(Instant::now() < deadline, "the parts did not show up");
            thread::sleep(Duration::from_millis(20));
        };
        // The window gets the topics to follow and the look of the robot.
        let info: SimInfo = serde_json::from_slice(
            &viewer
                .fetch("sim/world", Duration::from_secs(5))
                .unwrap()
                .unwrap(),
        )
        .unwrap();
        sim.stop();
        assert_eq!(info.topics.scans[0].topic, "/front/scan");
        assert_eq!(info.topics.ranges[0].topic, "/sonar/range");
        assert_eq!(info.topics.odom.as_deref(), Some("/odom"));
        assert!(info.robot.is_some_and(|look| !look.blocks.is_empty()));
        assert!(
            running.iter().all(|node| node.name != NAME),
            "no `sim` node"
        );
        for planned in &parts.nodes {
            let planned = kodora_project::plan::part_node(planned);
            let running = running
                .iter()
                .find(|node| node.name == planned.name)
                .unwrap();
            assert_eq!(running.program, planned.program);
            assert_eq!(running.publishers, planned.publishers, "{}", planned.name);
            assert_eq!(running.subscribers, planned.subscribers, "{}", planned.name);
        }
    }

    /// A servo turns to the angle asked on its topic, at its own speed, and
    /// its angle comes back on `/joint_states`; the window gets its node as
    /// planned.
    #[test]
    fn a_servo_turns_to_the_angle_asked() {
        let dir = tempfile::tempdir().unwrap();
        std::fs::write(dir.path().join("w.yaml"), "size: [4, 3]\n").unwrap();
        let robot = kodora_project::config::Robot::parse(
            "name: turret\nsimulator: { world: w.yaml, noise: false }\nparts:\n  \
             plate: { shape: box, size: [0.1, 0.1, 0.005] }\n  \
             pan: { part: mg996r }\n  \
             arm: { shape: box, size: [0.06, 0.01, 0.004], on: pan, at: [0.02, 0, 0] }\n",
            dir.path(),
        )
        .unwrap();
        let parts = robot.parts.as_ref().unwrap();
        let router = Router::start_on_free_port().unwrap();
        let config = robot.simulator.as_ref().unwrap();
        let sim =
            SimNode::start(config, Some(parts), router.endpoint(), String::new(), None).unwrap();
        let tester = Node::connect("_test", router.endpoint()).unwrap();
        let inbox = Inbox::new();
        let _joints = tester
            .subscriber("joint_states", JointState::schema(), &inbox)
            .unwrap();
        let angle = tester.publisher("pan/angle", Float64::schema()).unwrap();
        let graph = Graph::watch(&tester).unwrap();
        // 45°, asked until the servo is there: the first messages may be
        // sent before the simulator listens.
        let deadline = Instant::now() + Duration::from_secs(10);
        let target = 45f64.to_radians();
        loop {
            angle.publish(&Float64 { data: target }.to_value()).unwrap();
            let state = inbox
                .recv_timeout(Duration::from_millis(200))
                .and_then(|received| received.result.ok())
                .and_then(|value| JointState::from_value(&value));
            if let Some(state) = state {
                assert_eq!(state.name, ["pan"]);
                if (state.position[0] - target).abs() < 1e-6 {
                    break;
                }
            }
            assert!(Instant::now() < deadline, "the servo did not turn");
        }
        let running = graph
            .nodes()
            .into_iter()
            .find(|node| node.name == "pan")
            .unwrap();
        sim.stop();
        let planned = kodora_project::plan::part_node(&parts.nodes[0]);
        assert_eq!(planned.name, "pan");
        assert_eq!(running.subscribers, planned.subscribers);
    }
}

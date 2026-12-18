//! The bridge to ROS 2 (`ros:` in robot.yaml): the robot's topics are also
//! ROS 2 topics, through the router of rmw_zenoh, ROS 2's Zenoh middleware
//! (`ros2 run rmw_zenoh_cpp rmw_zenohd`, ROS 2 Jazzy or later, with
//! `RMW_IMPLEMENTATION=rmw_zenoh_cpp`).
//!
//! A hidden node, `_ros`, follows the graph of the running robot. Every
//! topic of one of Kodora's standard messages that has a ROS 2 type
//! (`kodora_ros::convert`) is bridged:
//!
//! - published by a Kodora node: its messages are converted and published
//!   to ROS 2, from the ROS 2 node `/kodora` (a publisher in `ros2 topic
//!   info`). `/odom` also gives the robot's transform on `/tf`;
//! - listened to by a Kodora node: ROS 2's messages on it (whatever their
//!   type hash) are converted and published to Kodora by `_ros`.
//!
//! Where the sensors are on the robot goes on `/tf` too (each one's frame
//! is its part's name, in `base_link`), so that ROS 2's tools place what
//! they measure. Kodora's own topics stay at home: the window's keys
//! (`/cmd_vel/teleop`) and the simulator's truth (`/sim/…`).
//!
//! Its own messages are not sent back: on the Kodora side `_ros` is their
//! publisher, on the ROS 2 side their GID is its own. If ROS 2's router is
//! not there, the robot runs without it and the bridge tries again every
//! few seconds.

use std::collections::{HashMap, HashSet};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, LazyLock};
use std::thread;
use std::time::{Duration, Instant};

use kodora_core::graph::{self, Graph, NodeInfo, TopicInfo};
use kodora_core::log::{Level, LogBook};
use kodora_core::msgs::{self, Message};
use kodora_core::node::RawMessage;
use kodora_core::{Node, Publisher, Schema, Tap};
use kodora_parts::Assembly;
use kodora_project::config::RosConfig;
use kodora_ros::convert::{self, Stamp};
use kodora_ros::{
    Attachment, EntityKind, GID_LEN, Interfaces, Qos, Token, TokenTopic, cdr, dds_type_name,
    topic_key, type_hash,
};
use zenoh::Wait;

use crate::error::CliError;

/// The bridge's Kodora node: hidden, like the simulator's.
pub const NAME: &str = "_ros";

/// What ROS 2 calls the bridge: the node `/kodora`.
pub const ROS_NODE: &str = "kodora";

/// The label of its output lines.
pub const LABEL: &str = "ros";

/// The frame of the robot in ROS 2 (REP 105): what odometry follows.
pub const BASE_FRAME: &str = "base_link";

/// How often the graph is read again.
const SYNC_EVERY: Duration = Duration::from_millis(500);

/// How often ROS 2's router is looked for while it is not there.
const RETRY_EVERY: Duration = Duration::from_secs(3);

/// How often the sensors' frames are sent on `/tf`.
const FRAMES_EVERY: Duration = Duration::from_millis(100);

/// ROS 2's type of `/tf`.
const TF: &str = "tf2_msgs/msg/TFMessage";

/// Kodora's own topics, not the robot's: the window's keys and the
/// simulator's truth.
fn kodora_only(topic: &str) -> bool {
    topic == "/cmd_vel/teleop" || topic.starts_with("/sim/")
}

/// Where a sensor is on the robot, for `/tf`: its frame, named as its
/// part, in `base_link`.
#[derive(Debug, Clone, PartialEq)]
pub struct SensorFrame {
    pub name: String,
    /// Meters.
    pub at: [f64; 3],
    /// Roll, pitch and yaw, radians.
    pub rpy: [f64; 3],
}

/// The frames of the robot's sensors: lidars and distance sensors where
/// they scan from (as built, for one on a servo), IMUs where they are.
pub fn sensor_frames(parts: &Assembly) -> Vec<SensorFrame> {
    let scanners = parts
        .lidars
        .iter()
        .chain(&parts.rangers)
        .map(|lidar| SensorFrame {
            name: lidar.key.clone(),
            at: [lidar.at.x, lidar.at.y, lidar.height],
            rpy: [0.0, 0.0, lidar.yaw],
        });
    let imus = parts.imus.iter().filter_map(|imu| {
        let frame = parts.placed(&imu.key)?.frame;
        // The angles of the rotation whose columns are the part's axes.
        let (x, y, z) = (frame.x, frame.y, frame.z);
        Some(SensorFrame {
            name: imu.key.clone(),
            at: frame.origin,
            rpy: [
                y[2].atan2(z[2]),
                -x[2].clamp(-1.0, 1.0).asin(),
                x[1].atan2(x[0]),
            ],
        })
    });
    scanners.chain(imus).collect()
}

/// ROS 2's types, with their hashes computed once.
static INTERFACES: LazyLock<Interfaces> = LazyLock::new(Interfaces::standard);

/// The bridge, running in a thread of `kd run`.
pub struct RosBridge {
    stop: Arc<AtomicBool>,
    thread: Option<thread::JoinHandle<()>>,
}

impl RosBridge {
    /// Connects `_ros` to the robot's router at `endpoint` and starts the
    /// bridge's thread. `prefix` starts every line it prints; the lines are
    /// also published in `log`.
    pub fn start(
        config: &RosConfig,
        frames: Vec<SensorFrame>,
        endpoint: &str,
        prefix: String,
        log: Option<Arc<LogBook>>,
    ) -> Result<Self, CliError> {
        let node = Node::connect(NAME, endpoint)?;
        node.set_program("bridge to ROS 2");
        let graph = Graph::watch(&node)?;
        let (events, inbox) = mpsc::channel();
        let running = Running {
            config: config.clone(),
            frames,
            node,
            graph,
            prefix,
            log,
            events,
            inbox,
            ros: None,
            outs: HashMap::new(),
            ins: HashMap::new(),
            tf: None,
            ours: HashSet::new(),
            next_entity: 1,
            told: HashSet::new(),
        };
        let stop = Arc::new(AtomicBool::new(false));
        let thread_stop = Arc::clone(&stop);
        let thread = thread::Builder::new()
            .name("kodora-ros".into())
            .spawn(move || running.run(&thread_stop))
            .map_err(|err| {
                CliError::new("KD0715", format!("cannot start the bridge to ROS 2: {err}"))
            })?;
        Ok(Self {
            stop,
            thread: Some(thread),
        })
    }

    /// Stops the bridge and waits for its thread to end.
    pub fn stop(mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

impl Drop for RosBridge {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
    }
}

/// A message to bridge, from a callback to the bridge's thread.
enum Event {
    Kodora {
        topic: String,
        message: RawMessage,
    },
    Ros {
        topic: String,
        payload: Vec<u8>,
        attachment: Option<Vec<u8>>,
    },
}

/// The connection to ROS 2's router.
struct RosLink {
    session: zenoh::Session,
    /// The node `/kodora`, for `ros2 node list`.
    _node: zenoh::liveliness::LivelinessToken,
}

/// A ROS 2 publisher of the bridge.
struct RosPublisher {
    publisher: zenoh::pubsub::Publisher<'static>,
    gid: [u8; GID_LEN],
    sequence: i64,
    _token: zenoh::liveliness::LivelinessToken,
}

impl RosPublisher {
    /// Publishes `value`, a message of the ROS 2 type `ros_type`, with
    /// rmw_zenoh's attachment.
    fn put(
        &mut self,
        ros_type: &str,
        value: &kodora_core::Value,
        stamp: Stamp,
    ) -> Result<(), String> {
        let bytes = cdr::encode(&INTERFACES, ros_type, value).map_err(|err| err.to_string())?;
        self.sequence += 1;
        let attachment = Attachment {
            sequence: self.sequence,
            timestamp: stamp.nanos(),
            gid: self.gid,
        };
        self.publisher
            .put(bytes)
            .attachment(attachment.to_bytes())
            .wait()
            .map_err(|err| err.to_string())
    }
}

/// A topic sent to ROS 2.
struct Out {
    kodora_type: &'static str,
    ros_type: &'static str,
    ros: RosPublisher,
    _tap: Tap,
}

/// A topic heard from ROS 2.
struct In {
    kodora_type: &'static str,
    ros_type: &'static str,
    schema: Arc<Schema>,
    /// Created at the first message, so that `_ros` is not listed as a
    /// publisher of a topic ROS 2 does not send.
    publisher: Option<Publisher>,
    _subscriber: zenoh::pubsub::Subscriber<()>,
    _token: zenoh::liveliness::LivelinessToken,
}

struct Running {
    config: RosConfig,
    frames: Vec<SensorFrame>,
    node: Node,
    graph: Graph,
    prefix: String,
    log: Option<Arc<LogBook>>,
    events: Sender<Event>,
    inbox: Receiver<Event>,
    ros: Option<RosLink>,
    outs: HashMap<String, Out>,
    ins: HashMap<String, In>,
    /// `/tf`, once `/odom` is bridged.
    tf: Option<RosPublisher>,
    /// The GIDs of the bridge's publishers, whose messages are its own.
    ours: HashSet<[u8; GID_LEN]>,
    next_entity: u32,
    /// What was said once already (errors of a topic).
    told: HashSet<String>,
}

impl Running {
    fn run(mut self, stop: &AtomicBool) {
        let mut last_try: Option<Instant> = None;
        let mut last_sync = Instant::now() - SYNC_EVERY;
        let mut last_frames = Instant::now();
        let mut waiting_said = false;
        while !stop.load(Ordering::SeqCst) {
            if self.ros.is_none() && last_try.is_none_or(|at| at.elapsed() >= RETRY_EVERY) {
                last_try = Some(Instant::now());
                match self.connect() {
                    Ok(link) => {
                        self.say(&format!(
                            "connected to ROS 2's router at {} (domain {}), as the node /{ROS_NODE}",
                            self.config.router, self.config.domain
                        ));
                        self.ros = Some(link);
                    }
                    Err(err) if !waiting_said => {
                        waiting_said = true;
                        self.say(&format!(
                            "waiting for ROS 2's router at {}: {err}. Start it with \
                             `ros2 run rmw_zenoh_cpp rmw_zenohd`, or set `router:` under \
                             `ros:` in robot.yaml",
                            self.config.router
                        ));
                    }
                    Err(_) => {}
                }
            }
            if self.ros.is_some() && last_sync.elapsed() >= SYNC_EVERY {
                last_sync = Instant::now();
                self.sync();
            }
            if self.ros.is_some()
                && !self.frames.is_empty()
                && last_frames.elapsed() >= FRAMES_EVERY
            {
                last_frames = Instant::now();
                self.send_frames();
            }
            if let Ok(event) = self.inbox.recv_timeout(Duration::from_millis(50)) {
                self.handle(event);
                // Then whatever came meanwhile, before looking at the clock.
                while let Ok(event) = self.inbox.try_recv() {
                    self.handle(event);
                }
            }
        }
    }

    /// Opens a Zenoh session to ROS 2's router, as a client.
    fn connect(&self) -> Result<RosLink, String> {
        let error = |err: zenoh::Error| err.to_string();
        let mut config = zenoh::Config::default();
        config.insert_json5("mode", r#""client""#).map_err(error)?;
        config
            .insert_json5(
                "connect/endpoints",
                &format!(r#"["tcp/{}"]"#, self.config.router),
            )
            .map_err(error)?;
        config
            .insert_json5("scouting/multicast/enabled", "false")
            .map_err(error)?;
        let session = zenoh::open(config).wait().map_err(|err| {
            let text = err.to_string();
            if text.contains("Unable to connect") {
                "nothing answers there yet".to_owned()
            } else {
                // Without where in Zenoh's code it was said.
                let text = text.lines().next().unwrap_or_default();
                text.split(" at /").next().unwrap_or(text).trim().to_owned()
            }
        })?;
        let token = Token {
            domain: self.config.domain,
            session: session.zid().to_string(),
            node_id: 0,
            entity_id: 0,
            kind: EntityKind::Node,
            enclave: String::new(),
            namespace: String::new(),
            node: ROS_NODE.to_owned(),
            topic: None,
        };
        let node = session
            .liveliness()
            .declare_token(token.to_string())
            .wait()
            .map_err(error)?;
        Ok(RosLink {
            session,
            _node: node,
        })
    }

    /// Bridges the topics of the graph not bridged yet.
    fn sync(&mut self) {
        let nodes: Vec<NodeInfo> = (self.graph.nodes().into_iter())
            .filter(|node| node.name != NAME)
            .collect();
        for summary in graph::topics(&nodes) {
            if kodora_only(&summary.topic) {
                continue;
            }
            if let Some(kodora_type) = summary
                .publishers
                .iter()
                .find_map(|(_, info)| standard(info))
                && !self.outs.contains_key(&summary.topic)
            {
                self.add_out(&summary.topic, kodora_type);
            }
            if let Some(kodora_type) = summary
                .subscribers
                .iter()
                .find_map(|(_, info)| standard(info))
                && !self.ins.contains_key(&summary.topic)
            {
                self.add_in(&summary.topic, kodora_type);
            }
        }
    }

    /// A ROS 2 publisher of the bridge on `topic`.
    fn ros_publisher(&mut self, topic: &str, ros_type: &str) -> Result<RosPublisher, String> {
        let entity = self.entity();
        let link = self.ros.as_ref().ok_or("not connected")?;
        let hash = type_hash(&INTERFACES, ros_type).map_err(|err| err.to_string())?;
        let key = topic_key(self.config.domain, topic, ros_type, &hash);
        let publisher = (link.session.declare_publisher(key))
            .wait()
            .map_err(|err| err.to_string())?;
        let token = self.token(EntityKind::Publisher, entity, topic, ros_type, hash);
        let token = (link.session.liveliness().declare_token(token.to_string()))
            .wait()
            .map_err(|err| err.to_string())?;
        // A GID of the session and the entity, unique like rmw_zenoh's.
        let mut gid = link.session.zid().to_le_bytes();
        for (byte, entity) in gid.iter_mut().rev().zip(entity.to_le_bytes()) {
            *byte ^= entity;
        }
        self.ours.insert(gid);
        Ok(RosPublisher {
            publisher,
            gid,
            sequence: 0,
            _token: token,
        })
    }

    fn entity(&mut self) -> u32 {
        let entity = self.next_entity;
        self.next_entity += 1;
        entity
    }

    fn token(
        &self,
        kind: EntityKind,
        entity: u32,
        topic: &str,
        ros_type: &str,
        hash: String,
    ) -> Token {
        Token {
            domain: self.config.domain,
            session: (self.ros.as_ref())
                .map(|link| link.session.zid().to_string())
                .unwrap_or_default(),
            node_id: 0,
            entity_id: entity,
            kind,
            enclave: String::new(),
            namespace: String::new(),
            node: ROS_NODE.to_owned(),
            topic: Some(TokenTopic {
                name: topic.to_owned(),
                interface: ros_type.to_owned(),
                hash,
                qos: Qos::default(),
            }),
        }
    }

    fn add_out(&mut self, topic: &str, kodora_type: &'static str) {
        let Some(ros_type) = convert::ros_type(kodora_type) else {
            return;
        };
        let events = self.events.clone();
        let owned = topic.to_owned();
        let tap = self.node.tap(topic, move |message| {
            let _ = events.send(Event::Kodora {
                topic: owned.clone(),
                message,
            });
        });
        let ros = self.ros_publisher(topic, ros_type);
        match (tap, ros) {
            (Ok(tap), Ok(ros)) => {
                self.say(&format!("{topic} → ROS 2 ({ros_type})"));
                self.outs.insert(
                    topic.to_owned(),
                    Out {
                        kodora_type,
                        ros_type,
                        ros,
                        _tap: tap,
                    },
                );
            }
            (Err(err), _) => self.tell(topic, &format!("{topic} cannot be sent to ROS 2: {err}")),
            (_, Err(err)) => self.tell(topic, &format!("{topic} cannot be sent to ROS 2: {err}")),
        }
    }

    fn add_in(&mut self, topic: &str, kodora_type: &'static str) {
        let (Some(ros_type), Some(schema)) = (convert::ros_type(kodora_type), schema(kodora_type))
        else {
            return;
        };
        let entity = self.entity();
        let Some(link) = &self.ros else {
            return;
        };
        let hash = type_hash(&INTERFACES, ros_type).unwrap_or_default();
        // Any type hash: a ROS 2 node of another distribution is heard, and
        // told when its messages cannot be read.
        let key = format!(
            "{}/{}/{}/*",
            self.config.domain,
            topic.trim_matches('/'),
            dds_type_name(ros_type)
        );
        let events = self.events.clone();
        let owned = topic.to_owned();
        let subscriber = link
            .session
            .declare_subscriber(key)
            .callback(move |sample| {
                let _ = events.send(Event::Ros {
                    topic: owned.clone(),
                    payload: sample.payload().to_bytes().into_owned(),
                    attachment: sample
                        .attachment()
                        .map(|bytes| bytes.to_bytes().into_owned()),
                });
            })
            .wait();
        let token = self.token(EntityKind::Subscription, entity, topic, ros_type, hash);
        let token = (link.session.liveliness().declare_token(token.to_string())).wait();
        match (subscriber, token) {
            (Ok(subscriber), Ok(token)) => {
                self.say(&format!("{topic} ← ROS 2 ({ros_type})"));
                self.ins.insert(
                    topic.to_owned(),
                    In {
                        kodora_type,
                        ros_type,
                        schema,
                        publisher: None,
                        _subscriber: subscriber,
                        _token: token,
                    },
                );
            }
            (Err(err), _) | (_, Err(err)) => {
                self.tell(topic, &format!("{topic} cannot be heard from ROS 2: {err}"));
            }
        }
    }

    fn handle(&mut self, event: Event) {
        match event {
            Event::Kodora { topic, message } => self.send_to_ros(&topic, &message),
            Event::Ros {
                topic,
                payload,
                attachment,
            } => self.bring_from_ros(&topic, &payload, attachment.as_deref()),
        }
    }

    fn send_to_ros(&mut self, topic: &str, message: &RawMessage) {
        // What the bridge itself brought from ROS 2 does not go back.
        if message.publisher == NAME {
            return;
        }
        let Some(out) = self.outs.get_mut(topic) else {
            return;
        };
        let Ok((schema, value)) = message.decode() else {
            return;
        };
        // Another type on the same topic is not bridged.
        if schema.name() != out.kodora_type {
            return;
        }
        let stamp = Stamp::now();
        // Odometry is the robot's; a sensor's frame is its part's.
        let frame = if out.kodora_type == "Odometry" {
            BASE_FRAME
        } else {
            message.publisher.as_str()
        };
        let result = convert::to_ros(out.kodora_type, &value, stamp, frame)
            .map_err(|err| err.to_string())
            .and_then(|ros| out.ros.put(out.ros_type, &ros, stamp));
        if let Err(err) = result {
            self.tell(
                topic,
                &format!("a message of {topic} cannot be sent to ROS 2: {err}"),
            );
            return;
        }
        if out.kodora_type == "Odometry"
            && let Some(odometry) = msgs::Odometry::from_value(&value)
        {
            self.send_tf(&odometry, stamp);
        }
    }

    /// The robot's transform in `odom`, on `/tf`.
    fn send_tf(&mut self, odometry: &msgs::Odometry, stamp: Stamp) {
        let transform = convert::odom_transform(odometry, stamp, BASE_FRAME);
        self.put_tf(vec![transform], stamp);
    }

    /// Where the sensors are in `base_link`, on `/tf`.
    fn send_frames(&mut self) {
        let stamp = Stamp::now();
        let transforms = (self.frames.iter())
            .map(|frame| convert::transform(BASE_FRAME, &frame.name, frame.at, frame.rpy, stamp))
            .collect();
        self.put_tf(transforms, stamp);
    }

    fn put_tf(&mut self, transforms: Vec<kodora_core::Value>, stamp: Stamp) {
        if self.tf.is_none() {
            match self.ros_publisher("/tf", TF) {
                Ok(publisher) => {
                    let mut frames = vec![format!("{BASE_FRAME} in {}", convert::ODOM_FRAME)];
                    frames.extend(
                        (self.frames.iter()).map(|frame| format!("{} in {BASE_FRAME}", frame.name)),
                    );
                    self.say(&format!("/tf → ROS 2 ({TF}): {}", frames.join(", ")));
                    self.tf = Some(publisher);
                }
                Err(err) => {
                    self.tell("/tf", &format!("/tf cannot be sent to ROS 2: {err}"));
                    return;
                }
            }
        }
        let message = convert::tf_message(transforms);
        if let Some(tf) = &mut self.tf
            && let Err(err) = tf.put(TF, &message, stamp)
        {
            self.tell("/tf", &format!("/tf cannot be sent to ROS 2: {err}"));
        }
    }

    fn bring_from_ros(&mut self, topic: &str, payload: &[u8], attachment: Option<&[u8]>) {
        // The bridge's own messages, if it also sends this topic.
        let attachment = attachment.and_then(|bytes| Attachment::from_bytes(bytes).ok());
        if attachment.is_some_and(|attachment| self.ours.contains(&attachment.gid)) {
            return;
        }
        let Some(input) = self.ins.get_mut(topic) else {
            return;
        };
        let value = cdr::decode(&INTERFACES, input.ros_type, payload)
            .and_then(|ros| convert::from_ros(input.kodora_type, &ros));
        let value = match value {
            Ok(value) => value,
            Err(err) => {
                let text = format!(
                    "a message from ROS 2 on {topic} cannot be read: {err} ({})",
                    err.fix()
                );
                self.tell(topic, &text);
                return;
            }
        };
        let first = input.publisher.is_none();
        if first {
            match self.node.publisher(topic, Arc::clone(&input.schema)) {
                Ok(publisher) => input.publisher = Some(publisher),
                Err(err) => {
                    self.tell(topic, &format!("{topic} cannot be published: {err}"));
                    return;
                }
            }
        }
        if let Some(publisher) = &input.publisher
            && let Err(err) = publisher.publish(&value)
        {
            self.tell(topic, &format!("{topic} cannot be published: {err}"));
            return;
        }
        if first {
            self.say(&format!("first message from ROS 2 on {topic}"));
        }
    }

    /// Says `text` once for `topic`.
    fn tell(&mut self, topic: &str, text: &str) {
        if self.told.insert(topic.to_owned()) {
            self.say(&format!("error: {text}"));
        }
    }

    fn say(&self, line: &str) {
        anstream::println!("{}{line}", self.prefix);
        if let Some(log) = &self.log {
            let level = if line.starts_with("error") {
                Level::Error
            } else {
                Level::Info
            };
            log.add(LABEL, line, level);
        }
    }
}

/// The name of the standard message of `info`, if it has a ROS 2 type:
/// same name and same fields (a node's own `Twist` is not bridged).
fn standard(info: &TopicInfo) -> Option<&'static str> {
    convert::MAPPINGS.iter().find_map(|(name, _)| {
        let schema = schema(name)?;
        (schema.name() == info.type_name && schema.fingerprint() == info.fingerprint())
            .then_some(*name)
    })
}

/// The schema of the standard message `name`.
fn schema(name: &str) -> Option<Arc<Schema>> {
    msgs::all_schemas()
        .into_iter()
        .find(|schema| schema.name() == name)
}

#[cfg(test)]
mod tests {
    use super::*;
    use kodora_core::{Inbox, Router};
    use kodora_ros::convert::ros_type;

    /// A free port of this computer, for ROS 2's router started later.
    fn free_port() -> u16 {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        listener.local_addr().unwrap().port()
    }

    /// A ROS 2 node as rmw_zenoh makes one: a Zenoh session connected to
    /// ROS 2's router.
    fn ros_session(router: &str) -> zenoh::Session {
        let mut config = zenoh::Config::default();
        config.insert_json5("mode", r#""client""#).unwrap();
        config
            .insert_json5("connect/endpoints", &format!(r#"["tcp/{router}"]"#))
            .unwrap();
        config
            .insert_json5("scouting/multicast/enabled", "false")
            .unwrap();
        zenoh::open(config).wait().unwrap()
    }

    fn key(topic: &str, kodora_type: &str) -> String {
        let ros = ros_type(kodora_type).unwrap();
        topic_key(0, topic, ros, &type_hash(&INTERFACES, ros).unwrap())
    }

    /// Without ROS 2: the bridge waits for a router that comes later, then
    /// sends `/odom` (and `/tf`) the way rmw_zenoh would, shows itself in
    /// ROS 2's graph, and brings `/cmd_vel` from ROS 2 to the robot.
    #[test]
    fn topics_go_to_ros_2_and_come_back() {
        let robot = Router::start_on_free_port().unwrap();
        // The robot: a node that publishes odometry and listens to speeds.
        let base = Node::connect("base", robot.endpoint()).unwrap();
        let odom = base.publisher("odom", msgs::Odometry::schema()).unwrap();
        let inbox = Inbox::new();
        let _commands = base
            .subscriber("cmd_vel", msgs::Twist::schema(), &inbox)
            .unwrap();

        // ROS 2's router is not there yet.
        let port = free_port();
        let router = format!("127.0.0.1:{port}");
        let config = RosConfig {
            router: router.clone(),
            domain: 0,
        };
        let frames = vec![SensorFrame {
            name: "lidar".into(),
            at: [0.05, 0.0, 0.1],
            rpy: [0.0, 0.0, 0.0],
        }];
        let bridge =
            RosBridge::start(&config, frames, robot.endpoint(), String::new(), None).unwrap();
        thread::sleep(Duration::from_millis(300));
        let _ros_router = Router::start(&router).unwrap();
        let ros = ros_session(&router);

        // `/odom` arrives as nav_msgs/Odometry, with its attachment.
        let (sender, odometry) = mpsc::channel();
        let _odom = ros
            .declare_subscriber(key("/odom", "Odometry"))
            .callback(move |sample| {
                let _ = sender.send((
                    sample.payload().to_bytes().into_owned(),
                    sample
                        .attachment()
                        .map(|bytes| bytes.to_bytes().into_owned()),
                ));
            })
            .wait()
            .unwrap();
        let (sender, transforms) = mpsc::channel();
        let _tf = ros
            .declare_subscriber(topic_key(
                0,
                "/tf",
                TF,
                &type_hash(&INTERFACES, TF).unwrap(),
            ))
            .callback(move |sample| {
                let _ = sender.send(sample.payload().to_bytes().into_owned());
            })
            .wait()
            .unwrap();
        let sent = msgs::Odometry {
            pose: msgs::Pose::planar(1.5, -0.5, 0.25),
            twist: msgs::Twist::drive(0.2, 0.0),
        };
        // Sent until it arrives: the bridge connects within a few seconds.
        let deadline = Instant::now() + Duration::from_secs(20);
        let (payload, attachment) = loop {
            odom.publish(&sent.to_value()).unwrap();
            if let Ok(received) = odometry.recv_timeout(Duration::from_millis(100)) {
                break received;
            }
            assert!(Instant::now() < deadline, "/odom did not reach ROS 2");
        };
        let message = cdr::decode(&INTERFACES, "nav_msgs/msg/Odometry", &payload).unwrap();
        let kodora_core::Value::Message(fields) = &message else {
            panic!("{message:?}")
        };
        assert_eq!(fields[1], kodora_core::Value::String(BASE_FRAME.into()));
        let back =
            msgs::Odometry::from_value(&convert::from_ros("Odometry", &message).unwrap()).unwrap();
        assert!((back.pose.position.x - 1.5).abs() < 1e-9);
        assert!((back.pose.yaw() - 0.25).abs() < 1e-9);
        let attachment = Attachment::from_bytes(&attachment.unwrap()).unwrap();
        assert!(attachment.sequence >= 1);
        assert!(attachment.timestamp > 0);
        // On /tf: the robot in `odom`, and the lidar in `base_link`.
        let mut children = HashSet::new();
        let deadline = Instant::now() + Duration::from_secs(5);
        while children.len() < 2 {
            let tf = transforms.recv_timeout(Duration::from_secs(5)).unwrap();
            let kodora_core::Value::Message(fields) = cdr::decode(&INTERFACES, TF, &tf).unwrap()
            else {
                panic!()
            };
            let kodora_core::Value::List(transforms) = &fields[0] else {
                panic!()
            };
            for transform in transforms {
                let kodora_core::Value::Message(fields) = transform else {
                    panic!()
                };
                if let kodora_core::Value::String(child) = &fields[1] {
                    children.insert(child.clone());
                }
            }
            assert!(Instant::now() < deadline, "{children:?}");
        }
        assert!(children.contains("lidar"), "{children:?}");

        // The bridge is in ROS 2's graph: the node /kodora, a publisher of
        // /odom, a subscription to /cmd_vel.
        let tokens: Vec<Token> = ros
            .liveliness()
            .get(Token::all(0))
            .wait()
            .unwrap()
            .iter()
            .filter_map(|reply| reply.into_result().ok())
            .filter_map(|sample| Token::parse(sample.key_expr().as_str()))
            .collect();
        let has = |kind: EntityKind, topic: Option<&str>| {
            tokens.iter().any(|token| {
                token.node == ROS_NODE
                    && token.kind == kind
                    && token.topic.as_ref().map(|t| t.name.as_str()) == topic
            })
        };
        assert!(has(EntityKind::Node, None), "{tokens:?}");
        assert!(has(EntityKind::Publisher, Some("/odom")), "{tokens:?}");
        assert!(
            has(EntityKind::Subscription, Some("/cmd_vel")),
            "{tokens:?}"
        );

        // A ROS 2 node publishes a speed: the robot gets it.
        let twist = ros
            .declare_publisher(key("/cmd_vel", "Twist"))
            .wait()
            .unwrap();
        let command = convert::to_ros(
            "Twist",
            &msgs::Twist::drive(0.3, -0.2).to_value(),
            Stamp::now(),
            "",
        )
        .unwrap();
        let bytes = cdr::encode(&INTERFACES, "geometry_msgs/msg/Twist", &command).unwrap();
        let attachment = Attachment {
            sequence: 1,
            timestamp: Stamp::now().nanos(),
            gid: [9; GID_LEN],
        };
        let deadline = Instant::now() + Duration::from_secs(10);
        let received = loop {
            twist
                .put(bytes.clone())
                .attachment(attachment.to_bytes())
                .wait()
                .unwrap();
            if let Some(received) = inbox.recv_timeout(Duration::from_millis(100)) {
                break received;
            }
            assert!(
                Instant::now() < deadline,
                "/cmd_vel did not come from ROS 2"
            );
        };
        let received = msgs::Twist::from_value(&received.result.unwrap()).unwrap();
        assert_eq!(received, msgs::Twist::drive(0.3, -0.2));
        bridge.stop();
    }

    #[test]
    fn the_sensors_frames_are_where_their_parts_are() {
        let dir = tempfile::tempdir().unwrap();
        let folder = dir.path().join("car");
        kodora_project::new::create(&folder, kodora_project::new::Template::MobileRobot, None)
            .unwrap();
        let robot = kodora_project::config::Robot::load_from_dir(&folder).unwrap();
        let frames = sensor_frames(robot.parts.as_ref().unwrap());
        let lidar = frames.iter().find(|frame| frame.name == "lidar").unwrap();
        // On the car, a little in front of its middle and above it.
        assert!(lidar.at[2] > 0.05, "{lidar:?}");
        assert!(lidar.at[0].abs() < 0.2, "{lidar:?}");
        assert!(kodora_only("/sim/pose") && kodora_only("/cmd_vel/teleop"));
        assert!(!kodora_only("/cmd_vel"));
    }

    #[test]
    fn only_standard_messages_with_a_ros_2_type_are_bridged() {
        let info = |schema: &Schema| TopicInfo {
            topic: "/x".into(),
            type_name: schema.name().into(),
            signature: schema.full_signature(),
        };
        assert_eq!(
            standard(&info(&msgs::LaserScan::schema())),
            Some("LaserScan")
        );
        assert_eq!(standard(&info(&msgs::Empty::schema())), None);
        // A node's own `Twist`, with other fields.
        let own = Schema::new(
            "Twist",
            vec![kodora_core::Field::new(
                "speed",
                kodora_core::FieldType::F64,
            )],
        )
        .unwrap();
        assert_eq!(standard(&info(&own)), None);
    }
}

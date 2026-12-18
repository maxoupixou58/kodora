//! Nodes, publishers, subscribers and the router.
//!
//! Every node connects, as a Zenoh *client*, to a *router* started by
//! `kd run`. The router only listens on the local machine (`127.0.0.1`), so
//! nothing is exposed to the network and no firewall prompt appears.

use std::collections::{HashMap, HashSet};
use std::net::TcpListener;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, mpsc};
use std::time::{Duration, Instant};

use zenoh::Wait;
use zenoh::sample::Sample;

use crate::codec::{self, Value};
use crate::error::{Error, Result};
use crate::graph::{Declared, Presence, Role};
use crate::lifecycle::ShutdownListener;
use crate::meta::Metadata;
use crate::names::{check_node_name, normalize_topic, topic_key};
use crate::schema::Schema;
use crate::service::{Incoming, Responder};
use crate::signature::parse_signature;

/// Router address used when nothing else is configured.
pub const DEFAULT_ENDPOINT: &str = "127.0.0.1:7447";

/// Environment variable set by `kd run` to tell nodes where the router is.
pub const ENDPOINT_ENV: &str = "KODORA_ENDPOINT";

/// How long a node waits for the router before giving up.
const CONNECT_TIMEOUT: Duration = Duration::from_secs(3);

/// The router endpoint: `KODORA_ENDPOINT` if set, else [`DEFAULT_ENDPOINT`].
pub fn endpoint_from_env() -> String {
    std::env::var(ENDPOINT_ENV).unwrap_or_else(|_| DEFAULT_ENDPOINT.to_owned())
}

pub(crate) fn base_config(mode: &str) -> Result<zenoh::Config> {
    let mut config = zenoh::Config::default();
    config.insert_json5("mode", &format!("{mode:?}"))?;
    // No multicast discovery: everything goes through the local router.
    config.insert_json5("scouting/multicast/enabled", "false")?;
    config.insert_json5("scouting/gossip/enabled", "false")?;
    Ok(config)
}

// ---------------------------------------------------------------------------
// Router
// ---------------------------------------------------------------------------

/// The local router that connects all the nodes of a robot.
pub struct Router {
    endpoint: String,
    _session: zenoh::Session,
}

impl Router {
    /// Starts a router listening on `endpoint` (for example `127.0.0.1:7447`).
    pub fn start(endpoint: &str) -> Result<Self> {
        Self::open(endpoint, endpoint.to_owned(), false)
    }

    /// Starts a router on a free port of `127.0.0.1`.
    pub fn start_on_free_port() -> Result<Self> {
        Self::start(&format!("127.0.0.1:{}", free_local_port()?))
    }

    /// Starts a router visible on the local network (see
    /// [`crate::discovery`]): it listens on every network interface and
    /// answers discovery requests. Its port is
    /// [`NETWORK_PORT`](crate::discovery::NETWORK_PORT) when that port is
    /// free (so an address alone is enough to reach it), another one
    /// otherwise.
    ///
    /// It never connects to the other routers it sees: two robots on the
    /// same network stay separate.
    pub fn start_network() -> Result<Self> {
        Self::start_network_except(None)
    }

    /// Like [`Router::start_network`], but never on the port `taken`:
    /// one that another program of this computer listens on, or will
    /// (ROS 2's router, on the same port as Kodora's).
    pub fn start_network_except(taken: Option<u16>) -> Result<Self> {
        let wanted = crate::discovery::NETWORK_PORT;
        let port = if taken != Some(wanted) && port_is_free(wanted) {
            wanted
        } else {
            free_local_port()?
        };
        Self::open(
            &format!("0.0.0.0:{port}"),
            format!("127.0.0.1:{port}"),
            true,
        )
    }

    /// Starts a router listening on `listen`, reached by the nodes of this
    /// computer at `endpoint`. With `network`, it answers discovery.
    fn open(listen: &str, endpoint: String, network: bool) -> Result<Self> {
        let start_error = |details: String| Error::RouterStart {
            endpoint: listen.to_owned(),
            details,
        };
        let mut config = base_config("router")?;
        config
            .insert_json5("listen/endpoints", &format!(r#"["tcp/{listen}"]"#))
            .map_err(|err| start_error(err.to_string()))?;
        if network {
            // Answer the multicast discovery of the tools (`kd robots`).
            // Routers never connect to the routers they discover (Zenoh's
            // default for routers; tests/discovery.rs checks it), and
            // gossip stays off.
            config.insert_json5("scouting/multicast/enabled", "true")?;
        }
        let session = zenoh::open(config)
            .wait()
            .map_err(|err| start_error(err.to_string()))?;
        Ok(Self {
            endpoint,
            _session: session,
        })
    }

    /// The address nodes must connect to (for example `127.0.0.1:7447`).
    pub fn endpoint(&self) -> &str {
        &self.endpoint
    }

    /// The port the router listens on.
    pub fn port(&self) -> u16 {
        self.endpoint
            .rsplit_once(':')
            .and_then(|(_, port)| port.parse().ok())
            .unwrap_or_default()
    }
}

/// Whether nothing listens on `port`, on any interface.
fn port_is_free(port: u16) -> bool {
    // Both: on Windows, a program may listen on 127.0.0.1 only while
    // 0.0.0.0 can still be bound.
    TcpListener::bind(("0.0.0.0", port)).is_ok() && TcpListener::bind(("127.0.0.1", port)).is_ok()
}

/// Asks the operating system for a free TCP port on `127.0.0.1`.
fn free_local_port() -> Result<u16> {
    let listener = TcpListener::bind("127.0.0.1:0").map_err(|err| Error::RouterStart {
        endpoint: "127.0.0.1".into(),
        details: err.to_string(),
    })?;
    let port = listener
        .local_addr()
        .map_err(|err| Error::Transport(err.to_string()))?
        .port();
    Ok(port)
}

// ---------------------------------------------------------------------------
// Node
// ---------------------------------------------------------------------------

/// A node: one program of the robot, with a unique name.
///
/// A node describes itself to the tools (`kd node list`, the window): see
/// [`crate::graph`].
pub struct Node {
    name: String,
    session: zenoh::Session,
    presence: Arc<Presence>,
    /// Topics renamed by `topics:` in robot.yaml: name in the code → name
    /// used (both normalized).
    renames: Mutex<HashMap<String, String>>,
    shutdown: ShutdownListener,
    _declared: Declared,
}

impl Node {
    /// Creates a node and connects it to the router at `endpoint`.
    pub fn connect(name: &str, endpoint: &str) -> Result<Self> {
        check_node_name(name)?;
        let unreachable = |details: String| Error::RouterUnreachable {
            endpoint: endpoint.to_owned(),
            details,
        };
        let mut config = base_config("client")?;
        config
            .insert_json5("connect/endpoints", &format!(r#"["tcp/{endpoint}"]"#))
            .map_err(|err| unreachable(err.to_string()))?;
        config.insert_json5(
            "connect/timeout_ms",
            &CONNECT_TIMEOUT.as_millis().to_string(),
        )?;
        config.insert_json5("connect/exit_on_failure", "true")?;
        let session = zenoh::open(config)
            .wait()
            .map_err(|err| unreachable(err.to_string()))?;
        // Listen for a stop request before telling the tools that this node
        // runs: a tool that sees the node can then stop it.
        let shutdown = ShutdownListener::start(&session)?;
        let (presence, declared) = Presence::declare(&session, name)?;
        Ok(Self {
            name: name.to_owned(),
            session,
            presence,
            renames: Mutex::new(HashMap::new()),
            shutdown,
            _declared: declared,
        })
    }

    /// Makes this node use the topic `to` wherever its code says `topic`
    /// (`topics:` in robot.yaml), so that a node can be connected to other
    /// nodes without changing its code. It applies to the publishers,
    /// subscribers and services created afterwards, and to service calls.
    pub fn rename_topic(&self, topic: &str, to: &str) -> Result<()> {
        let topic = normalize_topic(topic)?;
        let to = normalize_topic(to)?;
        self.lock_renames().insert(topic, to);
        Ok(())
    }

    /// The name used for the normalized name `name` of the code.
    pub(crate) fn renamed(&self, name: String) -> String {
        self.lock_renames().get(&name).cloned().unwrap_or(name)
    }

    fn lock_renames(&self) -> std::sync::MutexGuard<'_, HashMap<String, String>> {
        self.renames
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }

    /// The node name.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Unique identifier of this node (two nodes may have the same name).
    pub fn id(&self) -> String {
        self.presence.id()
    }

    /// Says what runs this node (for example `nodes/avoid.py`), for the
    /// tools.
    pub fn set_program(&self, program: &str) {
        self.presence.set_program(program);
    }

    /// Watches the messages of `topic`, whatever their type, without
    /// decoding them: `callback` is called (on a Zenoh thread) for each one.
    ///
    /// Unlike a subscriber, a tap is not listed in the node's description:
    /// it is how tools observe the system (`kd topic echo`, the window).
    pub fn tap(
        &self,
        topic: &str,
        callback: impl Fn(RawMessage) + Send + Sync + 'static,
    ) -> Result<Tap> {
        let topic = normalize_topic(topic)?;
        let key = topic_key(&topic);
        let inner = self
            .session
            .declare_subscriber(key)
            .callback(move |sample| {
                // Messages not sent by Kodora are skipped.
                let Some(metadata) = sample
                    .attachment()
                    .and_then(|bytes| Metadata::decode(&bytes.to_bytes()).ok())
                else {
                    return;
                };
                callback(RawMessage {
                    topic: topic.clone(),
                    publisher: metadata.node,
                    signature: metadata.signature,
                    fingerprint: metadata.fingerprint,
                    payload: sample.payload().to_bytes().into_owned(),
                });
            })
            .wait()?;
        Ok(Tap { _inner: inner })
    }

    /// What this node tells the tools about itself.
    pub(crate) fn presence(&self) -> &Arc<Presence> {
        &self.presence
    }

    /// Whether the robot was asked to stop, for [`crate::lifecycle`].
    pub(crate) fn shutdown_listener(&self) -> &ShutdownListener {
        &self.shutdown
    }

    /// The Zenoh session, for the other modules of this crate.
    pub(crate) fn session(&self) -> &zenoh::Session {
        &self.session
    }

    /// Creates a publisher of `schema` messages on `topic`.
    pub fn publisher(&self, topic: &str, schema: Arc<Schema>) -> Result<Publisher> {
        let topic = self.renamed(normalize_topic(topic)?);
        let metadata = Metadata {
            fingerprint: schema.fingerprint(),
            node: self.name.clone(),
            signature: schema.full_signature(),
        }
        .encode();
        let inner = self.session.declare_publisher(topic_key(&topic)).wait()?;
        let entry = self.presence.add(Role::Publisher, &topic, &schema);
        Ok(Publisher {
            topic,
            schema,
            metadata,
            inner,
            _listed: Listed {
                presence: Arc::clone(&self.presence),
                entry,
            },
        })
    }

    /// Subscribes to `schema` messages on `topic`. Received messages are
    /// delivered to `inbox`, tagged with the returned subscriber's id.
    ///
    /// One inbox can collect the messages of several subscribers, so a node
    /// can wait for "the next message on any topic" in a single call.
    pub fn subscriber(
        &self,
        topic: &str,
        schema: Arc<Schema>,
        inbox: &Inbox,
    ) -> Result<Subscriber> {
        let topic = Arc::new(TopicCheck {
            topic: self.renamed(normalize_topic(topic)?),
            schema,
            reported: Mutex::new(HashSet::new()),
        });
        let id = NEXT_SUBSCRIBER_ID.fetch_add(1, Ordering::Relaxed);
        let sender = inbox.sender.clone();
        let check = topic.clone();
        let inner = self
            .session
            .declare_subscriber(topic_key(&topic.topic))
            .callback(move |sample| {
                // The inbox may be gone if the node is shutting down: the
                // message is then simply dropped.
                let _ = sender.send(Delivery::Message(id, check.clone(), sample));
            })
            .wait()?;
        let entry = self
            .presence
            .add(Role::Subscriber, &topic.topic, &topic.schema);
        Ok(Subscriber {
            id,
            topic,
            _inner: inner,
            _listed: Listed {
                presence: Arc::clone(&self.presence),
                entry,
            },
        })
    }
}

// ---------------------------------------------------------------------------
// Publisher
// ---------------------------------------------------------------------------

/// Publishes messages of one type on one topic.
pub struct Publisher {
    topic: String,
    schema: Arc<Schema>,
    metadata: Vec<u8>,
    inner: zenoh::pubsub::Publisher<'static>,
    _listed: Listed,
}

/// A publisher, subscriber or service listed in its node's description.
/// Dropping it removes it from the description.
pub(crate) struct Listed {
    pub(crate) presence: Arc<Presence>,
    pub(crate) entry: u64,
}

impl Drop for Listed {
    fn drop(&mut self) {
        self.presence.remove(self.entry);
    }
}

impl Publisher {
    /// The normalized topic name (for example `/chatter`).
    pub fn topic(&self) -> &str {
        &self.topic
    }

    /// The message type published.
    pub fn schema(&self) -> &Arc<Schema> {
        &self.schema
    }

    /// Waits up to `timeout` until at least one subscriber listens to this
    /// topic. Returns whether one does.
    ///
    /// A message published right after the publisher is created may reach
    /// nobody, because subscribers learn about new publishers after a short
    /// moment. Tools that send a single message wait for this first.
    pub fn wait_for_subscribers(&self, timeout: Duration) -> bool {
        let deadline = Instant::now() + timeout;
        loop {
            let matching = self
                .inner
                .matching_status()
                .wait()
                .is_ok_and(|status| status.matching());
            if matching || Instant::now() >= deadline {
                return matching;
            }
            std::thread::sleep(Duration::from_millis(20));
        }
    }

    /// Encodes and sends `value` (a [`Value::Message`] matching the schema).
    pub fn publish(&self, value: &Value) -> Result<()> {
        let bytes = codec::encode(&self.schema, value)?;
        self.inner
            .put(bytes)
            .attachment(self.metadata.clone())
            .wait()?;
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Taps
// ---------------------------------------------------------------------------

/// Watches a topic for a tool (see [`Node::tap`]). Dropping it stops.
pub struct Tap {
    _inner: zenoh::pubsub::Subscriber<()>,
}

/// A message seen by a [`Tap`], not decoded yet.
#[derive(Debug, Clone)]
pub struct RawMessage {
    /// Normalized topic name.
    pub topic: String,
    /// Name of the node that published it.
    pub publisher: String,
    /// Full signature of its type.
    pub signature: String,
    /// Fingerprint of its type.
    pub fingerprint: u64,
    /// The encoded message.
    pub payload: Vec<u8>,
}

impl RawMessage {
    /// Decodes the message with the type described by its signature.
    pub fn decode(&self) -> Result<(Arc<Schema>, Value)> {
        let schema = parse_signature(&self.signature)?;
        let value = codec::decode(&schema, &self.payload)?;
        Ok((schema, value))
    }
}

// ---------------------------------------------------------------------------
// Subscriber and inbox
// ---------------------------------------------------------------------------

/// Ids of subscribers and services, unique in the process.
pub(crate) static NEXT_SUBSCRIBER_ID: AtomicU64 = AtomicU64::new(1);

/// A subscription to one topic. Messages go to the [`Inbox`] given when it
/// was created. Dropping the subscriber ends the subscription.
pub struct Subscriber {
    id: u64,
    topic: Arc<TopicCheck>,
    _inner: zenoh::pubsub::Subscriber<()>,
    _listed: Listed,
}

impl Subscriber {
    /// Identifier of this subscriber, found in [`Received::subscriber`].
    pub fn id(&self) -> u64 {
        self.id
    }

    /// The normalized topic name (for example `/chatter`).
    pub fn topic(&self) -> &str {
        &self.topic.topic
    }

    /// The message type expected.
    pub fn schema(&self) -> &Arc<Schema> {
        &self.topic.schema
    }
}

/// A message, a service request, or a problem, delivered to an [`Inbox`].
#[derive(Debug)]
pub struct Received {
    /// Id of the [`Subscriber`] or [`Service`] it was received for.
    pub subscriber: u64,
    /// The decoded message or request, or why it could not be used.
    pub result: Result<Value>,
    /// For a service request: how to answer it.
    pub reply: Option<Responder>,
}

/// What subscribers and services put in an inbox.
pub(crate) enum Delivery {
    Message(u64, Arc<TopicCheck>, Sample),
    Request(u64, Incoming),
}

/// Collects the messages of one or more subscribers (and the requests of
/// services), in arrival order.
pub struct Inbox {
    pub(crate) sender: mpsc::Sender<Delivery>,
    // `Receiver` cannot be shared between threads; the mutex makes `Inbox`
    // shareable (needed by the Python bindings).
    receiver: Mutex<mpsc::Receiver<Delivery>>,
}

impl Default for Inbox {
    fn default() -> Self {
        Self::new()
    }
}

impl Inbox {
    pub fn new() -> Self {
        let (sender, receiver) = mpsc::channel();
        Self {
            sender,
            receiver: Mutex::new(receiver),
        }
    }

    /// Waits up to `timeout` for the next message. Returns `None` on
    /// timeout.
    ///
    /// A message of the wrong type is never returned as a message: the first
    /// one from a given publisher is returned as an [`Error::TypeMismatch`],
    /// the next ones are dropped silently.
    pub fn recv_timeout(&self, timeout: Duration) -> Option<Received> {
        let deadline = Instant::now() + timeout;
        let receiver = self
            .receiver
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        loop {
            let remaining = deadline.saturating_duration_since(Instant::now());
            match receiver.recv_timeout(remaining).ok()? {
                Delivery::Message(subscriber, topic, sample) => {
                    if let Some(result) = topic.check(&sample) {
                        return Some(Received {
                            subscriber,
                            result,
                            reply: None,
                        });
                    }
                }
                Delivery::Request(service, incoming) => {
                    let (result, responder) = incoming.open();
                    return Some(Received {
                        subscriber: service,
                        result,
                        reply: Some(responder),
                    });
                }
            }
        }
    }

    /// Returns the next message if one is already waiting, without blocking.
    pub fn try_recv(&self) -> Option<Received> {
        self.recv_timeout(Duration::ZERO)
    }
}

/// What a subscriber needs to check incoming samples.
pub(crate) struct TopicCheck {
    topic: String,
    schema: Arc<Schema>,
    /// Publishers already reported for a type mismatch (node name and
    /// fingerprint), so each problem is reported once, not per message.
    reported: Mutex<HashSet<(String, u64)>>,
}

impl TopicCheck {
    /// Checks and decodes a sample. Returns `None` when the sample must be
    /// dropped silently.
    fn check(&self, sample: &Sample) -> Option<Result<Value>> {
        let metadata = match sample.attachment() {
            None => {
                return Some(Err(Error::BadMetadata {
                    topic: self.topic.clone(),
                    details: "it was probably not sent by Kodora".into(),
                }));
            }
            Some(bytes) => match Metadata::decode(&bytes.to_bytes()) {
                Ok(metadata) => metadata,
                Err(details) => {
                    return Some(Err(Error::BadMetadata {
                        topic: self.topic.clone(),
                        details: details.into(),
                    }));
                }
            },
        };
        if metadata.fingerprint != self.schema.fingerprint() {
            let key = (metadata.node.clone(), metadata.fingerprint);
            // A poisoned lock only means another thread panicked while
            // holding it; the set itself is still usable.
            let mut reported = self
                .reported
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            if !reported.insert(key) {
                return None;
            }
            return Some(Err(Error::TypeMismatch {
                topic: self.topic.clone(),
                publisher: metadata.node,
                published: metadata.signature,
                expected: self.schema.full_signature(),
            }));
        }
        Some(codec::decode(&self.schema, &sample.payload().to_bytes()).map_err(Error::from))
    }
}

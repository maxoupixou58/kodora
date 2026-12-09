//! Nodes, publishers, subscribers and the router.
//!
//! Every node connects, as a Zenoh *client*, to a *router* started by
//! `kd run`. The router only listens on the local machine (`127.0.0.1`), so
//! nothing is exposed to the network and no firewall prompt appears.

use std::collections::HashSet;
use std::net::TcpListener;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use zenoh::Wait;
use zenoh::handlers::FifoChannelHandler;
use zenoh::sample::Sample;

use crate::codec::{self, Value};
use crate::error::{Error, Result};
use crate::meta::Metadata;
use crate::names::{check_node_name, normalize_topic, topic_key};
use crate::schema::Schema;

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

fn base_config(mode: &str) -> Result<zenoh::Config> {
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
        let start_error = |details: String| Error::RouterStart {
            endpoint: endpoint.to_owned(),
            details,
        };
        let mut config = base_config("router")?;
        config
            .insert_json5("listen/endpoints", &format!(r#"["tcp/{endpoint}"]"#))
            .map_err(|err| start_error(err.to_string()))?;
        let session = zenoh::open(config)
            .wait()
            .map_err(|err| start_error(err.to_string()))?;
        Ok(Self {
            endpoint: endpoint.to_owned(),
            _session: session,
        })
    }

    /// Starts a router on a free port of `127.0.0.1`.
    pub fn start_on_free_port() -> Result<Self> {
        Self::start(&format!("127.0.0.1:{}", free_local_port()?))
    }

    /// The address nodes must connect to (for example `127.0.0.1:7447`).
    pub fn endpoint(&self) -> &str {
        &self.endpoint
    }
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
pub struct Node {
    name: String,
    session: zenoh::Session,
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
        Ok(Self {
            name: name.to_owned(),
            session,
        })
    }

    /// The node name.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Creates a publisher of `schema` messages on `topic`.
    pub fn publisher(&self, topic: &str, schema: Arc<Schema>) -> Result<Publisher> {
        let topic = normalize_topic(topic)?;
        let metadata = Metadata {
            fingerprint: schema.fingerprint(),
            node: self.name.clone(),
            signature: schema.full_signature(),
        }
        .encode();
        let inner = self.session.declare_publisher(topic_key(&topic)).wait()?;
        Ok(Publisher {
            topic,
            schema,
            metadata,
            inner,
        })
    }

    /// Creates a subscriber to `schema` messages on `topic`.
    pub fn subscriber(&self, topic: &str, schema: Arc<Schema>) -> Result<Subscriber> {
        let topic = normalize_topic(topic)?;
        let inner = self.session.declare_subscriber(topic_key(&topic)).wait()?;
        Ok(Subscriber {
            topic,
            schema,
            inner,
            reported: Mutex::new(HashSet::new()),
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
// Subscriber
// ---------------------------------------------------------------------------

/// Receives messages of one type on one topic.
///
/// Messages are queued as they arrive; read them with
/// [`Subscriber::recv_timeout`] or [`Subscriber::try_recv`].
pub struct Subscriber {
    topic: String,
    schema: Arc<Schema>,
    inner: zenoh::pubsub::Subscriber<FifoChannelHandler<Sample>>,
    /// Publishers already reported for a type mismatch (node name and
    /// fingerprint), so each problem is reported once, not per message.
    reported: Mutex<HashSet<(String, u64)>>,
}

impl Subscriber {
    /// The normalized topic name (for example `/chatter`).
    pub fn topic(&self) -> &str {
        &self.topic
    }

    /// The message type expected.
    pub fn schema(&self) -> &Arc<Schema> {
        &self.schema
    }

    /// Waits up to `timeout` for a message. Returns `Ok(None)` on timeout.
    ///
    /// A message of the wrong type is never returned: the first one from a
    /// given publisher gives an [`Error::TypeMismatch`], the next ones are
    /// dropped silently.
    pub fn recv_timeout(&self, timeout: Duration) -> Result<Option<Value>> {
        let deadline = std::time::Instant::now() + timeout;
        loop {
            match self.inner.recv_deadline(deadline)? {
                None => return Ok(None),
                Some(sample) => {
                    if let Some(result) = self.check(&sample) {
                        return result.map(Some);
                    }
                }
            }
        }
    }

    /// Returns a message if one is already waiting, without blocking.
    pub fn try_recv(&self) -> Result<Option<Value>> {
        while let Some(sample) = self.inner.try_recv()? {
            if let Some(result) = self.check(&sample) {
                return result.map(Some);
            }
        }
        Ok(None)
    }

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

//! Seeing the whole system: which nodes run, and what they publish and
//! listen to.
//!
//! Every [`Node`] describes itself on the Kodora network:
//!
//! | key                    | what                                               |
//! |------------------------|----------------------------------------------------|
//! | `kd/@node/<name>/<id>` | a liveliness token: present while the node runs    |
//! | `kd/@info/<name>/<id>` | its [`NodeInfo`] in JSON, published when it changes |
//! |                        | and answered when asked                            |
//!
//! `<id>` is unique to each node, so two nodes with the same name are both
//! seen (and can be reported). A key segment that starts with `@` is only
//! matched by the very same segment, never by `*` or `**`: these keys never
//! mix with topics (`kd/**`).
//!
//! Tools (the CLI, `kd run`, the window) follow the system with a [`Graph`].

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::sync::{Arc, Mutex, MutexGuard, mpsc};
use std::thread;
use std::time::Duration;

use serde::{Deserialize, Serialize};
use zenoh::Wait;
use zenoh::query::{ConsolidationMode, QueryTarget};
use zenoh::sample::{Sample, SampleKind};

use crate::error::Result;
use crate::node::Node;
use crate::param::{self, ParamTable};
use crate::schema::{Schema, fnv1a_64};

/// How long tools wait for the nodes to answer.
const QUERY_TIMEOUT: Duration = Duration::from_secs(2);

/// What a node says about itself.
///
/// Fields added in later versions have a default, so tools and nodes of
/// different Kodora versions still understand each other.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct NodeInfo {
    /// The node name, for example `avoid`.
    pub name: String,
    /// Unique identifier of this node.
    pub id: String,
    /// What runs the node, for example `nodes/avoid.py` or `simulator`.
    #[serde(default)]
    pub program: String,
    /// Process id.
    #[serde(default)]
    pub pid: u32,
    /// Name of the computer the node runs on.
    #[serde(default)]
    pub host: String,
    /// Kodora version of the node.
    #[serde(default)]
    pub version: String,
    #[serde(default)]
    pub publishers: Vec<TopicInfo>,
    #[serde(default)]
    pub subscribers: Vec<TopicInfo>,
    /// Services the node answers.
    #[serde(default)]
    pub services: Vec<ServiceInfo>,
    /// Parameters, with their current values (see [`Node::declare_param`]).
    #[serde(default)]
    pub params: BTreeMap<String, serde_json::Value>,
    /// Grows each time the node describes itself: of two descriptions of a
    /// node, the one with the higher revision is the newer.
    #[serde(default)]
    pub revision: u64,
}

impl NodeInfo {
    /// Hidden nodes (whose name starts with `_`) are the tools' own nodes,
    /// such as `kd topic echo`. They are not listed by default and never
    /// cause warnings.
    pub fn is_hidden(&self) -> bool {
        self.name.starts_with('_')
    }
}

/// One publisher or subscriber of a node.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TopicInfo {
    /// Normalized topic name, for example `/scan`.
    pub topic: String,
    /// Message type name, for example `LaserScan`.
    #[serde(rename = "type")]
    pub type_name: String,
    /// Full signature of the message type (see [`Schema::full_signature`]).
    pub signature: String,
}

impl TopicInfo {
    fn new(topic: &str, schema: &Schema) -> Self {
        Self {
            topic: topic.to_owned(),
            type_name: schema.name().to_owned(),
            signature: schema.full_signature(),
        }
    }

    /// Fingerprint of the message type, as in [`Schema::fingerprint`].
    pub fn fingerprint(&self) -> u64 {
        fnv1a_64(self.signature.as_bytes())
    }
}

/// A service offered by a node.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ServiceInfo {
    /// Normalized service name, for example `/sim/reset`.
    pub name: String,
    /// What the service expects.
    pub request: TypeInfo,
    /// What the service answers.
    pub response: TypeInfo,
}

/// A message type, as published in a description.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TypeInfo {
    /// Message type name, for example `Empty`.
    #[serde(rename = "type")]
    pub type_name: String,
    /// Full signature of the message type (see [`Schema::full_signature`]).
    pub signature: String,
}

impl TypeInfo {
    pub(crate) fn new(schema: &Schema) -> Self {
        Self {
            type_name: schema.name().to_owned(),
            signature: schema.full_signature(),
        }
    }
}

/// Everything known about one topic, gathered from the nodes.
#[derive(Debug, Clone, PartialEq)]
pub struct TopicSummary {
    pub topic: String,
    /// Nodes that publish it, with the type they publish.
    pub publishers: Vec<(String, TopicInfo)>,
    /// Nodes that listen to it, with the type they expect.
    pub subscribers: Vec<(String, TopicInfo)>,
}

impl TopicSummary {
    /// The type names used on this topic (more than one means a mismatch).
    pub fn type_names(&self) -> BTreeSet<&str> {
        self.publishers
            .iter()
            .chain(&self.subscribers)
            .map(|(_, info)| info.type_name.as_str())
            .collect()
    }
}

/// Gathers the topics used by `nodes`, sorted by name.
pub fn topics(nodes: &[NodeInfo]) -> Vec<TopicSummary> {
    let mut topics: BTreeMap<&str, TopicSummary> = BTreeMap::new();
    let empty = |topic: &str| TopicSummary {
        topic: topic.to_owned(),
        publishers: Vec::new(),
        subscribers: Vec::new(),
    };
    for node in nodes {
        for info in &node.publishers {
            topics
                .entry(info.topic.as_str())
                .or_insert_with(|| empty(&info.topic))
                .publishers
                .push((node.name.clone(), info.clone()));
        }
        for info in &node.subscribers {
            topics
                .entry(info.topic.as_str())
                .or_insert_with(|| empty(&info.topic))
                .subscribers
                .push((node.name.clone(), info.clone()));
        }
    }
    topics.into_values().collect()
}

// ---------------------------------------------------------------------------
// Node side
// ---------------------------------------------------------------------------

fn presence_key(name: &str, id: &str) -> String {
    format!("kd/@node/{name}/{id}")
}

fn info_key(name: &str, id: &str) -> String {
    format!("kd/@info/{name}/{id}")
}

/// Whether a topic entry is a publisher or a subscriber.
#[derive(Clone, Copy, PartialEq)]
pub(crate) enum Role {
    Publisher,
    Subscriber,
}

/// What a node publishes about itself. Shared by the node and by its
/// publishers and subscribers, which add and remove themselves.
pub(crate) struct Presence {
    session: zenoh::Session,
    key: String,
    state: Mutex<PresenceState>,
}

struct PresenceState {
    info: NodeInfo,
    /// Publishers and subscribers, each with an entry number so it can be
    /// removed when dropped.
    entries: Vec<(u64, Role, TopicInfo)>,
    services: Vec<(u64, ServiceInfo)>,
    params: ParamTable,
    next_entry: u64,
}

/// What keeps a node visible: dropping it makes the node disappear.
pub(crate) struct Declared {
    _token: zenoh::liveliness::LivelinessToken,
    _queryable: zenoh::query::Queryable<()>,
    _params: zenoh::query::Queryable<()>,
}

impl Presence {
    /// Makes the node `name` visible to the tools.
    pub(crate) fn declare(session: &zenoh::Session, name: &str) -> Result<(Arc<Self>, Declared)> {
        let id = session.zid().to_string();
        let key = info_key(name, &id);
        let presence = Arc::new(Self {
            session: session.clone(),
            key: key.clone(),
            state: Mutex::new(PresenceState {
                info: NodeInfo {
                    name: name.to_owned(),
                    id: id.clone(),
                    program: String::new(),
                    pid: std::process::id(),
                    host: host_name(),
                    version: crate::VERSION.to_owned(),
                    ..NodeInfo::default()
                },
                entries: Vec::new(),
                services: Vec::new(),
                params: ParamTable::default(),
                next_entry: 0,
            }),
        });
        // The queryable keeps a reference to the presence; it is dropped
        // (with that reference) when the node is dropped.
        let answer = Arc::clone(&presence);
        let queryable = session
            .declare_queryable(key.clone())
            .callback(move |query| {
                // Answer with this node's own key (the query's key may be
                // `kd/@info/*/*`). A tool that stopped waiting is not a
                // problem of this node.
                let _ = query.reply(&answer.key, answer.json()).wait();
            })
            .wait()?;
        let params = param::serve(session, &presence, name, &id)?;
        let token = session
            .liveliness()
            .declare_token(presence_key(name, &id))
            .wait()?;
        presence.announce();
        let declared = Declared {
            _token: token,
            _queryable: queryable,
            _params: params,
        };
        Ok((presence, declared))
    }

    /// The node id (see [`NodeInfo::id`]).
    pub(crate) fn id(&self) -> String {
        self.lock().info.id.clone()
    }

    /// Records a new publisher or subscriber; returns its entry number.
    pub(crate) fn add(&self, role: Role, topic: &str, schema: &Schema) -> u64 {
        let entry = {
            let mut state = self.lock();
            let entry = state.next_entry;
            state.next_entry += 1;
            state
                .entries
                .push((entry, role, TopicInfo::new(topic, schema)));
            entry
        };
        self.announce();
        entry
    }

    /// Records a new service; returns its entry number.
    pub(crate) fn add_service(&self, info: ServiceInfo) -> u64 {
        let entry = {
            let mut state = self.lock();
            let entry = state.next_entry;
            state.next_entry += 1;
            state.services.push((entry, info));
            entry
        };
        self.announce();
        entry
    }

    /// Whether this node offers the service `name` (normalized).
    pub(crate) fn offers(&self, name: &str) -> bool {
        self.lock()
            .services
            .iter()
            .any(|(_, info)| info.name == name)
    }

    /// Forgets a publisher, subscriber or service that was dropped.
    pub(crate) fn remove(&self, entry: u64) {
        {
            let mut state = self.lock();
            state.entries.retain(|(number, _, _)| *number != entry);
            state.services.retain(|(number, _)| *number != entry);
        }
        self.announce();
    }

    pub(crate) fn set_program(&self, program: &str) {
        self.lock().info.program = program.to_owned();
        self.announce();
    }

    /// The current description, in JSON.
    fn json(&self) -> Vec<u8> {
        let info = {
            let mut state = self.lock();
            state.info.revision += 1;
            let mut info = state.info.clone();
            for (_, role, topic) in &state.entries {
                match role {
                    Role::Publisher => info.publishers.push(topic.clone()),
                    Role::Subscriber => info.subscribers.push(topic.clone()),
                }
            }
            info.services = state.services.iter().map(|(_, s)| s.clone()).collect();
            info.params = state.params.values().clone();
            info
        };
        // Serializing plain strings and numbers cannot fail.
        serde_json::to_vec(&info).unwrap_or_default()
    }

    /// Runs `f` on the node's parameters. Call [`announce`](Self::announce)
    /// after changing them.
    pub(crate) fn params<R>(&self, f: impl FnOnce(&mut ParamTable) -> R) -> R {
        f(&mut self.lock().params)
    }

    /// Tells the tools that the description changed.
    pub(crate) fn announce(&self) {
        // Errors are ignored: tools that missed it will ask again.
        let _ = self.session.put(&self.key, self.json()).wait();
    }

    fn lock(&self) -> MutexGuard<'_, PresenceState> {
        // A poisoned lock only means another thread panicked while holding
        // it; the state itself is still usable.
        self.state
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }
}

/// Name of this computer, as nodes report it in [`NodeInfo::host`].
pub fn host_name() -> String {
    let from_env = |name: &str| std::env::var(name).ok().filter(|v| !v.is_empty());
    #[cfg(windows)]
    {
        if let Some(name) = from_env("COMPUTERNAME") {
            return name;
        }
    }
    #[cfg(unix)]
    {
        for path in ["/proc/sys/kernel/hostname", "/etc/hostname"] {
            if let Ok(text) = std::fs::read_to_string(path) {
                let text = text.trim();
                if !text.is_empty() {
                    return text.to_owned();
                }
            }
        }
    }
    from_env("HOSTNAME").unwrap_or_else(|| String::from("unknown"))
}

// ---------------------------------------------------------------------------
// Tool side
// ---------------------------------------------------------------------------

/// Follows the nodes of a robot: who is there, and what each one does.
///
/// ```no_run
/// use kodora_core::{Node, graph::Graph};
///
/// let node = Node::connect("_list", "127.0.0.1:7447")?;
/// let graph = Graph::watch(&node)?;
/// for info in graph.nodes() {
///     println!("{} publishes {} topic(s)", info.name, info.publishers.len());
/// }
/// # Ok::<(), kodora_core::Error>(())
/// ```
pub struct Graph {
    state: Arc<Mutex<GraphState>>,
    // Dropping the subscribers stops the updates and the fetching thread.
    _presence: zenoh::pubsub::Subscriber<()>,
    _infos: zenoh::pubsub::Subscriber<()>,
}

#[derive(Default)]
struct GraphState {
    /// Nodes present, as `<name>/<id>`.
    alive: BTreeSet<String>,
    /// Latest description of each node, by `<name>/<id>`.
    infos: HashMap<String, NodeInfo>,
    /// Counts changes, so a window knows when to redraw.
    changes: u64,
}

impl Graph {
    /// Starts following the system through `node`'s connection. When it
    /// returns, the nodes already running are known.
    pub fn watch(node: &Node) -> Result<Self> {
        let session = node.session();
        let state = Arc::new(Mutex::new(GraphState::default()));

        // Nodes whose description must be asked for, handled by a thread:
        // Zenoh callbacks must not wait for answers themselves.
        let (to_fetch, fetch_queue) = mpsc::channel::<String>();

        let presence_state = Arc::clone(&state);
        let presence = session
            .liveliness()
            .declare_subscriber("kd/@node/*/*")
            .history(true)
            .callback(move |sample| {
                let Some(node) = node_of(&sample, "kd/@node/") else {
                    return;
                };
                let mut state = lock(&presence_state);
                match sample.kind() {
                    SampleKind::Put => {
                        if !state.infos.contains_key(&node) {
                            let _ = to_fetch.send(node.clone());
                        }
                        state.alive.insert(node);
                    }
                    SampleKind::Delete => {
                        state.alive.remove(&node);
                        state.infos.remove(&node);
                    }
                }
                state.changes += 1;
            })
            .wait()?;

        let info_state = Arc::clone(&state);
        let infos = session
            .declare_subscriber("kd/@info/*/*")
            .callback(move |sample| store_info(&info_state, &sample))
            .wait()?;

        let fetch_state = Arc::clone(&state);
        let fetch_session = session.clone();
        // If the thread cannot start, descriptions published later still
        // arrive; only nodes that never change would be missing.
        let _ = thread::Builder::new()
            .name("kodora-graph".to_owned())
            .spawn(move || {
                // Ends when the presence subscriber (and its sender) is gone.
                for node in fetch_queue {
                    fetch_infos(&fetch_session, &format!("kd/@info/{node}"), &fetch_state);
                }
            });

        // Know the nodes already running before returning.
        let tokens = session
            .liveliness()
            .get("kd/@node/*/*")
            .timeout(QUERY_TIMEOUT)
            .wait()?;
        while let Ok(reply) = tokens.recv() {
            if let Ok(sample) = reply.result()
                && let Some(node) = node_of(sample, "kd/@node/")
            {
                lock(&state).alive.insert(node);
            }
        }
        fetch_infos(session, "kd/@info/*/*", &state);

        Ok(Self {
            state,
            _presence: presence,
            _infos: infos,
        })
    }

    /// The nodes running now, sorted by name.
    pub fn nodes(&self) -> Vec<NodeInfo> {
        let state = lock(&self.state);
        let mut nodes: Vec<NodeInfo> = state
            .alive
            .iter()
            .filter_map(|node| state.infos.get(node).cloned())
            .collect();
        nodes.sort_by(|a, b| (&a.name, &a.id).cmp(&(&b.name, &b.id)));
        nodes
    }

    /// A number that grows whenever a node arrives, leaves or changes.
    pub fn changes(&self) -> u64 {
        lock(&self.state).changes
    }
}

/// `<name>/<id>` from a key such as `kd/@node/<name>/<id>`.
fn node_of(sample: &Sample, prefix: &str) -> Option<String> {
    sample
        .key_expr()
        .as_str()
        .strip_prefix(prefix)
        .map(str::to_owned)
}

fn store_info(state: &Mutex<GraphState>, sample: &Sample) {
    let (Some(node), Ok(info)) = (
        node_of(sample, "kd/@info/"),
        serde_json::from_slice::<NodeInfo>(&sample.payload().to_bytes()),
    ) else {
        // A description we cannot read (another Kodora version?) is skipped.
        return;
    };
    keep_newest(&mut lock(state), node, info);
}

/// Stores the description `info` of `node`, unless a newer one is known:
/// the answer to a request may arrive after an update the node published
/// later.
fn keep_newest(state: &mut GraphState, node: String, info: NodeInfo) {
    let newer_known = state
        .infos
        .get(&node)
        .is_some_and(|known| known.revision > info.revision);
    if !newer_known {
        state.infos.insert(node, info);
        state.changes += 1;
    }
}

/// Asks the nodes matching `key` for their description.
fn fetch_infos(session: &zenoh::Session, key: &str, state: &Mutex<GraphState>) {
    fetch_infos_within(session, key, state, QUERY_TIMEOUT);
}

fn fetch_infos_within(
    session: &zenoh::Session,
    key: &str,
    state: &Mutex<GraphState>,
    timeout: Duration,
) {
    let Ok(replies) = session
        .get(key)
        .target(QueryTarget::All)
        .consolidation(ConsolidationMode::None)
        .timeout(timeout)
        .wait()
    else {
        return;
    };
    while let Ok(reply) = replies.recv() {
        if let Ok(sample) = reply.result() {
            store_info(state, sample);
        }
    }
}

/// Asks every running node for its description, waiting at most `timeout`.
pub(crate) fn describe_all(session: &zenoh::Session, timeout: Duration) -> Vec<NodeInfo> {
    let state = Mutex::new(GraphState::default());
    fetch_infos_within(session, "kd/@info/*/*", &state, timeout);
    let state = state
        .into_inner()
        .unwrap_or_else(|poisoned| poisoned.into_inner());
    state.infos.into_values().collect()
}

fn lock(state: &Mutex<GraphState>) -> MutexGuard<'_, GraphState> {
    state
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::msgs::{LaserScan, Message, Twist};

    #[test]
    fn a_late_description_does_not_replace_a_newer_one() {
        let described = |revision: u64, topics: usize| NodeInfo {
            name: "avoid".to_owned(),
            revision,
            subscribers: vec![TopicInfo::new("/scan", &LaserScan::schema()); topics],
            ..NodeInfo::default()
        };
        let mut state = GraphState::default();
        let node = String::from("avoid/1");
        keep_newest(&mut state, node.clone(), described(2, 1));
        // The answer to a request made before the subscription arrives late.
        keep_newest(&mut state, node.clone(), described(1, 0));
        assert_eq!(state.infos[&node].subscribers.len(), 1);
        assert_eq!(state.changes, 1);
        keep_newest(&mut state, node.clone(), described(3, 2));
        assert_eq!(state.infos[&node].subscribers.len(), 2);
    }

    fn info(
        name: &str,
        publishes: &[(&str, Arc<Schema>)],
        listens: &[(&str, Arc<Schema>)],
    ) -> NodeInfo {
        NodeInfo {
            name: name.to_owned(),
            id: format!("{name}-id"),
            program: String::new(),
            pid: 1,
            host: String::new(),
            version: String::new(),
            publishers: publishes
                .iter()
                .map(|(topic, schema)| TopicInfo::new(topic, schema))
                .collect(),
            subscribers: listens
                .iter()
                .map(|(topic, schema)| TopicInfo::new(topic, schema))
                .collect(),
            ..NodeInfo::default()
        }
    }

    #[test]
    fn topics_gather_publishers_and_subscribers() {
        let nodes = [
            info(
                "sim",
                &[("/scan", LaserScan::schema())],
                &[("/cmd_vel", Twist::schema())],
            ),
            info(
                "avoid",
                &[("/cmd_vel", Twist::schema())],
                &[("/scan", LaserScan::schema())],
            ),
        ];
        let topics = topics(&nodes);
        let names: Vec<&str> = topics.iter().map(|t| t.topic.as_str()).collect();
        assert_eq!(names, ["/cmd_vel", "/scan"]);
        assert_eq!(topics[0].publishers[0].0, "avoid");
        assert_eq!(topics[0].subscribers[0].0, "sim");
        assert_eq!(topics[0].type_names(), BTreeSet::from(["Twist"]));
        assert_eq!(
            topics[1].publishers[0].1.fingerprint(),
            LaserScan::schema().fingerprint()
        );
    }

    #[test]
    fn descriptions_read_with_missing_fields() {
        // A description from a version that knew fewer fields.
        let info: NodeInfo = serde_json::from_str(r#"{"name": "old", "id": "1"}"#).unwrap();
        assert_eq!(info.name, "old");
        assert!(info.publishers.is_empty());
        assert!(!info.is_hidden());
    }
}

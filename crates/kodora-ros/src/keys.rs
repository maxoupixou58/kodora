//! rmw_zenoh's Zenoh keys: where a topic's messages go, and the liveliness
//! tokens that tell ROS 2 which nodes, publishers and subscriptions exist
//! (what `ros2 node list` and `ros2 topic list` show).
//!
//! From rmw_zenoh's design document (`docs/design.md`):
//!
//! - a topic: `<domain>/<topic>/<DDS type>/<type hash>`, for example
//!   `0/chatter/std_msgs::msg::dds_::String_/RIHS01_df66…`;
//! - a node: `@ros2_lv/<domain>/<session>/<node id>/<node id>/NN/<enclave>/<namespace>/<node>`;
//! - a publisher (`MP`), a subscription (`MS`), a service server (`SS`)
//!   or client (`SC`): the node's key with `<entity id>` in place of the
//!   second node id, then `/<topic>/<DDS type>/<type hash>/<QoS>`.
//!
//! In a token, names are "mangled": each `/` becomes `%`, and an empty name
//! is `%`.

use std::fmt;

/// The DDS name of a ROS 2 type, as rmw_zenoh writes it in its keys:
/// `sensor_msgs/msg/LaserScan` → `sensor_msgs::msg::dds_::LaserScan_`.
pub fn dds_type_name(interface: &str) -> String {
    let mut parts: Vec<&str> = interface.split('/').collect();
    let last = parts.pop().unwrap_or_default();
    parts.push("dds_");
    format!("{}::{last}_", parts.join("::"))
}

/// The ROS 2 name of a DDS type name: the opposite of [`dds_type_name`].
pub fn ros_type_name(dds: &str) -> Option<String> {
    let (package, rest) = dds.split_once("::")?;
    let (kind, rest) = rest.split_once("::dds_::")?;
    let name = rest.strip_suffix('_')?;
    Some(format!("{package}/{kind}/{name}"))
}

/// The key of a topic's messages. `topic` is the fully qualified name
/// (`/scan`, `/robot1/scan`); `hash` is [`crate::type_hash`]'s.
///
/// ```
/// use kodora_ros::topic_key;
///
/// assert_eq!(
///     topic_key(0, "/chatter", "std_msgs/msg/String", "RIHS01_df66"),
///     "0/chatter/std_msgs::msg::dds_::String_/RIHS01_df66"
/// );
/// ```
pub fn topic_key(domain: u32, topic: &str, interface: &str, hash: &str) -> String {
    format!(
        "{domain}/{}/{}/{hash}",
        topic.trim_matches('/'),
        dds_type_name(interface)
    )
}

/// A name in a liveliness token: each `/` becomes `%`; an empty name is `%`.
pub fn mangle(name: &str) -> String {
    if name.is_empty() {
        "%".to_owned()
    } else {
        name.replace('/', "%")
    }
}

/// The opposite of [`mangle`].
pub fn unmangle(name: &str) -> String {
    if name == "%" {
        String::new()
    } else {
        name.replace('%', "/")
    }
}

/// What a liveliness token stands for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EntityKind {
    Node,
    Publisher,
    Subscription,
    ServiceServer,
    ServiceClient,
}

impl EntityKind {
    fn code(self) -> &'static str {
        match self {
            EntityKind::Node => "NN",
            EntityKind::Publisher => "MP",
            EntityKind::Subscription => "MS",
            EntityKind::ServiceServer => "SS",
            EntityKind::ServiceClient => "SC",
        }
    }

    fn from_code(code: &str) -> Option<Self> {
        Some(match code {
            "NN" => EntityKind::Node,
            "MP" => EntityKind::Publisher,
            "MS" => EntityKind::Subscription,
            "SS" => EntityKind::ServiceServer,
            "SC" => EntityKind::ServiceClient,
            _ => return None,
        })
    }
}

/// The quality of service of a publisher or a subscription, as much of it
/// as Kodora uses. ROS 2's default: reliable, volatile, the last 10
/// messages kept.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Qos {
    /// Reliable (resent when lost), or best effort (sensor data).
    pub reliable: bool,
    /// A late subscriber still gets the last messages (`/tf_static`).
    pub transient_local: bool,
    /// How many messages are kept.
    pub depth: u32,
}

impl Default for Qos {
    fn default() -> Self {
        Qos {
            reliable: true,
            transient_local: false,
            depth: 10,
        }
    }
}

/// rmw's numbers of the policies (`rmw/types.h`).
const RELIABILITY_BEST_EFFORT: u8 = 2;
const DURABILITY_TRANSIENT_LOCAL: u8 = 1;

impl Qos {
    /// ROS 2's profile for sensor data: best effort, the last 5 messages.
    pub fn sensor_data() -> Self {
        Qos {
            reliable: false,
            transient_local: false,
            depth: 5,
        }
    }

    /// The QoS in a token, as rmw_zenoh's `qos_to_keyexpr` writes it:
    /// `<reliability>:<durability>:<history>,<depth>:<deadline s>,<ns>:<lifespan s>,<ns>:<liveliness>,<s>,<ns>`,
    /// each policy left empty when it is ROS 2's default.
    pub fn to_key(self) -> String {
        let reliability = if self.reliable {
            String::new()
        } else {
            RELIABILITY_BEST_EFFORT.to_string()
        };
        let durability = if self.transient_local {
            DURABILITY_TRANSIENT_LOCAL.to_string()
        } else {
            String::new()
        };
        format!("{reliability}:{durability}:,{}:,:,:,,", self.depth)
    }

    /// The QoS of a token's last chunk; policies Kodora does not use are
    /// ignored.
    pub fn from_key(key: &str) -> Option<Self> {
        let mut parts = key.split(':');
        let reliability = parts.next()?;
        let durability = parts.next()?;
        let history = parts.next()?;
        let depth = history.split(',').nth(1)?;
        Some(Qos {
            reliable: reliability != RELIABILITY_BEST_EFFORT.to_string(),
            transient_local: durability == DURABILITY_TRANSIENT_LOCAL.to_string(),
            depth: depth.parse().unwrap_or(0),
        })
    }
}

/// A topic or a service in a liveliness token.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TokenTopic {
    /// Fully qualified (`/scan`).
    pub name: String,
    /// ROS 2's name (`sensor_msgs/msg/LaserScan`).
    pub interface: String,
    /// `RIHS01_…`.
    pub hash: String,
    pub qos: Qos,
}

/// A liveliness token of rmw_zenoh: a node, or one of its publishers,
/// subscriptions, service servers or clients.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Token {
    pub domain: u32,
    /// The Zenoh session's id, in hexadecimal.
    pub session: String,
    pub node_id: u32,
    /// The node's own id for a node.
    pub entity_id: u32,
    pub kind: EntityKind,
    /// SROS's enclave, empty when not set.
    pub enclave: String,
    /// The node's namespace (`/` or `/robot1`).
    pub namespace: String,
    pub node: String,
    /// The topic or service of an entity other than a node.
    pub topic: Option<TokenTopic>,
}

/// The prefix of every token: `@` makes it a namespace of its own, never
/// matched by `*` or `**`.
pub const TOKEN_PREFIX: &str = "@ros2_lv";

impl Token {
    /// The key of every token of a domain: what to watch to know the ROS 2
    /// graph.
    pub fn all(domain: u32) -> String {
        format!("{TOKEN_PREFIX}/{domain}/**")
    }

    /// Reads a token's key; `None` if it is not one.
    pub fn parse(key: &str) -> Option<Self> {
        let chunks: Vec<&str> = key.split('/').collect();
        let [
            prefix,
            domain,
            session,
            node_id,
            entity_id,
            kind,
            enclave,
            namespace,
            node,
            rest @ ..,
        ] = chunks.as_slice()
        else {
            return None;
        };
        if *prefix != TOKEN_PREFIX {
            return None;
        }
        let kind = EntityKind::from_code(kind)?;
        let topic = match (kind, rest) {
            (EntityKind::Node, []) => None,
            (EntityKind::Node, _) => return None,
            (_, [topic, dds, hash, qos]) => Some(TokenTopic {
                name: unmangle(topic),
                interface: ros_type_name(dds)?,
                hash: (*hash).to_owned(),
                qos: Qos::from_key(qos)?,
            }),
            _ => return None,
        };
        Some(Token {
            domain: domain.parse().ok()?,
            session: (*session).to_owned(),
            node_id: node_id.parse().ok()?,
            entity_id: entity_id.parse().ok()?,
            kind,
            enclave: unmangle(enclave),
            namespace: unmangle(namespace),
            node: (*node).to_owned(),
            topic,
        })
    }
}

impl fmt::Display for Token {
    /// The token's key.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        // The namespace `/` is written `%`, as an empty one.
        let namespace = if self.namespace == "/" {
            ""
        } else {
            &self.namespace
        };
        write!(
            f,
            "{TOKEN_PREFIX}/{}/{}/{}/{}/{}/{}/{}/{}",
            self.domain,
            self.session,
            self.node_id,
            self.entity_id,
            self.kind.code(),
            mangle(&self.enclave),
            mangle(namespace),
            self.node
        )?;
        if let Some(topic) = &self.topic {
            write!(
                f,
                "/{}/{}/{}/{}",
                mangle(&topic.name),
                dds_type_name(&topic.interface),
                topic.hash,
                topic.qos.to_key()
            )?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const STRING_HASH: &str =
        "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18";

    #[test]
    fn keys_are_the_ones_of_the_design_document() {
        assert_eq!(
            topic_key(0, "/chatter", "std_msgs/msg/String", STRING_HASH),
            format!("0/chatter/std_msgs::msg::dds_::String_/{STRING_HASH}")
        );
        assert_eq!(
            topic_key(0, "/robot1/chatter", "std_msgs/msg/String", STRING_HASH),
            format!("0/robot1/chatter/std_msgs::msg::dds_::String_/{STRING_HASH}")
        );
        assert_eq!(
            dds_type_name("example_interfaces/srv/AddTwoInts"),
            "example_interfaces::srv::dds_::AddTwoInts_"
        );
        assert_eq!(
            ros_type_name("sensor_msgs::msg::dds_::LaserScan_").as_deref(),
            Some("sensor_msgs/msg/LaserScan")
        );
    }

    /// The tokens of ROS 2's talker and listener, from the design document.
    #[test]
    fn the_tokens_of_the_design_document_are_read_and_written_back() {
        let node = "@ros2_lv/0/aac3178e146ba6f1fc6e6a4085e77f21/0/0/NN/%/%/listener";
        let subscription = format!(
            "@ros2_lv/0/aac3178e146ba6f1fc6e6a4085e77f21/0/10/MS/%/%/listener/%chatter/std_msgs::msg::dds_::String_/{STRING_HASH}/::,10:,:,:,,"
        );
        let publisher = format!(
            "@ros2_lv/0/8b20917502ee955ac4476e0266340d5c/0/10/MP/%/%/talker/%chatter/std_msgs::msg::dds_::String_/{STRING_HASH}/::,7:,:,:,,"
        );
        let token = Token::parse(node).unwrap();
        assert_eq!(token.kind, EntityKind::Node);
        assert_eq!(token.node, "listener");
        assert_eq!(token.namespace, "");
        assert_eq!(token.to_string(), node);

        let token = Token::parse(&subscription).unwrap();
        assert_eq!(token.kind, EntityKind::Subscription);
        let topic = token.topic.clone().unwrap();
        assert_eq!(topic.name, "/chatter");
        assert_eq!(topic.interface, "std_msgs/msg/String");
        assert_eq!(topic.qos, Qos::default());
        assert_eq!(token.to_string(), subscription);

        let token = Token::parse(&publisher).unwrap();
        assert_eq!(token.topic.as_ref().unwrap().qos.depth, 7);
        assert_eq!(token.to_string(), publisher);
    }

    #[test]
    fn namespaces_and_qos_are_written_as_ros_2_writes_them() {
        assert_eq!(mangle("/robot1/scan"), "%robot1%scan");
        assert_eq!(unmangle("%robot1%scan"), "/robot1/scan");
        assert_eq!(Qos::sensor_data().to_key(), "2::,5:,:,:,,");
        assert_eq!(Qos::from_key("2::,5:,:,:,,").unwrap(), Qos::sensor_data());
        let token = Token {
            domain: 3,
            session: "ab".into(),
            node_id: 1,
            entity_id: 4,
            kind: EntityKind::Publisher,
            enclave: String::new(),
            namespace: "/robot1".into(),
            node: "kodora".into(),
            topic: Some(TokenTopic {
                name: "/robot1/scan".into(),
                interface: "sensor_msgs/msg/LaserScan".into(),
                hash: "RIHS01_x".into(),
                qos: Qos::sensor_data(),
            }),
        };
        let key = token.to_string();
        assert_eq!(
            key,
            "@ros2_lv/3/ab/1/4/MP/%/%robot1/kodora/%robot1%scan/sensor_msgs::msg::dds_::LaserScan_/RIHS01_x/2::,5:,:,:,,"
        );
        assert_eq!(Token::parse(&key).unwrap(), token);
    }

    #[test]
    fn other_keys_are_not_tokens() {
        assert!(Token::parse("0/chatter/std_msgs::msg::dds_::String_/RIHS01_x").is_none());
        assert!(Token::parse("@ros2_lv/0/ab/0/0/XX/%/%/node").is_none());
        assert!(Token::parse("@ros2_lv/0/ab/0/0/NN/%/%/node/extra").is_none());
        assert!(Token::parse("@ros2_lv/0/ab/0/0/MP/%/%/node").is_none());
    }
}

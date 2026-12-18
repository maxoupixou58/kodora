//! Kodora's side of ROS 2: what it takes to talk to ROS 2 nodes through
//! rmw_zenoh, ROS 2's Zenoh middleware, without ROS 2 installed.
//!
//! A pure library (no network), so that every part is tested directly:
//!
//! - [`Interfaces`]: ROS 2 message types, written as in their `.msg` files
//!   ([`Interfaces::standard`]: the ones Kodora's messages map to);
//! - [`type_hash`]: a type's hash (`RIHS01_…`), which rmw_zenoh puts in
//!   every key;
//! - [`cdr`]: ROS 2 messages in CDR, with their fixed-size arrays;
//! - [`topic_key`], [`Token`]: rmw_zenoh's keys of a topic and the
//!   liveliness tokens of its graph (nodes, publishers, subscriptions);
//! - [`Attachment`]: what rmw_zenoh attaches to every message;
//! - [`convert`]: Kodora's standard messages as ROS 2's, and back.
//!
//! What is checked: the hashes against ones published for ROS 2 (the
//! design document of rmw_zenoh, and values seen on ROS 2 Jazzy), the keys
//! and tokens against the examples of that document. What is not, yet:
//! a conversation with a running ROS 2 (ROADMAP, v0.6).

mod attachment;
pub mod cdr;
pub mod convert;
mod hash;
mod interface;
mod keys;

pub use attachment::{Attachment, GID_LEN};
pub use hash::type_hash;
pub use interface::{Element, Interface, Interfaces, Primitive, RosField, RosType};
pub use keys::{
    EntityKind, Qos, TOKEN_PREFIX, Token, TokenTopic, dds_type_name, mangle, ros_type_name,
    topic_key, unmangle,
};

use thiserror::Error;

/// A problem with a ROS 2 type or message.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum RosError {
    #[error("unknown ROS 2 type {0}")]
    UnknownInterface(String),

    #[error("in the ROS 2 type {interface}, this line cannot be read: {line}")]
    BadDefinition { interface: String, line: String },

    #[error("a ROS 2 message {interface} cannot be read or written: {why}")]
    Cdr { interface: String, why: String },

    #[error("the attachment of a ROS 2 message has {0} bytes, not the 33 rmw_zenoh writes")]
    BadAttachment(usize),

    #[error("Kodora's {0} has no ROS 2 type")]
    NoMapping(String),

    #[error("a {kodora} cannot be converted: {why}")]
    Mapping { kodora: String, why: String },
}

impl RosError {
    /// Stable error code, shown to users so they can search for it.
    pub fn code(&self) -> &'static str {
        match self {
            RosError::UnknownInterface(_) => "KD1301",
            RosError::BadDefinition { .. } => "KD1302",
            RosError::Cdr { .. } => "KD1303",
            RosError::BadAttachment(_) => "KD1304",
            RosError::NoMapping(_) => "KD1305",
            RosError::Mapping { .. } => "KD1306",
        }
    }

    /// How to fix the problem.
    pub fn fix(&self) -> String {
        match self {
            RosError::UnknownInterface(_) | RosError::NoMapping(_) => format!(
                "Kodora knows these ROS 2 types: {}",
                convert::MAPPINGS
                    .iter()
                    .map(|(_, ros)| *ros)
                    .collect::<Vec<_>>()
                    .join(", ")
            ),
            RosError::BadDefinition { .. } => {
                "write one field per line: its type, then its name (`float64 x`)".to_owned()
            }
            RosError::Cdr { .. } | RosError::BadAttachment(_) | RosError::Mapping { .. } => {
                "the ROS 2 node and Kodora disagree on the type: check that both use the \
                 same ROS 2 distribution (Jazzy or later)"
                    .to_owned()
            }
        }
    }
}

//! Errors of the Kodora core.
//!
//! Every error has a stable code (`KDxxxx`) and a message that says what
//! happened and how to fix it.

use thiserror::Error;

use crate::codec::CodecError;
use crate::schema::SchemaError;

/// Result type of the Kodora core.
pub type Result<T, E = Error> = std::result::Result<T, E>;

/// Any error returned by the Kodora core.
#[derive(Debug, Error)]
pub enum Error {
    #[error(transparent)]
    Schema(#[from] SchemaError),

    #[error(transparent)]
    Codec(#[from] CodecError),

    #[error(
        "`{topic}` is not a valid topic name: {reason}. \
         Examples of valid names: `chatter`, `/robot/cmd_vel`"
    )]
    InvalidTopic { topic: String, reason: &'static str },

    #[error(
        "`{name}` is not a valid node name: use letters, digits and `_`, \
         and do not start with a digit (for example `talker`)"
    )]
    InvalidNodeName { name: String },

    #[error(
        "cannot reach the Kodora router at {endpoint}.\n\
         Nodes talk to each other through a router started by `kd run`.\n\
         Fix: start your nodes with `kd run` from your project folder \
         (or start `kd run` first, then this node)."
    )]
    RouterUnreachable { endpoint: String, details: String },

    #[error(
        "cannot start the Kodora router on {endpoint}: {details}.\n\
         Fix: another program may already use this port; stop it or choose another port."
    )]
    RouterStart { endpoint: String, details: String },

    #[error(
        "type mismatch on topic `{topic}`: node `{publisher}` publishes {published}, \
         but this subscriber expects {expected}.\n\
         Fix: use the same message definition on both sides (same name, same fields \
         in the same order, same types)."
    )]
    TypeMismatch {
        topic: String,
        publisher: String,
        published: String,
        expected: String,
    },

    #[error("received a message without Kodora metadata on topic `{topic}`: {details}")]
    BadMetadata { topic: String, details: String },

    #[error("transport error: {0}")]
    Transport(String),
}

impl Error {
    /// Stable error code, shown to users so they can search for it.
    pub fn code(&self) -> &'static str {
        match self {
            Error::Schema(err) => err.code(),
            Error::Codec(err) => err.code(),
            Error::InvalidTopic { .. } => "KD0301",
            Error::InvalidNodeName { .. } => "KD0302",
            Error::RouterUnreachable { .. } => "KD0303",
            Error::RouterStart { .. } => "KD0304",
            Error::TypeMismatch { .. } => "KD0401",
            Error::BadMetadata { .. } => "KD0402",
            Error::Transport(_) => "KD0399",
        }
    }
}

impl From<zenoh::Error> for Error {
    fn from(err: zenoh::Error) -> Self {
        Error::Transport(err.to_string())
    }
}

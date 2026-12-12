//! Core of Kodora: nodes, messages and transport.
//!
//! This crate is used by the `kodora` CLI and by the Python package. Users
//! normally do not depend on it directly.

pub mod codec;
mod data;
pub mod diagnose;
pub mod discovery;
pub mod error;
pub mod graph;
pub mod lifecycle;
pub mod log;
mod meta;
pub mod msgs;
pub mod names;
pub mod node;
mod param;
pub mod schema;
pub mod service;
pub mod signature;
pub mod text;

pub use codec::{CodecError, Value, decode, encode};
pub use data::Offer;
pub use error::{Error, Result};
pub use node::{
    DEFAULT_ENDPOINT, ENDPOINT_ENV, Inbox, Node, Publisher, RawMessage, Received, Router,
    Subscriber, Tap, endpoint_from_env,
};
pub use param::check_param_value;
pub use schema::{Field, FieldType, Schema, SchemaError};
pub use service::{Answer, Responder, Service};

/// Version of the Kodora core, taken from `Cargo.toml`.
pub const VERSION: &str = env!("CARGO_PKG_VERSION");

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn version_is_not_empty() {
        assert!(!VERSION.is_empty());
    }
}

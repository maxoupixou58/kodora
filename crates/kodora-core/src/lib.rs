//! Core of Kodora: nodes, messages and transport.
//!
//! This crate is used by the `kodora` CLI and by the Python package. Users
//! normally do not depend on it directly.

pub mod codec;
pub mod schema;

pub use codec::{CodecError, Value, decode, encode};
pub use schema::{Field, FieldType, Schema, SchemaError};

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

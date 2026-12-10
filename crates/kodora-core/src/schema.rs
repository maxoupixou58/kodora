//! Message schemas: the description of a message type.
//!
//! Users never write schemas by hand. In Python, the `@msg` decorator builds
//! one from a dataclass; in Rust, it will be derived from a struct. The
//! schema is then used to encode and decode messages (see [`crate::codec`])
//! and to check that a publisher and a subscriber agree on the type of a
//! topic (see [`Schema::fingerprint`]).

use std::fmt;
use std::sync::Arc;

use thiserror::Error;

/// The type of one field of a message.
#[derive(Debug, Clone, PartialEq)]
pub enum FieldType {
    Bool,
    I8,
    I16,
    I32,
    /// Python's `int`.
    I64,
    U8,
    U16,
    U32,
    U64,
    F32,
    /// Python's `float`.
    F64,
    /// UTF-8 text. Python's `str`.
    String,
    /// Raw bytes. Python's `bytes`.
    Bytes,
    /// A variable-length list of values of the same type.
    List(Box<FieldType>),
    /// Another message, nested inside this one.
    Message(Arc<Schema>),
}

impl fmt::Display for FieldType {
    /// Writes the type the way users see it (Python-friendly names).
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            FieldType::Bool => f.write_str("bool"),
            FieldType::I8 => f.write_str("i8"),
            FieldType::I16 => f.write_str("i16"),
            FieldType::I32 => f.write_str("i32"),
            FieldType::I64 => f.write_str("int"),
            FieldType::U8 => f.write_str("u8"),
            FieldType::U16 => f.write_str("u16"),
            FieldType::U32 => f.write_str("u32"),
            FieldType::U64 => f.write_str("u64"),
            FieldType::F32 => f.write_str("f32"),
            FieldType::F64 => f.write_str("float"),
            FieldType::String => f.write_str("str"),
            FieldType::Bytes => f.write_str("bytes"),
            FieldType::List(item) => write!(f, "list[{item}]"),
            FieldType::Message(schema) => f.write_str(&schema.name),
        }
    }
}

/// One named field of a message.
#[derive(Debug, Clone, PartialEq)]
pub struct Field {
    pub name: String,
    pub ty: FieldType,
}

impl Field {
    pub fn new(name: impl Into<String>, ty: FieldType) -> Self {
        Self {
            name: name.into(),
            ty,
        }
    }
}

/// The description of a message type: its name and its ordered fields.
///
/// Field order matters: it is the order in which fields are encoded.
#[derive(Debug, Clone, PartialEq)]
pub struct Schema {
    name: String,
    fields: Vec<Field>,
}

/// An invalid message definition.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum SchemaError {
    #[error(
        "`{name}` is not a valid message name: use letters, digits and `_`, \
         and do not start with a digit (for example `RobotState`)"
    )]
    InvalidTypeName { name: String },

    #[error(
        "`{field}` is not a valid field name in message `{message}`: use letters, \
         digits and `_`, and do not start with a digit (for example `linear_speed`)"
    )]
    InvalidFieldName { message: String, field: String },

    #[error("message `{message}` has two fields named `{field}`: rename one of them")]
    DuplicateField { message: String, field: String },

    #[error(
        "cannot read the message type `{signature}`: {reason}.\n\
         Fix: make sure every node and tool uses the same Kodora version."
    )]
    BadSignature {
        signature: String,
        reason: &'static str,
    },
}

impl SchemaError {
    /// Stable error code, shown to users so they can search for it.
    pub fn code(&self) -> &'static str {
        match self {
            SchemaError::InvalidTypeName { .. } => "KD0101",
            SchemaError::InvalidFieldName { .. } => "KD0102",
            SchemaError::DuplicateField { .. } => "KD0103",
            SchemaError::BadSignature { .. } => "KD0104",
        }
    }
}

impl Schema {
    /// Creates a schema, checking that the names are valid and that no field
    /// name is used twice.
    pub fn new(name: impl Into<String>, fields: Vec<Field>) -> Result<Self, SchemaError> {
        let name = name.into();
        if !is_identifier(&name) {
            return Err(SchemaError::InvalidTypeName { name });
        }
        for (i, field) in fields.iter().enumerate() {
            if !is_identifier(&field.name) {
                return Err(SchemaError::InvalidFieldName {
                    message: name,
                    field: field.name.clone(),
                });
            }
            if fields[..i].iter().any(|other| other.name == field.name) {
                return Err(SchemaError::DuplicateField {
                    message: name,
                    field: field.name.clone(),
                });
            }
        }
        Ok(Self { name, fields })
    }

    /// Creates a schema without checking the names. Only for definitions
    /// written in Kodora itself, which tests check with [`Schema::new`].
    pub(crate) fn trusted(name: &str, fields: Vec<Field>) -> Self {
        Self {
            name: name.to_owned(),
            fields,
        }
    }

    /// The message type name, for example `Chatter`.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The fields, in encoding order.
    pub fn fields(&self) -> &[Field] {
        &self.fields
    }

    /// A one-line, human-readable description of this message, used in
    /// error messages. Example: `Chatter(text: str, count: int)`.
    pub fn signature(&self) -> String {
        let fields: Vec<String> = self
            .fields
            .iter()
            .map(|field| format!("{}: {}", field.name, field.ty))
            .collect();
        format!("{}({})", self.name, fields.join(", "))
    }

    /// The signature of this message followed by the signatures of every
    /// message nested inside it (each one once, in order of appearance).
    ///
    /// Two schemas are compatible exactly when their full signatures are
    /// equal.
    pub fn full_signature(&self) -> String {
        let mut signatures = vec![self.signature()];
        let mut seen = vec![self.name.clone()];
        collect_nested(&self.fields, &mut signatures, &mut seen);
        signatures.join("; ")
    }

    /// A short, stable identifier of this message type, computed from its
    /// full signature. Publishers attach it to every message so subscribers
    /// can detect a type mismatch.
    ///
    /// The value only depends on the signature, so it is identical in every
    /// language, on every platform and in every version of Kodora that keeps
    /// the same signature format.
    pub fn fingerprint(&self) -> u64 {
        fnv1a_64(self.full_signature().as_bytes())
    }
}

fn collect_nested(fields: &[Field], signatures: &mut Vec<String>, seen: &mut Vec<String>) {
    for field in fields {
        collect_nested_type(&field.ty, signatures, seen);
    }
}

fn collect_nested_type(ty: &FieldType, signatures: &mut Vec<String>, seen: &mut Vec<String>) {
    match ty {
        FieldType::List(item) => collect_nested_type(item, signatures, seen),
        FieldType::Message(schema) if !seen.contains(&schema.name) => {
            seen.push(schema.name.clone());
            signatures.push(schema.signature());
            collect_nested(&schema.fields, signatures, seen);
        }
        _ => {}
    }
}

/// Returns true if `name` looks like `my_name` or `MyName2`.
fn is_identifier(name: &str) -> bool {
    let mut chars = name.chars();
    match chars.next() {
        Some(first) if first.is_ascii_alphabetic() || first == '_' => {}
        _ => return false,
    }
    chars.all(|c| c.is_ascii_alphanumeric() || c == '_')
}

/// 64-bit FNV-1a hash. Implemented here (it is a few lines) so that the
/// fingerprint never changes because a dependency changed.
pub(crate) fn fnv1a_64(bytes: &[u8]) -> u64 {
    const OFFSET_BASIS: u64 = 0xcbf2_9ce4_8422_2325;
    const PRIME: u64 = 0x0000_0100_0000_01b3;
    let mut hash = OFFSET_BASIS;
    for &byte in bytes {
        hash ^= u64::from(byte);
        hash = hash.wrapping_mul(PRIME);
    }
    hash
}

#[cfg(test)]
mod tests {
    use super::*;

    fn chatter() -> Schema {
        Schema::new(
            "Chatter",
            vec![
                Field::new("text", FieldType::String),
                Field::new("count", FieldType::I64),
            ],
        )
        .unwrap()
    }

    #[test]
    fn signature_uses_python_friendly_names() {
        assert_eq!(chatter().signature(), "Chatter(text: str, count: int)");
    }

    #[test]
    fn full_signature_lists_nested_messages_once() {
        let point = Arc::new(
            Schema::new(
                "Point",
                vec![
                    Field::new("x", FieldType::F64),
                    Field::new("y", FieldType::F64),
                ],
            )
            .unwrap(),
        );
        let path = Schema::new(
            "Path",
            vec![
                Field::new("start", FieldType::Message(point.clone())),
                Field::new(
                    "points",
                    FieldType::List(Box::new(FieldType::Message(point))),
                ),
            ],
        )
        .unwrap();
        assert_eq!(
            path.full_signature(),
            "Path(start: Point, points: list[Point]); Point(x: float, y: float)"
        );
    }

    #[test]
    fn fingerprint_is_stable() {
        // This value must never change: it is sent over the network and
        // compared between different versions and languages.
        assert_eq!(chatter().fingerprint(), 0xd7c3_6e92_5935_e98b);
    }

    #[test]
    fn fingerprint_changes_with_field_type() {
        let other = Schema::new(
            "Chatter",
            vec![
                Field::new("text", FieldType::String),
                Field::new("count", FieldType::I32),
            ],
        )
        .unwrap();
        assert_ne!(chatter().fingerprint(), other.fingerprint());
    }

    #[test]
    fn fnv1a_matches_reference_values() {
        assert_eq!(fnv1a_64(b""), 0xcbf2_9ce4_8422_2325);
        assert_eq!(fnv1a_64(b"a"), 0xaf63_dc4c_8601_ec8c);
    }

    #[test]
    fn rejects_invalid_type_name() {
        let err = Schema::new("2fast", vec![]).unwrap_err();
        assert_eq!(err.code(), "KD0101");
    }

    #[test]
    fn rejects_invalid_field_name() {
        let err = Schema::new("Ok", vec![Field::new("my-field", FieldType::Bool)]).unwrap_err();
        assert_eq!(err.code(), "KD0102");
    }

    #[test]
    fn rejects_duplicate_field() {
        let err = Schema::new(
            "Ok",
            vec![
                Field::new("a", FieldType::Bool),
                Field::new("a", FieldType::I32),
            ],
        )
        .unwrap_err();
        assert_eq!(
            err.to_string(),
            "message `Ok` has two fields named `a`: rename one of them"
        );
    }
}

//! Reading a message type back from its signature.
//!
//! Every published message carries the full signature of its type (see
//! [`Schema::full_signature`]), for example:
//!
//! ```text
//! Twist(linear: Vector3, angular: Vector3); Vector3(x: float, y: float, z: float)
//! ```
//!
//! [`parse_signature`] rebuilds the [`Schema`] from it. Tools use it to decode
//! the messages of any topic without knowing their type in advance
//! (`kd topic echo`, the window).

use std::collections::HashMap;
use std::sync::Arc;

use crate::schema::{Field, FieldType, Schema, SchemaError};

/// Rebuilds the schema described by a full signature.
///
/// The result has exactly this signature, hence the same fingerprint as the
/// schema the publisher used.
///
/// ```
/// use kodora_core::signature::parse_signature;
///
/// let schema = parse_signature("Chatter(text: str, count: int)").unwrap();
/// assert_eq!(schema.name(), "Chatter");
/// assert_eq!(schema.fields().len(), 2);
/// ```
pub fn parse_signature(signature: &str) -> Result<Arc<Schema>, SchemaError> {
    let error = |reason| SchemaError::BadSignature {
        signature: signature.to_owned(),
        reason,
    };
    let mut definitions = HashMap::new();
    let mut root = None;
    for text in signature.split("; ") {
        let (name, fields) = parse_definition(text).ok_or_else(|| error("unexpected text"))?;
        root.get_or_insert(name);
        if definitions.insert(name, fields).is_some() {
            return Err(error("a message is described twice"));
        }
    }
    let root = root.ok_or_else(|| error("it is empty"))?;
    let mut builder = Builder {
        definitions,
        built: HashMap::new(),
        in_progress: Vec::new(),
    };
    let schema = builder.message(root).map_err(error)?;
    // The rebuilt schema must describe exactly the same type: otherwise its
    // fingerprint would differ from the publisher's.
    if schema.full_signature() != signature {
        return Err(error("it is not written the way Kodora writes it"));
    }
    Ok(schema)
}

/// One message of a signature: its name, then `(field, type)` pairs.
type Definition<'a> = (&'a str, Vec<(&'a str, &'a str)>);

/// Splits `Name(a: int, b: list[float])`.
fn parse_definition(text: &str) -> Option<Definition<'_>> {
    let (name, rest) = text.split_once('(')?;
    let body = rest.strip_suffix(')')?;
    let fields = if body.is_empty() {
        Vec::new()
    } else {
        body.split(", ")
            .map(|field| field.split_once(": "))
            .collect::<Option<Vec<_>>>()?
    };
    Some((name, fields))
}

/// Builds the schemas of a signature, each nested message once.
///
/// `'a` is the lifetime of the signature text: the builder only borrows
/// names from it, it never copies them.
struct Builder<'a> {
    definitions: HashMap<&'a str, Vec<(&'a str, &'a str)>>,
    built: HashMap<&'a str, Arc<Schema>>,
    /// Messages being built, to detect a message that contains itself.
    in_progress: Vec<&'a str>,
}

impl<'a> Builder<'a> {
    fn message(&mut self, name: &'a str) -> Result<Arc<Schema>, &'static str> {
        if let Some(schema) = self.built.get(name) {
            return Ok(Arc::clone(schema));
        }
        if self.in_progress.contains(&name) {
            return Err("a message contains itself");
        }
        // Cloning the list of `(field, type)` pairs only copies references
        // into the signature; it frees `self` for the recursive calls below.
        let fields = self
            .definitions
            .get(name)
            .ok_or("a nested message is not described")?
            .clone();
        self.in_progress.push(name);
        let fields = fields
            .into_iter()
            .map(|(field, ty)| Ok(Field::new(field, self.field_type(ty)?)))
            .collect::<Result<Vec<_>, &'static str>>()?;
        self.in_progress.pop();
        let schema =
            Arc::new(Schema::new(name, fields).map_err(|_| "it contains an invalid name")?);
        self.built.insert(name, Arc::clone(&schema));
        Ok(schema)
    }

    fn field_type(&mut self, text: &'a str) -> Result<FieldType, &'static str> {
        Ok(match text {
            "bool" => FieldType::Bool,
            "i8" => FieldType::I8,
            "i16" => FieldType::I16,
            "i32" => FieldType::I32,
            "int" => FieldType::I64,
            "u8" => FieldType::U8,
            "u16" => FieldType::U16,
            "u32" => FieldType::U32,
            "u64" => FieldType::U64,
            "f32" => FieldType::F32,
            "float" => FieldType::F64,
            "str" => FieldType::String,
            "bytes" => FieldType::Bytes,
            _ => match text.strip_prefix("list[").and_then(|t| t.strip_suffix(']')) {
                Some(item) => FieldType::List(Box::new(self.field_type(item)?)),
                None => FieldType::Message(self.message(text)?),
            },
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::msgs::all_schemas;

    fn round_trip(schema: &Schema) {
        let parsed = parse_signature(&schema.full_signature()).unwrap();
        assert_eq!(parsed.as_ref(), schema);
        assert_eq!(parsed.fingerprint(), schema.fingerprint());
    }

    #[test]
    fn standard_messages_round_trip() {
        for schema in all_schemas() {
            round_trip(&schema);
        }
    }

    #[test]
    fn every_field_type_round_trips() {
        let point = Arc::new(
            Schema::new(
                "Point",
                vec![
                    Field::new("x", FieldType::F32),
                    Field::new("tag", FieldType::String),
                ],
            )
            .unwrap(),
        );
        let empty = Arc::new(Schema::new("Nothing", vec![]).unwrap());
        let primitives = [
            FieldType::Bool,
            FieldType::I8,
            FieldType::I16,
            FieldType::I32,
            FieldType::I64,
            FieldType::U8,
            FieldType::U16,
            FieldType::U32,
            FieldType::U64,
            FieldType::F32,
            FieldType::F64,
            FieldType::String,
            FieldType::Bytes,
        ];
        let mut fields: Vec<Field> = primitives
            .into_iter()
            .enumerate()
            .map(|(i, ty)| Field::new(format!("f{i}"), ty))
            .collect();
        fields.push(Field::new("origin", FieldType::Message(point.clone())));
        fields.push(Field::new(
            "grid",
            FieldType::List(Box::new(FieldType::List(Box::new(FieldType::Message(
                point,
            ))))),
        ));
        fields.push(Field::new("nothing", FieldType::Message(empty)));
        round_trip(&Schema::new("Everything", fields).unwrap());
    }

    #[test]
    fn garbage_is_rejected() {
        for text in [
            "",
            "Chatter",
            "Chatter(text str)",
            "Chatter(text: str",
            "Path(start: Point)",
            "A(b: B); B(a: A)",
            "A(x: int); A(x: int)",
            "Chatter(text: str); Unused(x: int)",
            "Chatter(my-text: str)",
        ] {
            let err = parse_signature(text).unwrap_err();
            assert_eq!(err.code(), "KD0104", "signature {text:?}");
        }
    }
}

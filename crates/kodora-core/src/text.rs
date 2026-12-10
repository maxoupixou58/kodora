//! Messages as readable text: what `kd topic echo` prints and what
//! `kd topic pub` reads.
//!
//! Messages are printed in YAML block style:
//!
//! ```text
//! linear:
//!   x: 0.2
//!   y: 0.0
//!   z: 0.0
//! angular:
//!   ...
//! ```
//!
//! They are read from JSON values (the CLI turns the user's YAML into JSON
//! first). Missing fields take their zero value, so `{linear: {x: 0.2}}` is
//! a complete `Twist`.

use std::fmt::Write;
use std::sync::Arc;

use crate::codec::{CodecError, Value, join};
use crate::schema::{FieldType, Schema};

// ---------------------------------------------------------------------------
// Value to text
// ---------------------------------------------------------------------------

/// Writes `value` (a message of type `schema`) as YAML.
///
/// Lists longer than `max_list` show only their first `max_list` items and
/// their length; `None` shows every item.
///
/// ```
/// use kodora_core::msgs::{Message, Vector3};
/// use kodora_core::text::to_text;
///
/// let v = Vector3 { x: 1.0, y: 0.5, z: 0.0 };
/// assert_eq!(to_text(&Vector3::schema(), &v.to_value(), None), "x: 1.0\ny: 0.5\nz: 0.0\n");
/// ```
pub fn to_text(schema: &Schema, value: &Value, max_list: Option<usize>) -> String {
    let mut out = String::new();
    let printer = Printer { max_list };
    match value {
        Value::Message(values) if values.is_empty() => out.push_str("{}\n"),
        Value::Message(values) => printer.fields(&mut out, schema, values, 0),
        other => {
            out.push_str(&printer.inline(&FieldType::Message(Arc::new(schema.clone())), other))
        }
    }
    out
}

/// Writes `value` (a message of type `schema`) on one line, in YAML flow
/// style: `{linear: {x: 0.2, y: 0.0, z: 0.0}, angular: {...}}`.
///
/// ```
/// use kodora_core::msgs::{Message, Vector3};
/// use kodora_core::text::to_inline;
///
/// let v = Vector3 { x: 1.0, y: 0.5, z: 0.0 };
/// assert_eq!(to_inline(&Vector3::schema(), &v.to_value()), "{x: 1.0, y: 0.5, z: 0.0}");
/// ```
pub fn to_inline(schema: &Schema, value: &Value) -> String {
    let printer = Printer { max_list: None };
    printer.inline(&FieldType::Message(Arc::new(schema.clone())), value)
}

struct Printer {
    max_list: Option<usize>,
}

impl Printer {
    /// Writes one `name: value` line per field, indented by `indent` spaces.
    fn fields(&self, out: &mut String, schema: &Schema, values: &[Value], indent: usize) {
        for (field, value) in schema.fields().iter().zip(values) {
            out.push_str(&" ".repeat(indent));
            out.push_str(&field.name);
            out.push(':');
            self.after_key(out, &field.ty, value, indent);
        }
    }

    /// Writes what follows `name:`: either ` value` on the same line, or a
    /// block on the next lines.
    fn after_key(&self, out: &mut String, ty: &FieldType, value: &Value, indent: usize) {
        match (ty, value) {
            (FieldType::Message(schema), Value::Message(values)) if !values.is_empty() => {
                out.push('\n');
                self.fields(out, schema, values, indent + 2);
            }
            (FieldType::List(item), Value::List(items))
                if matches!(item.as_ref(), FieldType::Message(_)) && !items.is_empty() =>
            {
                out.push('\n');
                let shown = self.shown(items.len());
                for item_value in &items[..shown] {
                    self.list_item(out, item, item_value, indent + 2);
                }
                if shown < items.len() {
                    let _ = writeln!(
                        out,
                        "{}- ... ({} items)",
                        " ".repeat(indent + 2),
                        items.len()
                    );
                }
            }
            _ => {
                out.push(' ');
                out.push_str(&self.inline(ty, value));
                out.push('\n');
            }
        }
    }

    /// Writes `- field: value` for one message of a list.
    fn list_item(&self, out: &mut String, ty: &FieldType, value: &Value, indent: usize) {
        match (ty, value) {
            (FieldType::Message(schema), Value::Message(values)) if !values.is_empty() => {
                // Write the fields as a block indented by two more spaces,
                // then put the `- ` in the spaces before the first one.
                let mut block = String::new();
                self.fields(&mut block, schema, values, indent + 2);
                out.push_str(&" ".repeat(indent));
                out.push_str("- ");
                out.push_str(&block[indent + 2..]);
            }
            _ => {
                let _ = writeln!(out, "{}- {}", " ".repeat(indent), self.inline(ty, value));
            }
        }
    }

    /// Writes a value on one line: `1.5`, `"text"`, `[1, 2]`, `{x: 1.0}`.
    fn inline(&self, ty: &FieldType, value: &Value) -> String {
        match (ty, value) {
            (_, Value::Bool(v)) => v.to_string(),
            (_, Value::I8(v)) => v.to_string(),
            (_, Value::I16(v)) => v.to_string(),
            (_, Value::I32(v)) => v.to_string(),
            (_, Value::I64(v)) => v.to_string(),
            (_, Value::U8(v)) => v.to_string(),
            (_, Value::U16(v)) => v.to_string(),
            (_, Value::U32(v)) => v.to_string(),
            (_, Value::U64(v)) => v.to_string(),
            (_, Value::F32(v)) => float(f64::from(*v), format!("{v:?}")),
            (_, Value::F64(v)) => float(*v, format!("{v:?}")),
            // JSON quoting is also valid YAML, and escapes everything needed.
            (_, Value::String(text)) => {
                serde_json::to_string(text).unwrap_or_else(|_| String::from("\"?\""))
            }
            (_, Value::Bytes(bytes)) => {
                let items: Vec<String> = bytes.iter().map(u8::to_string).collect();
                self.list(items, bytes.len())
            }
            (FieldType::List(item), Value::List(items)) => {
                let shown = self.shown(items.len());
                let texts = items[..shown]
                    .iter()
                    .map(|value| self.inline(item, value))
                    .collect();
                self.list(texts, items.len())
            }
            (FieldType::Message(schema), Value::Message(values)) => {
                let fields: Vec<String> = schema
                    .fields()
                    .iter()
                    .zip(values)
                    .map(|(field, value)| {
                        format!("{}: {}", field.name, self.inline(&field.ty, value))
                    })
                    .collect();
                format!("{{{}}}", fields.join(", "))
            }
            // A value that does not match its type cannot come out of the
            // decoder; show something rather than nothing.
            _ => String::from("?"),
        }
    }

    /// `[a, b, c]`, or `[a, b, ... (180 items)]` when cut.
    fn list(&self, mut items: Vec<String>, len: usize) -> String {
        let shown = self.shown(len);
        items.truncate(shown);
        if shown < len {
            items.push(format!("... ({len} items)"));
        }
        format!("[{}]", items.join(", "))
    }

    fn shown(&self, len: usize) -> usize {
        self.max_list.map_or(len, |max| len.min(max))
    }
}

/// YAML spelling of a number: `1.0`, `.inf`, `-.inf`, `.nan`.
fn float(value: f64, debug: String) -> String {
    if value.is_nan() {
        String::from(".nan")
    } else if value == f64::INFINITY {
        String::from(".inf")
    } else if value == f64::NEG_INFINITY {
        String::from("-.inf")
    } else {
        debug
    }
}

// ---------------------------------------------------------------------------
// JSON to value
// ---------------------------------------------------------------------------

/// Builds a message of type `schema` from a JSON object. Missing fields
/// (and `null`) take their zero value.
///
/// ```
/// use kodora_core::msgs::{Message, Twist};
/// use kodora_core::text::from_json;
///
/// let json = serde_json::json!({"linear": {"x": 0.2}});
/// let value = from_json(&Twist::schema(), &json).unwrap();
/// assert_eq!(Twist::from_value(&value), Some(Twist::drive(0.2, 0.0)));
/// ```
pub fn from_json(schema: &Schema, json: &serde_json::Value) -> Result<Value, CodecError> {
    Reader { root: schema }.message(schema, json, "")
}

/// The zero value of a type: `0`, `0.0`, `false`, `""`, `[]`, or a message
/// whose fields are all zero.
pub fn zero(ty: &FieldType) -> Value {
    match ty {
        FieldType::Bool => Value::Bool(false),
        FieldType::I8 => Value::I8(0),
        FieldType::I16 => Value::I16(0),
        FieldType::I32 => Value::I32(0),
        FieldType::I64 => Value::I64(0),
        FieldType::U8 => Value::U8(0),
        FieldType::U16 => Value::U16(0),
        FieldType::U32 => Value::U32(0),
        FieldType::U64 => Value::U64(0),
        FieldType::F32 => Value::F32(0.0),
        FieldType::F64 => Value::F64(0.0),
        FieldType::String => Value::String(String::new()),
        FieldType::Bytes => Value::Bytes(Vec::new()),
        FieldType::List(_) => Value::List(Vec::new()),
        FieldType::Message(schema) => Value::Message(
            schema
                .fields()
                .iter()
                .map(|field| zero(&field.ty))
                .collect(),
        ),
    }
}

struct Reader<'a> {
    /// The top-level message, named in error messages.
    root: &'a Schema,
}

impl Reader<'_> {
    fn message(
        &self,
        schema: &Schema,
        json: &serde_json::Value,
        path: &str,
    ) -> Result<Value, CodecError> {
        let empty = serde_json::Map::new();
        let object = match json {
            serde_json::Value::Object(object) => object,
            serde_json::Value::Null => &empty,
            other => return Err(self.wrong(path, schema.name().to_owned(), other)),
        };
        if let Some(unknown) = object
            .keys()
            .find(|key| !schema.fields().iter().any(|field| &field.name == *key))
        {
            let known: Vec<&str> = schema.fields().iter().map(|f| f.name.as_str()).collect();
            return Err(CodecError::UnknownField {
                message: schema.name().to_owned(),
                path: join(path, unknown),
                known: if known.is_empty() {
                    String::from("(none)")
                } else {
                    known.join(", ")
                },
            });
        }
        schema
            .fields()
            .iter()
            .map(|field| {
                let field_path = join(path, &field.name);
                match object.get(&field.name) {
                    Some(json) => self.value(&field.ty, json, &field_path),
                    None => Ok(zero(&field.ty)),
                }
            })
            .collect::<Result<Vec<_>, _>>()
            .map(Value::Message)
    }

    fn value(
        &self,
        ty: &FieldType,
        json: &serde_json::Value,
        path: &str,
    ) -> Result<Value, CodecError> {
        use serde_json::Value as Json;
        if json.is_null() {
            return Ok(zero(ty));
        }
        let wrong = || self.wrong(path, ty.to_string(), json);
        // Integers must fit their type: `300` is not a `u8`.
        let integer = || -> Result<i128, CodecError> {
            json.as_i64()
                .map(i128::from)
                .or_else(|| json.as_u64().map(i128::from))
                .ok_or_else(wrong)
        };
        let out_of_range = || CodecError::WrongValue {
            message: self.root.name().to_owned(),
            path: path.to_owned(),
            expected: ty.to_string(),
            got: "a number out of range",
        };
        Ok(match ty {
            FieldType::Bool => Value::Bool(json.as_bool().ok_or_else(wrong)?),
            FieldType::I8 => Value::I8(integer()?.try_into().map_err(|_| out_of_range())?),
            FieldType::I16 => Value::I16(integer()?.try_into().map_err(|_| out_of_range())?),
            FieldType::I32 => Value::I32(integer()?.try_into().map_err(|_| out_of_range())?),
            FieldType::I64 => Value::I64(integer()?.try_into().map_err(|_| out_of_range())?),
            FieldType::U8 => Value::U8(integer()?.try_into().map_err(|_| out_of_range())?),
            FieldType::U16 => Value::U16(integer()?.try_into().map_err(|_| out_of_range())?),
            FieldType::U32 => Value::U32(integer()?.try_into().map_err(|_| out_of_range())?),
            FieldType::U64 => Value::U64(integer()?.try_into().map_err(|_| out_of_range())?),
            // Narrowing to f32 is what the user asks for with an f32 field.
            FieldType::F32 => Value::F32(json.as_f64().ok_or_else(wrong)? as f32),
            FieldType::F64 => Value::F64(json.as_f64().ok_or_else(wrong)?),
            FieldType::String => Value::String(json.as_str().ok_or_else(wrong)?.to_owned()),
            FieldType::Bytes => match json {
                Json::String(text) => Value::Bytes(text.as_bytes().to_vec()),
                Json::Array(items) => Value::Bytes(
                    items
                        .iter()
                        .map(|item| item.as_u64().and_then(|n| u8::try_from(n).ok()))
                        .collect::<Option<Vec<u8>>>()
                        .ok_or_else(wrong)?,
                ),
                _ => return Err(wrong()),
            },
            FieldType::List(item) => {
                let Json::Array(items) = json else {
                    return Err(wrong());
                };
                Value::List(
                    items
                        .iter()
                        .enumerate()
                        .map(|(i, json)| self.value(item, json, &format!("{path}[{i}]")))
                        .collect::<Result<_, _>>()?,
                )
            }
            FieldType::Message(schema) => self.message(schema, json, path)?,
        })
    }

    fn wrong(&self, path: &str, expected: String, json: &serde_json::Value) -> CodecError {
        use serde_json::Value as Json;
        CodecError::WrongValue {
            message: self.root.name().to_owned(),
            path: if path.is_empty() {
                self.root.name().to_owned()
            } else {
                path.to_owned()
            },
            expected,
            got: match json {
                Json::Null => "nothing",
                Json::Bool(_) => "true/false",
                Json::Number(_) => "a number",
                Json::String(_) => "text",
                Json::Array(_) => "a list",
                Json::Object(_) => "fields",
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    use super::*;
    use crate::msgs::{LaserScan, Message, Odometry, Pose, Twist};
    use crate::schema::Field;

    fn point() -> Arc<Schema> {
        Arc::new(
            Schema::new(
                "Point",
                vec![
                    Field::new("x", FieldType::F64),
                    Field::new("y", FieldType::F64),
                ],
            )
            .unwrap(),
        )
    }

    fn path() -> Schema {
        Schema::new(
            "Path",
            vec![
                Field::new("name", FieldType::String),
                Field::new("closed", FieldType::Bool),
                Field::new("count", FieldType::U8),
                Field::new(
                    "points",
                    FieldType::List(Box::new(FieldType::Message(point()))),
                ),
                Field::new("data", FieldType::Bytes),
            ],
        )
        .unwrap()
    }

    #[test]
    fn nested_messages_are_indented() {
        let odom = Odometry {
            pose: Pose::planar(1.0, 2.0, 0.5),
            twist: Twist::drive(0.2, -0.1),
        };
        let text = to_text(&Odometry::schema(), &odom.to_value(), None);
        assert_eq!(
            text,
            "pose:\n  position:\n    x: 1.0\n    y: 2.0\n    z: 0.0\n  orientation:\n    \
             x: 0.0\n    y: 0.0\n    z: 0.5\ntwist:\n  linear:\n    x: 0.2\n    y: 0.0\n    \
             z: 0.0\n  angular:\n    x: 0.0\n    y: 0.0\n    z: -0.1\n"
        );
    }

    #[test]
    fn long_lists_can_be_cut() {
        let scan = LaserScan {
            ranges: vec![1.0, 2.5, f64::INFINITY, f64::NAN],
            ..LaserScan::default()
        };
        let value = scan.to_value();
        let full = to_text(&LaserScan::schema(), &value, None);
        assert!(full.ends_with("ranges: [1.0, 2.5, .inf, .nan]\n"), "{full}");
        let cut = to_text(&LaserScan::schema(), &value, Some(2));
        assert!(
            cut.ends_with("ranges: [1.0, 2.5, ... (4 items)]\n"),
            "{cut}"
        );
    }

    #[test]
    fn lists_of_messages_are_blocks() {
        let value = from_json(
            &path(),
            &json!({"name": "a \"b\"", "points": [{"x": 1}, {"y": 2.5}], "data": "hi"}),
        )
        .unwrap();
        assert_eq!(
            to_text(&path(), &value, None),
            "name: \"a \\\"b\\\"\"\nclosed: false\ncount: 0\npoints:\n  - x: 1.0\n    y: 0.0\n  \
             - x: 0.0\n    y: 2.5\ndata: [104, 105]\n"
        );
        let empty = from_json(&path(), &json!({})).unwrap();
        assert!(to_text(&path(), &empty, None).contains("points: []\n"));
    }

    #[test]
    fn missing_fields_are_zero() {
        let value = from_json(&Twist::schema(), &json!({"angular": {"z": 1}})).unwrap();
        assert_eq!(Twist::from_value(&value), Some(Twist::drive(0.0, 1.0)));
        let value = from_json(&Twist::schema(), &json!(null)).unwrap();
        assert_eq!(Twist::from_value(&value), Some(Twist::default()));
        assert_eq!(value, zero(&FieldType::Message(Twist::schema())));
    }

    #[test]
    fn unknown_fields_are_named() {
        let err = from_json(&Twist::schema(), &json!({"linear": {"q": 1.0}})).unwrap_err();
        assert_eq!(err.code(), "KD0207");
        assert_eq!(
            err.to_string(),
            "`Vector3` has no field `linear.q`; its fields are: x, y, z"
        );
    }

    #[test]
    fn wrong_values_are_named() {
        let err = from_json(&Twist::schema(), &json!({"linear": {"x": "fast"}})).unwrap_err();
        assert_eq!(
            err.to_string(),
            "field `linear.x` of `Twist`: expected float, got text"
        );
        let err = from_json(&path(), &json!({"count": 300})).unwrap_err();
        assert_eq!(
            err.to_string(),
            "field `count` of `Path`: expected u8, got a number out of range"
        );
        let err = from_json(&path(), &json!({"points": [{"x": 1}, 3]})).unwrap_err();
        assert_eq!(
            err.to_string(),
            "field `points[1]` of `Path`: expected Point, got a number"
        );
        let err = from_json(&Twist::schema(), &json!([1, 2])).unwrap_err();
        assert_eq!(
            err.to_string(),
            "field `Twist` of `Twist`: expected Twist, got a list"
        );
    }
}

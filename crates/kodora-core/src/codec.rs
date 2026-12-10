//! Encoding and decoding of messages in CDR (little endian).
//!
//! CDR is the binary format used by ROS 2. Using it from the start keeps the
//! door open for direct compatibility with ROS 2 nodes.
//!
//! Layout of an encoded message:
//!
//! - a 4-byte header `00 01 00 00` ("CDR, little endian");
//! - the fields, in schema order. Each primitive is aligned on its own size
//!   (an `f64` starts at a multiple of 8), counted from the end of the
//!   header. Padding bytes are zeros;
//! - strings: a `u32` length that counts the final NUL byte, the UTF-8
//!   bytes, then a NUL byte;
//! - lists and bytes: a `u32` element count, then the elements;
//! - nested messages: their fields, inline.

use thiserror::Error;

use crate::schema::{FieldType, Schema};

/// A message value, checked against a [`Schema`] when encoding.
///
/// A message is a list of field values in schema order.
#[derive(Debug, Clone, PartialEq)]
pub enum Value {
    Bool(bool),
    I8(i8),
    I16(i16),
    I32(i32),
    I64(i64),
    U8(u8),
    U16(u16),
    U32(u32),
    U64(u64),
    F32(f32),
    F64(f64),
    String(String),
    Bytes(Vec<u8>),
    List(Vec<Value>),
    Message(Vec<Value>),
}

impl Value {
    /// Short name of the kind of value, for error messages.
    fn kind(&self) -> &'static str {
        match self {
            Value::Bool(_) => "bool",
            Value::I8(_) => "i8",
            Value::I16(_) => "i16",
            Value::I32(_) => "i32",
            Value::I64(_) => "int",
            Value::U8(_) => "u8",
            Value::U16(_) => "u16",
            Value::U32(_) => "u32",
            Value::U64(_) => "u64",
            Value::F32(_) => "f32",
            Value::F64(_) => "float",
            Value::String(_) => "str",
            Value::Bytes(_) => "bytes",
            Value::List(_) => "list",
            Value::Message(_) => "message",
        }
    }
}

/// CDR encapsulation header for little-endian plain CDR.
const HEADER: [u8; 4] = [0x00, 0x01, 0x00, 0x00];

/// An error while encoding or decoding a message.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum CodecError {
    #[error("field `{path}` of `{message}`: expected {expected}, got {got}")]
    WrongValue {
        message: String,
        path: String,
        expected: String,
        got: &'static str,
    },

    #[error("message `{message}` has {expected} fields, but {got} values were given")]
    WrongFieldCount {
        message: String,
        expected: usize,
        got: usize,
    },

    #[error("field `{path}` is too long to be sent ({len} elements, the limit is 4294967295)")]
    TooLong { path: String, len: usize },

    #[error("received data is not a Kodora message (unknown header {header:02x?})")]
    BadHeader { header: Vec<u8> },

    #[error("received message is truncated (while reading field `{path}`)")]
    Truncated { path: String },

    #[error("received message is corrupted: field `{path}` {reason}")]
    Corrupted { path: String, reason: &'static str },

    #[error("`{message}` has no field `{path}`; its fields are: {known}")]
    UnknownField {
        message: String,
        path: String,
        known: String,
    },
}

impl CodecError {
    /// Stable error code, shown to users so they can search for it.
    pub fn code(&self) -> &'static str {
        match self {
            CodecError::WrongValue { .. } => "KD0201",
            CodecError::WrongFieldCount { .. } => "KD0202",
            CodecError::TooLong { .. } => "KD0203",
            CodecError::BadHeader { .. } => "KD0204",
            CodecError::Truncated { .. } => "KD0205",
            CodecError::Corrupted { .. } => "KD0206",
            CodecError::UnknownField { .. } => "KD0207",
        }
    }
}

// ---------------------------------------------------------------------------
// Encoding
// ---------------------------------------------------------------------------

/// Encodes `value` (a [`Value::Message`]) according to `schema`.
pub fn encode(schema: &Schema, value: &Value) -> Result<Vec<u8>, CodecError> {
    let mut writer = Writer {
        buf: HEADER.to_vec(),
    };
    writer.message(schema, value, "")?;
    Ok(writer.buf)
}

struct Writer {
    buf: Vec<u8>,
}

impl Writer {
    /// Adds zero bytes until the position (counted after the header) is a
    /// multiple of `align`.
    fn align(&mut self, align: usize) {
        let pos = self.buf.len() - HEADER.len();
        let padding = (align - pos % align) % align;
        self.buf.extend(std::iter::repeat_n(0, padding));
    }

    fn primitive<const N: usize>(&mut self, bytes: [u8; N]) {
        self.align(N);
        self.buf.extend_from_slice(&bytes);
    }

    fn length(&mut self, len: usize, path: &str) -> Result<(), CodecError> {
        let len = u32::try_from(len).map_err(|_| CodecError::TooLong {
            path: path.to_owned(),
            len,
        })?;
        self.primitive(len.to_le_bytes());
        Ok(())
    }

    fn message(&mut self, schema: &Schema, value: &Value, path: &str) -> Result<(), CodecError> {
        let Value::Message(values) = value else {
            return Err(CodecError::WrongValue {
                message: schema.name().to_owned(),
                path: display_path(path, schema),
                expected: schema.name().to_owned(),
                got: value.kind(),
            });
        };
        if values.len() != schema.fields().len() {
            return Err(CodecError::WrongFieldCount {
                message: schema.name().to_owned(),
                expected: schema.fields().len(),
                got: values.len(),
            });
        }
        if values.is_empty() {
            // Like ROS 2, an empty message is sent as one placeholder byte,
            // so that every message takes at least one byte.
            self.primitive([0u8]);
        }
        for (field, value) in schema.fields().iter().zip(values) {
            let field_path = join(path, &field.name);
            self.field(schema, &field.ty, value, &field_path)?;
        }
        Ok(())
    }

    fn field(
        &mut self,
        schema: &Schema,
        ty: &FieldType,
        value: &Value,
        path: &str,
    ) -> Result<(), CodecError> {
        match (ty, value) {
            (FieldType::Bool, Value::Bool(v)) => self.primitive([u8::from(*v)]),
            (FieldType::I8, Value::I8(v)) => self.primitive(v.to_le_bytes()),
            (FieldType::I16, Value::I16(v)) => self.primitive(v.to_le_bytes()),
            (FieldType::I32, Value::I32(v)) => self.primitive(v.to_le_bytes()),
            (FieldType::I64, Value::I64(v)) => self.primitive(v.to_le_bytes()),
            (FieldType::U8, Value::U8(v)) => self.primitive(v.to_le_bytes()),
            (FieldType::U16, Value::U16(v)) => self.primitive(v.to_le_bytes()),
            (FieldType::U32, Value::U32(v)) => self.primitive(v.to_le_bytes()),
            (FieldType::U64, Value::U64(v)) => self.primitive(v.to_le_bytes()),
            (FieldType::F32, Value::F32(v)) => self.primitive(v.to_le_bytes()),
            (FieldType::F64, Value::F64(v)) => self.primitive(v.to_le_bytes()),
            (FieldType::String, Value::String(text)) => {
                // The length counts the terminating NUL byte.
                self.length(text.len() + 1, path)?;
                self.buf.extend_from_slice(text.as_bytes());
                self.buf.push(0);
            }
            (FieldType::Bytes, Value::Bytes(bytes)) => {
                self.length(bytes.len(), path)?;
                self.buf.extend_from_slice(bytes);
            }
            (FieldType::List(item_ty), Value::List(items)) => {
                self.length(items.len(), path)?;
                for (i, item) in items.iter().enumerate() {
                    self.field(schema, item_ty, item, &format!("{path}[{i}]"))?;
                }
            }
            (FieldType::Message(nested), value) => self.message(nested, value, path)?,
            (ty, value) => {
                return Err(CodecError::WrongValue {
                    message: schema.name().to_owned(),
                    path: path.to_owned(),
                    expected: ty.to_string(),
                    got: value.kind(),
                });
            }
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Decoding
// ---------------------------------------------------------------------------

/// Decodes bytes produced by [`encode`] with the same `schema`.
pub fn decode(schema: &Schema, bytes: &[u8]) -> Result<Value, CodecError> {
    let Some((header, body)) = bytes.split_first_chunk::<4>() else {
        return Err(CodecError::BadHeader {
            header: bytes.to_vec(),
        });
    };
    if *header != HEADER {
        return Err(CodecError::BadHeader {
            header: header.to_vec(),
        });
    }
    let mut reader = Reader { body, pos: 0 };
    reader.message(schema, "")
}

struct Reader<'a> {
    body: &'a [u8],
    pos: usize,
}

impl Reader<'_> {
    fn take(&mut self, len: usize, path: &str) -> Result<&[u8], CodecError> {
        let end = self
            .pos
            .checked_add(len)
            .filter(|&end| end <= self.body.len());
        let Some(end) = end else {
            return Err(CodecError::Truncated {
                path: path.to_owned(),
            });
        };
        let bytes = &self.body[self.pos..end];
        self.pos = end;
        Ok(bytes)
    }

    fn primitive<const N: usize>(&mut self, path: &str) -> Result<[u8; N], CodecError> {
        let padding = (N - self.pos % N) % N;
        self.take(padding, path)?;
        let bytes = self.take(N, path)?;
        // `take` returned exactly N bytes, so this conversion cannot fail.
        let mut array = [0u8; N];
        array.copy_from_slice(bytes);
        Ok(array)
    }

    fn length(&mut self, path: &str) -> Result<usize, CodecError> {
        let len = u32::from_le_bytes(self.primitive(path)?) as usize;
        // Every element takes at least one byte (even an empty message, see
        // `Writer::message`): a larger count means the data is corrupted. Checking now avoids a huge allocation.
        if len > self.body.len() - self.pos {
            return Err(CodecError::Truncated {
                path: path.to_owned(),
            });
        }
        Ok(len)
    }

    fn message(&mut self, schema: &Schema, path: &str) -> Result<Value, CodecError> {
        if schema.fields().is_empty() {
            // Placeholder byte of an empty message (see `Writer::message`).
            self.primitive::<1>(path)?;
        }
        let mut values = Vec::with_capacity(schema.fields().len());
        for field in schema.fields() {
            let field_path = join(path, &field.name);
            values.push(self.field(&field.ty, &field_path)?);
        }
        Ok(Value::Message(values))
    }

    fn field(&mut self, ty: &FieldType, path: &str) -> Result<Value, CodecError> {
        Ok(match ty {
            FieldType::Bool => match self.primitive::<1>(path)? {
                [0] => Value::Bool(false),
                [1] => Value::Bool(true),
                _ => {
                    return Err(CodecError::Corrupted {
                        path: path.to_owned(),
                        reason: "is a bool that is neither 0 nor 1",
                    });
                }
            },
            FieldType::I8 => Value::I8(i8::from_le_bytes(self.primitive(path)?)),
            FieldType::I16 => Value::I16(i16::from_le_bytes(self.primitive(path)?)),
            FieldType::I32 => Value::I32(i32::from_le_bytes(self.primitive(path)?)),
            FieldType::I64 => Value::I64(i64::from_le_bytes(self.primitive(path)?)),
            FieldType::U8 => Value::U8(u8::from_le_bytes(self.primitive(path)?)),
            FieldType::U16 => Value::U16(u16::from_le_bytes(self.primitive(path)?)),
            FieldType::U32 => Value::U32(u32::from_le_bytes(self.primitive(path)?)),
            FieldType::U64 => Value::U64(u64::from_le_bytes(self.primitive(path)?)),
            FieldType::F32 => Value::F32(f32::from_le_bytes(self.primitive(path)?)),
            FieldType::F64 => Value::F64(f64::from_le_bytes(self.primitive(path)?)),
            FieldType::String => {
                let len = self.length(path)?;
                let bytes = self.take(len, path)?;
                let Some((&0, text)) = bytes.split_last() else {
                    return Err(CodecError::Corrupted {
                        path: path.to_owned(),
                        reason: "is a string without its final NUL byte",
                    });
                };
                let text = std::str::from_utf8(text).map_err(|_| CodecError::Corrupted {
                    path: path.to_owned(),
                    reason: "is a string that is not valid UTF-8",
                })?;
                Value::String(text.to_owned())
            }
            FieldType::Bytes => {
                let len = self.length(path)?;
                Value::Bytes(self.take(len, path)?.to_vec())
            }
            FieldType::List(item_ty) => {
                let len = self.length(path)?;
                let mut items = Vec::with_capacity(len);
                for i in 0..len {
                    items.push(self.field(item_ty, &format!("{path}[{i}]"))?);
                }
                Value::List(items)
            }
            FieldType::Message(nested) => self.message(nested, path)?,
        })
    }
}

pub(crate) fn join(path: &str, name: &str) -> String {
    if path.is_empty() {
        name.to_owned()
    } else {
        format!("{path}.{name}")
    }
}

fn display_path(path: &str, schema: &Schema) -> String {
    if path.is_empty() {
        schema.name().to_owned()
    } else {
        path.to_owned()
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::*;
    use crate::schema::Field;

    fn schema(name: &str, fields: Vec<(&str, FieldType)>) -> Schema {
        Schema::new(
            name,
            fields
                .into_iter()
                .map(|(name, ty)| Field::new(name, ty))
                .collect(),
        )
        .unwrap()
    }

    fn roundtrip(schema: &Schema, value: Value) {
        let bytes = encode(schema, &value).unwrap();
        assert_eq!(decode(schema, &bytes).unwrap(), value);
    }

    #[test]
    fn string_matches_ros2_std_msgs_string() {
        // Bytes produced by ROS 2 for std_msgs/String { data: "hello" }.
        let s = schema("String", vec![("data", FieldType::String)]);
        let bytes = encode(&s, &Value::Message(vec![Value::String("hello".into())])).unwrap();
        assert_eq!(
            bytes,
            [
                0x00, 0x01, 0x00, 0x00, // header: CDR little endian
                0x06, 0x00, 0x00, 0x00, // length, including the final NUL
                b'h', b'e', b'l', b'l', b'o', 0x00,
            ]
        );
    }

    #[test]
    fn primitives_are_aligned_on_their_size() {
        let s = schema(
            "Aligned",
            vec![
                ("a", FieldType::U8),
                ("b", FieldType::F64),
                ("c", FieldType::U16),
                ("d", FieldType::I32),
            ],
        );
        let value = Value::Message(vec![
            Value::U8(1),
            Value::F64(1.0),
            Value::U16(2),
            Value::I32(-1),
        ]);
        let bytes = encode(&s, &value).unwrap();
        let mut expected = vec![0x00, 0x01, 0x00, 0x00];
        expected.extend([1, 0, 0, 0, 0, 0, 0, 0]); // a + 7 bytes of padding
        expected.extend(1.0f64.to_le_bytes()); // b at offset 8
        expected.extend([2, 0, 0, 0]); // c at offset 16 + 2 bytes of padding
        expected.extend((-1i32).to_le_bytes()); // d at offset 20
        assert_eq!(bytes, expected);
        assert_eq!(decode(&s, &bytes).unwrap(), value);
    }

    #[test]
    fn roundtrip_all_primitive_types() {
        let s = schema(
            "All",
            vec![
                ("a", FieldType::Bool),
                ("b", FieldType::I8),
                ("c", FieldType::I16),
                ("d", FieldType::I32),
                ("e", FieldType::I64),
                ("f", FieldType::U8),
                ("g", FieldType::U16),
                ("h", FieldType::U32),
                ("i", FieldType::U64),
                ("j", FieldType::F32),
                ("k", FieldType::F64),
                ("l", FieldType::String),
                ("m", FieldType::Bytes),
            ],
        );
        roundtrip(
            &s,
            Value::Message(vec![
                Value::Bool(true),
                Value::I8(-8),
                Value::I16(-16),
                Value::I32(-32),
                Value::I64(i64::MIN),
                Value::U8(8),
                Value::U16(16),
                Value::U32(32),
                Value::U64(u64::MAX),
                Value::F32(1.5),
                Value::F64(-2.25),
                Value::String("héllo 🤖".into()),
                Value::Bytes(vec![0, 1, 2, 255]),
            ]),
        );
    }

    #[test]
    fn roundtrip_lists_and_nested_messages() {
        let point = Arc::new(schema(
            "Point",
            vec![("x", FieldType::F64), ("y", FieldType::F64)],
        ));
        let path = schema(
            "Path",
            vec![
                ("name", FieldType::String),
                (
                    "points",
                    FieldType::List(Box::new(FieldType::Message(point.clone()))),
                ),
                ("ids", FieldType::List(Box::new(FieldType::I32))),
                ("origin", FieldType::Message(point)),
            ],
        );
        roundtrip(
            &path,
            Value::Message(vec![
                Value::String("p".into()),
                Value::List(vec![
                    Value::Message(vec![Value::F64(1.0), Value::F64(2.0)]),
                    Value::Message(vec![Value::F64(3.0), Value::F64(4.0)]),
                ]),
                Value::List(vec![Value::I32(7), Value::I32(8), Value::I32(9)]),
                Value::Message(vec![Value::F64(0.0), Value::F64(0.0)]),
            ]),
        );
        roundtrip(
            &path,
            Value::Message(vec![
                Value::String(String::new()),
                Value::List(vec![]),
                Value::List(vec![]),
                Value::Message(vec![Value::F64(0.0), Value::F64(0.0)]),
            ]),
        );
    }

    #[test]
    fn empty_message_takes_one_byte() {
        let empty = schema("Empty", vec![]);
        let bytes = encode(&empty, &Value::Message(vec![])).unwrap();
        assert_eq!(bytes, [0x00, 0x01, 0x00, 0x00, 0x00]);
        roundtrip(&empty, Value::Message(vec![]));
    }

    #[test]
    fn wrong_value_type_names_the_field() {
        let s = schema(
            "Chatter",
            vec![("text", FieldType::String), ("count", FieldType::I64)],
        );
        let err = encode(
            &s,
            &Value::Message(vec![Value::String("hi".into()), Value::String("3".into())]),
        )
        .unwrap_err();
        assert_eq!(err.code(), "KD0201");
        assert_eq!(
            err.to_string(),
            "field `count` of `Chatter`: expected int, got str"
        );
    }

    #[test]
    fn wrong_field_count_is_reported() {
        let s = schema("One", vec![("a", FieldType::Bool)]);
        let err = encode(&s, &Value::Message(vec![])).unwrap_err();
        assert_eq!(err.code(), "KD0202");
    }

    #[test]
    fn truncated_data_is_reported() {
        let s = schema("Num", vec![("value", FieldType::F64)]);
        let bytes = encode(&s, &Value::Message(vec![Value::F64(1.0)])).unwrap();
        let err = decode(&s, &bytes[..bytes.len() - 1]).unwrap_err();
        assert_eq!(
            err,
            CodecError::Truncated {
                path: "value".into()
            }
        );
    }

    #[test]
    fn huge_length_does_not_allocate() {
        let s = schema("Blob", vec![("data", FieldType::Bytes)]);
        let bytes = [0x00, 0x01, 0x00, 0x00, 0xff, 0xff, 0xff, 0xff];
        assert_eq!(decode(&s, &bytes).unwrap_err().code(), "KD0205");
    }

    #[test]
    fn bad_header_is_reported() {
        let s = schema("Num", vec![("value", FieldType::U8)]);
        assert_eq!(decode(&s, &[1, 2]).unwrap_err().code(), "KD0204");
        assert_eq!(
            decode(&s, &[0x00, 0x00, 0x00, 0x00, 1]).unwrap_err().code(),
            "KD0204"
        );
    }

    #[test]
    fn invalid_bool_and_utf8_are_reported() {
        let b = schema("B", vec![("flag", FieldType::Bool)]);
        assert_eq!(
            decode(&b, &[0x00, 0x01, 0x00, 0x00, 2]).unwrap_err().code(),
            "KD0206"
        );
        let s = schema("S", vec![("text", FieldType::String)]);
        let bytes = [0x00, 0x01, 0x00, 0x00, 2, 0, 0, 0, 0xff, 0];
        assert_eq!(decode(&s, &bytes).unwrap_err().code(), "KD0206");
    }
}

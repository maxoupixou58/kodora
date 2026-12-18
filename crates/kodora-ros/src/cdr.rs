//! ROS 2 messages in CDR, the bytes rmw_zenoh sends.
//!
//! The same rules as Kodora's own codec (`kodora_core::codec`): a 4-byte
//! header, little endian, each number aligned on its size counted from the
//! end of the header. ROS 2 adds fixed-size arrays, written without their
//! length. A message is a [`Value::Message`] of its fields in order; an
//! array or a sequence is a [`Value::List`].

use kodora_core::Value;

use crate::RosError;
use crate::interface::{Element, Interfaces, Primitive, RosType};

/// "CDR, little endian".
const HEADER: [u8; 4] = [0x00, 0x01, 0x00, 0x00];

/// The bytes of `value`, a message of the type `name` of `set`.
pub fn encode(set: &Interfaces, name: &str, value: &Value) -> Result<Vec<u8>, RosError> {
    let mut writer = Writer {
        set,
        buf: HEADER.to_vec(),
    };
    writer.message(name, value, name)?;
    Ok(writer.buf)
}

/// The message of the type `name` of `set` in `bytes`.
pub fn decode(set: &Interfaces, name: &str, bytes: &[u8]) -> Result<Value, RosError> {
    let Some((header, body)) = bytes.split_first_chunk::<4>() else {
        return Err(wrong(name, "the 4 bytes of the header are missing"));
    };
    // Byte 1 is 1 for little endian; bytes 2 and 3 are options.
    if header[..2] != HEADER[..2] {
        return Err(wrong(name, "not CDR in little endian"));
    }
    let mut reader = Reader {
        set,
        body,
        pos: 0,
        name,
    };
    reader.message(name)
}

fn wrong(name: &str, why: impl Into<String>) -> RosError {
    RosError::Cdr {
        interface: name.to_owned(),
        why: why.into(),
    }
}

struct Writer<'a> {
    set: &'a Interfaces,
    buf: Vec<u8>,
}

impl Writer<'_> {
    fn align(&mut self, size: usize) {
        let pos = self.buf.len() - HEADER.len();
        self.buf
            .extend(std::iter::repeat_n(0, (size - pos % size) % size));
    }

    fn put<const N: usize>(&mut self, bytes: [u8; N]) {
        self.align(N);
        self.buf.extend_from_slice(&bytes);
    }

    fn length(&mut self, len: usize, path: &str) -> Result<(), RosError> {
        let len = u32::try_from(len).map_err(|_| wrong(path, "too long"))?;
        self.put(len.to_le_bytes());
        Ok(())
    }

    fn message(&mut self, name: &str, value: &Value, path: &str) -> Result<(), RosError> {
        let interface = self.set.get(name)?;
        let Value::Message(values) = value else {
            return Err(wrong(path, "a message was expected"));
        };
        if values.len() != interface.fields.len() {
            return Err(wrong(
                path,
                format!(
                    "{} fields expected, {} given",
                    interface.fields.len(),
                    values.len()
                ),
            ));
        }
        for (field, value) in interface.fields.iter().zip(values) {
            let path = format!("{path}.{}", field.name);
            match (&field.ty, value) {
                (RosType::One(element), value) => self.element(element, value, &path)?,
                (RosType::Array(element, size), Value::List(items)) => {
                    if items.len() != *size {
                        return Err(wrong(
                            &path,
                            format!("{size} items expected, {} given", items.len()),
                        ));
                    }
                    for item in items {
                        self.element(element, item, &path)?;
                    }
                }
                (RosType::Sequence(element), Value::List(items)) => {
                    self.length(items.len(), &path)?;
                    for item in items {
                        self.element(element, item, &path)?;
                    }
                }
                _ => return Err(wrong(&path, "a list was expected")),
            }
        }
        Ok(())
    }

    fn element(&mut self, element: &Element, value: &Value, path: &str) -> Result<(), RosError> {
        let primitive = match element {
            Element::Nested(name) => return self.message(name, value, path),
            Element::Primitive(primitive) => primitive,
        };
        match (primitive, value) {
            (Primitive::Bool, Value::Bool(v)) => self.put([u8::from(*v)]),
            (Primitive::Byte | Primitive::U8, Value::U8(v)) => self.put([*v]),
            (Primitive::I8, Value::I8(v)) => self.put(v.to_le_bytes()),
            (Primitive::I16, Value::I16(v)) => self.put(v.to_le_bytes()),
            (Primitive::U16, Value::U16(v)) => self.put(v.to_le_bytes()),
            (Primitive::I32, Value::I32(v)) => self.put(v.to_le_bytes()),
            (Primitive::U32, Value::U32(v)) => self.put(v.to_le_bytes()),
            (Primitive::I64, Value::I64(v)) => self.put(v.to_le_bytes()),
            (Primitive::U64, Value::U64(v)) => self.put(v.to_le_bytes()),
            (Primitive::F32, Value::F32(v)) => self.put(v.to_le_bytes()),
            (Primitive::F64, Value::F64(v)) => self.put(v.to_le_bytes()),
            (Primitive::String, Value::String(text)) => {
                // The length counts the final NUL byte.
                self.length(text.len() + 1, path)?;
                self.buf.extend_from_slice(text.as_bytes());
                self.buf.push(0);
            }
            _ => return Err(wrong(path, format!("a {primitive:?} was expected"))),
        }
        Ok(())
    }
}

struct Reader<'a> {
    set: &'a Interfaces,
    body: &'a [u8],
    pos: usize,
    /// The message's type, for errors.
    name: &'a str,
}

impl Reader<'_> {
    fn take<const N: usize>(&mut self) -> Result<[u8; N], RosError> {
        self.pos += (N - self.pos % N) % N;
        let bytes = self
            .body
            .get(self.pos..self.pos + N)
            .and_then(|bytes| <[u8; N]>::try_from(bytes).ok())
            .ok_or_else(|| wrong(self.name, "the message ends too soon"))?;
        self.pos += N;
        Ok(bytes)
    }

    fn length(&mut self) -> Result<usize, RosError> {
        let len = u32::from_le_bytes(self.take()?) as usize;
        // Every item takes at least one byte: a longer length is wrong, and
        // would make us reserve memory for nothing.
        if len > self.body.len().saturating_sub(self.pos) {
            return Err(wrong(self.name, "a length is longer than the message"));
        }
        Ok(len)
    }

    fn message(&mut self, name: &str) -> Result<Value, RosError> {
        let interface = self.set.get(name)?;
        let mut values = Vec::with_capacity(interface.fields.len());
        for field in &interface.fields {
            values.push(match &field.ty {
                RosType::One(element) => self.element(element)?,
                RosType::Array(element, size) => Value::List(
                    (0..*size)
                        .map(|_| self.element(element))
                        .collect::<Result<_, _>>()?,
                ),
                RosType::Sequence(element) => {
                    let len = self.length()?;
                    Value::List(
                        (0..len)
                            .map(|_| self.element(element))
                            .collect::<Result<_, _>>()?,
                    )
                }
            });
        }
        Ok(Value::Message(values))
    }

    fn element(&mut self, element: &Element) -> Result<Value, RosError> {
        let primitive = match element {
            Element::Nested(name) => return self.message(name),
            Element::Primitive(primitive) => primitive,
        };
        Ok(match primitive {
            Primitive::Bool => Value::Bool(self.take::<1>()?[0] != 0),
            Primitive::Byte | Primitive::U8 => Value::U8(self.take::<1>()?[0]),
            Primitive::I8 => Value::I8(i8::from_le_bytes(self.take()?)),
            Primitive::I16 => Value::I16(i16::from_le_bytes(self.take()?)),
            Primitive::U16 => Value::U16(u16::from_le_bytes(self.take()?)),
            Primitive::I32 => Value::I32(i32::from_le_bytes(self.take()?)),
            Primitive::U32 => Value::U32(u32::from_le_bytes(self.take()?)),
            Primitive::I64 => Value::I64(i64::from_le_bytes(self.take()?)),
            Primitive::U64 => Value::U64(u64::from_le_bytes(self.take()?)),
            Primitive::F32 => Value::F32(f32::from_le_bytes(self.take()?)),
            Primitive::F64 => Value::F64(f64::from_le_bytes(self.take()?)),
            Primitive::String => {
                let len = self.length()?;
                let bytes = self
                    .body
                    .get(self.pos..self.pos + len)
                    .ok_or_else(|| wrong(self.name, "the message ends too soon"))?;
                self.pos += len;
                // Without its final NUL byte.
                let text = bytes.strip_suffix(&[0]).unwrap_or(bytes);
                Value::String(
                    String::from_utf8(text.to_vec())
                        .map_err(|_| wrong(self.name, "a string is not UTF-8"))?,
                )
            }
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn set() -> Interfaces {
        Interfaces::standard()
    }

    /// `std_msgs/String` "Hello World: 1", as ROS 2's talker sends it.
    #[test]
    fn a_string_is_written_as_ros_2_writes_it() {
        let value = Value::Message(vec![Value::String("Hello World: 1".into())]);
        let bytes = encode(&set(), "std_msgs/msg/String", &value).unwrap();
        let mut expected = vec![0, 1, 0, 0, 15, 0, 0, 0];
        expected.extend_from_slice(b"Hello World: 1\0");
        assert_eq!(bytes, expected);
        assert_eq!(
            decode(&set(), "std_msgs/msg/String", &bytes).unwrap(),
            value
        );
    }

    fn header(sec: i32, frame: &str) -> Value {
        Value::Message(vec![
            Value::Message(vec![Value::I32(sec), Value::U32(5)]),
            Value::String(frame.into()),
        ])
    }

    #[test]
    fn arrays_have_no_length_and_numbers_are_aligned() {
        let vector = |x: f64| Value::Message(vec![Value::F64(x), Value::F64(0.0), Value::F64(0.0)]);
        let nine = Value::List(vec![Value::F64(0.0); 9]);
        let imu = Value::Message(vec![
            header(7, "imu"),
            Value::Message(vec![
                Value::F64(0.0),
                Value::F64(0.0),
                Value::F64(0.0),
                Value::F64(1.0),
            ]),
            nine.clone(),
            vector(0.5),
            nine.clone(),
            vector(9.8),
            nine,
        ]);
        let bytes = encode(&set(), "sensor_msgs/msg/Imu", &imu).unwrap();
        // Header: 4 + 4 (stamp) + 4 (length) + "imu\0" = 12 bytes, padded
        // to 16 for the quaternion; 4 + 3 × 9 + 3 × 3 f64 after it.
        assert_eq!(bytes.len(), 4 + 16 + 8 * (4 + 27 + 6));
        assert_eq!(decode(&set(), "sensor_msgs/msg/Imu", &bytes).unwrap(), imu);
    }

    #[test]
    fn sequences_of_messages_survive() {
        let transform = Value::Message(vec![
            header(1, "odom"),
            Value::String("base_link".into()),
            Value::Message(vec![
                Value::Message(vec![Value::F64(1.0), Value::F64(2.0), Value::F64(0.0)]),
                Value::Message(vec![
                    Value::F64(0.0),
                    Value::F64(0.0),
                    Value::F64(0.0),
                    Value::F64(1.0),
                ]),
            ]),
        ]);
        let tf = Value::Message(vec![Value::List(vec![transform.clone(), transform])]);
        let bytes = encode(&set(), "tf2_msgs/msg/TFMessage", &tf).unwrap();
        assert_eq!(
            decode(&set(), "tf2_msgs/msg/TFMessage", &bytes).unwrap(),
            tf
        );
    }

    #[test]
    fn wrong_values_and_bytes_are_refused() {
        let wrong_count = Value::Message(vec![]);
        assert!(encode(&set(), "std_msgs/msg/String", &wrong_count).is_err());
        let wrong_type = Value::Message(vec![Value::F64(1.0)]);
        assert!(encode(&set(), "std_msgs/msg/String", &wrong_type).is_err());
        assert!(decode(&set(), "std_msgs/msg/Float64", &[0, 1, 0, 0, 1, 2]).is_err());
        assert!(
            decode(
                &set(),
                "std_msgs/msg/String",
                &[0, 1, 0, 0, 255, 255, 255, 255]
            )
            .is_err()
        );
        assert!(decode(&set(), "std_msgs/msg/String", &[1, 0]).is_err());
    }
}

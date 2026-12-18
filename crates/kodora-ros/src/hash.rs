//! The type hash of a ROS 2 message type (REP 2016, `RIHS01_…`).
//!
//! rmw_zenoh puts it in every key: a ROS 2 node hears a topic only if the
//! hash in the key is the one of its own type. The hash is the SHA-256 of
//! the type's description in JSON, written exactly as ROS 2's
//! `rosidl_generator_type_description` writes it (Python's `json.dumps`
//! with `", "` and `": "` between items): the type's fields, then every
//! type it holds, sorted by name. Default values and constants are not in
//! it.

use sha2::{Digest, Sha256};

use crate::RosError;
use crate::interface::{Element, Interface, Interfaces, RosType};

/// Added to a type's number when the field is a fixed-size array.
const ARRAY: u8 = 48;
/// Added to a type's number when the field is a sequence without a bound.
const SEQUENCE: u8 = 144;
/// The number of a nested message.
const NESTED: u8 = 1;

/// The type hash of the type `name` of `set`, as rmw_zenoh writes it in
/// its keys: `RIHS01_` and 64 hexadecimal digits.
///
/// ```
/// use kodora_ros::{Interfaces, type_hash};
///
/// let hash = type_hash(&Interfaces::standard(), "std_msgs/msg/String")?;
/// assert_eq!(
///     hash,
///     "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18"
/// );
/// # Ok::<(), kodora_ros::RosError>(())
/// ```
pub fn type_hash(set: &Interfaces, name: &str) -> Result<String, RosError> {
    let json = description_json(set, name)?;
    let digest = Sha256::digest(json.as_bytes());
    let mut hash = String::from("RIHS01_");
    for byte in digest {
        hash.push_str(&format!("{byte:02x}"));
    }
    Ok(hash)
}

/// The JSON text that is hashed.
fn description_json(set: &Interfaces, name: &str) -> Result<String, RosError> {
    let main = set.get(name)?;
    let referenced = set
        .referenced(name)?
        .into_iter()
        .map(describe)
        .collect::<Vec<_>>()
        .join(", ");
    Ok(format!(
        "{{\"type_description\": {}, \"referenced_type_descriptions\": [{referenced}]}}",
        describe(main)
    ))
}

/// One type: `{"type_name": …, "fields": [...]}`.
fn describe(interface: &Interface) -> String {
    let fields = interface
        .fields
        .iter()
        .map(|field| {
            let (type_id, capacity) = type_id(&field.ty);
            let nested = match field.ty.element() {
                Element::Nested(name) => name.as_str(),
                Element::Primitive(_) => "",
            };
            format!(
                "{{\"name\": {}, \"type\": {{\"type_id\": {type_id}, \"capacity\": {capacity}, \
                 \"string_capacity\": 0, \"nested_type_name\": {}}}}}",
                quoted(&field.name),
                quoted(nested)
            )
        })
        .collect::<Vec<_>>()
        .join(", ");
    format!(
        "{{\"type_name\": {}, \"fields\": [{fields}]}}",
        quoted(&interface.name)
    )
}

/// The field's type number in a type description, and its capacity (the
/// size of an array, 0 otherwise).
fn type_id(ty: &RosType) -> (u8, usize) {
    let base = match ty.element() {
        Element::Primitive(primitive) => primitive.type_id(),
        Element::Nested(_) => NESTED,
    };
    match ty {
        RosType::One(_) => (base, 0),
        RosType::Array(_, size) => (base + ARRAY, *size),
        RosType::Sequence(_) => (base + SEQUENCE, 0),
    }
}

/// A JSON string. Names of ROS 2 types and fields are letters, digits,
/// `_` and `/`: nothing to escape.
fn quoted(text: &str) -> String {
    format!("\"{text}\"")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hash(name: &str) -> String {
        type_hash(&Interfaces::standard(), name).unwrap()
    }

    /// The hash of `std_msgs/msg/String` is the one of rmw_zenoh's design
    /// document (its `chatter` example).
    #[test]
    fn the_string_hash_is_the_one_ros_2_documents() {
        assert_eq!(
            hash("std_msgs/msg/String"),
            "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18"
        );
    }

    /// Hashes published by others for ROS 2 Jazzy, marked as checked
    /// against a running ROS 2: types with arrays, nested types, `uint8`
    /// and `uint32`.
    #[test]
    fn hashes_match_the_ones_seen_on_ros_2_jazzy() {
        let known = [
            (
                "std_msgs/msg/Float32",
                "7170d3d8f841f7be3172ce5f4f59f3a4d7f63b0447e8b33327601ad64d83d6e2",
            ),
            (
                "std_msgs/msg/Int32",
                "b6578ded3c58c626cfe8d1a6fb6e04f706f97e9f03d2727c9ff4e74b1cef0deb",
            ),
            (
                "sensor_msgs/msg/Range",
                "b42b62562e93cbfe9d42b82fe5994dfa3d63d7d5c90a317981703f7388adff3a",
            ),
            (
                "sensor_msgs/msg/Imu",
                "7d9a00ff131080897a5ec7e26e315954b8eae3353c3f995c55faf71574000b5b",
            ),
            (
                "rcl_interfaces/msg/Log",
                "e28ce254ca8abc06abf92773b74602cdbf116ed34fbaf294fb9f81da9f318eac",
            ),
        ];
        for (name, expected) in known {
            assert_eq!(hash(name), format!("RIHS01_{expected}"), "{name}");
        }
    }

    #[test]
    fn the_json_is_written_as_python_writes_it() {
        let json = description_json(&Interfaces::standard(), "std_msgs/msg/String").unwrap();
        assert_eq!(
            json,
            "{\"type_description\": {\"type_name\": \"std_msgs/msg/String\", \"fields\": \
             [{\"name\": \"data\", \"type\": {\"type_id\": 17, \"capacity\": 0, \
             \"string_capacity\": 0, \"nested_type_name\": \"\"}}]}, \
             \"referenced_type_descriptions\": []}"
        );
    }

    #[test]
    fn arrays_and_sequences_have_their_own_numbers() {
        use crate::interface::Primitive;
        let f64 = Element::Primitive(Primitive::F64);
        assert_eq!(type_id(&RosType::Array(f64.clone(), 9)), (59, 9));
        assert_eq!(type_id(&RosType::Sequence(f64)), (155, 0));
        assert_eq!(
            type_id(&RosType::Sequence(Element::Nested("a/msg/B".into()))),
            (145, 0)
        );
    }
}

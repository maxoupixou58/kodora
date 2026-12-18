//! ROS 2 message types ("interfaces"), as ROS 2 defines them.
//!
//! A type is written as in its `.msg` file (one field per line: its type
//! and its name), so that it can be compared with ROS 2's own files at a
//! glance. [`Interfaces::standard`] holds the types Kodora's messages map
//! to, copied from ROS 2 Jazzy's `common_interfaces`, `rcl_interfaces` and
//! `geometry2`.

use std::collections::BTreeMap;

use crate::RosError;

/// A primitive type of ROS 2.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Primitive {
    Bool,
    /// One byte, not a number (`byte`).
    Byte,
    I8,
    U8,
    I16,
    U16,
    I32,
    U32,
    I64,
    U64,
    F32,
    F64,
    String,
}

impl Primitive {
    /// The primitive named `word` in a `.msg` file.
    fn from_word(word: &str) -> Option<Self> {
        Some(match word {
            "bool" => Primitive::Bool,
            "byte" => Primitive::Byte,
            "char" | "uint8" => Primitive::U8,
            "int8" => Primitive::I8,
            "int16" => Primitive::I16,
            "uint16" => Primitive::U16,
            "int32" => Primitive::I32,
            "uint32" => Primitive::U32,
            "int64" => Primitive::I64,
            "uint64" => Primitive::U64,
            "float32" => Primitive::F32,
            "float64" => Primitive::F64,
            "string" => Primitive::String,
            _ => return None,
        })
    }

    /// The number ROS 2 gives this type in a type description
    /// (`type_description_interfaces/msg/FieldType`).
    pub fn type_id(self) -> u8 {
        match self {
            Primitive::I8 => 2,
            Primitive::U8 => 3,
            Primitive::I16 => 4,
            Primitive::U16 => 5,
            Primitive::I32 => 6,
            Primitive::U32 => 7,
            Primitive::I64 => 8,
            Primitive::U64 => 9,
            Primitive::F32 => 10,
            Primitive::F64 => 11,
            Primitive::Bool => 15,
            Primitive::Byte => 16,
            Primitive::String => 17,
        }
    }
}

/// What one element of a field is: a primitive, or another message.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Element {
    Primitive(Primitive),
    /// Another message, by its full name (`geometry_msgs/msg/Vector3`).
    Nested(String),
}

/// The type of a field: one element, a fixed number of them (`float64[9]`),
/// or as many as the message holds (`float64[]`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RosType {
    One(Element),
    Array(Element, usize),
    Sequence(Element),
}

impl RosType {
    /// The element of this type.
    pub fn element(&self) -> &Element {
        match self {
            RosType::One(element) | RosType::Array(element, _) | RosType::Sequence(element) => {
                element
            }
        }
    }
}

/// One named field of a ROS 2 message.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RosField {
    pub name: String,
    pub ty: RosType,
}

/// A ROS 2 message type: its full name (`sensor_msgs/msg/LaserScan`) and
/// its fields in order.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Interface {
    pub name: String,
    pub fields: Vec<RosField>,
}

impl Interface {
    /// Reads a type from the text of its `.msg` file. Comments, constants
    /// (`uint8 INFRARED=1`) and default values are left out: they change
    /// neither the bytes of a message nor its type hash.
    ///
    /// ```
    /// use kodora_ros::Interface;
    ///
    /// let time = Interface::parse("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec")?;
    /// assert_eq!(time.fields.len(), 2);
    /// # Ok::<(), kodora_ros::RosError>(())
    /// ```
    pub fn parse(name: &str, text: &str) -> Result<Self, RosError> {
        let package = name.split('/').next().unwrap_or_default();
        let mut fields = Vec::new();
        for line in text.lines() {
            let line = line.split('#').next().unwrap_or_default().trim();
            if line.is_empty() {
                continue;
            }
            let mut words = line.split_whitespace();
            let (Some(ty), Some(field)) = (words.next(), words.next()) else {
                return Err(bad(name, line));
            };
            if field.contains('=') || words.next().is_some_and(|word| word.starts_with('=')) {
                continue; // a constant
            }
            fields.push(RosField {
                name: field.to_owned(),
                ty: parse_type(package, ty).ok_or_else(|| bad(name, line))?,
            });
        }
        Ok(Interface {
            name: name.to_owned(),
            fields,
        })
    }
}

fn bad(interface: &str, line: &str) -> RosError {
    RosError::BadDefinition {
        interface: interface.to_owned(),
        line: line.to_owned(),
    }
}

/// The type written `word` in a `.msg` file of `package`: `float64`,
/// `float64[9]`, `string[]`, `Vector3` (a type of the same package),
/// `std_msgs/Header`, or `Header` (always `std_msgs`'s).
fn parse_type(package: &str, word: &str) -> Option<RosType> {
    let (base, brackets) = match word.split_once('[') {
        Some((base, rest)) => (base, Some(rest.strip_suffix(']')?)),
        None => (word, None),
    };
    let element = match Primitive::from_word(base) {
        Some(primitive) => Element::Primitive(primitive),
        None => Element::Nested(match base.split_once('/') {
            Some((pkg, ty)) => format!("{pkg}/msg/{ty}"),
            None if base == "Header" => "std_msgs/msg/Header".to_owned(),
            None => format!("{package}/msg/{base}"),
        }),
    };
    Some(match brackets {
        None => RosType::One(element),
        Some("") => RosType::Sequence(element),
        // Bounded sequences (`[<=5]`) are not used by the types Kodora maps.
        Some(size) => RosType::Array(element, size.parse().ok()?),
    })
}

/// The `.msg` files of the types Kodora's messages map to, and of the types
/// they hold, as in ROS 2 Jazzy.
const STANDARD: &[(&str, &str)] = &[
    ("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec"),
    (
        "std_msgs/msg/Header",
        "builtin_interfaces/Time stamp\nstring frame_id",
    ),
    ("std_msgs/msg/String", "string data"),
    ("std_msgs/msg/Float32", "float32 data"),
    ("std_msgs/msg/Float64", "float64 data"),
    ("std_msgs/msg/Int32", "int32 data"),
    (
        "geometry_msgs/msg/Vector3",
        "float64 x\nfloat64 y\nfloat64 z",
    ),
    ("geometry_msgs/msg/Point", "float64 x\nfloat64 y\nfloat64 z"),
    (
        "geometry_msgs/msg/Quaternion",
        "float64 x 0\nfloat64 y 0\nfloat64 z 0\nfloat64 w 1",
    ),
    (
        "geometry_msgs/msg/Pose",
        "Point position\nQuaternion orientation",
    ),
    (
        "geometry_msgs/msg/PoseWithCovariance",
        "Pose pose\nfloat64[36] covariance",
    ),
    ("geometry_msgs/msg/Twist", "Vector3 linear\nVector3 angular"),
    (
        "geometry_msgs/msg/TwistWithCovariance",
        "Twist twist\nfloat64[36] covariance",
    ),
    (
        "geometry_msgs/msg/Transform",
        "Vector3 translation\nQuaternion rotation",
    ),
    (
        "geometry_msgs/msg/TransformStamped",
        "std_msgs/Header header\nstring child_frame_id\nTransform transform",
    ),
    (
        "tf2_msgs/msg/TFMessage",
        "geometry_msgs/TransformStamped[] transforms",
    ),
    (
        "nav_msgs/msg/Odometry",
        "std_msgs/Header header\nstring child_frame_id\n\
         geometry_msgs/PoseWithCovariance pose\ngeometry_msgs/TwistWithCovariance twist",
    ),
    (
        "sensor_msgs/msg/LaserScan",
        "std_msgs/Header header\nfloat32 angle_min\nfloat32 angle_max\n\
         float32 angle_increment\nfloat32 time_increment\nfloat32 scan_time\n\
         float32 range_min\nfloat32 range_max\nfloat32[] ranges\nfloat32[] intensities",
    ),
    (
        // `variance` is new in Jazzy: Humble's Range has no such field.
        "sensor_msgs/msg/Range",
        "std_msgs/Header header\nuint8 ULTRASOUND=0\nuint8 INFRARED=1\n\
         uint8 radiation_type\nfloat32 field_of_view\nfloat32 min_range\n\
         float32 max_range\nfloat32 range\nfloat32 variance",
    ),
    (
        "sensor_msgs/msg/Imu",
        "std_msgs/Header header\ngeometry_msgs/Quaternion orientation\n\
         float64[9] orientation_covariance\ngeometry_msgs/Vector3 angular_velocity\n\
         float64[9] angular_velocity_covariance\ngeometry_msgs/Vector3 linear_acceleration\n\
         float64[9] linear_acceleration_covariance",
    ),
    (
        "sensor_msgs/msg/JointState",
        "std_msgs/Header header\nstring[] name\nfloat64[] position\n\
         float64[] velocity\nfloat64[] effort",
    ),
    (
        // What ROS 2 nodes log on /rosout.
        "rcl_interfaces/msg/Log",
        "builtin_interfaces/Time stamp\nuint8 level\nstring name\nstring msg\n\
         string file\nstring function\nuint32 line",
    ),
];

/// A set of ROS 2 types, found by name. A type's nested types must be in
/// the same set.
#[derive(Debug, Clone, Default)]
pub struct Interfaces {
    types: BTreeMap<String, Interface>,
}

impl Interfaces {
    /// The types Kodora's standard messages map to (see
    /// [`crate::convert`]), and the types they hold.
    pub fn standard() -> Self {
        let mut set = Interfaces::default();
        for (name, text) in STANDARD {
            // The definitions above are tested: they all parse.
            if let Ok(interface) = Interface::parse(name, text) {
                set.add(interface);
            }
        }
        set
    }

    /// Adds a type, or replaces the one of the same name.
    pub fn add(&mut self, interface: Interface) {
        self.types.insert(interface.name.clone(), interface);
    }

    /// The type named `name` (`sensor_msgs/msg/LaserScan`).
    pub fn get(&self, name: &str) -> Result<&Interface, RosError> {
        self.types
            .get(name)
            .ok_or_else(|| RosError::UnknownInterface(name.to_owned()))
    }

    /// Every type of the set, by name.
    pub fn names(&self) -> impl Iterator<Item = &str> {
        self.types.keys().map(String::as_str)
    }

    /// The types `name` holds, and the types they hold, each once, sorted
    /// by name (as the type hash wants them).
    pub fn referenced(&self, name: &str) -> Result<Vec<&Interface>, RosError> {
        let mut found = BTreeMap::new();
        let mut todo = vec![self.get(name)?];
        while let Some(interface) = todo.pop() {
            for field in &interface.fields {
                if let Element::Nested(nested) = field.ty.element()
                    && !found.contains_key(nested.as_str())
                {
                    let inner = self.get(nested)?;
                    found.insert(nested.as_str(), inner);
                    todo.push(inner);
                }
            }
        }
        Ok(found.into_values().collect())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_standard_definition_parses_and_its_types_are_known() {
        let set = Interfaces::standard();
        assert_eq!(set.names().count(), STANDARD.len());
        for name in set.names() {
            set.referenced(name).unwrap();
        }
    }

    #[test]
    fn types_are_read_as_ros_2_writes_them() {
        let set = Interfaces::standard();
        let imu = set.get("sensor_msgs/msg/Imu").unwrap();
        assert_eq!(imu.fields.len(), 7);
        assert_eq!(
            imu.fields[0].ty,
            RosType::One(Element::Nested("std_msgs/msg/Header".into()))
        );
        assert_eq!(
            imu.fields[2].ty,
            RosType::Array(Element::Primitive(Primitive::F64), 9)
        );
        let range = set.get("sensor_msgs/msg/Range").unwrap();
        // The constants are not fields.
        assert_eq!(range.fields[1].name, "radiation_type");
        let tf = set.get("tf2_msgs/msg/TFMessage").unwrap();
        assert_eq!(
            tf.fields[0].ty,
            RosType::Sequence(Element::Nested("geometry_msgs/msg/TransformStamped".into()))
        );
    }

    #[test]
    fn the_types_held_are_sorted_by_name() {
        let set = Interfaces::standard();
        let names: Vec<_> = set
            .referenced("sensor_msgs/msg/Imu")
            .unwrap()
            .iter()
            .map(|interface| interface.name.as_str())
            .collect();
        assert_eq!(
            names,
            [
                "builtin_interfaces/msg/Time",
                "geometry_msgs/msg/Quaternion",
                "geometry_msgs/msg/Vector3",
                "std_msgs/msg/Header",
            ]
        );
    }

    #[test]
    fn a_wrong_line_is_refused() {
        assert!(matches!(
            Interface::parse("a/msg/B", "float64"),
            Err(RosError::BadDefinition { .. })
        ));
        assert!(Interface::parse("a/msg/B", "float64[x] data").is_err());
        assert!(matches!(
            Interfaces::standard().get("a/msg/B"),
            Err(RosError::UnknownInterface(_))
        ));
    }
}

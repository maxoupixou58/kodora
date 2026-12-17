//! Standard messages: the types used by the simulator, the viewer and, on a
//! real robot, by the drivers.
//!
//! They are simpler than their ROS 2 counterparts (no header, Euler angles
//! instead of quaternions) but keep three dimensions. The same messages are
//! defined in Python in `python/kodora/msgs.py`; a test checks that both
//! definitions have the same fingerprint, so a Python node and the Rust
//! simulator understand each other.

use std::sync::{Arc, LazyLock};

use crate::codec::Value;
use crate::schema::{Field, FieldType, Schema};

/// A Rust type that is a Kodora message.
pub trait Message: Sized {
    /// The schema of this message type.
    fn schema() -> Arc<Schema>;
    /// Converts this message to a [`Value`] that matches [`Message::schema`].
    fn to_value(&self) -> Value;
    /// Reads a message from a decoded value, or `None` if the value does not
    /// have the shape of this message.
    fn from_value(value: &Value) -> Option<Self>;
}

/// The schemas of every standard message, for tests and tools.
pub fn all_schemas() -> Vec<Arc<Schema>> {
    vec![
        Empty::schema(),
        Vector3::schema(),
        Twist::schema(),
        Pose::schema(),
        Odometry::schema(),
        LaserScan::schema(),
        Float64::schema(),
        JointState::schema(),
        Range::schema(),
        Imu::schema(),
    ]
}

/// A message without fields: the request or the answer of a service that
/// needs nothing (for example `/sim/reset`).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Empty;

/// A vector in 3D: a position in meters, a speed in m/s, or angles in
/// radians.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Vector3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

/// A speed command or a measured speed: `linear` in m/s along the robot's
/// axes (x forward, y left, z up), `angular` in rad/s around them.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Twist {
    pub linear: Vector3,
    pub angular: Vector3,
}

/// A position (meters) and an orientation as roll, pitch and yaw (radians,
/// stored in `orientation.x`, `.y` and `.z`).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Pose {
    pub position: Vector3,
    pub orientation: Vector3,
}

/// Where the robot thinks it is, and how fast it moves, from its wheels.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Odometry {
    pub pose: Pose,
    pub twist: Twist,
}

/// One turn of a laser scanner. `ranges[i]` is the distance in meters seen at
/// angle `angle_min + i * (angle_max - angle_min) / (len - 1)` (radians,
/// 0 = straight ahead, positive = to the left). Infinity means nothing was
/// hit within `range_max`.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct LaserScan {
    pub angle_min: f64,
    pub angle_max: f64,
    pub range_min: f64,
    pub range_max: f64,
    pub ranges: Vec<f64>,
}

/// A number: the angle asked of a servo (radians), for example.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Float64 {
    pub data: f64,
}

/// Where the joints of a robot are: `position[i]` is the angle of the
/// joint `name[i]` (radians), for example its servos.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct JointState {
    pub name: Vec<String>,
    pub position: Vec<f64>,
}

/// What a distance sensor sees (an ultrasonic sensor, an infrared or a
/// time-of-flight one): the distance to the closest thing in its cone of
/// `field_of_view` radians, in meters. Infinity: nothing within
/// `max_range`.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Range {
    pub field_of_view: f64,
    pub min_range: f64,
    pub max_range: f64,
    pub range: f64,
}

/// What an inertial measurement unit measures: its orientation as roll,
/// pitch and yaw (radians, in `orientation.x`, `.y` and `.z`; the yaw
/// drifts on a real one without a compass), how fast it turns (rad/s) and
/// its acceleration (m/s², without gravity).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Imu {
    pub orientation: Vector3,
    pub angular_velocity: Vector3,
    pub linear_acceleration: Vector3,
}

impl Twist {
    /// A command for a ground robot: `speed` forward (m/s) and `turn` to the
    /// left (rad/s).
    pub fn drive(speed: f64, turn: f64) -> Self {
        Self {
            linear: Vector3 {
                x: speed,
                ..Vector3::default()
            },
            angular: Vector3 {
                z: turn,
                ..Vector3::default()
            },
        }
    }
}

impl Pose {
    /// A pose on the ground: position `(x, y)` and heading `yaw`.
    pub fn planar(x: f64, y: f64, yaw: f64) -> Self {
        Self {
            position: Vector3 { x, y, z: 0.0 },
            orientation: Vector3 {
                x: 0.0,
                y: 0.0,
                z: yaw,
            },
        }
    }

    /// The heading, in radians.
    pub fn yaw(&self) -> f64 {
        self.orientation.z
    }
}

impl LaserScan {
    /// The angle of the measure `index`, in radians.
    pub fn angle(&self, index: usize) -> f64 {
        if self.ranges.len() < 2 {
            return self.angle_min;
        }
        let step = (self.angle_max - self.angle_min) / (self.ranges.len() - 1) as f64;
        self.angle_min + index as f64 * step
    }
}

// --- Schemas -------------------------------------------------------------
//
// `LazyLock` builds each schema the first time it is used, then shares it.
// The schemas are wrapped in `Arc` (a shared pointer) because nested
// messages and publishers keep a reference to them.

fn float(name: &str) -> Field {
    Field::new(name, FieldType::F64)
}

fn nested(name: &str, schema: Arc<Schema>) -> Field {
    Field::new(name, FieldType::Message(schema))
}

static EMPTY: LazyLock<Arc<Schema>> = LazyLock::new(|| Arc::new(Schema::trusted("Empty", vec![])));

static VECTOR3: LazyLock<Arc<Schema>> = LazyLock::new(|| {
    Arc::new(Schema::trusted(
        "Vector3",
        vec![float("x"), float("y"), float("z")],
    ))
});

static TWIST: LazyLock<Arc<Schema>> = LazyLock::new(|| {
    Arc::new(Schema::trusted(
        "Twist",
        vec![
            nested("linear", Vector3::schema()),
            nested("angular", Vector3::schema()),
        ],
    ))
});

static POSE: LazyLock<Arc<Schema>> = LazyLock::new(|| {
    Arc::new(Schema::trusted(
        "Pose",
        vec![
            nested("position", Vector3::schema()),
            nested("orientation", Vector3::schema()),
        ],
    ))
});

static ODOMETRY: LazyLock<Arc<Schema>> = LazyLock::new(|| {
    Arc::new(Schema::trusted(
        "Odometry",
        vec![
            nested("pose", Pose::schema()),
            nested("twist", Twist::schema()),
        ],
    ))
});

static LASER_SCAN: LazyLock<Arc<Schema>> = LazyLock::new(|| {
    Arc::new(Schema::trusted(
        "LaserScan",
        vec![
            float("angle_min"),
            float("angle_max"),
            float("range_min"),
            float("range_max"),
            Field::new("ranges", FieldType::List(Box::new(FieldType::F64))),
        ],
    ))
});

static FLOAT64: LazyLock<Arc<Schema>> =
    LazyLock::new(|| Arc::new(Schema::trusted("Float64", vec![float("data")])));

static JOINT_STATE: LazyLock<Arc<Schema>> = LazyLock::new(|| {
    Arc::new(Schema::trusted(
        "JointState",
        vec![
            Field::new("name", FieldType::List(Box::new(FieldType::String))),
            Field::new("position", FieldType::List(Box::new(FieldType::F64))),
        ],
    ))
});

static RANGE: LazyLock<Arc<Schema>> = LazyLock::new(|| {
    Arc::new(Schema::trusted(
        "Range",
        vec![
            float("field_of_view"),
            float("min_range"),
            float("max_range"),
            float("range"),
        ],
    ))
});

static IMU: LazyLock<Arc<Schema>> = LazyLock::new(|| {
    Arc::new(Schema::trusted(
        "Imu",
        vec![
            nested("orientation", Vector3::schema()),
            nested("angular_velocity", Vector3::schema()),
            nested("linear_acceleration", Vector3::schema()),
        ],
    ))
});

// --- Conversions -----------------------------------------------------------

/// The fields of a message value, if it has exactly `count` of them.
fn fields(value: &Value, count: usize) -> Option<&[Value]> {
    match value {
        Value::Message(fields) if fields.len() == count => Some(fields),
        _ => None,
    }
}

fn as_f64(value: &Value) -> Option<f64> {
    match value {
        Value::F64(number) => Some(*number),
        _ => None,
    }
}

impl Message for Empty {
    fn schema() -> Arc<Schema> {
        Arc::clone(&EMPTY)
    }

    fn to_value(&self) -> Value {
        Value::Message(Vec::new())
    }

    fn from_value(value: &Value) -> Option<Self> {
        fields(value, 0).map(|_| Self)
    }
}

impl Message for Vector3 {
    fn schema() -> Arc<Schema> {
        Arc::clone(&VECTOR3)
    }

    fn to_value(&self) -> Value {
        Value::Message(vec![
            Value::F64(self.x),
            Value::F64(self.y),
            Value::F64(self.z),
        ])
    }

    fn from_value(value: &Value) -> Option<Self> {
        let [x, y, z] = fields(value, 3)? else {
            return None;
        };
        Some(Self {
            x: as_f64(x)?,
            y: as_f64(y)?,
            z: as_f64(z)?,
        })
    }
}

impl Message for Twist {
    fn schema() -> Arc<Schema> {
        Arc::clone(&TWIST)
    }

    fn to_value(&self) -> Value {
        Value::Message(vec![self.linear.to_value(), self.angular.to_value()])
    }

    fn from_value(value: &Value) -> Option<Self> {
        let [linear, angular] = fields(value, 2)? else {
            return None;
        };
        Some(Self {
            linear: Vector3::from_value(linear)?,
            angular: Vector3::from_value(angular)?,
        })
    }
}

impl Message for Pose {
    fn schema() -> Arc<Schema> {
        Arc::clone(&POSE)
    }

    fn to_value(&self) -> Value {
        Value::Message(vec![self.position.to_value(), self.orientation.to_value()])
    }

    fn from_value(value: &Value) -> Option<Self> {
        let [position, orientation] = fields(value, 2)? else {
            return None;
        };
        Some(Self {
            position: Vector3::from_value(position)?,
            orientation: Vector3::from_value(orientation)?,
        })
    }
}

impl Message for Odometry {
    fn schema() -> Arc<Schema> {
        Arc::clone(&ODOMETRY)
    }

    fn to_value(&self) -> Value {
        Value::Message(vec![self.pose.to_value(), self.twist.to_value()])
    }

    fn from_value(value: &Value) -> Option<Self> {
        let [pose, twist] = fields(value, 2)? else {
            return None;
        };
        Some(Self {
            pose: Pose::from_value(pose)?,
            twist: Twist::from_value(twist)?,
        })
    }
}

impl Message for LaserScan {
    fn schema() -> Arc<Schema> {
        Arc::clone(&LASER_SCAN)
    }

    fn to_value(&self) -> Value {
        Value::Message(vec![
            Value::F64(self.angle_min),
            Value::F64(self.angle_max),
            Value::F64(self.range_min),
            Value::F64(self.range_max),
            Value::List(self.ranges.iter().copied().map(Value::F64).collect()),
        ])
    }

    fn from_value(value: &Value) -> Option<Self> {
        let [
            angle_min,
            angle_max,
            range_min,
            range_max,
            Value::List(ranges),
        ] = fields(value, 5)?
        else {
            return None;
        };
        Some(Self {
            angle_min: as_f64(angle_min)?,
            angle_max: as_f64(angle_max)?,
            range_min: as_f64(range_min)?,
            range_max: as_f64(range_max)?,
            ranges: ranges.iter().map(as_f64).collect::<Option<Vec<_>>>()?,
        })
    }
}

impl Message for Float64 {
    fn schema() -> Arc<Schema> {
        Arc::clone(&FLOAT64)
    }

    fn to_value(&self) -> Value {
        Value::Message(vec![Value::F64(self.data)])
    }

    fn from_value(value: &Value) -> Option<Self> {
        let [data] = fields(value, 1)? else {
            return None;
        };
        Some(Self {
            data: as_f64(data)?,
        })
    }
}

impl Message for JointState {
    fn schema() -> Arc<Schema> {
        Arc::clone(&JOINT_STATE)
    }

    fn to_value(&self) -> Value {
        Value::Message(vec![
            Value::List(self.name.iter().cloned().map(Value::String).collect()),
            Value::List(self.position.iter().copied().map(Value::F64).collect()),
        ])
    }

    fn from_value(value: &Value) -> Option<Self> {
        let [Value::List(name), Value::List(position)] = fields(value, 2)? else {
            return None;
        };
        let text = |value: &Value| match value {
            Value::String(text) => Some(text.clone()),
            _ => None,
        };
        Some(Self {
            name: name.iter().map(text).collect::<Option<Vec<_>>>()?,
            position: position.iter().map(as_f64).collect::<Option<Vec<_>>>()?,
        })
    }
}

impl Message for Range {
    fn schema() -> Arc<Schema> {
        Arc::clone(&RANGE)
    }

    fn to_value(&self) -> Value {
        Value::Message(vec![
            Value::F64(self.field_of_view),
            Value::F64(self.min_range),
            Value::F64(self.max_range),
            Value::F64(self.range),
        ])
    }

    fn from_value(value: &Value) -> Option<Self> {
        let [field_of_view, min_range, max_range, range] = fields(value, 4)? else {
            return None;
        };
        Some(Self {
            field_of_view: as_f64(field_of_view)?,
            min_range: as_f64(min_range)?,
            max_range: as_f64(max_range)?,
            range: as_f64(range)?,
        })
    }
}

impl Message for Imu {
    fn schema() -> Arc<Schema> {
        Arc::clone(&IMU)
    }

    fn to_value(&self) -> Value {
        Value::Message(vec![
            self.orientation.to_value(),
            self.angular_velocity.to_value(),
            self.linear_acceleration.to_value(),
        ])
    }

    fn from_value(value: &Value) -> Option<Self> {
        let [orientation, angular_velocity, linear_acceleration] = fields(value, 3)? else {
            return None;
        };
        Some(Self {
            orientation: Vector3::from_value(orientation)?,
            angular_velocity: Vector3::from_value(angular_velocity)?,
            linear_acceleration: Vector3::from_value(linear_acceleration)?,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::codec::{decode, encode};

    fn round_trip<M: Message + PartialEq + std::fmt::Debug>(message: M) {
        let schema = M::schema();
        let bytes = encode(&schema, &message.to_value()).unwrap();
        let value = decode(&schema, &bytes).unwrap();
        assert_eq!(M::from_value(&value), Some(message));
    }

    #[test]
    fn standard_schemas_are_valid() {
        for schema in all_schemas() {
            let checked = Schema::new(schema.name(), schema.fields().to_vec());
            assert_eq!(checked.as_ref(), Ok(schema.as_ref()));
        }
    }

    #[test]
    fn signatures_match_the_python_definitions() {
        // python/kodora/msgs.py must produce exactly these signatures.
        assert_eq!(
            Twist::schema().full_signature(),
            "Twist(linear: Vector3, angular: Vector3); Vector3(x: float, y: float, z: float)"
        );
        assert_eq!(
            LaserScan::schema().signature(),
            "LaserScan(angle_min: float, angle_max: float, range_min: float, \
             range_max: float, ranges: list[float])"
        );
    }

    #[test]
    fn every_message_survives_encoding() {
        round_trip(Empty);
        round_trip(Vector3 {
            x: 1.0,
            y: -2.0,
            z: 0.5,
        });
        round_trip(Twist::drive(0.3, -1.2));
        round_trip(Pose::planar(1.0, 2.0, 0.7));
        round_trip(Odometry {
            pose: Pose::planar(1.0, 2.0, 0.7),
            twist: Twist::drive(0.2, 0.1),
        });
        round_trip(LaserScan {
            angle_min: -1.0,
            angle_max: 1.0,
            range_min: 0.05,
            range_max: 6.0,
            ranges: vec![1.0, f64::INFINITY, 2.5],
        });
        round_trip(Float64 { data: 0.75 });
        round_trip(JointState {
            name: vec!["shoulder".to_owned(), "elbow".to_owned()],
            position: vec![0.5, -1.0],
        });
        round_trip(Range {
            field_of_view: 0.26,
            min_range: 0.02,
            max_range: 4.0,
            range: 1.5,
        });
        round_trip(Imu {
            orientation: Vector3 {
                x: 0.0,
                y: 0.0,
                z: 1.2,
            },
            angular_velocity: Vector3 {
                x: 0.0,
                y: 0.0,
                z: 0.5,
            },
            linear_acceleration: Vector3 {
                x: 0.1,
                y: 0.0,
                z: 0.0,
            },
        });
    }

    #[test]
    fn wrong_shapes_are_rejected() {
        assert_eq!(Twist::from_value(&Value::F64(1.0)), None);
        assert_eq!(
            Vector3::from_value(&Value::Message(vec![Value::F64(1.0)])),
            None
        );
    }

    #[test]
    fn scan_angles_are_evenly_spread() {
        let scan = LaserScan {
            angle_min: -1.0,
            angle_max: 1.0,
            ranges: vec![0.0; 5],
            ..LaserScan::default()
        };
        assert_eq!(scan.angle(0), -1.0);
        assert_eq!(scan.angle(2), 0.0);
        assert_eq!(scan.angle(4), 1.0);
    }
}

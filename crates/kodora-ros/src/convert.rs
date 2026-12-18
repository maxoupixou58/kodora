//! Kodora's standard messages as ROS 2's, and back.
//!
//! Kodora's messages are made simple for students; ROS 2's carry more.
//! What changes on the way:
//!
//! - every ROS 2 message of a sensor has a `header`: when it was measured
//!   and the frame it is measured in (its part: `lidar`, `imu`);
//! - Kodora writes an orientation as roll, pitch and yaw (radians, in a
//!   `Vector3`), ROS 2 as a quaternion;
//! - `LaserScan`: `float32` numbers in ROS 2, the angle between two rays
//!   written out (`angle_increment`), no intensities;
//! - `Range`: ROS 2 says what the sensor sends (ultrasound, written for
//!   every sensor since Kodora does not know it) and a variance (0);
//! - `Imu`: ROS 2's accelerometer feels gravity (REP 145), Kodora's does
//!   not: 9.81 m/s² up is added on the way to ROS 2 and taken away on the
//!   way back. Covariances are 0 ("not known");
//! - `Odometry`: in the frame `odom`, of the robot's frame;
//! - `JointState`: no speeds and no efforts.
//!
//! `Twist`, `Vector3` and `Float64` are the same in both.

use std::time::{SystemTime, UNIX_EPOCH};

use kodora_core::Value;
use kodora_core::msgs::{self, Message};

use crate::RosError;

/// Gravity, m/s² (the standard value).
pub const GRAVITY: f64 = 9.80665;

/// The frame odometry is measured in (REP 105).
pub const ODOM_FRAME: &str = "odom";

/// The ROS 2 type of each Kodora message that has one.
pub const MAPPINGS: &[(&str, &str)] = &[
    ("Twist", "geometry_msgs/msg/Twist"),
    ("Vector3", "geometry_msgs/msg/Vector3"),
    ("Pose", "geometry_msgs/msg/Pose"),
    ("Float64", "std_msgs/msg/Float64"),
    ("Odometry", "nav_msgs/msg/Odometry"),
    ("LaserScan", "sensor_msgs/msg/LaserScan"),
    ("Range", "sensor_msgs/msg/Range"),
    ("Imu", "sensor_msgs/msg/Imu"),
    ("JointState", "sensor_msgs/msg/JointState"),
];

/// The ROS 2 type of the Kodora message `kodora` (`LaserScan` →
/// `sensor_msgs/msg/LaserScan`), if it has one.
pub fn ros_type(kodora: &str) -> Option<&'static str> {
    MAPPINGS
        .iter()
        .find(|(name, _)| *name == kodora)
        .map(|(_, ros)| *ros)
}

/// When a message was measured: a ROS 2 time (`builtin_interfaces/Time`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Stamp {
    pub sec: i32,
    pub nanosec: u32,
}

impl Stamp {
    /// Now, from the computer's clock.
    pub fn now() -> Self {
        let since = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default();
        Stamp {
            sec: i32::try_from(since.as_secs()).unwrap_or(i32::MAX),
            nanosec: since.subsec_nanos(),
        }
    }

    /// In nanoseconds since 1970, as in rmw_zenoh's attachment.
    pub fn nanos(self) -> i64 {
        i64::from(self.sec) * 1_000_000_000 + i64::from(self.nanosec)
    }

    fn value(self) -> Value {
        Value::Message(vec![Value::I32(self.sec), Value::U32(self.nanosec)])
    }
}

/// A quaternion (x, y, z, w) from roll, pitch and yaw, turned in this
/// order about the fixed axes x, y, z (as `tf2`'s `setRPY`).
pub fn quaternion(roll: f64, pitch: f64, yaw: f64) -> [f64; 4] {
    let (sr, cr) = (roll / 2.0).sin_cos();
    let (sp, cp) = (pitch / 2.0).sin_cos();
    let (sy, cy) = (yaw / 2.0).sin_cos();
    [
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ]
}

/// Roll, pitch and yaw from a quaternion (x, y, z, w): the opposite of
/// [`quaternion`].
pub fn roll_pitch_yaw([x, y, z, w]: [f64; 4]) -> [f64; 3] {
    let roll = (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y));
    let pitch = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0).asin();
    let yaw = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z));
    [roll, pitch, yaw]
}

/// Gravity as an accelerometer turned by `roll` and `pitch` feels it, in
/// its own axes (it reads +9.81 m/s² up when it lies flat).
fn gravity(roll: f64, pitch: f64) -> [f64; 3] {
    [
        -GRAVITY * pitch.sin(),
        GRAVITY * roll.sin() * pitch.cos(),
        GRAVITY * roll.cos() * pitch.cos(),
    ]
}

/// The ROS 2 message (a value of [`ros_type`]`(kodora)`) for the Kodora
/// message `value`, of the type `kodora`, measured at `stamp` in the frame
/// `frame` (for odometry: the robot's frame, in `odom`).
pub fn to_ros(kodora: &str, value: &Value, stamp: Stamp, frame: &str) -> Result<Value, RosError> {
    let header = |frame: &str| Value::Message(vec![stamp.value(), text(frame)]);
    Ok(match kodora {
        "Twist" => twist(&read::<msgs::Twist>(kodora, value)?),
        "Vector3" => vector(&read::<msgs::Vector3>(kodora, value)?),
        "Pose" => pose(&read::<msgs::Pose>(kodora, value)?),
        "Float64" => Value::Message(vec![Value::F64(read::<msgs::Float64>(kodora, value)?.data)]),
        "Odometry" => {
            let odom = read::<msgs::Odometry>(kodora, value)?;
            Value::Message(vec![
                header(ODOM_FRAME),
                text(frame),
                Value::Message(vec![pose(&odom.pose), zeros(36)]),
                Value::Message(vec![twist(&odom.twist), zeros(36)]),
            ])
        }
        "LaserScan" => {
            let scan = read::<msgs::LaserScan>(kodora, value)?;
            let increment = if scan.ranges.len() > 1 {
                (scan.angle_max - scan.angle_min) / (scan.ranges.len() - 1) as f64
            } else {
                0.0
            };
            Value::Message(vec![
                header(frame),
                f32(scan.angle_min),
                f32(scan.angle_max),
                f32(increment),
                f32(0.0),
                f32(0.0),
                f32(scan.range_min),
                f32(scan.range_max),
                Value::List(scan.ranges.iter().map(|range| f32(*range)).collect()),
                Value::List(Vec::new()),
            ])
        }
        "Range" => {
            let range = read::<msgs::Range>(kodora, value)?;
            Value::Message(vec![
                header(frame),
                Value::U8(0), // ULTRASOUND
                f32(range.field_of_view),
                f32(range.min_range),
                f32(range.max_range),
                f32(range.range),
                f32(0.0),
            ])
        }
        "Imu" => {
            let imu = read::<msgs::Imu>(kodora, value)?;
            let [roll, pitch, yaw] = [imu.orientation.x, imu.orientation.y, imu.orientation.z];
            let [gx, gy, gz] = gravity(roll, pitch);
            let acceleration = msgs::Vector3 {
                x: imu.linear_acceleration.x + gx,
                y: imu.linear_acceleration.y + gy,
                z: imu.linear_acceleration.z + gz,
            };
            Value::Message(vec![
                header(frame),
                quaternion_value(quaternion(roll, pitch, yaw)),
                zeros(9),
                vector(&imu.angular_velocity),
                zeros(9),
                vector(&acceleration),
                zeros(9),
            ])
        }
        "JointState" => {
            let joints = read::<msgs::JointState>(kodora, value)?;
            Value::Message(vec![
                header(frame),
                Value::List(joints.name.iter().map(|name| text(name)).collect()),
                Value::List(joints.position.iter().map(|p| Value::F64(*p)).collect()),
                Value::List(Vec::new()),
                Value::List(Vec::new()),
            ])
        }
        _ => return Err(RosError::NoMapping(kodora.to_owned())),
    })
}

/// The Kodora message of the type `kodora` for the ROS 2 message `value`
/// (a value of [`ros_type`]`(kodora)`): the opposite of [`to_ros`].
pub fn from_ros(kodora: &str, value: &Value) -> Result<Value, RosError> {
    let wrong = || RosError::Mapping {
        kodora: kodora.to_owned(),
        why: "the ROS 2 message does not have the fields of its type".to_owned(),
    };
    let fields = |value: &Value, count: usize| -> Result<Vec<Value>, RosError> {
        match value {
            Value::Message(fields) if fields.len() == count => Ok(fields.clone()),
            _ => Err(wrong()),
        }
    };
    let message = match kodora {
        "Twist" => {
            let [linear, angular] = array(fields(value, 2)?).ok_or_else(wrong)?;
            msgs::Twist {
                linear: get_vector(&linear).ok_or_else(wrong)?,
                angular: get_vector(&angular).ok_or_else(wrong)?,
            }
            .to_value()
        }
        "Vector3" => get_vector(value).ok_or_else(wrong)?.to_value(),
        "Pose" => get_pose(value).ok_or_else(wrong)?.to_value(),
        "Float64" => {
            let [data] = array(fields(value, 1)?).ok_or_else(wrong)?;
            msgs::Float64 {
                data: number(&data).ok_or_else(wrong)?,
            }
            .to_value()
        }
        "Odometry" => {
            let [_, _, pose, twist] = array(fields(value, 4)?).ok_or_else(wrong)?;
            let [pose, _] = array(fields(&pose, 2)?).ok_or_else(wrong)?;
            let [twist, _] = array(fields(&twist, 2)?).ok_or_else(wrong)?;
            let [linear, angular] = array(fields(&twist, 2)?).ok_or_else(wrong)?;
            msgs::Odometry {
                pose: get_pose(&pose).ok_or_else(wrong)?,
                twist: msgs::Twist {
                    linear: get_vector(&linear).ok_or_else(wrong)?,
                    angular: get_vector(&angular).ok_or_else(wrong)?,
                },
            }
            .to_value()
        }
        "LaserScan" => {
            let [_, min, _, increment, _, _, range_min, range_max, ranges, _] =
                array(fields(value, 10)?).ok_or_else(wrong)?;
            let ranges = numbers(&ranges).ok_or_else(wrong)?;
            let min = number(&min).ok_or_else(wrong)?;
            let increment = number(&increment).ok_or_else(wrong)?;
            msgs::LaserScan {
                angle_min: min,
                // The angle of the last ray, as Kodora counts them.
                angle_max: min + increment * ranges.len().saturating_sub(1) as f64,
                range_min: number(&range_min).ok_or_else(wrong)?,
                range_max: number(&range_max).ok_or_else(wrong)?,
                ranges,
            }
            .to_value()
        }
        "Range" => {
            let [_, _, fov, min, max, range, _] = array(fields(value, 7)?).ok_or_else(wrong)?;
            msgs::Range {
                field_of_view: number(&fov).ok_or_else(wrong)?,
                min_range: number(&min).ok_or_else(wrong)?,
                max_range: number(&max).ok_or_else(wrong)?,
                range: number(&range).ok_or_else(wrong)?,
            }
            .to_value()
        }
        "Imu" => {
            let [_, orientation, _, turn, _, acceleration, _] =
                array(fields(value, 7)?).ok_or_else(wrong)?;
            let [x, y, z, w] = array(numbers(&orientation).ok_or_else(wrong)?).ok_or_else(wrong)?;
            let [roll, pitch, yaw] = roll_pitch_yaw([x, y, z, w]);
            let felt = get_vector(&acceleration).ok_or_else(wrong)?;
            let [gx, gy, gz] = gravity(roll, pitch);
            msgs::Imu {
                orientation: msgs::Vector3 {
                    x: roll,
                    y: pitch,
                    z: yaw,
                },
                angular_velocity: get_vector(&turn).ok_or_else(wrong)?,
                linear_acceleration: msgs::Vector3 {
                    x: felt.x - gx,
                    y: felt.y - gy,
                    z: felt.z - gz,
                },
            }
            .to_value()
        }
        "JointState" => {
            let [_, names, position, _, _] = array(fields(value, 5)?).ok_or_else(wrong)?;
            let Value::List(names) = names else {
                return Err(wrong());
            };
            msgs::JointState {
                name: names
                    .iter()
                    .map(|name| match name {
                        Value::String(name) => Some(name.clone()),
                        _ => None,
                    })
                    .collect::<Option<_>>()
                    .ok_or_else(wrong)?,
                position: numbers(&position).ok_or_else(wrong)?,
            }
            .to_value()
        }
        _ => return Err(RosError::NoMapping(kodora.to_owned())),
    };
    Ok(message)
}

/// The transform of the robot's frame `child` in `odom`, from odometry:
/// what `/tf` carries for ROS 2's tools to place the robot.
pub fn odom_transform(odom: &msgs::Odometry, stamp: Stamp, child: &str) -> Value {
    transform(
        ODOM_FRAME,
        child,
        [
            odom.pose.position.x,
            odom.pose.position.y,
            odom.pose.position.z,
        ],
        [
            odom.pose.orientation.x,
            odom.pose.orientation.y,
            odom.pose.orientation.z,
        ],
        stamp,
    )
}

/// A `geometry_msgs/msg/TransformStamped`: where the frame `child` is in
/// `parent` (meters), turned by roll, pitch and yaw (radians).
pub fn transform(parent: &str, child: &str, at: [f64; 3], rpy: [f64; 3], stamp: Stamp) -> Value {
    Value::Message(vec![
        Value::Message(vec![stamp.value(), text(parent)]),
        text(child),
        Value::Message(vec![
            Value::Message(at.iter().map(|v| Value::F64(*v)).collect()),
            quaternion_value(quaternion(rpy[0], rpy[1], rpy[2])),
        ]),
    ])
}

/// A `tf2_msgs/msg/TFMessage` of `transforms` ([`transform`]s).
pub fn tf_message(transforms: Vec<Value>) -> Value {
    Value::Message(vec![Value::List(transforms)])
}

fn read<M: Message>(kodora: &str, value: &Value) -> Result<M, RosError> {
    M::from_value(value).ok_or_else(|| RosError::Mapping {
        kodora: kodora.to_owned(),
        why: "the message does not have the fields of its type".to_owned(),
    })
}

fn text(text: &str) -> Value {
    Value::String(text.to_owned())
}

fn f32(value: f64) -> Value {
    Value::F32(value as f32)
}

fn zeros(count: usize) -> Value {
    Value::List(vec![Value::F64(0.0); count])
}

fn vector(v: &msgs::Vector3) -> Value {
    Value::Message(vec![Value::F64(v.x), Value::F64(v.y), Value::F64(v.z)])
}

fn quaternion_value(q: [f64; 4]) -> Value {
    Value::Message(q.iter().map(|v| Value::F64(*v)).collect())
}

fn twist(twist: &msgs::Twist) -> Value {
    Value::Message(vec![vector(&twist.linear), vector(&twist.angular)])
}

fn pose(pose: &msgs::Pose) -> Value {
    let o = pose.orientation;
    Value::Message(vec![
        vector(&pose.position),
        quaternion_value(quaternion(o.x, o.y, o.z)),
    ])
}

/// A number of a ROS 2 message (`float32` or `float64`).
fn number(value: &Value) -> Option<f64> {
    match value {
        Value::F64(v) => Some(*v),
        Value::F32(v) => Some(f64::from(*v)),
        _ => None,
    }
}

/// The numbers of a list or of a message's fields.
fn numbers(value: &Value) -> Option<Vec<f64>> {
    match value {
        Value::List(items) | Value::Message(items) => items.iter().map(number).collect(),
        _ => None,
    }
}

fn array<T, const N: usize>(items: Vec<T>) -> Option<[T; N]> {
    items.try_into().ok()
}

fn get_vector(value: &Value) -> Option<msgs::Vector3> {
    let [x, y, z] = array(numbers(value)?)?;
    Some(msgs::Vector3 { x, y, z })
}

fn get_pose(value: &Value) -> Option<msgs::Pose> {
    let Value::Message(fields) = value else {
        return None;
    };
    let [position, orientation] = array(fields.clone())?;
    let [roll, pitch, yaw] = roll_pitch_yaw(array(numbers(&orientation)?)?);
    Some(msgs::Pose {
        position: get_vector(&position)?,
        orientation: msgs::Vector3 {
            x: roll,
            y: pitch,
            z: yaw,
        },
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Interfaces, cdr};

    const STAMP: Stamp = Stamp {
        sec: 12,
        nanosec: 500,
    };

    /// Each mapped message goes to ROS 2, is written in CDR as ROS 2's
    /// type, read back, and comes back to Kodora as it was (within a
    /// `float32`'s precision).
    fn round_trip(kodora: &str, value: Value) -> Value {
        let set = Interfaces::standard();
        let ros = ros_type(kodora).unwrap();
        let message = to_ros(kodora, &value, STAMP, "part").unwrap();
        let bytes = cdr::encode(&set, ros, &message).unwrap();
        let read = cdr::decode(&set, ros, &bytes).unwrap();
        from_ros(kodora, &read).unwrap()
    }

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-6 || (a.is_infinite() && a == b)
    }

    #[test]
    fn the_same_messages_come_back_as_they_were() {
        let twist = msgs::Twist::drive(0.3, -0.5);
        assert_eq!(round_trip("Twist", twist.to_value()), twist.to_value());
        let number = msgs::Float64 { data: 0.25 }.to_value();
        assert_eq!(round_trip("Float64", number.clone()), number);
        let joints = msgs::JointState {
            name: vec!["shoulder".into(), "elbow".into()],
            position: vec![0.5, -1.0],
        }
        .to_value();
        assert_eq!(round_trip("JointState", joints.clone()), joints);
    }

    #[test]
    fn orientations_become_quaternions_and_back() {
        for [roll, pitch, yaw] in [[0.0, 0.0, 1.0], [0.3, -0.2, 2.5], [0.0, 0.0, -3.0]] {
            let [x, y, z, w] = quaternion(roll, pitch, yaw);
            assert!(close(x * x + y * y + z * z + w * w, 1.0));
            let back = roll_pitch_yaw([x, y, z, w]);
            assert!(close(back[0], roll) && close(back[1], pitch) && close(back[2], yaw));
        }
        // A quarter turn to the left about z.
        let [x, y, z, w] = quaternion(0.0, 0.0, std::f64::consts::FRAC_PI_2);
        assert!(close(x, 0.0) && close(y, 0.0));
        assert!(close(z, w) && close(w, std::f64::consts::FRAC_1_SQRT_2));

        let odom = msgs::Odometry {
            pose: msgs::Pose::planar(1.0, 2.0, 0.7),
            twist: msgs::Twist::drive(0.2, 0.1),
        };
        let back = msgs::Odometry::from_value(&round_trip("Odometry", odom.to_value())).unwrap();
        assert!(close(back.pose.position.y, 2.0));
        assert!(close(back.pose.yaw(), 0.7));
        assert!(close(back.twist.angular.z, 0.1));
    }

    #[test]
    fn a_scan_keeps_its_angles_in_float32() {
        let scan = msgs::LaserScan {
            angle_min: -1.0,
            angle_max: 1.0,
            range_min: 0.15,
            range_max: 12.0,
            ranges: vec![1.0, f64::INFINITY, 2.5, 3.0, 0.5],
        };
        let ros = to_ros("LaserScan", &scan.to_value(), STAMP, "lidar").unwrap();
        let Value::Message(fields) = &ros else {
            panic!()
        };
        assert_eq!(fields[3], Value::F32(0.5)); // angle_increment
        let back = msgs::LaserScan::from_value(&round_trip("LaserScan", scan.to_value())).unwrap();
        assert!(close(back.angle_max, 1.0));
        assert!(back.ranges[1].is_infinite());
        assert!((back.range_min - 0.15).abs() < 1e-6);
    }

    #[test]
    fn an_imu_feels_gravity_in_ros_2_only() {
        let imu = msgs::Imu {
            orientation: msgs::Vector3 {
                x: 0.0,
                y: 0.0,
                z: 1.2,
            },
            angular_velocity: msgs::Vector3 {
                x: 0.0,
                y: 0.0,
                z: 0.4,
            },
            linear_acceleration: msgs::Vector3 {
                x: 0.5,
                y: 0.0,
                z: 0.0,
            },
        };
        let ros = to_ros("Imu", &imu.to_value(), STAMP, "imu").unwrap();
        let Value::Message(fields) = &ros else {
            panic!()
        };
        assert_eq!(
            get_vector(&fields[5]).unwrap(),
            msgs::Vector3 {
                x: 0.5,
                y: 0.0,
                z: GRAVITY
            }
        );
        let back = msgs::Imu::from_value(&round_trip("Imu", imu.to_value())).unwrap();
        assert!(close(back.orientation.z, 1.2));
        assert!(close(back.linear_acceleration.x, 0.5));
        assert!(close(back.linear_acceleration.z, 0.0));
    }

    #[test]
    fn a_range_is_an_ultrasound_one_in_ros_2() {
        let range = msgs::Range {
            field_of_view: 0.26,
            min_range: 0.02,
            max_range: 4.0,
            range: 1.5,
        };
        let back = msgs::Range::from_value(&round_trip("Range", range.to_value())).unwrap();
        assert!((back.range - 1.5).abs() < 1e-6 && (back.max_range - 4.0).abs() < 1e-6);
        let ros = to_ros("Range", &range.to_value(), STAMP, "sonar").unwrap();
        let Value::Message(fields) = &ros else {
            panic!()
        };
        assert_eq!(fields[1], Value::U8(0));
        // The header: when, and the part's frame.
        assert_eq!(
            fields[0],
            Value::Message(vec![
                Value::Message(vec![Value::I32(12), Value::U32(500)]),
                Value::String("sonar".into())
            ])
        );
    }

    #[test]
    fn odometry_gives_the_transform_of_the_robot() {
        let set = Interfaces::standard();
        let odom = msgs::Odometry {
            pose: msgs::Pose::planar(1.0, 0.5, 0.3),
            twist: msgs::Twist::default(),
        };
        let tf = tf_message(vec![odom_transform(&odom, STAMP, "base_link")]);
        let bytes = cdr::encode(&set, "tf2_msgs/msg/TFMessage", &tf).unwrap();
        assert_eq!(
            cdr::decode(&set, "tf2_msgs/msg/TFMessage", &bytes).unwrap(),
            tf
        );
    }

    #[test]
    fn messages_without_a_ros_2_type_are_refused() {
        assert_eq!(ros_type("Empty"), None);
        assert!(matches!(
            to_ros("Empty", &Value::Message(vec![]), STAMP, ""),
            Err(RosError::NoMapping(_))
        ));
        assert!(matches!(
            from_ros("Twist", &Value::Message(vec![])),
            Err(RosError::Mapping { .. })
        ));
        assert!(to_ros("Twist", &Value::F64(1.0), STAMP, "").is_err());
    }
}

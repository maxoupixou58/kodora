//! What the window needs to draw a robot made of parts: its coloured
//! blocks in 3D, and the topics its sensors and wheels use. The simulation
//! itself stays 2D; the blocks are only shown.

use serde::{Deserialize, Serialize};

use crate::geometry::Point;

/// The look of a robot made of parts, in the robot's frame: x forward, y to
/// the left, z up, the origin on the floor under the point it turns around.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct RobotLook {
    /// Its outline seen from above (the polygon it collides with).
    pub footprint: Vec<Point>,
    pub blocks: Vec<Block3>,
}

/// One coloured block of a part.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Block3 {
    /// What it is, shown when the pointer is on it: "lidar (Slamtec
    /// RPLIDAR A1)".
    pub name: String,
    pub shape: Shape3,
    /// Red, green and blue, 0 to 255.
    pub color: [u8; 3],
}

/// The shape of a block, in meters.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Shape3 {
    /// A box: its center, its size along its own axes, and its heading
    /// around the vertical (radians).
    Box {
        center: [f64; 3],
        size: [f64; 3],
        yaw: f64,
    },
    /// A cylinder: its center, its radius, its length, and the direction of
    /// its axis (of length 1; `[0, 0, 1]` stands up).
    Cylinder {
        center: [f64; 3],
        radius: f64,
        length: f64,
        axis: [f64; 3],
    },
}

/// The topics the window follows: the lidars, with where they are on the
/// robot, and the odometry.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RobotTopics {
    pub scans: Vec<ScanTopic>,
    /// `None`: the robot has no encoders, so no odometry.
    pub odom: Option<String>,
}

/// The topic of a lidar, and where it is on the robot (in its frame).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ScanTopic {
    pub topic: String,
    pub at: Point,
    /// Where its angle 0 points, from the robot's front (radians).
    pub yaw: f64,
    /// The height of the plane it scans, above the floor (m), for the 3D
    /// view; 0 for the robot of a project without parts (the window knows
    /// where its lidar is).
    #[serde(default)]
    pub height: f64,
}

impl Default for RobotTopics {
    /// The topics of the robot of a project without parts: one lidar in its
    /// middle on `/scan`, and `/odom`.
    fn default() -> Self {
        Self {
            scans: vec![ScanTopic {
                topic: "/scan".to_owned(),
                at: Point::default(),
                yaw: 0.0,
                height: 0.0,
            }],
            odom: Some("/odom".to_owned()),
        }
    }
}

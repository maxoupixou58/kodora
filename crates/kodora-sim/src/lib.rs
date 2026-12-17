//! Kodora's 2D robot simulator.
//!
//! This crate is pure computation, without any networking, so that every
//! part can be tested directly:
//!
//! - [`World`]: walls, boxes, cylinders and an optional PNG map, loaded from
//!   a YAML file;
//! - [`Simulation`]: a differential-drive robot (two wheels) moved by speed
//!   commands: a disc, or the outline of its parts, with lidars where they
//!   are, encoders or not, and optional sensor noise;
//! - [`Servos`]: servos that turn to the angle asked, at their speed, and
//!   the parts on them (a lidar on a turret scans where it points);
//! - [`RobotLook`]: the blocks of a robot made of parts, for the window.
//!
//! `kd run` wraps a [`Simulation`] in nodes that publish `/scan`, `/odom`
//! and `/sim/pose` and listen to `/cmd_vel`.

mod error;
pub mod geometry;
mod lidar;
mod look;
mod rng;
mod servo;
mod sim;
mod world;

pub use error::SimError;
pub use geometry::Footprint;
pub use lidar::{LidarConfig, LidarMount};
pub use look::{Block3, Form3, Frame3, RobotLook, RobotTopics, ScanTopic};
pub use rng::Rng;
pub use servo::{Servo, Servos, Turning};
pub use sim::{Encoders, RobotConfig, SimConfig, Simulation};
pub use world::{Grid, World};

/// What the simulator tells the window: the world, the robot and the
/// topics to follow. Sent in JSON on request (`kd/@sim/world`); fields
/// added later have defaults, so a window and a simulator of different
/// versions get along.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SimInfo {
    pub world: World,
    /// The distance from the robot's center to its farthest point (meters):
    /// the radius of the disc drawn for a robot without parts.
    pub robot_radius: f64,
    /// The blocks of a robot made of parts; `None`: a disc.
    #[serde(default)]
    pub robot: Option<RobotLook>,
    #[serde(default)]
    pub topics: RobotTopics,
}

impl SimInfo {
    /// The angle of each servo of the robot (radians, in the order of
    /// its look's servos) in `joints`; those it does not give, at their
    /// start.
    pub fn servo_angles(&self, joints: Option<&kodora_core::msgs::JointState>) -> Vec<f64> {
        let Some(look) = &self.robot else {
            return Vec::new();
        };
        look.servos
            .servos
            .iter()
            .map(|servo| {
                joints
                    .and_then(|joints| {
                        let at = joints.name.iter().position(|name| *name == servo.name)?;
                        joints.position.get(at).copied()
                    })
                    .unwrap_or(servo.start)
            })
            .collect()
    }

    /// Where the lidar number `index` is on the robot, and where its angle
    /// 0 points (radians from the robot's front), the servos at `angles`.
    pub fn lidar_place(&self, index: usize, angles: &[f64]) -> Option<(geometry::Point, f64)> {
        Some(self.place(self.topics.scans.get(index)?, angles))
    }

    /// Where the distance sensor number `index` is on the robot, and where
    /// it looks (radians from the robot's front), the servos at `angles`.
    pub fn range_place(&self, index: usize, angles: &[f64]) -> Option<(geometry::Point, f64)> {
        Some(self.place(self.topics.ranges.get(index)?, angles))
    }

    /// Where the sensor of `topic` is, turned by the servos at `angles`.
    fn place(&self, topic: &ScanTopic, angles: &[f64]) -> (geometry::Point, f64) {
        match &self.robot {
            Some(look) if !topic.moved_by.is_empty() => {
                let posed = look.servos.pose(&topic.frame, &topic.moved_by, angles);
                (
                    geometry::Point::new(posed.origin[0], posed.origin[1]),
                    posed.yaw(),
                )
            }
            _ => (topic.at, topic.yaw),
        }
    }

    /// What the simulator of `config` in `world` tells the window, with
    /// the look of its parts if it has some, and its topics.
    pub fn new(
        world: World,
        config: &SimConfig,
        robot: Option<RobotLook>,
        topics: RobotTopics,
    ) -> Self {
        Self {
            world,
            robot_radius: config.robot.footprint.radius(),
            robot,
            topics,
        }
    }
}

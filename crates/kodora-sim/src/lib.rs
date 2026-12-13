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
//! - [`RobotLook`]: the blocks of a robot made of parts, for the window.
//!
//! `kd run` wraps a [`Simulation`] in nodes that publish `/scan`, `/odom`
//! and `/sim/pose` and listen to `/cmd_vel`.

mod error;
pub mod geometry;
mod lidar;
mod look;
mod rng;
mod sim;
mod world;

pub use error::SimError;
pub use geometry::Footprint;
pub use lidar::{LidarConfig, LidarMount};
pub use look::{Block3, Form3, Frame3, RobotLook, RobotTopics, ScanTopic};
pub use rng::Rng;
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

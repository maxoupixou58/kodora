//! Kodora's 2D robot simulator.
//!
//! This crate is pure computation, without any networking, so that every
//! part can be tested directly:
//!
//! - [`World`]: walls, boxes, cylinders and an optional PNG map, loaded from
//!   a YAML file;
//! - [`Simulation`]: a differential-drive robot (two wheels) with a lidar,
//!   moved by speed commands, with optional sensor noise.
//!
//! `kd run` wraps a [`Simulation`] in a node that publishes `/scan`, `/odom`
//! and `/sim/pose` and listens to `/cmd_vel`.

mod error;
pub mod geometry;
mod lidar;
mod rng;
mod sim;
mod world;

pub use error::SimError;
pub use lidar::LidarConfig;
pub use rng::Rng;
pub use sim::{RobotConfig, SimConfig, Simulation};
pub use world::{Grid, World};

/// What the simulator tells the window: the world, and the size of the
/// robot. Sent in JSON on request (`kd/@sim/world`).
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SimInfo {
    pub world: World,
    /// Radius of the robot, in meters.
    pub robot_radius: f64,
}

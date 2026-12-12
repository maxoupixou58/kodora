//! Kodora robot projects, as the `kd` command and the window see them.
//!
//! - [`config`]: `robot.yaml`, loaded and checked.
//! - [`new`]: the templates of new projects.
//! - [`edit`]: changes to `robot.yaml` that keep its comments.
//! - [`catalog`]: the ready-made nodes of Kodora (`use:` in `robot.yaml`),
//!   and [`plan`]: the graph of a robot before it runs.
//! - [`recent`]: the projects opened recently, and [`places`]: where
//!   Kodora keeps things on this computer.
//! - [`children`]: the processes Kodora starts (they end with it), and
//!   [`running`]: where `kd run` says its router is.
//! - [`python`]: the Python where Kodora is installed, and [`check`]: the
//!   syntax of a project's files, checked as the window saves them.
//! - [`Error`]: errors with a stable code and how to fix them.
//!
//! The command line and the window both read and change projects through
//! this crate, so they agree on what a project is.

pub mod catalog;
pub mod check;
pub mod children;
pub mod config;
pub mod edit;
pub mod error;
pub mod new;
pub mod places;
pub mod plan;
pub mod python;
pub mod recent;
pub mod running;

pub use error::Error;

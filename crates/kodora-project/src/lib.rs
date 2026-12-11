//! Kodora robot projects, as the `kd` command and the window see them.
//!
//! - [`config`]: `robot.yaml`, loaded and checked.
//! - [`new`]: the templates of new projects.
//! - [`edit`]: changes to `robot.yaml` that keep its comments.
//! - [`Error`]: errors with a stable code and how to fix them.
//!
//! The command line and the window both read and change projects through
//! this crate, so they agree on what a project is.

pub mod config;
pub mod edit;
pub mod error;
pub mod new;

pub use error::Error;

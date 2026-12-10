//! The Kodora window: shows the simulated world, the robot and what its
//! lidar sees, and drives the robot with the keyboard.
//!
//! The window is a node of its own (`view`): it subscribes to `/sim/pose`,
//! `/odom` and `/scan`, and publishes keyboard commands on
//! `/cmd_vel/teleop`. `kd run` starts it in a separate process, so a problem
//! with the display never stops the robot.

mod app;
mod link;
mod teleop;
mod transform;

use std::any::Any;
use std::panic::{self, AssertUnwindSafe};
use std::path::PathBuf;
use std::time::Duration;

use eframe::egui;
use kodora_sim::World;

pub use link::NAME;

/// What the window shows, and how it behaves.
pub struct ViewOptions {
    /// Router endpoint, as in `KODORA_ENDPOINT`.
    pub endpoint: String,
    /// Robot (project) name, shown in the title bar.
    pub title: String,
    pub world: World,
    /// Radius of the robot, in meters.
    pub robot_radius: f64,
    /// Close the window after this long (tests).
    pub exit_after: Option<Duration>,
    /// Save a PNG screenshot of the window here, then close it (tests and
    /// documentation).
    pub screenshot: Option<PathBuf>,
}

/// Why the window could not be shown.
#[derive(Debug)]
pub enum ViewError {
    /// No robot is running at the endpoint.
    Connect(kodora_core::Error),
    /// The window could not be created or stopped unexpectedly (no display,
    /// missing graphics library or driver...).
    Window(String),
}

/// Opens the window and returns when it is closed.
pub fn run(options: ViewOptions) -> Result<(), ViewError> {
    let mut link = link::Link::connect(&options.endpoint).map_err(ViewError::Connect)?;
    let native = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title(format!("Kodora — {}", options.title))
            .with_inner_size([960.0, 720.0])
            .with_min_inner_size([320.0, 240.0]),
        ..eframe::NativeOptions::default()
    };
    // The windowing and graphics libraries panic, instead of returning an
    // error, when a system library is missing (libxkbcommon-x11 on Linux, for
    // example). Turn the panic into an error that `kd` can explain, without
    // printing a backtrace. `AssertUnwindSafe`: after a panic nothing of the
    // window is used again, so no half-updated state can be observed.
    let default_hook = panic::take_hook();
    panic::set_hook(Box::new(|_| {}));
    let result = panic::catch_unwind(AssertUnwindSafe(|| {
        eframe::run_native(
            "Kodora",
            native,
            Box::new(|creation| {
                link.start(creation.egui_ctx.clone())?;
                Ok(Box::new(app::ViewerApp::new(options, link)))
            }),
        )
    }));
    panic::set_hook(default_hook);
    match result {
        Ok(result) => result.map_err(|err| ViewError::Window(err.to_string())),
        // `*payload`: the message is inside the box, not the box itself.
        Err(payload) => Err(ViewError::Window(panic_message(&*payload))),
    }
}

/// The text of a panic: `panic!` gives a `&str` or a `String`.
fn panic_message(payload: &(dyn Any + Send)) -> String {
    if let Some(text) = payload.downcast_ref::<&str>() {
        (*text).to_owned()
    } else if let Some(text) = payload.downcast_ref::<String>() {
        text.clone()
    } else {
        "unknown error".to_owned()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn panic_messages_are_recovered() {
        let payload = panic::catch_unwind(|| panic!("plain")).unwrap_err();
        assert_eq!(panic_message(&*payload), "plain");
        let payload = panic::catch_unwind(|| panic!("with {}", "format")).unwrap_err();
        assert_eq!(panic_message(&*payload), "with format");
    }
}

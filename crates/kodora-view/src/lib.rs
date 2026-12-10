//! The Kodora window: everything that runs, while it runs.
//!
//! - **Robot**: the simulated world, the robot and what its lidar sees; the
//!   keyboard drives it. Shown only when a simulator runs.
//! - **Graph**: the nodes and the topics that connect them.
//! - **Topics**: every topic with its type and rate, and the latest message
//!   of the one selected.
//! - **Logs**: what the nodes print, and the warnings of `kd run`.
//!
//! The window is a node of its own (`_view`). All it needs is the router's
//! address: the nodes describe themselves, and the simulator sends its
//! world. `kd run` starts it in a separate process, so a problem with the
//! display never stops the robot.

mod app;
mod graph_tab;
mod layout;
mod link;
mod logs_tab;
mod panel;
mod robot;
mod style;
mod teleop;
mod topics_tab;
mod transform;
mod watch;

use std::any::Any;
use std::panic::{self, AssertUnwindSafe};
use std::path::PathBuf;
use std::time::Duration;

use eframe::egui;

pub use link::NAME;

/// What the window shows, and how it behaves.
pub struct ViewOptions {
    /// Router endpoint, as in `KODORA_ENDPOINT`.
    pub endpoint: String,
    /// Robot (project) name, shown in the title bar.
    pub title: String,
    /// The tab to show first (by default the robot when a simulator runs,
    /// else the graph).
    pub tab: Option<Tab>,
    /// Open the panel of this node in the graph (tests and screenshots).
    pub node: Option<String>,
    /// Close the window after this long (tests).
    pub exit_after: Option<Duration>,
    /// Save a PNG screenshot of the window here, then close it (tests and
    /// documentation).
    pub screenshot: Option<PathBuf>,
}

/// A tab of the window.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tab {
    Robot,
    Graph,
    Topics,
    Logs,
}

impl Tab {
    /// All the tabs, in the order they are shown.
    pub const ALL: [Self; 4] = [Self::Robot, Self::Graph, Self::Topics, Self::Logs];

    /// The tab of this name (`robot`, `graph`, `topics` or `logs`).
    pub fn from_name(name: &str) -> Option<Self> {
        Self::ALL
            .into_iter()
            .find(|tab| tab.label().eq_ignore_ascii_case(name))
    }

    fn label(self) -> &'static str {
        match self {
            Self::Robot => "Robot",
            Self::Graph => "Graph",
            Self::Topics => "Topics",
            Self::Logs => "Logs",
        }
    }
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
    fn tabs_are_found_by_name() {
        assert_eq!(Tab::from_name("graph"), Some(Tab::Graph));
        assert_eq!(Tab::from_name("Logs"), Some(Tab::Logs));
        assert_eq!(Tab::from_name("map"), None);
    }

    #[test]
    fn panic_messages_are_recovered() {
        let payload = panic::catch_unwind(|| panic!("plain")).unwrap_err();
        assert_eq!(panic_message(&*payload), "plain");
        let payload = panic::catch_unwind(|| panic!("with {}", "format")).unwrap_err();
        assert_eq!(panic_message(&*payload), "with format");
    }
}

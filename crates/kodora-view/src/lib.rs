//! The Kodora window and app.
//!
//! - **The app** ([`run_app`]): a home screen to create or open a project,
//!   then the project, whose robot it starts, stops and restarts (it runs
//!   `kd run` for it). No terminal needed.
//! - **The window of `kd run`** ([`run`]): the same project window, for a
//!   robot that `kd run` runs; `kd run` starts it in a separate process,
//!   so a problem with the display never stops the robot.
//!
//! A project shows these tabs:
//! - **Robot**: the simulated world, the robot and what its lidar sees; the
//!   keyboard drives it. Shown only with a simulator.
//! - **Graph**: the nodes, as cards in a space that zooms, and the topics
//!   that connect them, as wires.
//! - **Code**: the files of the project, edited in the window; saving
//!   checks their syntax. Shown when the project is on this computer.
//! - **Topics**: every topic with its type and rate, and the latest message
//!   of the one selected.
//! - **Logs**: what the nodes print, and the warnings of `kd run`.
//!
//! The window is a node of its own (`_view`). All it needs is the router's
//! address: the nodes describe themselves, and the simulator sends its
//! world.

mod app;
mod build_card;
mod build_tab;
mod canvas;
mod code_files;
mod code_tab;
mod graph_edit;
mod graph_tab;
mod highlight;
mod home;
mod layout;
mod link;
mod logs_tab;
mod node_card;
mod panel;
mod parts_edit;
mod placing;
mod posing;
mod project;
mod robot;
mod runner;
mod scene3d;
mod style;
mod teleop;
mod topics_tab;
mod transform;
mod value_line;
mod view;
mod watch;
mod wires;

use std::any::Any;
use std::panic::{self, AssertUnwindSafe};
use std::path::PathBuf;

use eframe::egui;

pub use app::{Automation, Interrupted};
pub use link::NAME;
pub use runner::Launcher;

/// The window of a robot run by `kd run`.
pub struct ViewOptions {
    /// Router endpoint, as in `KODORA_ENDPOINT`.
    pub endpoint: String,
    /// Robot (project) name, shown in the title bar.
    pub title: String,
    /// The project folder, when the robot runs on this computer: the
    /// window then says when its files change.
    pub project: Option<PathBuf>,
    /// The tab to show first (by default the robot when a simulator runs,
    /// else the graph).
    pub tab: Option<Tab>,
    /// Open the panel of this node in the graph (tests and screenshots).
    pub node: Option<String>,
    /// Show the robot in 3D (tests and screenshots).
    pub three_d: bool,
    /// Closing after a while, screenshots (tests and documentation).
    pub automation: Automation,
}

/// The app.
pub struct AppOptions {
    /// Open this project at once, instead of the home screen.
    pub project: Option<PathBuf>,
    /// Start its robot at once (tests and screenshots).
    pub start: bool,
    /// The tab to show first.
    pub tab: Option<Tab>,
    /// Open the panel of this node (screenshots).
    pub node: Option<String>,
    /// Show the robot in 3D (tests and screenshots).
    pub three_d: bool,
    /// Open this file of the project in the Code tab, at this line (tests
    /// and screenshots).
    pub file: Option<(PathBuf, Option<usize>)>,
    /// How the app starts `kd run`.
    pub launcher: Launcher,
    pub automation: Automation,
    /// Closes the app when it returns true (Ctrl+C in a terminal).
    pub interrupted: Option<Interrupted>,
}

/// A tab of the window.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tab {
    Build,
    Robot,
    Graph,
    Code,
    Topics,
    Logs,
}

impl Tab {
    /// All the tabs, in the order they are shown.
    pub const ALL: [Self; 6] = [
        Self::Build,
        Self::Robot,
        Self::Graph,
        Self::Code,
        Self::Topics,
        Self::Logs,
    ];

    /// The tab of this name (`build`, `robot`, `graph`, `code`, `topics`
    /// or `logs`).
    pub fn from_name(name: &str) -> Option<Self> {
        Self::ALL
            .into_iter()
            .find(|tab| tab.label().eq_ignore_ascii_case(name))
    }

    fn label(self) -> &'static str {
        match self {
            Self::Build => "Build",
            Self::Robot => "Robot",
            Self::Graph => "Graph",
            Self::Code => "Code",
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

/// Opens the window of a robot run by `kd run`, and returns when it is
/// closed.
pub fn run(options: ViewOptions) -> Result<(), ViewError> {
    let link = link::Link::connect(&options.endpoint).map_err(ViewError::Connect)?;
    let title = format!("Kodora — {}", options.title);
    launch(&title, move |ctx| {
        let mut link = link;
        link.start(ctx.clone())?;
        let mut project = project::ProjectScreen::attached(link, options.title, options.project);
        if let Some(tab) = options.tab {
            project.view_mut().choose(tab);
        }
        if let Some(node) = &options.node {
            project.view_mut().select_node(node);
        }
        if options.three_d {
            project.view_mut().show_3d();
        }
        Ok(app::KodoraApp::attached(project, options.automation))
    })
}

/// Opens the app, and returns when it is closed (the robot it runs stops
/// first).
pub fn run_app(options: AppOptions) -> Result<(), ViewError> {
    launch("Kodora", move |_ctx| {
        let project = options.project.map(|root| {
            let mut project = project::ProjectScreen::owned(root, options.launcher.clone());
            if let Some(tab) = options.tab {
                project.view_mut().choose(tab);
            }
            if let Some(node) = &options.node {
                project.view_mut().select_node(node);
            }
            if options.three_d {
                project.view_mut().show_3d();
            }
            if let Some((file, line)) = &options.file {
                project.view_mut().open_file(file, *line);
            }
            if options.start {
                project.start();
            }
            project
        });
        Ok(app::KodoraApp::app(
            project,
            options.launcher,
            options.automation,
            options.interrupted,
        ))
    })
}

/// Opens a window showing what `create` makes, and returns when it is
/// closed.
fn launch(
    title: &str,
    create: impl FnOnce(&egui::Context) -> std::io::Result<app::KodoraApp> + 'static,
) -> Result<(), ViewError> {
    let native = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title(title)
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
                let app = create(&creation.egui_ctx)?;
                Ok(Box::new(app))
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

/// Shows an error in a dialog box: for the app started without a terminal,
/// where nothing printed can be seen.
pub fn show_error(text: &str) {
    rfd::MessageDialog::new()
        .set_level(rfd::MessageLevel::Error)
        .set_title("Kodora")
        .set_description(text)
        .set_buttons(rfd::MessageButtons::Ok)
        .show();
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
        assert_eq!(Tab::from_name("code"), Some(Tab::Code));
        assert_eq!(Tab::from_name("build"), Some(Tab::Build));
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

//! The window: the home screen or a project, and what tests ask for
//! (closing after a while, screenshots).

use std::path::Path;
use std::sync::Arc;
use std::time::{Duration, Instant};

use eframe::egui::{self, ColorImage};
use kodora_project::recent::Recent;

use crate::home::{Home, HomeAction};
use crate::project::{ProjectAction, ProjectScreen};
use crate::runner::Launcher;

/// The window redraws at least this often, to show the rates and the new
/// nodes.
const REFRESH: Duration = Duration::from_millis(250);
/// When a screenshot is asked for without `exit_after`.
const DEFAULT_SCREENSHOT_DELAY: Duration = Duration::from_secs(3);

/// What tests ask of the window: close after a while, or take a
/// screenshot and close.
#[derive(Debug, Clone, Default)]
pub struct Automation {
    pub exit_after: Option<Duration>,
    pub screenshot: Option<std::path::PathBuf>,
}

/// Closes the window when asked to stop (Ctrl+C in the terminal that
/// started it).
pub type Interrupted = Box<dyn Fn() -> bool>;

enum Screen {
    Home(Home),
    Project(Box<ProjectScreen>),
}

pub struct KodoraApp {
    screen: Screen,
    /// How the app starts `kd run`; `None` in the window of `kd run`,
    /// which has no home screen.
    launcher: Option<Launcher>,
    recent: Recent,
    automation: Automation,
    interrupted: Option<Interrupted>,
    started: Instant,
    screenshot_requested: bool,
    /// The title shown, to change it only when needed.
    title: String,
    /// The window may close without asking about unsaved changes: the
    /// user answered, or the app closes it itself (tests, Ctrl+C).
    may_close: bool,
}

impl KodoraApp {
    /// The window of a robot run by `kd run`.
    pub fn attached(project: ProjectScreen, automation: Automation) -> Self {
        Self::with_screen(Screen::Project(Box::new(project)), None, automation)
    }

    /// The app: its home screen, or `project` if given.
    pub fn app(
        project: Option<ProjectScreen>,
        launcher: Launcher,
        automation: Automation,
        interrupted: Option<Interrupted>,
    ) -> Self {
        let screen = match project {
            Some(project) => Screen::Project(Box::new(project)),
            None => Screen::Home(Home::default()),
        };
        let mut app = Self::with_screen(screen, Some(launcher), automation);
        app.interrupted = interrupted;
        if let Screen::Project(project) = &app.screen
            && let Some(root) = project.root()
        {
            app.recent.add(root);
        }
        app
    }

    fn with_screen(screen: Screen, launcher: Option<Launcher>, automation: Automation) -> Self {
        Self {
            screen,
            launcher,
            recent: Recent::load(),
            automation,
            interrupted: None,
            started: Instant::now(),
            screenshot_requested: false,
            title: String::new(),
            may_close: false,
        }
    }

    /// `exit_after` and `screenshot`, used by tests.
    fn automation(&mut self, ctx: &egui::Context) {
        let elapsed = self.started.elapsed();
        if let Some(path) = &self.automation.screenshot {
            let delay = self
                .automation
                .exit_after
                .unwrap_or(DEFAULT_SCREENSHOT_DELAY);
            if elapsed >= delay && !self.screenshot_requested {
                self.screenshot_requested = true;
                let path = path.clone();
                let window = ctx.clone();
                ctx.request_screenshot(move |image| {
                    if let Err(err) = save_png(&path, &image) {
                        eprintln!("cannot save the screenshot {}: {err}", path.display());
                    }
                    window.send_viewport_cmd(egui::ViewportCommand::Close);
                    window.request_repaint();
                });
                self.may_close = true;
            }
        } else if self
            .automation
            .exit_after
            .is_some_and(|limit| elapsed >= limit)
        {
            self.may_close = true;
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        }
        if self.automation.exit_after.is_some() || self.automation.screenshot.is_some() {
            ctx.request_repaint_after(Duration::from_millis(100));
        }
    }

    /// Shows the name of the project in the title bar.
    fn set_title(&mut self, ctx: &egui::Context) {
        let title = match &self.screen {
            Screen::Home(_) => "Kodora".to_owned(),
            Screen::Project(project) => format!("Kodora — {}", project.name()),
        };
        if title != self.title {
            ctx.send_viewport_cmd(egui::ViewportCommand::Title(title.clone()));
            self.title = title;
        }
    }
}

impl eframe::App for KodoraApp {
    /// A screenshot must not depend on where the mouse pointer happens to
    /// be: on Windows a new window can open under it, and a tooltip would
    /// then cover part of the picture. Screenshots ignore the pointer.
    fn raw_input_hook(&mut self, _ctx: &egui::Context, raw_input: &mut egui::RawInput) {
        if self.automation.screenshot.is_some() {
            raw_input.events.retain(|event| !is_pointer(event));
        }
    }

    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        self.automation(&ctx);
        if self
            .interrupted
            .as_ref()
            .is_some_and(|interrupted| interrupted())
        {
            self.may_close = true;
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        }
        // Closing the window with unsaved changes: ask first.
        if ctx.input(|input| input.viewport().close_requested())
            && !self.may_close
            && let Screen::Project(project) = &mut self.screen
            && project.ask_before_closing()
        {
            ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
        }
        self.set_title(&ctx);
        match &mut self.screen {
            Screen::Home(home) => {
                if let Some(HomeAction::Open(root)) = home.show(ui, &mut self.recent)
                    && let Some(launcher) = &self.launcher
                {
                    self.recent.add(&root);
                    let project = ProjectScreen::owned(root, launcher.clone());
                    self.screen = Screen::Project(Box::new(project));
                }
            }
            Screen::Project(project) => match project.show(ui) {
                Some(ProjectAction::Home) => {
                    project.shut_down();
                    self.screen = Screen::Home(Home::default());
                }
                Some(ProjectAction::Close) => {
                    self.may_close = true;
                    ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                }
                None => {}
            },
        }
        ctx.request_repaint_after(REFRESH);
    }

    /// The window closes: the robot the app runs stops with it.
    fn on_exit(&mut self) {
        if let Screen::Project(project) = &mut self.screen {
            project.shut_down();
        }
    }
}

/// Events of the mouse, the touchpad and the touch screen.
fn is_pointer(event: &egui::Event) -> bool {
    matches!(
        event,
        egui::Event::PointerMoved(_)
            | egui::Event::MouseMoved(_)
            | egui::Event::PointerButton { .. }
            | egui::Event::PointerGone
            | egui::Event::MouseWheel { .. }
            | egui::Event::Zoom(_)
            | egui::Event::Rotate(_)
            | egui::Event::Touch { .. }
    )
}

fn save_png(path: &Path, image: &Arc<ColorImage>) -> Result<(), String> {
    let file = std::fs::File::create(path).map_err(|err| err.to_string())?;
    let [width, height] = image.resolution();
    let mut encoder = png::Encoder::new(std::io::BufWriter::new(file), width as u32, height as u32);
    encoder.set_color(png::ColorType::Rgba);
    encoder.set_depth(png::BitDepth::Eight);
    let mut writer = encoder.write_header().map_err(|err| err.to_string())?;
    let bytes: Vec<u8> = image
        .pixels()
        .iter()
        .flat_map(|pixel| pixel.to_array())
        .collect();
    writer
        .write_image_data(&bytes)
        .map_err(|err| err.to_string())?;
    writer.finish().map_err(|err| err.to_string())
}

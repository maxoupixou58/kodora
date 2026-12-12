//! The window of a project: a bar with ▶ Start, ■ Stop and ↻ Restart, a
//! banner when files changed since the robot started, and the tabs. Files
//! edited in the Code tab are saved when the robot starts or restarts; the
//! window asks before unsaved changes are lost.
//!
//! Two cases:
//! - **The app runs the robot** ([`ProjectScreen::owned`]): it starts
//!   `kd run` itself (see [`crate::runner`]), and the robot can be stopped
//!   and started again while the window stays open.
//! - **`kd run` runs the robot** ([`ProjectScreen::attached`], the window
//!   it opens, or `kd view`): the window asks it to restart or to stop;
//!   stopping ends `kd run`, and its window with it.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::thread;
use std::time::{Duration, Instant, SystemTime};

use eframe::egui::{self, RichText};
use kodora_core::Node;
use kodora_core::lifecycle::{RESTART_REQUEST, RequestAnswer, STOP_REQUEST};
use kodora_project::config::Robot;
use kodora_project::python::installed_python;
use kodora_sim::{RobotTopics, SimConfig, SimInfo};

use crate::Tab;
use crate::link::Link;
use crate::logs_tab::LogSource;
use crate::runner::{Launcher, Output, Runner};
use crate::style::{ERROR, GOOD, MUTED, WARNING};
use crate::view::{RobotView, Shown};

/// How long `kd run` gets to answer a request.
const ANSWER_TIME: Duration = Duration::from_secs(5);
/// How long `kd run` gets to stop once asked (its nodes get 3 s).
const STOP_TIME: Duration = Duration::from_secs(8);

/// What the project window asks of the app.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProjectAction {
    /// Back to the home screen.
    Home,
    /// Close the window: the user answered about unsaved changes.
    Close,
}

pub struct ProjectScreen {
    /// The project folder; `None` for a robot of the network.
    root: Option<PathBuf>,
    name: String,
    mode: Mode,
    view: RobotView,
    /// Files changed since the robot started.
    files: Option<FileWatch>,
    /// The world of robot.yaml, shown while the robot does not run.
    world: Option<Arc<SimInfo>>,
    /// A request to `kd run`, waiting for its answer.
    request: Option<Pending>,
    /// The latest problem, shown in the bar.
    problem: Option<String>,
    /// Leaving, once the user says what becomes of unsaved changes.
    leaving: Option<Leaving>,
}

/// What waits for the user to say what becomes of unsaved changes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Leaving {
    /// Back to the home screen, or the window closes.
    App(ProjectAction),
    /// The robot stops, and with it `kd run` and its window.
    StopRobot,
}

enum Mode {
    /// `kd run` was started elsewhere: the window only talks to it.
    /// (Boxed, like `run` below, so that both cases take little room.)
    Attached { link: Box<Link> },
    /// The app starts and stops `kd run`.
    Owned {
        launcher: Launcher,
        output: Arc<Output>,
        /// Boxed: a running `kd run` takes much more room than the rest (a
        /// `Box` keeps it elsewhere in memory, behind a pointer).
        run: Option<Box<Running>>,
    },
}

/// A `kd run` started by the app.
struct Running {
    runner: Runner,
    link: Option<Link>,
    /// When it was asked to stop.
    stopping_since: Option<Instant>,
}

/// What the bar says.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    Stopped,
    /// `kd run` prepares the Python environment, then starts the router.
    Starting,
    Running,
    Restarting,
    Stopping,
}

impl ProjectScreen {
    /// The window of a robot run by `kd run` (started from a terminal).
    pub fn attached(link: Link, name: String, root: Option<PathBuf>) -> Self {
        let files = root.as_deref().map(FileWatch::new);
        let mut view = RobotView::default();
        view.set_project(root.clone(), installed_python());
        // `kd run` runs robot.yaml as it is now.
        view.robot_started();
        Self {
            root,
            name,
            mode: Mode::Attached {
                link: Box::new(link),
            },
            view,
            files,
            world: None,
            request: None,
            problem: None,
            leaving: None,
        }
    }

    /// The project in `root`, whose robot the app runs.
    pub fn owned(root: PathBuf, launcher: Launcher) -> Self {
        let mut view = RobotView::default();
        view.set_project(Some(root.clone()), Some(launcher.python.clone()));
        let mut screen = Self {
            name: project_name(&root),
            root: Some(root),
            mode: Mode::Owned {
                launcher,
                output: Arc::new(Output::default()),
                run: None,
            },
            view,
            files: None,
            world: None,
            request: None,
            problem: None,
            leaving: None,
        };
        screen.read_robot_yaml();
        screen
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    pub fn root(&self) -> Option<&Path> {
        self.root.as_deref()
    }

    /// The tabs, to choose one or open a node's panel (tests).
    pub fn view_mut(&mut self) -> &mut RobotView {
        &mut self.view
    }

    /// Reads robot.yaml for the name and the world. A broken robot.yaml is
    /// reported by `kd run` when the robot starts.
    fn read_robot_yaml(&mut self) {
        let Some(root) = &self.root else {
            return;
        };
        if let Ok(robot) = Robot::load_from_dir(root) {
            self.name = robot.name;
            // The robot as the simulator will show it: its parts, or a disc.
            let parts = robot.parts;
            self.world = robot.simulator.map(|simulator| {
                let config = match &parts {
                    Some(parts) => parts.sim_config(simulator.noise),
                    None => SimConfig::default(),
                };
                Arc::new(SimInfo::new(
                    simulator.world,
                    &config,
                    parts.as_ref().map(|parts| parts.look()),
                    parts
                        .as_ref()
                        .map_or_else(RobotTopics::default, |parts| parts.topics()),
                ))
            });
        }
    }

    fn state(&self) -> State {
        let requested = self.request.as_ref().map(|request| request.kind);
        match &self.mode {
            Mode::Attached { .. } => match requested {
                Some(Request::Stop) => State::Stopping,
                Some(Request::Restart) => State::Restarting,
                None => State::Running,
            },
            Mode::Owned { run: None, .. } => State::Stopped,
            Mode::Owned { run: Some(run), .. } => {
                if run.stopping_since.is_some() {
                    State::Stopping
                } else if run.link.is_none() {
                    State::Starting
                } else if requested == Some(Request::Restart) {
                    State::Restarting
                } else {
                    State::Running
                }
            }
        }
    }

    /// The connection to the running robot.
    fn link(&self) -> Option<&Link> {
        match &self.mode {
            Mode::Attached { link } => Some(&**link),
            Mode::Owned { run, .. } => run.as_ref().and_then(|run| run.link.as_ref()),
        }
    }

    /// Starts the robot (the app runs it).
    pub fn start(&mut self) {
        let Some(root) = self.root.clone() else {
            return;
        };
        let Mode::Owned {
            launcher,
            output,
            run,
        } = &mut self.mode
        else {
            return;
        };
        if run.is_some() {
            return;
        }
        self.problem = None;
        // The robot runs the code as the Code tab shows it.
        if let Err(err) = self.view.code_mut().save_all() {
            self.problem = Some(err);
            return;
        }
        match Runner::start(launcher, &root, output) {
            Ok(runner) => {
                *run = Some(Box::new(Running {
                    runner,
                    link: None,
                    stopping_since: None,
                }));
                self.files = Some(FileWatch::new(&root));
                self.view.robot_started();
            }
            Err(err) => {
                self.problem = Some(format!(
                    "cannot start `kd run` with {}: {err}",
                    launcher.python.display()
                ));
            }
        }
        self.read_robot_yaml();
    }

    /// Stops the robot.
    pub fn stop(&mut self) {
        let node = self.link().map(|link| Arc::clone(link.node()));
        match &mut self.mode {
            Mode::Attached { .. } => {
                if let Some(node) = node {
                    self.request = Some(Pending::send(node, Request::Stop));
                }
            }
            Mode::Owned { run: Some(run), .. } if run.stopping_since.is_none() => {
                run.stopping_since = Some(Instant::now());
                match node {
                    // Its nodes end properly.
                    Some(node) => self.request = Some(Pending::send(node, Request::Stop)),
                    // Still preparing: nothing to stop properly yet.
                    None => run.runner.kill(),
                }
            }
            Mode::Owned { .. } => {}
        }
    }

    /// Restarts the robot: robot.yaml and the nodes are read again.
    pub fn restart(&mut self) {
        if let Some(node) = self.link().map(|link| Arc::clone(link.node())) {
            self.problem = None;
            if let Err(err) = self.view.code_mut().save_all() {
                self.problem = Some(err);
                return;
            }
            self.request = Some(Pending::send(node, Request::Restart));
        }
    }

    /// Whether the window must wait before closing: the user is asked what
    /// becomes of unsaved changes, then [`ProjectAction::Close`] comes.
    pub fn ask_before_closing(&mut self) -> bool {
        self.leave(Leaving::App(ProjectAction::Close)).is_none()
    }

    /// ■ Stop. In the window of `kd run`, stopping closes the window: the
    /// user is asked about unsaved changes first.
    fn ask_then_stop(&mut self) {
        let closes_window = matches!(self.mode, Mode::Attached { .. });
        if !closes_window || self.leave(Leaving::StopRobot).is_some() {
            self.stop();
        }
    }

    /// Leaves now if nothing is unsaved; else asks first.
    fn leave(&mut self, action: Leaving) -> Option<Leaving> {
        if self.view.code_mut().unsaved().is_empty() {
            Some(action)
        } else {
            self.leaving = Some(action);
            None
        }
    }

    /// Asks what becomes of unsaved changes before leaving.
    fn ask_about_unsaved(&mut self, ctx: &egui::Context) -> Option<Leaving> {
        let leaving = self.leaving?;
        let unsaved = self.view.code_mut().unsaved();
        let mut answer = None;
        let modal = egui::Modal::new(egui::Id::unique("kodora_unsaved_changes")).show(ctx, |ui| {
            ui.set_max_width(420.0);
            ui.heading("Save your changes?");
            ui.add_space(6.0);
            ui.label("These files have changes that are not saved:");
            for file in &unsaved {
                ui.label(RichText::new(format!("  {file}")).monospace());
            }
            ui.add_space(10.0);
            ui.horizontal(|ui| {
                if ui.button("Save").clicked() {
                    answer = Some(Answer::Save);
                }
                if ui.button("Don't save").clicked() {
                    answer = Some(Answer::Discard);
                }
                if ui.button("Cancel").clicked() {
                    answer = Some(Answer::Cancel);
                }
            });
        });
        if answer.is_none() && modal.should_close() {
            answer = Some(Answer::Cancel);
        }
        match answer? {
            Answer::Save => {
                self.leaving = None;
                match self.view.code_mut().save_all() {
                    Ok(()) => Some(leaving),
                    Err(err) => {
                        self.problem = Some(err);
                        None
                    }
                }
            }
            Answer::Discard => {
                self.leaving = None;
                Some(leaving)
            }
            Answer::Cancel => {
                self.leaving = None;
                None
            }
        }
    }

    /// Stops the robot the app runs, and waits for it (the window closes).
    pub fn shut_down(&mut self) {
        let node = self.link().map(|link| Arc::clone(link.node()));
        if let Mode::Owned { run: Some(run), .. } = &mut self.mode {
            if let Some(node) = node {
                let _ = node.fetch(STOP_REQUEST, Duration::from_secs(1));
            }
            run.runner.wait_or_kill(STOP_TIME);
        }
    }

    /// Follows `kd run` and the answers to the requests; call it once per
    /// frame.
    fn update(&mut self, ctx: &egui::Context) {
        if let Some(request) = &self.request
            && let Some(answer) = request.answer()
        {
            let kind = request.kind;
            self.request = None;
            match answer {
                Ok(()) if kind == Request::Restart => {
                    // Files changed before the restart are now applied.
                    if let Some(root) = &self.root {
                        self.files = Some(FileWatch::new(root));
                    }
                    self.view.robot_started();
                    self.read_robot_yaml();
                }
                Ok(()) => {}
                Err(problem) => self.problem = Some(problem),
            }
        }
        let root = self.root.clone();
        let Mode::Owned { run, output, .. } = &mut self.mode else {
            return;
        };
        let Some(running) = run else {
            return;
        };
        if running.link.is_none()
            && let Some(root) = &root
            && let Some(endpoint) = running.runner.endpoint(root)
            && let Ok(mut link) = Link::connect(&endpoint)
            && link.start(ctx.clone()).is_ok()
        {
            running.link = Some(link);
        }
        if running
            .stopping_since
            .is_some_and(|since| since.elapsed() >= STOP_TIME)
        {
            running.runner.kill();
        }
        if let Some(status) = running.runner.poll() {
            let asked = running.stopping_since.is_some();
            *run = None;
            self.request = None;
            if !asked && !status.success() {
                self.problem = Some(
                    output
                        .last_error()
                        .unwrap_or_else(|| "the robot stopped with an error".to_owned()),
                );
                // The details are there.
                self.view.choose(Tab::Logs);
            }
        }
    }

    pub fn show(&mut self, ui: &mut egui::Ui) -> Option<ProjectAction> {
        let ctx = ui.ctx().clone();
        self.update(&ctx);
        let state = self.state();
        let mut action = None;
        egui::Panel::top("project_bar").show(ui, |ui| {
            ui.horizontal(|ui| action = self.bar(ui, state));
        });
        if let Some(asked) = action {
            action = match self.leave(Leaving::App(asked)) {
                Some(Leaving::App(action)) => Some(action),
                _ => None,
            };
        }
        match self.ask_about_unsaved(&ctx) {
            Some(Leaving::App(answered)) => action = Some(answered),
            Some(Leaving::StopRobot) => self.stop(),
            None => {}
        }
        let changed =
            state == State::Running && self.files.as_mut().is_some_and(FileWatch::changed);
        if changed {
            egui::Panel::top("changed").show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.colored_label(
                        WARNING,
                        "Files changed since the robot started: restart it to apply them.",
                    );
                    if ui.button("↻ Restart").clicked() {
                        self.restart();
                    }
                });
            });
        }
        // Two fields of `self` borrowed at once: Rust allows it, since they
        // are distinct.
        let (link, logs): (Option<&mut Link>, Option<&dyn LogSource>) = match &mut self.mode {
            // The window of `kd run` reads what `kd run` publishes.
            Mode::Attached { link } => (Some(&mut **link), None),
            Mode::Owned { run, output, .. } => (
                run.as_mut().and_then(|run| run.link.as_mut()),
                Some(&**output),
            ),
        };
        let world = self.world.clone();
        self.view.show(ui, Shown { link, world, logs });
        if let Some(files) = &mut self.files {
            for (before, after) in self.view.take_live_saves() {
                files.accept(before, after);
            }
        }
        action
    }

    /// The bar: the project, the buttons, and what happens.
    fn bar(&mut self, ui: &mut egui::Ui, state: State) -> Option<ProjectAction> {
        let mut action = None;
        let owned = matches!(self.mode, Mode::Owned { .. });
        if owned && ui.button("◀ Projects").clicked() {
            action = Some(ProjectAction::Home);
        }
        ui.label(RichText::new(&self.name).strong().size(16.0));
        ui.separator();
        if owned {
            let start = ui.add_enabled(state == State::Stopped, egui::Button::new("▶ Start"));
            if start.clicked() {
                self.start();
            }
        }
        let busy = matches!(state, State::Stopping | State::Restarting);
        let can_stop = !busy && state != State::Stopped;
        let stop = ui
            .add_enabled(can_stop, egui::Button::new("■ Stop"))
            .on_hover_text(if owned {
                "stop the robot"
            } else {
                "stop the robot: `kd run` ends, and this window closes"
            });
        if stop.clicked() {
            self.ask_then_stop();
        }
        // Stopped, the robot starts with ▶ Start.
        let can_restart = state == State::Running;
        let restart = ui
            .add_enabled(can_restart, egui::Button::new("↻ Restart"))
            .on_hover_text("read robot.yaml again and start the nodes again");
        if restart.clicked() {
            self.restart();
        }
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let (text, color) = match state {
                State::Stopped => ("stopped", MUTED),
                State::Starting => ("preparing the Python environment…", WARNING),
                State::Running => ("running", GOOD),
                State::Restarting => ("restarting…", WARNING),
                State::Stopping => ("stopping…", WARNING),
            };
            ui.colored_label(color, text);
            if matches!(state, State::Starting | State::Restarting | State::Stopping) {
                ui.spinner();
            }
            if let Some(problem) = &self.problem {
                let first_line = problem.lines().next().unwrap_or_default();
                ui.colored_label(ERROR, first_line).on_hover_text(problem);
            }
        });
        action
    }
}

/// What the user answers about unsaved changes.
enum Answer {
    Save,
    Discard,
    Cancel,
}

/// The name of a project before robot.yaml is read: its folder.
fn project_name(root: &Path) -> String {
    root.file_name()
        .map(|name| name.to_string_lossy().into_owned())
        .unwrap_or_else(|| "robot".to_owned())
}

/// A request to `kd run`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Request {
    Stop,
    Restart,
}

/// A request sent in the background (the window keeps drawing), and its
/// answer once it comes: `Err` says why it was refused.
struct Pending {
    kind: Request,
    answer: Receiver<Result<(), String>>,
}

impl Pending {
    fn send(node: Arc<Node>, kind: Request) -> Self {
        let (sender, answer) = mpsc::channel();
        let name = match kind {
            Request::Stop => STOP_REQUEST,
            Request::Restart => RESTART_REQUEST,
        };
        thread::spawn(move || {
            let reply = node.fetch(name, ANSWER_TIME).ok().flatten();
            let result = match reply.and_then(|bytes| RequestAnswer::from_json(&bytes)) {
                Some(RequestAnswer { error: None }) => Ok(()),
                Some(RequestAnswer { error: Some(error) }) => Err(error),
                None => Err("the robot did not answer: it may be stopping already".to_owned()),
            };
            // The window may have closed meanwhile.
            let _ = sender.send(result);
        });
        Self { kind, answer }
    }

    /// The answer, once it has come.
    fn answer(&self) -> Option<Result<(), String>> {
        match self.answer.try_recv() {
            Ok(answer) => Some(answer),
            Err(TryRecvError::Empty) => None,
            Err(TryRecvError::Disconnected) => Some(Err("no answer".to_owned())),
        }
    }
}

/// Notices that the files of a project changed: the code of its nodes,
/// robot.yaml, the worlds.
pub struct FileWatch {
    root: PathBuf,
    seen: Snapshot,
    checked_at: Instant,
    changed: bool,
}

/// When a file was last modified, and its size.
pub(crate) type FileState = (Option<SystemTime>, u64);

/// The state of each file of a project.
pub(crate) type Snapshot = BTreeMap<PathBuf, FileState>;

/// Only these files change what the robot does.
const WATCHED: [&str; 5] = ["py", "yaml", "yml", "png", "toml"];
/// The files are looked at this often.
const CHECK_EVERY: Duration = Duration::from_secs(1);
/// Enough for any project; a folder with more files is not looked at
/// further.
const MAX_FILES: usize = 2000;

impl FileWatch {
    /// Remembers the files of `root` as they are now.
    pub fn new(root: &Path) -> Self {
        Self {
            root: root.to_path_buf(),
            seen: snapshot(root),
            checked_at: Instant::now(),
            changed: false,
        }
    }

    /// robot.yaml was saved with values the running robot already has
    /// (see [`crate::graph_edit::ProjectGraph::apply_live`]): it is not a
    /// change to apply by restarting, unless the file had other changes
    /// before.
    pub fn accept(&mut self, before: Option<FileState>, after: Option<FileState>) {
        let path = self.root.join(kodora_project::config::FILE_NAME);
        if self.changed || self.seen.get(&path).copied() != before {
            return;
        }
        match after {
            Some(state) => self.seen.insert(path, state),
            None => self.seen.remove(&path),
        };
    }

    /// Whether a file changed, appeared or disappeared since [`Self::new`].
    pub fn changed(&mut self) -> bool {
        if !self.changed && self.checked_at.elapsed() >= CHECK_EVERY {
            self.changed = snapshot(&self.root) != self.seen;
            self.checked_at = Instant::now();
        }
        self.changed
    }
}

/// The state of the file at `path`, if it exists.
pub(crate) fn file_state(path: &Path) -> Option<FileState> {
    let metadata = std::fs::metadata(path).ok()?;
    Some((metadata.modified().ok(), metadata.len()))
}

pub(crate) fn snapshot(root: &Path) -> Snapshot {
    let mut files = Snapshot::new();
    let mut folders = vec![(root.to_path_buf(), 0)];
    while let Some((folder, depth)) = folders.pop() {
        let Ok(entries) = std::fs::read_dir(&folder) else {
            continue;
        };
        for entry in entries.flatten() {
            if files.len() >= MAX_FILES {
                return files;
            }
            let path = entry.path();
            let name = entry.file_name();
            let name = name.to_string_lossy();
            let Ok(kind) = entry.file_type() else {
                continue;
            };
            // Not the environment (.venv), the run file (.kodora), git,
            // nor Python's caches.
            if kind.is_dir() {
                if depth < 6 && !name.starts_with('.') && name != "__pycache__" {
                    folders.push((path, depth + 1));
                }
            } else if path
                .extension()
                .is_some_and(|extension| WATCHED.iter().any(|watched| extension == *watched))
            {
                let metadata = entry.metadata().ok();
                let modified = metadata.as_ref().and_then(|data| data.modified().ok());
                let size = metadata.map_or(0, |data| data.len());
                files.insert(path, (modified, size));
            }
        }
    }
    files
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn changes_to_the_project_are_noticed() {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path();
        std::fs::create_dir_all(root.join("nodes")).unwrap();
        std::fs::write(root.join("robot.yaml"), "nodes: {}\n").unwrap();
        std::fs::write(root.join("nodes/avoid.py"), "pass\n").unwrap();
        // Not watched: the environment, caches, other files.
        std::fs::create_dir_all(root.join(".venv")).unwrap();
        std::fs::create_dir_all(root.join("nodes/__pycache__")).unwrap();

        let mut watch = FileWatch::new(root);
        watch.checked_at -= CHECK_EVERY;
        std::fs::write(root.join(".venv/site.py"), "x\n").unwrap();
        std::fs::write(root.join("nodes/__pycache__/avoid.pyc"), "x\n").unwrap();
        std::fs::write(root.join("notes.txt"), "x\n").unwrap();
        assert!(!watch.changed());

        watch.checked_at -= CHECK_EVERY;
        std::fs::write(root.join("nodes/avoid.py"), "print('changed')\n").unwrap();
        assert!(watch.changed());

        let mut fresh = FileWatch::new(root);
        fresh.checked_at -= CHECK_EVERY;
        std::fs::write(root.join("nodes/new.py"), "pass\n").unwrap();
        assert!(fresh.changed());
    }

    #[test]
    fn values_the_robot_already_has_are_not_changes() {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path();
        let yaml = root.join("robot.yaml");
        std::fs::write(&yaml, "nodes: {}\n").unwrap();
        let mut watch = FileWatch::new(root);

        // A parameter set in the running robot, then saved.
        let before = file_state(&yaml);
        std::fs::write(&yaml, "nodes: { a: {} }\n").unwrap();
        watch.accept(before, file_state(&yaml));
        watch.checked_at -= CHECK_EVERY;
        assert!(!watch.changed());

        // robot.yaml changed elsewhere first: restarting is still needed.
        std::fs::write(&yaml, "nodes: { b: {} }  # by hand\n").unwrap();
        let before = file_state(&yaml);
        std::fs::write(&yaml, "nodes: { b: {}, c: {} }\n").unwrap();
        watch.accept(before, file_state(&yaml));
        watch.checked_at -= CHECK_EVERY;
        assert!(watch.changed());
    }

    #[test]
    fn a_project_is_named_after_its_folder_until_robot_yaml_is_read() {
        assert_eq!(project_name(Path::new("/home/ada/rover")), "rover");
    }
}

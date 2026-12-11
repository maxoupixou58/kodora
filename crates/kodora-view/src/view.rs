//! The tabs of a robot (Robot, Graph, Code, Topics, Logs) and driving with
//! the keyboard. The same tabs serve the window of `kd run` and the app.

use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};

use eframe::egui::{self, Key};
use kodora_core::msgs::Twist;
use kodora_sim::SimInfo;

use crate::Tab;
use crate::code_tab::CodeTab;
use crate::graph_tab::{GraphAction, GraphTab, System};
use crate::link::{Latest, Link};
use crate::logs_tab::{LogSource, LogsTab};
use crate::robot::RobotTab;
use crate::style::{MUTED, WARNING};
use crate::teleop::Keys;
use crate::topics_tab::TopicsTab;

/// Keyboard commands are sent this often while a key is held.
const SEND_EVERY: Duration = Duration::from_millis(50);

/// What the tabs show.
pub struct Shown<'a> {
    /// The connection to the robot, while it runs.
    pub link: Option<&'a mut Link>,
    /// The world of robot.yaml, shown while the robot does not run.
    pub world: Option<Arc<SimInfo>>,
    /// Where the Logs tab reads; `None`: what `kd run` publishes, through
    /// the link.
    pub logs: Option<&'a dyn LogSource>,
}

#[derive(Default)]
pub struct RobotView {
    /// The tab chosen by the user, or with `--tab`.
    chosen: Option<Tab>,
    robot: RobotTab,
    graph: GraphTab,
    code: CodeTab,
    topics: TopicsTab,
    logs: LogsTab,
    /// A driving key was held at the last frame.
    driving: bool,
    last_sent: Option<Instant>,
}

impl RobotView {
    /// Shows `tab` first (`--tab`).
    pub fn choose(&mut self, tab: Tab) {
        self.chosen = Some(tab);
    }

    /// Opens the panel of the node `name` in the graph (`--node`).
    pub fn select_node(&mut self, name: &str) {
        self.graph.select(name);
        self.chosen = self.chosen.or(Some(Tab::Graph));
    }

    /// The Code tab.
    pub fn code_mut(&mut self) -> &mut CodeTab {
        &mut self.code
    }

    /// Opens `path` in the Code tab, at `line` if given, and shows it.
    pub fn open_file(&mut self, path: &Path, line: Option<usize>) {
        self.code.open(path, line);
        self.chosen = Some(Tab::Code);
    }

    /// The tab shown: the one chosen, else the robot when there is a
    /// simulated world, else the graph.
    fn tab(&self, simulated: bool) -> Tab {
        match self.chosen {
            Some(Tab::Robot) if !simulated => Tab::Graph,
            Some(Tab::Code) if !self.code.available() => Tab::Graph,
            Some(tab) => tab,
            None if simulated => Tab::Robot,
            None => Tab::Graph,
        }
    }

    pub fn show(&mut self, ui: &mut egui::Ui, shown: Shown<'_>) {
        let ctx = ui.ctx().clone();
        let Shown { link, world, logs } = shown;
        let mut link = link;
        if let Some(link) = link.as_deref_mut() {
            link.refresh();
        }
        // The live world when the simulator runs, else the one of
        // robot.yaml.
        let live = link.as_deref().and_then(Link::sim);
        let sim = live.clone().or(world);
        let tab = self.tab(sim.is_some());
        // The keys drive the robot only when it is shown, and not while
        // text is typed (a search field, a parameter).
        match link.as_deref() {
            Some(link) if tab == Tab::Robot && !ctx.egui_wants_keyboard_input() => {
                self.drive_with_keyboard(&ctx, link);
            }
            Some(link) => self.stop_driving(link),
            None => self.driving = false,
        }
        let (nodes, summaries, warnings) = match link.as_deref_mut() {
            Some(link) => {
                let nodes = link.nodes();
                let summaries = link.topics(&nodes);
                (nodes, summaries, link.warnings().to_vec())
            }
            None => (Vec::new(), Vec::new(), Vec::new()),
        };
        let counts = Counts {
            nodes: nodes.len(),
            topics: summaries.len(),
            warnings: warnings.len(),
        };
        egui::Panel::top("tabs").show(ui, |ui| {
            self.tab_bar(ui, tab, sim.is_some(), link.is_some().then_some(counts));
        });
        let link = link.as_deref();
        let mut opened: Option<(PathBuf, usize)> = None;
        egui::CentralPanel::no_frame().show(ui, |ui| match (tab, &sim, link) {
            (Tab::Code, _, _) => self.code.show(ui),
            (Tab::Robot, Some(sim), _) => {
                let latest = match (link, &live) {
                    (Some(link), Some(_)) => link.latest(),
                    _ => Latest::default(),
                };
                self.robot.show(ui, sim, &latest, link.is_some());
            }
            (Tab::Logs, _, _) => {
                let root = self.code.root().map(Path::to_path_buf);
                let root = root.as_deref();
                opened = match (logs, link) {
                    (Some(logs), _) => self.logs.show(ui, logs, root),
                    (None, Some(link)) => self.logs.show(ui, link.logs(), root),
                    (None, None) => {
                        not_running(ui);
                        None
                    }
                };
            }
            (_, _, None) => not_running(ui),
            (Tab::Robot | Tab::Graph, _, Some(link)) => {
                let system = System {
                    nodes: &nodes,
                    topics: &summaries,
                    watch: link.topic_watch(),
                    warnings: &warnings,
                };
                let action = egui::CentralPanel::default()
                    .show(ui, |ui| self.graph.show(ui, &system, link.node()))
                    .inner;
                if let Some(GraphAction::OpenTopic(topic)) = action {
                    self.topics.selected = Some(topic);
                    self.chosen = Some(Tab::Topics);
                }
            }
            (Tab::Topics, _, Some(link)) => {
                self.topics
                    .show(ui, &summaries, link.topic_watch(), &warnings);
            }
        });
        // A file and line clicked in the Logs.
        if let Some((path, line)) = opened {
            self.open_file(&path, Some(line));
        }
    }

    fn drive_with_keyboard(&mut self, ctx: &egui::Context, link: &Link) {
        let keys = ctx.input(|input| {
            let down = |keys: &[Key]| keys.iter().any(|key| input.key_down(*key));
            Keys {
                forward: down(&[Key::ArrowUp, Key::W, Key::Z]),
                backward: down(&[Key::ArrowDown, Key::S]),
                left: down(&[Key::ArrowLeft, Key::A, Key::Q]),
                right: down(&[Key::ArrowRight, Key::D]),
            }
        });
        match keys.command() {
            Some(command) => {
                if self
                    .last_sent
                    .is_none_or(|sent| sent.elapsed() >= SEND_EVERY)
                {
                    link.drive(command);
                    self.last_sent = Some(Instant::now());
                }
                self.driving = true;
                // Keep sending while the key is held, even without events.
                ctx.request_repaint_after(SEND_EVERY);
            }
            None => self.stop_driving(link),
        }
    }

    /// Key released, or the keys now go elsewhere: stop now, then the nodes
    /// get control back.
    fn stop_driving(&mut self, link: &Link) {
        if self.driving {
            link.drive(Twist::default());
            self.driving = false;
            self.last_sent = None;
        }
    }

    /// The tabs, and what runs (`counts`, while the robot runs).
    fn tab_bar(&mut self, ui: &mut egui::Ui, shown: Tab, simulated: bool, counts: Option<Counts>) {
        ui.horizontal(|ui| {
            let mut chosen = shown;
            for tab in Tab::ALL {
                match tab {
                    Tab::Robot if !simulated => {}
                    Tab::Code if !self.code.available() => {}
                    Tab::Code => {
                        let unsaved = self.code.unsaved();
                        let label = if unsaved.is_empty() {
                            "Code".to_owned()
                        } else {
                            "Code ●".to_owned()
                        };
                        let response = ui.selectable_value(&mut chosen, tab, label);
                        if !unsaved.is_empty() {
                            response.on_hover_text(format!("unsaved: {}", unsaved.join(", ")));
                        }
                    }
                    _ => {
                        ui.selectable_value(&mut chosen, tab, tab.label());
                    }
                }
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let Some(counts) = counts else {
                    return;
                };
                ui.colored_label(
                    MUTED,
                    format!(
                        "{} · {}",
                        plural(counts.nodes, "node"),
                        plural(counts.topics, "topic")
                    ),
                );
                if counts.warnings > 0 {
                    let warnings = format!("⚠ {}", plural(counts.warnings, "warning"));
                    let link = egui::Label::new(egui::RichText::new(warnings).color(WARNING))
                        .sense(egui::Sense::click());
                    if ui
                        .add(link)
                        .on_hover_text("see them in the graph")
                        .clicked()
                    {
                        chosen = Tab::Graph;
                    }
                }
            });
            if chosen != shown {
                self.chosen = Some(chosen);
            }
        });
    }
}

/// The Graph and Topics tabs, while the robot does not run.
fn not_running(ui: &mut egui::Ui) {
    ui.centered_and_justified(|ui| {
        ui.colored_label(
            MUTED,
            "The robot is not running: start it (▶ Start) to see its nodes and topics.",
        );
    });
}

/// What the tab bar counts.
#[derive(Clone, Copy)]
struct Counts {
    nodes: usize,
    topics: usize,
    warnings: usize,
}

/// "1 node", "3 nodes".
fn plural(count: usize, word: &str) -> String {
    if count == 1 {
        format!("1 {word}")
    } else {
        format!("{count} {word}s")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn counts_are_spelled_out() {
        assert_eq!(plural(0, "node"), "0 nodes");
        assert_eq!(plural(1, "topic"), "1 topic");
        assert_eq!(plural(3, "topic"), "3 topics");
    }

    #[test]
    fn the_robot_tab_needs_a_world() {
        let mut view = RobotView::default();
        assert_eq!(view.tab(true), Tab::Robot);
        assert_eq!(view.tab(false), Tab::Graph);
        view.choose(Tab::Robot);
        assert_eq!(view.tab(false), Tab::Graph);
        view.choose(Tab::Logs);
        assert_eq!(view.tab(true), Tab::Logs);
    }

    #[test]
    fn the_code_tab_needs_the_project_folder() {
        let mut view = RobotView::default();
        view.choose(Tab::Code);
        assert_eq!(view.tab(false), Tab::Graph);
        let tmp = tempfile::tempdir().unwrap();
        view.code_mut()
            .set_project(Some(tmp.path().to_path_buf()), None);
        assert_eq!(view.tab(false), Tab::Code);
    }
}

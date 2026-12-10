//! The window: its tabs, driving with the keyboard, and what tests ask
//! for (closing after a while, screenshots).

use std::path::Path;
use std::sync::Arc;
use std::time::{Duration, Instant};

use eframe::egui::{self, ColorImage, Key};
use kodora_core::msgs::Twist;

use crate::graph_tab::{GraphAction, GraphTab, System};
use crate::link::Link;
use crate::logs_tab::LogsTab;
use crate::robot::RobotTab;
use crate::style::{MUTED, WARNING};
use crate::teleop::Keys;
use crate::topics_tab::TopicsTab;
use crate::{Tab, ViewOptions};

/// Keyboard commands are sent this often while a key is held.
const SEND_EVERY: Duration = Duration::from_millis(50);
/// The window redraws at least this often, to show the rates and the new
/// nodes.
const REFRESH: Duration = Duration::from_millis(250);
/// When a screenshot is asked for without `exit_after`.
const DEFAULT_SCREENSHOT_DELAY: Duration = Duration::from_secs(3);

pub struct ViewerApp {
    options: ViewOptions,
    link: Link,
    /// The tab chosen by the user, or with `--tab`.
    chosen: Option<Tab>,
    robot: RobotTab,
    graph: GraphTab,
    topics: TopicsTab,
    logs: LogsTab,
    /// A driving key was held at the last frame.
    driving: bool,
    last_sent: Option<Instant>,
    started: Instant,
    screenshot_requested: bool,
}

impl ViewerApp {
    pub fn new(options: ViewOptions, link: Link) -> Self {
        let mut graph = GraphTab::default();
        let mut chosen = options.tab;
        if let Some(node) = &options.node {
            graph.select(node);
            chosen = chosen.or(Some(Tab::Graph));
        }
        Self {
            chosen,
            options,
            link,
            robot: RobotTab::default(),
            graph,
            topics: TopicsTab::default(),
            logs: LogsTab::default(),
            driving: false,
            last_sent: None,
            started: Instant::now(),
            screenshot_requested: false,
        }
    }

    /// The tab shown: the one chosen, else the robot when a simulator runs,
    /// else the graph.
    fn tab(&self, simulated: bool) -> Tab {
        match self.chosen {
            Some(Tab::Robot) if !simulated => Tab::Graph,
            Some(tab) => tab,
            None if simulated => Tab::Robot,
            None => Tab::Graph,
        }
    }

    fn drive_with_keyboard(&mut self, ctx: &egui::Context) {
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
                    self.link.drive(command);
                    self.last_sent = Some(Instant::now());
                }
                self.driving = true;
                // Keep sending while the key is held, even without events.
                ctx.request_repaint_after(SEND_EVERY);
            }
            None => self.stop_driving(),
        }
    }

    /// Key released, or the keys now go elsewhere: stop now, then the nodes
    /// get control back.
    fn stop_driving(&mut self) {
        if self.driving {
            self.link.drive(Twist::default());
            self.driving = false;
            self.last_sent = None;
        }
    }

    /// `exit_after` and `screenshot`, used by tests.
    fn automation(&mut self, ctx: &egui::Context) {
        let elapsed = self.started.elapsed();
        if let Some(path) = &self.options.screenshot {
            let delay = self.options.exit_after.unwrap_or(DEFAULT_SCREENSHOT_DELAY);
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
            }
        } else if self
            .options
            .exit_after
            .is_some_and(|limit| elapsed >= limit)
        {
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        }
        if self.options.exit_after.is_some() || self.options.screenshot.is_some() {
            ctx.request_repaint_after(Duration::from_millis(100));
        }
    }

    fn tab_bar(&mut self, ui: &mut egui::Ui, shown: Tab, simulated: bool, counts: Counts) {
        ui.horizontal(|ui| {
            let mut chosen = shown;
            for tab in Tab::ALL {
                if tab != Tab::Robot || simulated {
                    ui.selectable_value(&mut chosen, tab, tab.label());
                }
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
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

impl eframe::App for ViewerApp {
    /// A screenshot must not depend on where the mouse pointer happens to
    /// be: on Windows a new window can open under it, and a tooltip would
    /// then cover part of the picture. Screenshots ignore the pointer.
    fn raw_input_hook(&mut self, _ctx: &egui::Context, raw_input: &mut egui::RawInput) {
        if self.options.screenshot.is_some() {
            raw_input.events.retain(|event| !is_pointer(event));
        }
    }

    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        self.automation(&ctx);
        let sim = self.link.sim();
        let tab = self.tab(sim.is_some());
        // The keys drive the robot only when it is shown, and not while
        // text is typed (a search field, a parameter).
        if tab == Tab::Robot && !ctx.egui_wants_keyboard_input() {
            self.drive_with_keyboard(&ctx);
        } else {
            self.stop_driving();
        }
        let nodes = self.link.nodes();
        let summaries = self.link.topics(&nodes);
        let warnings = self.link.warnings().to_vec();

        let counts = Counts {
            nodes: nodes.len(),
            topics: summaries.len(),
            warnings: warnings.len(),
        };
        egui::Panel::top("tabs").show(ui, |ui| {
            self.tab_bar(ui, tab, sim.is_some(), counts);
        });
        egui::CentralPanel::no_frame().show(ui, |ui| match (tab, &sim) {
            (Tab::Robot, Some(sim)) => self.robot.show(ui, sim, &self.link.latest()),
            (Tab::Robot, None) | (Tab::Graph, _) => {
                let system = System {
                    nodes: &nodes,
                    topics: &summaries,
                    watch: self.link.topic_watch(),
                    warnings: &warnings,
                };
                let node = self.link.node();
                let action = egui::CentralPanel::default()
                    .show(ui, |ui| self.graph.show(ui, &system, node))
                    .inner;
                if let Some(GraphAction::OpenTopic(topic)) = action {
                    self.topics.selected = Some(topic);
                    self.chosen = Some(Tab::Topics);
                }
            }
            (Tab::Topics, _) => {
                let watch = self.link.topic_watch();
                self.topics.show(ui, &summaries, watch, &warnings);
            }
            (Tab::Logs, _) => self.logs.show(ui, self.link.logs()),
        });
        ctx.request_repaint_after(REFRESH);
    }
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn counts_are_spelled_out() {
        assert_eq!(plural(0, "node"), "0 nodes");
        assert_eq!(plural(1, "topic"), "1 topic");
        assert_eq!(plural(3, "topic"), "3 topics");
    }
}

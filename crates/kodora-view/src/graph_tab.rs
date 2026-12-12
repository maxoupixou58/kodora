//! The Graph tab: the nodes, and the topics they publish and listen to.
//! Problems found by the diagnosis are listed above the graph, and their
//! topics and nodes are outlined. Clicking a node opens its panel.
//!
//! In a project, the graph can be changed (see [`crate::graph_edit`]):
//! "+ Node" adds a ready-made node or a new Python node, and dragging the
//! ● of a box to another box draws a wire (a node publishes on a topic, or
//! listens to it). The changes go to robot.yaml, and apply when the robot
//! starts or restarts; until then, the graph shows robot.yaml.

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::path::PathBuf;
use std::sync::Arc;

use eframe::egui::{
    self, Align2, Color32, CornerRadius, FontId, Galley, Painter, Pos2, Rect, RichText, Sense,
    Shape, Stroke, StrokeKind, Vec2, epaint::CubicBezierShape, pos2, vec2,
};
use kodora_core::Node;
use kodora_core::diagnose::Warning;
use kodora_core::graph::{NodeInfo, TopicSummary};
use kodora_project::catalog;
use kodora_project::config::FILE_NAME;
use kodora_project::edit::Change;

use crate::graph_edit::{self, ProjectGraph, Wire};
use crate::layout::{self, Item, Layout};
use crate::panel::{NodePanel, PanelAction};
use crate::style::{ERROR, GOOD, MUTED, WARNING};
use crate::watch::TopicWatch;

const NODE_FILL: Color32 = Color32::from_rgb(44, 66, 102);
const NODE_STROKE: Color32 = Color32::from_rgb(92, 136, 200);
const TOPIC_FILL: Color32 = Color32::from_rgb(42, 45, 52);
const TOPIC_STROKE: Color32 = Color32::from_rgb(100, 106, 118);
const ARROW: Color32 = Color32::from_rgb(120, 126, 138);
const SELECTED: Color32 = Color32::from_rgb(255, 255, 255);
const WIRE: Color32 = Color32::from_rgb(120, 200, 140);
/// Radius of the ● that starts a wire.
const HANDLE: f32 = 5.0;

/// Width of a column of the graph, in points.
const COLUMN_WIDTH: (f32, f32) = (130.0, 240.0);
/// Height of a row, in points.
const ROW_HEIGHT: (f32, f32) = (48.0, 72.0);
const PADDING: Vec2 = vec2(10.0, 5.0);

/// What the user asked for by clicking in the graph.
#[derive(Debug, Clone, PartialEq)]
pub enum GraphAction {
    /// Show the messages of this topic.
    OpenTopic(String),
    /// Open this file in the Code tab.
    OpenFile(PathBuf),
}

/// What the user did in the boxes.
enum Clicked {
    Topic(String),
    /// A wire from a box to another.
    Wire(Item, Item),
}

/// What the graph shows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Showing {
    /// The nodes that run.
    Running,
    /// robot.yaml: the robot does not run.
    Stopped,
    /// robot.yaml, which changed since the robot started.
    Changed,
}

#[derive(Default)]
pub struct GraphTab {
    shape: layout::Shape,
    layout: Layout,
    /// How far the user dragged each box from its place.
    moved: HashMap<Item, Vec2>,
    /// How far the user dragged the whole graph.
    panned: Vec2,
    /// The node whose panel is open.
    selected: Option<String>,
    panel: NodePanel,
    /// The box a wire is being drawn from.
    wiring: Option<Item>,
    /// Several topics fit the wire just drawn: the user chooses one.
    choosing: Option<Vec<(Change, String)>>,
    /// The library of nodes ("+ Node") is open.
    library: bool,
    /// The name typed for a new Python node.
    new_name: String,
    /// Where each box was drawn, at the last frame.
    rects: BTreeMap<Item, Rect>,
}

/// What the graph shows of the system.
pub struct System<'a> {
    pub nodes: &'a [NodeInfo],
    pub topics: &'a [TopicSummary],
    /// The message rates, while the robot runs.
    pub watch: Option<&'a TopicWatch>,
    pub warnings: &'a [Warning],
    pub showing: Showing,
}

/// A box, ready to be drawn.
struct Drawn {
    rect: Rect,
    title: Arc<Galley>,
    subtitle: Arc<Galley>,
    fill: Color32,
    stroke: Stroke,
    corner: CornerRadius,
    hover: String,
}

impl GraphTab {
    /// Opens the panel of the node `name`.
    pub fn select(&mut self, name: &str) {
        self.selected = Some(name.to_owned());
    }

    /// Shows the graph. `live` is the window's connection while the robot
    /// runs; `edit`, the project, when its graph can be changed.
    pub fn show(
        &mut self,
        ui: &mut egui::Ui,
        system: &System<'_>,
        live: Option<&Arc<Node>>,
        mut edit: Option<&mut ProjectGraph>,
    ) -> Option<GraphAction> {
        let mut action = None;
        let selected = self
            .selected
            .as_ref()
            .and_then(|name| system.nodes.iter().find(|info| &info.name == name));
        // Without a selected node, or when it stopped, no panel: if the node
        // starts again, its panel comes back.
        if let Some(info) = selected {
            let warnings: Vec<&Warning> = system
                .warnings
                .iter()
                .filter(|warning| warning.nodes.contains(&info.name))
                .collect();
            // Live values only when the graph shows what runs.
            let live = live.filter(|_| system.showing == Showing::Running);
            let done = egui::Panel::right("node_panel")
                .resizable(true)
                .default_size(300.0)
                .show(ui, |ui| {
                    egui::ScrollArea::vertical()
                        .show(ui, |ui| {
                            let project = edit.as_deref_mut();
                            self.panel.show(ui, info, live, &warnings, project)
                        })
                        .inner
                })
                .inner;
            match done {
                Some(PanelAction::Close) => self.selected = None,
                Some(PanelAction::OpenFile(file)) => action = Some(GraphAction::OpenFile(file)),
                None => {}
            }
        }
        if let Some(edit) = edit.as_deref_mut() {
            egui::Panel::top("graph_edit").show(ui, |ui| {
                if let Some(file) = self.edit_bar(ui, system.showing, edit) {
                    action = Some(GraphAction::OpenFile(file));
                }
            });
        }
        if !system.warnings.is_empty() {
            egui::Panel::top("graph_warnings").show(ui, |ui| {
                for warning in system.warnings {
                    ui.colored_label(
                        level_color(warning),
                        format!("⚠ {}: {}", warning.code, warning.message),
                    );
                    ui.colored_label(MUTED, format!("    {}", warning.hint));
                }
            });
        }
        // The nodes of robot.yaml can be wired.
        let wirable: Option<BTreeSet<String>> = edit
            .as_deref()
            .and_then(ProjectGraph::robot)
            .map(|robot| robot.nodes.iter().map(|node| node.name.clone()).collect());
        let clicked = egui::CentralPanel::no_frame()
            .show(ui, |ui| self.canvas(ui, system, wirable.as_ref()))
            .inner;
        match clicked {
            Some(Clicked::Topic(topic)) if live.is_some() => {
                action = Some(GraphAction::OpenTopic(topic));
            }
            Some(Clicked::Wire(from, to)) => {
                if let Some(edit) = edit.as_deref_mut() {
                    self.wire(edit, system.nodes, &from, &to);
                }
            }
            _ => {}
        }
        if let Some(edit) = edit {
            let ctx = ui.ctx().clone();
            if self.library
                && let Some(file) = self.library(&ctx, edit)
            {
                action = Some(GraphAction::OpenFile(file));
            }
            self.choose_topic(&ctx, edit);
        }
        action
    }

    /// Makes the wire from `from` to `to`, or says why it cannot be made.
    fn wire(&mut self, edit: &mut ProjectGraph, nodes: &[NodeInfo], from: &Item, to: &Item) {
        let Some(robot) = edit.robot() else {
            return;
        };
        match graph_edit::wire(robot, nodes, from, to) {
            Wire::Change(change, done) => edit.apply(&change, done),
            Wire::Choose(options) => self.choosing = Some(options),
            Wire::Refused(why) => edit.message = Some(Err(why)),
        }
    }

    /// "+ Node", what the graph shows, and what the last change did.
    fn edit_bar(
        &mut self,
        ui: &mut egui::Ui,
        showing: Showing,
        edit: &mut ProjectGraph,
    ) -> Option<PathBuf> {
        let mut opened = None;
        ui.horizontal_wrapped(|ui| {
            let can_add = edit.robot().is_some();
            let add = ui
                .add_enabled(can_add, egui::Button::new("+ Node"))
                .on_hover_text("add a ready-made node, or a new Python node");
            if add.clicked() {
                self.library = true;
            }
            match showing {
                Showing::Running => {}
                Showing::Stopped => {
                    ui.colored_label(MUTED, "The robot is not running: this is robot.yaml.");
                }
                Showing::Changed => {
                    ui.colored_label(
                        WARNING,
                        "robot.yaml changed: this is the robot after ↻ Restart.",
                    );
                }
            }
            let planned = edit.planned();
            if let Some(Err(err)) = planned.map(|planned| &planned.robot) {
                let first = err.to_string();
                let first = first.lines().next().unwrap_or_default().to_owned();
                ui.colored_label(ERROR, first)
                    .on_hover_text(err.to_string());
                if let Some(root) = edit.root()
                    && ui.button("Open robot.yaml").clicked()
                {
                    opened = Some(root.join(FILE_NAME));
                }
            }
            let notes = planned
                .map(|planned| planned.plan.notes.clone())
                .unwrap_or_default();
            if !notes.is_empty() {
                ui.colored_label(MUTED, format!("ⓘ {}", notes.len()))
                    .on_hover_text(notes.join("\n"));
            }
            match edit.message.clone() {
                Some(Ok(done)) => {
                    ui.colored_label(GOOD, format!("✔ {done}"));
                }
                Some(Err(why)) => {
                    let first = why.lines().next().unwrap_or_default().to_owned();
                    ui.colored_label(ERROR, format!("✖ {first}"))
                        .on_hover_text(&why);
                }
                None => {}
            }
            if edit.message.is_some() && ui.small_button("✕").on_hover_text("hide").clicked() {
                edit.message = None;
            }
        });
        opened
    }

    /// The nodes that can be added. Returns the file of a new Python node,
    /// to open it.
    fn library(&mut self, ctx: &egui::Context, edit: &mut ProjectGraph) -> Option<PathBuf> {
        let mut opened = None;
        let modal = egui::Modal::new(egui::Id::unique("kodora_node_library")).show(ctx, |ui| {
            ui.set_width(460.0);
            ui.heading("Add a node");
            ui.colored_label(MUTED, "Ready-made nodes of Kodora (`use:` in robot.yaml):");
            ui.add_space(4.0);
            egui::ScrollArea::vertical()
                .max_height(380.0)
                .show(ui, |ui| {
                    for card in catalog::cards() {
                        ui.group(|ui| {
                            ui.set_width(ui.available_width());
                            ui.horizontal(|ui| {
                                ui.label(RichText::new(&card.title).strong());
                                ui.colored_label(MUTED, format!("use: {}", card.name));
                                ui.with_layout(
                                    egui::Layout::right_to_left(egui::Align::Center),
                                    |ui| {
                                        if ui.button("Add").clicked() {
                                            edit.add_ready_made(&card.name);
                                            self.library = false;
                                        }
                                    },
                                );
                            });
                            ui.label(&card.summary);
                            let names = |ports: Vec<&String>| {
                                ports
                                    .iter()
                                    .map(|name| name.as_str())
                                    .collect::<Vec<_>>()
                                    .join(", ")
                            };
                            ui.colored_label(
                                MUTED,
                                format!(
                                    "listens to {} · publishes {}",
                                    names(card.inputs.keys().collect()),
                                    names(card.outputs.keys().collect())
                                ),
                            );
                        });
                    }
                });
            ui.add_space(8.0);
            ui.label(RichText::new("New Python node").strong());
            ui.horizontal(|ui| {
                ui.add(
                    egui::TextEdit::singleline(&mut self.new_name)
                        .hint_text("its name, e.g. brain")
                        .desired_width(200.0),
                );
                let name = self.new_name.trim().to_owned();
                if ui
                    .add_enabled(!name.is_empty(), egui::Button::new("Create"))
                    .clicked()
                    && let Some(file) = edit.add_python_node(&name)
                {
                    opened = Some(file);
                    self.new_name.clear();
                    self.library = false;
                }
            });
            ui.colored_label(
                MUTED,
                "Creates nodes/<name>.py and opens it in the Code tab.",
            );
            if let Some(Err(why)) = &edit.message {
                ui.colored_label(ERROR, why);
            }
            ui.add_space(6.0);
            if ui.button("Close").clicked() {
                self.library = false;
            }
        });
        if modal.should_close() {
            self.library = false;
        }
        opened
    }

    /// Asks which topic of the node a wire is for, when several fit.
    fn choose_topic(&mut self, ctx: &egui::Context, edit: &mut ProjectGraph) {
        let Some(options) = &self.choosing else {
            return;
        };
        let mut picked = None;
        let mut cancel = false;
        let modal = egui::Modal::new(egui::Id::unique("kodora_choose_topic")).show(ctx, |ui| {
            ui.set_max_width(460.0);
            ui.heading("Which topic?");
            ui.label("Several topics of this node fit:");
            ui.add_space(4.0);
            for (index, (_, done)) in options.iter().enumerate() {
                if ui.button(done).clicked() {
                    picked = Some(index);
                }
            }
            ui.add_space(6.0);
            cancel = ui.button("Cancel").clicked();
        });
        if let Some(index) = picked {
            let (change, done) = options[index].clone();
            edit.apply(&change, done);
            self.choosing = None;
        } else if cancel || modal.should_close() {
            self.choosing = None;
        }
    }

    /// The boxes and arrows.
    fn canvas(
        &mut self,
        ui: &mut egui::Ui,
        system: &System<'_>,
        wirable: Option<&BTreeSet<String>>,
    ) -> Option<Clicked> {
        let System {
            nodes,
            topics: summaries,
            watch,
            warnings,
            showing,
        } = *system;
        let shape = layout::shape(nodes);
        if shape != self.shape {
            self.layout = layout::layout(&shape);
            self.shape = shape;
            // Boxes that are still there stay where the user put them.
            let places = &self.layout.places;
            self.moved.retain(|item, _| places.contains_key(item));
        }

        let area = ui.available_rect_before_wrap();
        let background = ui.allocate_rect(area, Sense::click_and_drag());
        if background.double_clicked() {
            self.moved.clear();
            self.panned = Vec2::ZERO;
        } else if background.clicked() {
            self.selected = None;
        }
        if background.dragged() {
            self.panned += background.drag_delta();
        }
        let painter = ui.painter_at(area);
        if nodes.is_empty() {
            let empty = match showing {
                Showing::Running => "No node is running yet.",
                // robot.yaml always has nodes or a simulator: it has an error.
                Showing::Stopped | Showing::Changed => "Fix robot.yaml to see the graph.",
            };
            painter.text(
                area.center(),
                Align2::CENTER_CENTER,
                empty,
                FontId::proportional(16.0),
                MUTED,
            );
            return None;
        }

        let text = ui.visuals().strong_text_color();
        let infos: BTreeMap<&str, &NodeInfo> = nodes
            .iter()
            .map(|node| (node.name.as_str(), node))
            .collect();
        let topics: BTreeMap<&str, &TopicSummary> = summaries
            .iter()
            .map(|summary| (summary.topic.as_str(), summary))
            .collect();
        let problems = Problems::of(warnings);
        let centers = self.centers(area);
        let mut boxes: BTreeMap<&Item, Drawn> = BTreeMap::new();
        for (item, center) in &centers {
            let drawn = match item {
                Item::Node(name) => {
                    let program = infos.get(name.as_str()).map_or("", |info| &info.program);
                    Drawn::new(
                        &painter,
                        *center,
                        (name, text),
                        program,
                        (NODE_FILL, NODE_STROKE, CornerRadius::same(4)),
                        node_hover(name, infos.get(name.as_str()).copied()),
                    )
                }
                Item::Topic(topic) => {
                    let summary = topics.get(topic.as_str()).copied();
                    let types = summary.map(TopicSummary::type_names).unwrap_or_default();
                    let types: Vec<&str> = types.into_iter().collect();
                    let types = types.join(" ≠ ");
                    let subtitle = match watch {
                        Some(watch) => format!("{types} · {}", watch.rate(topic).text()),
                        None => types,
                    };
                    Drawn::new(
                        &painter,
                        *center,
                        (topic, text),
                        &subtitle,
                        (TOPIC_FILL, TOPIC_STROKE, CornerRadius::same(12)),
                        topic_hover(topic, summary),
                    )
                }
            };
            boxes.insert(item, problems.mark(item, drawn));
        }
        self.rects = boxes
            .iter()
            .map(|(item, drawn)| ((*item).clone(), drawn.rect))
            .collect();

        for edge in &self.layout.edges {
            if let (Some(from), Some(to)) = (boxes.get(&edge.from), boxes.get(&edge.to)) {
                draw_arrow(&painter, from.rect, to.rect, self.layout.goes_back(edge));
            }
        }

        let mut action = None;
        let mut dragged: Vec<(Item, Vec2)> = Vec::new();
        let pointer = ui.input(|input| input.pointer.latest_pos());
        // The box a wire being drawn would go to.
        let target = self.wiring.as_ref().and_then(|from| {
            let at = pointer?;
            boxes
                .iter()
                .find(|(item, drawn)| **item != from && drawn.rect.contains(at))
                .map(|(item, _)| (*item).clone())
        });
        for (item, drawn) in &boxes {
            let id = ui.scope_id().with(("graph", *item));
            let response = ui
                .interact(drawn.rect, id, Sense::click_and_drag())
                .on_hover_text(&drawn.hover);
            if response.dragged() {
                dragged.push(((*item).clone(), response.drag_delta()));
            }
            if response.clicked() {
                match item {
                    Item::Topic(topic) => action = Some(Clicked::Topic(topic.clone())),
                    Item::Node(name) => self.selected = Some(name.clone()),
                }
            }
            let is_selected =
                matches!(item, Item::Node(name) if self.selected.as_ref() == Some(name));
            let stroke = if target.as_ref() == Some(*item) {
                Stroke::new(2.5, WIRE)
            } else if is_selected {
                Stroke::new(2.5, SELECTED)
            } else if response.hovered() {
                Stroke::new(drawn.stroke.width, SELECTED)
            } else {
                drawn.stroke
            };
            drawn.paint(&painter, stroke);
            let can_wire = match item {
                Item::Node(name) => wirable.is_some_and(|names| names.contains(name)),
                Item::Topic(_) => wirable.is_some(),
            };
            if can_wire
                && let Some(wire) = self.handle(ui, &painter, item, drawn.rect, target.as_ref())
            {
                action = Some(wire);
            }
        }
        for (item, delta) in dragged {
            *self.moved.entry(item).or_default() += delta;
        }
        // The wire being drawn.
        if let (Some(from), Some(at)) = (&self.wiring, pointer)
            && let Some(drawn) = boxes.get(from)
        {
            painter.line_segment([drawn.rect.right_center(), at], Stroke::new(2.0, WIRE));
        }

        let hint = if wirable.is_some() {
            "click a box for details · drag to move · drag ● to another box to connect \
             · double-click to tidy up"
        } else {
            "click a box for details · drag to move · double-click to tidy up"
        };
        painter.text(
            area.left_bottom() + vec2(8.0, -8.0),
            Align2::LEFT_BOTTOM,
            hint,
            FontId::proportional(12.0),
            MUTED,
        );
        action
    }

    /// The ● on the right of a box, dragged to draw a wire. Returns the
    /// wire when it is dropped on another box (`target`).
    fn handle(
        &mut self,
        ui: &egui::Ui,
        painter: &Painter,
        item: &Item,
        rect: Rect,
        target: Option<&Item>,
    ) -> Option<Clicked> {
        let center = rect.right_center();
        let id = ui.scope_id().with(("wire", item));
        let hit = Rect::from_center_size(center, Vec2::splat(4.0 * HANDLE));
        let response = ui
            .interact(hit, id, Sense::drag())
            .on_hover_text("drag to a topic or a node to connect them");
        let color = if response.hovered() || response.dragged() {
            WIRE
        } else {
            ARROW
        };
        painter.circle(center, HANDLE, color, Stroke::new(1.0, TOPIC_FILL));
        if response.drag_started() {
            self.wiring = Some(item.clone());
        }
        if response.drag_stopped() {
            self.wiring = None;
            return target.map(|to| Clicked::Wire(item.clone(), to.clone()));
        }
        None
    }

    /// The center of each box on the screen.
    fn centers(&self, area: Rect) -> BTreeMap<Item, Pos2> {
        let layout = &self.layout;
        let columns = layout.columns.max(1) as f32;
        let tallest = layout
            .places
            .values()
            .map(|place| place.row.abs())
            .fold(0.0, f32::max);
        let column_width = (area.width() / columns).clamp(COLUMN_WIDTH.0, COLUMN_WIDTH.1);
        let row_height = (area.height() / (2.0 * tallest + 2.0)).clamp(ROW_HEIGHT.0, ROW_HEIGHT.1);
        let left = area.center().x - column_width * columns / 2.0;
        layout
            .places
            .iter()
            .map(|(item, place)| {
                let center = pos2(
                    left + (place.column as f32 + 0.5) * column_width,
                    area.center().y + place.row * row_height,
                );
                let moved = self.moved.get(item).copied().unwrap_or_default();
                (item.clone(), center + self.panned + moved)
            })
            .collect()
    }
}

/// The topics and nodes that warnings are about.
struct Problems<'a> {
    topics: BTreeMap<&'a str, Vec<&'a Warning>>,
    nodes: BTreeMap<&'a str, Vec<&'a Warning>>,
}

impl<'a> Problems<'a> {
    fn of(warnings: &'a [Warning]) -> Self {
        let mut problems = Self {
            topics: BTreeMap::new(),
            nodes: BTreeMap::new(),
        };
        for warning in warnings {
            if let Some(topic) = &warning.topic {
                problems.topics.entry(topic).or_default().push(warning);
            }
            let nodes: BTreeSet<&str> = warning.nodes.iter().map(String::as_str).collect();
            for node in nodes {
                problems.nodes.entry(node).or_default().push(warning);
            }
        }
        problems
    }

    /// Outlines a box in the color of its worst problem, and explains it
    /// when hovered.
    fn mark(&self, item: &Item, mut drawn: Drawn) -> Drawn {
        let warnings = match item {
            Item::Topic(topic) => self.topics.get(topic.as_str()),
            Item::Node(name) => self.nodes.get(name.as_str()),
        };
        let Some(warnings) = warnings else {
            return drawn;
        };
        let color = if warnings.iter().any(|w| level_color(w) == ERROR) {
            ERROR
        } else {
            WARNING
        };
        drawn.stroke = Stroke::new(2.0, color);
        for warning in warnings {
            drawn
                .hover
                .push_str(&format!("\n⚠ {}\n  {}", warning.message, warning.hint));
        }
        drawn
    }
}

/// Type mismatches lose messages: they are errors. The rest are warnings.
fn level_color(warning: &Warning) -> Color32 {
    if warning.code == "KD1103" {
        ERROR
    } else {
        WARNING
    }
}

impl Drawn {
    fn new(
        painter: &Painter,
        center: Pos2,
        (title, color): (&str, Color32),
        subtitle: &str,
        (fill, stroke, corner): (Color32, Color32, CornerRadius),
        hover: String,
    ) -> Self {
        let title = painter.layout_no_wrap(title.to_owned(), FontId::proportional(14.0), color);
        let subtitle =
            painter.layout_no_wrap(subtitle.to_owned(), FontId::proportional(11.0), MUTED);
        let size = vec2(
            title.size().x.max(subtitle.size().x),
            title.size().y + subtitle.size().y,
        ) + 2.0 * PADDING;
        Self {
            rect: Rect::from_center_size(center, size),
            title,
            subtitle,
            fill,
            stroke: Stroke::new(1.5, stroke),
            corner,
            hover,
        }
    }

    fn paint(&self, painter: &Painter, stroke: Stroke) {
        painter.rect_filled(self.rect, self.corner, self.fill);
        painter.rect_stroke(self.rect, self.corner, stroke, StrokeKind::Inside);
        let top = self.rect.center_top() + vec2(0.0, PADDING.y);
        let title_at = top - vec2(self.title.size().x / 2.0, 0.0);
        painter.galley(title_at, Arc::clone(&self.title), MUTED);
        let subtitle_at = top + vec2(-self.subtitle.size().x / 2.0, self.title.size().y);
        painter.galley(subtitle_at, Arc::clone(&self.subtitle), MUTED);
    }
}

/// An arrow from one box to another: from right to left, or, when it goes
/// back (closing a loop), a curve below the boxes.
fn draw_arrow(painter: &Painter, from: Rect, to: Rect, goes_back: bool) {
    let stroke = Stroke::new(1.5, ARROW);
    let (start, end, control_start, control_end, direction) = if goes_back {
        let (start, end) = (from.center_bottom(), to.center_bottom());
        let depth = vec2(0.0, 40.0 + 0.15 * (start.x - end.x).abs());
        (start, end, start + depth, end + depth, vec2(0.0, -1.0))
    } else {
        let (start, end) = (from.right_center(), to.left_center());
        let pull = vec2(((end.x - start.x) / 2.0).max(30.0), 0.0);
        (start, end, start + pull, end - pull, vec2(1.0, 0.0))
    };
    painter.add(CubicBezierShape::from_points_stroke(
        [start, control_start, control_end, end],
        false,
        Color32::TRANSPARENT,
        stroke,
    ));
    // The head of the arrow.
    let back = end - direction * 8.0;
    let side = vec2(-direction.y, direction.x) * 4.5;
    painter.add(Shape::convex_polygon(
        vec![end, back + side, back - side],
        ARROW,
        Stroke::NONE,
    ));
}

fn node_hover(name: &str, info: Option<&NodeInfo>) -> String {
    let Some(info) = info else {
        return format!("node `{name}`");
    };
    let mut text = if info.pid == 0 {
        format!("node `{name}`: {} (not running)", info.program)
    } else {
        format!("node `{name}`: {} (pid {})", info.program, info.pid)
    };
    if !info.services.is_empty() {
        let services: Vec<&str> = info.services.iter().map(|s| s.name.as_str()).collect();
        text.push_str(&format!("\nservices: {}", services.join(", ")));
    }
    if !info.params.is_empty() {
        let params: Vec<&str> = info.params.keys().map(String::as_str).collect();
        text.push_str(&format!("\nparameters: {}", params.join(", ")));
    }
    text
}

fn topic_hover(topic: &str, summary: Option<&TopicSummary>) -> String {
    let Some(summary) = summary else {
        return topic.to_owned();
    };
    let names = |entries: &[(String, kodora_core::graph::TopicInfo)]| {
        if entries.is_empty() {
            return String::from("nobody");
        }
        let names: Vec<String> = entries
            .iter()
            .map(|(node, info)| format!("{node} ({})", info.type_name))
            .collect();
        names.join(", ")
    };
    format!(
        "{topic}\npublished by: {}\nlistened to by: {}",
        names(&summary.publishers),
        names(&summary.subscribers)
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{Duration, Instant};

    /// A project of two ready-made nodes, read by a [`ProjectGraph`].
    fn project() -> (tempfile::TempDir, ProjectGraph) {
        let tmp = tempfile::tempdir().unwrap();
        std::fs::write(
            tmp.path().join(FILE_NAME),
            "name: rover\nnodes:\n  brain:\n    use: avoid\n  safety:\n    use: safety_stop\n",
        )
        .unwrap();
        let mut edit = ProjectGraph::default();
        edit.set_project(Some(tmp.path().to_path_buf()), None);
        let ctx = egui::Context::default();
        let deadline = Instant::now() + Duration::from_secs(10);
        while edit.robot().is_none() {
            assert!(Instant::now() < deadline, "robot.yaml never read");
            edit.refresh(&ctx);
            std::thread::sleep(Duration::from_millis(10));
        }
        (tmp, edit)
    }

    #[test]
    fn dragging_the_handle_of_a_node_to_a_topic_wires_them() {
        let (tmp, mut edit) = project();
        let nodes = edit.planned().unwrap().plan.nodes.clone();
        let topics = kodora_core::graph::topics(&nodes);
        let system = System {
            nodes: &nodes,
            topics: &topics,
            watch: None,
            warnings: &[],
            showing: Showing::Stopped,
        };
        let ctx = egui::Context::default();
        let mut tab = GraphTab::default();
        let mut time = 0.0;
        // One frame of the window, with these events.
        let mut frame = |tab: &mut GraphTab, edit: &mut ProjectGraph, events: Vec<egui::Event>| {
            time += 0.05;
            let input = egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(1280.0, 800.0))),
                time: Some(time),
                events,
                ..Default::default()
            };
            let mut output = ctx.run_ui(input, |ui| {
                tab.show(ui, &system, None, Some(&mut *edit));
            });
            // Nothing is drawn: the fonts' textures are not needed.
            output.textures_delta.clear();
        };
        frame(&mut tab, &mut edit, Vec::new());
        let handle = tab.rects[&Item::Node("brain".into())].right_center();
        let target = tab.rects[&Item::Topic("/cmd_vel/in".into())].center();

        let button = |pos, pressed| egui::Event::PointerButton {
            pos,
            button: egui::PointerButton::Primary,
            pressed,
            modifiers: egui::Modifiers::NONE,
        };
        frame(&mut tab, &mut edit, vec![egui::Event::PointerMoved(handle)]);
        frame(&mut tab, &mut edit, vec![button(handle, true)]);
        for step in 1..=10 {
            let at = handle + (target - handle) * (step as f32 / 10.0);
            frame(&mut tab, &mut edit, vec![egui::Event::PointerMoved(at)]);
        }
        assert_eq!(
            tab.wiring,
            Some(Item::Node("brain".into())),
            "a wire is drawn"
        );
        frame(&mut tab, &mut edit, vec![button(target, false)]);
        frame(&mut tab, &mut edit, Vec::new());

        assert_eq!(tab.wiring, None);
        assert_eq!(
            edit.message,
            Some(Ok(
                "`brain` now publishes on /cmd_vel/in (instead of /cmd_vel): restart to apply"
                    .to_owned()
            ))
        );
        let yaml = std::fs::read_to_string(tmp.path().join(FILE_NAME)).unwrap();
        assert!(yaml.contains("topics:"), "{yaml}");
        assert!(yaml.contains("cmd_vel: cmd_vel/in"), "{yaml}");
    }
}

//! The Graph tab, as Blender's node editor: the nodes are cards in a
//! space that can be moved and zoomed ([`crate::canvas`]), and the wires
//! are topics, from what a node publishes (a ● on its right) to what
//! another listens to (a ● on its left). Problems found by the diagnosis
//! are listed above the graph, and their nodes outlined.
//!
//! In a project, the graph can be changed (see [`crate::graph_edit`]):
//! "+ Node" adds a ready-made node or a new Python node, dragging a ● to
//! another draws a wire, and dragging a wire off an input removes it.
//! The parameters are changed in the cards: while the robot runs, at
//! once, and they are saved in robot.yaml too. The other changes apply
//! when the robot starts or restarts: until then, the graph shows
//! robot.yaml.

use std::collections::{BTreeMap, BTreeSet};
use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant};

use eframe::egui::{
    self, Align2, Color32, Key, PointerButton, Pos2, Rect, RichText, Sense, Stroke, TextEdit, Vec2,
    epaint::CubicBezierShape, vec2,
};
use kodora_core::Node;
use kodora_core::diagnose::Warning;
use kodora_core::graph::NodeInfo;
use kodora_project::catalog;
use kodora_project::config::FILE_NAME;
use kodora_project::edit::Change;
use serde_json::Value as Json;

use crate::canvas::{self, Camera};
use crate::graph_edit::{self, Port, ProjectGraph};
use crate::layout;
use crate::node_card::{self, Card, FieldLook, Param, PortRow, Range, Spot};
use crate::panel::{self, Job, NodePanel, PanelAction};
use crate::style::{ERROR, GOOD, MUTED, WARNING};
use crate::watch::{Rate, TopicWatch};

/// The outline of the selected node.
const ACTIVE: Color32 = Color32::from_rgb(255, 255, 255);
const OUTLINE: Color32 = Color32::from_rgb(18, 18, 18);
/// A wire being drawn.
const DRAWING: Color32 = Color32::from_rgb(230, 230, 230);
/// How close to a ● the pointer must be to drop a wire on it, in points.
const DROP: f32 = 14.0;
/// While a field is dragged, the running node gets its value this often.
const SEND_EVERY: Duration = Duration::from_millis(100);
/// A value just set is shown this long, or until the node has it.
const PENDING: Duration = Duration::from_secs(3);
/// Wires with messages are drawn again this often, to move their dots.
const ANIMATE_EVERY: Duration = Duration::from_millis(33);

/// What the user asked for by clicking in the graph.
#[derive(Debug, Clone, PartialEq)]
pub enum GraphAction {
    /// Show the messages of this topic.
    OpenTopic(String),
    /// Open this file in the Code tab.
    OpenFile(PathBuf),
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

/// What the graph shows of the system.
pub struct System<'a> {
    pub nodes: &'a [NodeInfo],
    /// The message rates, while the robot runs.
    pub watch: Option<&'a TopicWatch>,
    pub warnings: &'a [Warning],
    pub showing: Showing,
}

/// A wire being drawn with the mouse.
#[derive(Debug, Clone, PartialEq)]
enum Wiring {
    /// From an output, to drop on an input.
    FromOutput(Port),
    /// From an input, to drop on an output.
    FromInput(Port),
    /// A wire taken off an input, as in Blender: dropped on another
    /// input, it goes there; anywhere else, it is removed.
    Detached { output: Port, input: Port },
}

/// A number field being dragged.
struct FieldDrag {
    node: String,
    param: String,
    start: f64,
    moved: f32,
    now: f64,
    /// When the running node last got a value, and which.
    sent: Option<(Instant, f64)>,
}

/// A value being typed in a field.
struct Typing {
    node: String,
    param: String,
    text: String,
    /// The field was given the keyboard.
    focused: bool,
}

/// A wire, as drawn at the last frame.
#[derive(Debug, Clone)]
struct DrawnWire {
    output: Port,
    input: Port,
    curve: CubicBezierShape,
    /// The color of its messages' type, red when the types differ.
    color: Color32,
    hover: String,
}

#[derive(Default)]
pub struct GraphTab {
    camera: Camera,
    /// The whole graph was shown once: from then on, the user moves.
    framed: bool,
    /// The top left corner of each node, in the graph.
    places: BTreeMap<String, Pos2>,
    folded: BTreeSet<String>,
    /// The node selected: its details are in the side panel.
    active: Option<String>,
    /// The side panel (N) is open.
    sidebar: bool,
    panel: NodePanel,
    wiring: Option<Wiring>,
    dragging: Option<FieldDrag>,
    typing: Option<Typing>,
    /// Values just set, shown until the node has them.
    pending: BTreeMap<(String, String), (Json, Instant)>,
    /// A parameter being set in a running node.
    job: Option<Job>,
    /// The library of nodes ("+ Node") is open.
    library: bool,
    /// The name typed for a new Python node.
    new_name: String,
    /// Where each ● was drawn at the last frame: (node, output, topic).
    sockets: BTreeMap<(String, bool, String), Pos2>,
    /// Where each field was drawn at the last frame: (node, parameter).
    fields: BTreeMap<(String, String), Rect>,
    /// Where each node was drawn at the last frame.
    cards: BTreeMap<String, Rect>,
    wires: Vec<DrawnWire>,
}

impl GraphTab {
    /// Selects the node `name` and opens the side panel (`--node`).
    pub fn select(&mut self, name: &str) {
        self.active = Some(name.to_owned());
        self.sidebar = true;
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
        let active = self
            .active
            .as_ref()
            .and_then(|name| system.nodes.iter().find(|info| &info.name == name));
        // The side panel, while its node is shown.
        if self.sidebar
            && let Some(info) = active
        {
            let warnings: Vec<&Warning> = system
                .warnings
                .iter()
                .filter(|warning| warning.nodes.contains(&info.name))
                .collect();
            // Services can be called only when the graph shows what runs.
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
                Some(PanelAction::Close) => self.sidebar = false,
                Some(PanelAction::OpenFile(file)) => action = Some(GraphAction::OpenFile(file)),
                None => {}
            }
        }
        egui::Panel::top("graph_bar").show(ui, |ui| {
            if let Some(file) = self.toolbar(ui, system.showing, edit.as_deref_mut()) {
                action = Some(GraphAction::OpenFile(file));
            }
        });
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
        let clicked = egui::CentralPanel::no_frame()
            .show(ui, |ui| self.canvas(ui, system, live, edit.as_deref_mut()))
            .inner;
        if clicked.is_some() {
            action = clicked;
        }
        if let Some(edit) = edit {
            let ctx = ui.ctx().clone();
            if self.library
                && let Some(file) = self.library(&ctx, edit)
            {
                action = Some(GraphAction::OpenFile(file));
            }
        }
        action
    }

    /// "+ Node", the view, what the graph shows, and what the last change
    /// did.
    fn toolbar(
        &mut self,
        ui: &mut egui::Ui,
        showing: Showing,
        edit: Option<&mut ProjectGraph>,
    ) -> Option<PathBuf> {
        let mut opened = None;
        ui.horizontal_wrapped(|ui| {
            if let Some(edit) = &edit {
                let can_add = edit.robot().is_some();
                let add = ui
                    .add_enabled(can_add, egui::Button::new("+ Node"))
                    .on_hover_text("add a ready-made node, or a new Python node");
                if add.clicked() {
                    self.library = true;
                }
            }
            if ui
                .button("⌂ View all")
                .on_hover_text("show the whole graph (Home, or a double click)")
                .clicked()
            {
                self.framed = false;
            }
            if ui
                .button("Arrange")
                .on_hover_text("put every node back in its place, data flowing to the right")
                .clicked()
            {
                self.places.clear();
                self.framed = false;
            }
            let details = ui
                .selectable_label(self.sidebar, "Details (N)")
                .on_hover_text("the side panel of the selected node: services, code, topics");
            if details.clicked() {
                self.sidebar = !self.sidebar;
            }
            ui.separator();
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
            if let Some(job) = &self.job {
                match job.outcome() {
                    None => {
                        ui.colored_label(MUTED, format!("{}…", job.doing));
                    }
                    Some(Ok(_)) => {}
                    Some(Err(error)) => {
                        let first = error.lines().next().unwrap_or_default().to_owned();
                        ui.colored_label(ERROR, format!("✖ {first}"))
                            .on_hover_text(error);
                    }
                }
            }
            let Some(edit) = edit else {
                return;
            };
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
                    TextEdit::singleline(&mut self.new_name)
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

    /// The space, the wires and the nodes.
    fn canvas(
        &mut self,
        ui: &mut egui::Ui,
        system: &System<'_>,
        live: Option<&Arc<Node>>,
        mut edit: Option<&mut ProjectGraph>,
    ) -> Option<GraphAction> {
        let area = ui.available_rect_before_wrap();
        let background = ui.allocate_rect(area, Sense::click_and_drag());
        let painter = ui.painter_at(area);
        self.camera.paint_grid(&painter, area);
        if system.nodes.is_empty() {
            let empty = match system.showing {
                Showing::Running => "No node is running yet.",
                // robot.yaml always has nodes or a simulator: it has an error.
                Showing::Stopped | Showing::Changed => "Fix robot.yaml to see the graph.",
            };
            painter.text(
                area.center(),
                Align2::CENTER_CENTER,
                empty,
                egui::FontId::proportional(16.0),
                MUTED,
            );
            return None;
        }

        let infos = unique_nodes(system.nodes);
        let cards = self.cards(&infos, system, edit.as_deref());
        self.place_new(&infos, &cards);
        let typing = ui.ctx().egui_wants_keyboard_input();
        let home = !typing && ui.input(|input| input.key_pressed(Key::Home));
        if !self.framed || home {
            self.frame_all(area, &cards);
        }
        self.camera.navigate(ui, area, &background);
        if !typing && ui.input(|input| input.key_pressed(Key::N)) {
            self.sidebar = !self.sidebar;
        }

        // The wires, under the nodes.
        let pointer = ui.input(|input| input.pointer.latest_pos());
        let over_a_node = pointer.is_some_and(|at| self.cards.values().any(|r| r.contains(at)));
        self.wires = self.wires_of(area, &cards, system);
        let hovered_wire = pointer
            .filter(|_| !over_a_node && background.hovered() && self.wiring.is_none())
            .and_then(|at| {
                self.wires
                    .iter()
                    .position(|wire| distance(&wire.curve, at) < 6.0)
            });
        let time = ui.input(|input| input.time);
        let mut animated = false;
        for (index, wire) in self.wires.iter().enumerate() {
            let rate = system.watch.map(|watch| watch.rate(&wire.output.topic));
            let hovered = Some(index) == hovered_wire;
            animated |= paint_wire(&painter, &self.camera, wire, rate, hovered, time);
        }
        if animated {
            ui.ctx().request_repaint_after(ANIMATE_EVERY);
        }

        let mut action = None;
        if let Some(index) = hovered_wire {
            let wire = &self.wires[index];
            let topic = wire.output.topic.clone();
            let response = background.clone().on_hover_text_at_pointer(&wire.hover);
            if response.double_clicked() && system.watch.is_some() {
                action = Some(GraphAction::OpenTopic(topic));
            }
        } else if background.double_clicked() {
            self.framed = false;
        }
        if background.clicked() && hovered_wire.is_none() {
            self.active = None;
        }

        // The nodes, each above the ones before.
        let can_wire = edit.as_deref().is_some_and(|edit| edit.robot().is_some());
        let mut drawn = BTreeMap::new();
        let mut sockets = BTreeMap::new();
        let mut fields = BTreeMap::new();
        for (info, card) in infos.iter().zip(&cards) {
            let at = self.places.get(&card.name).copied().unwrap_or(Pos2::ZERO);
            let folded = self.folded.contains(&card.name);
            let camera = self.camera;
            let spot = Spot {
                camera: &camera,
                area,
                at,
            };
            let rect = spot.rect(Rect::from_min_size(Pos2::ZERO, card.size(folded)));
            drawn.insert(card.name.clone(), rect);
            let id = ui.scope_id().with(("graph_node", &card.name));
            let response = ui.interact(rect, id, Sense::click_and_drag());
            let header = spot.rect(card.header());
            if pointer.is_some_and(|at| header.contains(at)) {
                response.clone().on_hover_text(&card.hover);
            }
            let mut moved = Vec2::ZERO;
            if response.dragged_by(PointerButton::Primary) {
                moved = response.drag_delta() / camera.zoom;
            } else if response.dragged_by(PointerButton::Middle) {
                self.camera.offset += response.drag_delta();
            }
            if response.clicked() || response.drag_started_by(PointerButton::Primary) {
                self.active = Some(card.name.clone());
            }
            if response.double_clicked() {
                self.sidebar = true;
            }
            let outline = if self.active.as_ref() == Some(&card.name) {
                Stroke::new(1.5, ACTIVE)
            } else {
                Stroke::new(1.0, OUTLINE)
            };
            card.paint(&painter, spot, folded, outline);

            let fold = ui.interact(
                spot.rect(card.fold_button()),
                id.with("fold"),
                Sense::click(),
            );
            if fold.on_hover_text("fold or unfold").clicked() {
                if folded {
                    self.folded.remove(&card.name);
                } else {
                    self.folded.insert(card.name.clone());
                }
            }
            if !folded {
                if let Some(opened) = port_labels(ui, card, spot, system.watch.is_some()) {
                    action = Some(opened);
                }
                let running = system.showing == Showing::Running && info.pid != 0;
                let live = live.filter(|_| running);
                for (index, param) in card.params.iter().enumerate() {
                    let rect = spot.rect(card.field(index));
                    fields.insert((card.name.clone(), param.name.clone()), rect);
                    self.field(ui, rect, info, param, live, edit.as_deref_mut());
                }
            }
            for (output, ports) in [(true, &card.outputs), (false, &card.inputs)] {
                for (index, port) in ports.iter().enumerate() {
                    let center = spot.point(card.socket(folded, output, index));
                    sockets.insert((card.name.clone(), output, port.topic.clone()), center);
                    if can_wire {
                        self.socket(ui, &card.name, port, output, center);
                    }
                }
            }
            if moved != Vec2::ZERO
                && let Some(place) = self.places.get_mut(&card.name)
            {
                *place += moved;
            }
        }
        self.cards = drawn;
        self.sockets = sockets;
        self.fields = fields;

        match edit {
            Some(edit) => self.drop_wire(ui, &painter, &cards, system.nodes, edit),
            None => self.wiring = None,
        }

        let hint = if can_wire {
            "wheel: zoom · drag the background: move · Home: see all · drag a ● to another: \
             connect · drag a field: change it · N: details"
        } else {
            "wheel: zoom · drag the background: move · Home: see all · N: details"
        };
        painter.text(
            area.left_bottom() + vec2(8.0, -8.0),
            Align2::LEFT_BOTTOM,
            hint,
            egui::FontId::proportional(12.0),
            MUTED,
        );
        action
    }

    /// The cards of `infos`, with the values being changed.
    fn cards(
        &mut self,
        infos: &[&NodeInfo],
        system: &System<'_>,
        edit: Option<&ProjectGraph>,
    ) -> Vec<Card> {
        let now = Instant::now();
        // A value just set stays until the node has it.
        self.pending.retain(|(node, param), (value, since)| {
            let has_it = infos
                .iter()
                .any(|info| &info.name == node && info.params.get(param) == Some(value));
            !has_it && now.duration_since(*since) < PENDING
        });
        infos
            .iter()
            .map(|info| {
                let warnings: Vec<&Warning> = system
                    .warnings
                    .iter()
                    .filter(|warning| warning.nodes.contains(&info.name))
                    .collect();
                let config = edit.and_then(|edit| edit.config(&info.name));
                let mut card = Card::new(info, config, system.watch, &warnings);
                for param in &mut card.params {
                    let key = (info.name.clone(), param.name.clone());
                    if let Some((value, _)) = self.pending.get(&key) {
                        param.value = value.clone();
                    }
                    if let Some(drag) = &self.dragging
                        && drag.node == info.name
                        && drag.param == param.name
                    {
                        param.value = number_json(drag.now, &param.value);
                    }
                }
                card
            })
            .collect()
    }

    /// Places the nodes that have no place yet: all of them in columns
    /// the first time, then each new one where the columns would put it,
    /// or below the others when that place is taken.
    fn place_new(&mut self, infos: &[&NodeInfo], cards: &[Card]) {
        if cards
            .iter()
            .all(|card| self.places.contains_key(&card.name))
        {
            return;
        }
        let nodes: Vec<NodeInfo> = infos.iter().map(|info| (*info).clone()).collect();
        let sizes: BTreeMap<String, Vec2> = cards
            .iter()
            .map(|card| {
                let folded = self.folded.contains(&card.name);
                (card.name.clone(), card.size(folded))
            })
            .collect();
        let auto = layout::place(&layout::shape(&nodes), &sizes);
        let placed: Vec<Rect> = self
            .places
            .iter()
            .filter_map(|(name, at)| Some(Rect::from_min_size(*at, *sizes.get(name)?)))
            .collect();
        for card in cards {
            if self.places.contains_key(&card.name) {
                continue;
            }
            let size = sizes[&card.name];
            let wanted = auto.get(&card.name).copied().unwrap_or(Pos2::ZERO);
            let wanted_rect = Rect::from_min_size(wanted, size);
            let free = !placed
                .iter()
                .any(|rect| rect.expand(10.0).intersects(wanted_rect));
            let at = match canvas::bounds(placed.iter().copied()) {
                Some(all) if !free => all.left_bottom() + vec2(0.0, layout::GAP.y),
                _ => wanted,
            };
            self.places.insert(card.name.clone(), at);
        }
    }

    /// Shows every node.
    fn frame_all(&mut self, area: Rect, cards: &[Card]) {
        let rects = cards.iter().filter_map(|card| {
            let at = self.places.get(&card.name)?;
            let folded = self.folded.contains(&card.name);
            Some(Rect::from_min_size(*at, card.size(folded)))
        });
        if let Some(all) = canvas::bounds(rects) {
            self.camera.fit(area, all);
            self.framed = true;
        }
    }

    /// The wires between the cards: from every node that publishes a
    /// topic to every other node that listens to it.
    fn wires_of(&self, area: Rect, cards: &[Card], system: &System<'_>) -> Vec<DrawnWire> {
        let socket = |card: &Card, output: bool, index: usize| {
            let at = self.places.get(&card.name).copied().unwrap_or(Pos2::ZERO);
            let folded = self.folded.contains(&card.name);
            self.camera
                .to_screen(area, at + card.socket(folded, output, index))
        };
        let mut wires = Vec::new();
        for from in cards {
            for (out_index, out) in from.outputs.iter().enumerate() {
                for to in cards.iter().filter(|to| to.name != from.name) {
                    let Some(in_index) = to.inputs.iter().position(|i| i.topic == out.topic) else {
                        continue;
                    };
                    let input = &to.inputs[in_index];
                    let start = socket(from, true, out_index);
                    let end = socket(to, false, in_index);
                    let pull = ((end.x - start.x).abs() / 2.0).max(self.camera.size(60.0));
                    let known = out.type_name != "?" && input.type_name != "?";
                    let mismatch = known && out.type_name != input.type_name;
                    let color = if mismatch {
                        ERROR
                    } else {
                        node_card::type_color(&out.type_name)
                    };
                    let width = self.camera.size(2.5).max(1.5);
                    let curve = CubicBezierShape::from_points_stroke(
                        [start, start + vec2(pull, 0.0), end - vec2(pull, 0.0), end],
                        false,
                        Color32::TRANSPARENT,
                        Stroke::new(width, color),
                    );
                    let rate = system
                        .watch
                        .map(|watch| format!(" · {}", watch.rate(&out.topic).text()))
                        .unwrap_or_default();
                    let mut hover = format!(
                        "{} · {}{rate}\n`{}` → `{}`",
                        out.topic, out.type_name, from.name, to.name
                    );
                    if mismatch {
                        hover.push_str(&format!(
                            "\n⚠ `{}` listens to {}: the messages are lost",
                            to.name, input.type_name
                        ));
                    }
                    if system.watch.is_some() {
                        hover.push_str("\ndouble-click: see its messages");
                    }
                    wires.push(DrawnWire {
                        output: Port::new(&from.name, &out.topic),
                        input: Port::new(&to.name, &input.topic),
                        curve,
                        color,
                        hover,
                    });
                }
            }
        }
        wires
    }

    /// The field of a parameter: dragged, clicked to type, or reset with
    /// a right click.
    fn field(
        &mut self,
        ui: &mut egui::Ui,
        rect: Rect,
        info: &NodeInfo,
        param: &Param,
        live: Option<&Arc<Node>>,
        mut edit: Option<&mut ProjectGraph>,
    ) {
        let node = &info.name;
        let typing_here = self
            .typing
            .as_ref()
            .is_some_and(|typing| &typing.node == node && typing.param == param.name);
        if typing_here {
            self.type_value(ui, rect, info, param, live, edit);
            return;
        }
        let id = ui.scope_id().with(("graph_field", node, &param.name));
        let response = ui.interact(rect, id, Sense::click_and_drag());
        let about = param.about.as_ref();
        let in_robot_yaml = edit
            .as_deref()
            .and_then(|edit| edit.config(node))
            .is_some_and(|config| config.params.contains_key(&param.name));
        let mut hover = about
            .filter(|about| !about.about.is_empty())
            .map(|about| format!("{}\n", about.about))
            .unwrap_or_default();
        let mut new = None;
        let choices = about.map(|about| about.choices.as_slice()).unwrap_or(&[]);
        let hovered = response.hovered() || response.dragged();
        let look = match &param.value {
            Json::Bool(on) => {
                if response.clicked() {
                    new = Some(Json::Bool(!on));
                }
                hover.push_str("click: change it");
                FieldLook {
                    name: &param.name,
                    value: String::from(if *on { "☑ yes" } else { "☐ no" }),
                    filled: None,
                    hovered,
                    arrows: false,
                }
            }
            Json::String(current) if !choices.is_empty() => {
                egui::Popup::menu(&response).show(|ui| {
                    for choice in choices {
                        if ui.selectable_label(choice == current, choice).clicked() {
                            new = Some(Json::String(choice.clone()));
                        }
                    }
                });
                hover.push_str("click: choose");
                FieldLook {
                    name: &param.name,
                    value: format!("{current} ▾"),
                    filled: None,
                    hovered,
                    arrows: false,
                }
            }
            Json::Number(number) => {
                let value = number.as_f64().unwrap_or_default();
                let range = Range::of(about, &param.value);
                new = self.drag_number(ui, &response, info, &param.name, (value, &range), live);
                if response.clicked() {
                    // ◂ and ▸ on the sides change it by a step.
                    let at = response.interact_pointer_pos().unwrap_or(rect.center());
                    let side = (rect.height() * 0.8).min(rect.width() / 4.0);
                    let step = range.step(value);
                    if at.x < rect.min.x + side {
                        new = Some(number_json(range.clamp(value - step), &param.value));
                    } else if at.x > rect.max.x - side {
                        new = Some(number_json(range.clamp(value + step), &param.value));
                    } else {
                        self.start_typing(node, &param.name, panel::value_text(&param.value));
                    }
                }
                hover.push_str("drag: change it (Shift: finer) · click: type it");
                let unit = about.and_then(|about| about.unit.as_deref());
                FieldLook {
                    name: &param.name,
                    value: node_card::number_text(value, range.integer, unit),
                    filled: range.filled(value),
                    hovered,
                    arrows: true,
                }
            }
            other => {
                if response.clicked() {
                    self.start_typing(node, &param.name, panel::value_text(other));
                }
                hover.push_str("click: type it");
                FieldLook {
                    name: &param.name,
                    value: panel::value_text(other),
                    filled: None,
                    hovered,
                    arrows: false,
                }
            }
        };
        if in_robot_yaml {
            hover.push_str("\nright click: back to the value of the code");
        }
        node_card::paint_field(ui.painter(), &self.camera, rect, &look);
        let response = response.on_hover_text(hover);
        let mut reset = false;
        if in_robot_yaml {
            response.context_menu(|ui| {
                if ui.button("Back to the value of the code").clicked() {
                    reset = true;
                    ui.close();
                }
            });
        }
        if let Some(new) = new {
            self.commit(ui.ctx(), info, &param.name, new, live, edit.as_deref_mut());
        }
        if reset && let Some(edit) = edit {
            self.reset(ui.ctx(), info, param, live, edit);
        }
    }

    /// Dragging a number field, which shows `value` in `range`. Returns
    /// the value to keep when the drag ends; meanwhile, the running node
    /// gets it a few times a second.
    fn drag_number(
        &mut self,
        ui: &egui::Ui,
        response: &egui::Response,
        info: &NodeInfo,
        param: &str,
        (value, range): (f64, &Range),
        live: Option<&Arc<Node>>,
    ) -> Option<Json> {
        if response.drag_started_by(PointerButton::Primary) {
            // egui sees a drag once the pointer has moved a little: that
            // counts too. (This frame's move is added below.)
            let before = ui.input(|input| {
                let origin = input.pointer.press_origin()?;
                let now = input.pointer.latest_pos()?;
                Some(now.x - origin.x)
            });
            self.dragging = Some(FieldDrag {
                node: info.name.clone(),
                param: param.to_owned(),
                start: value,
                moved: before.unwrap_or_default() - response.drag_delta().x,
                now: value,
                sent: None,
            });
        }
        let current = info.params.get(param).cloned().unwrap_or(Json::Null);
        let drag = self
            .dragging
            .as_mut()
            .filter(|drag| drag.node == info.name && drag.param == param)?;
        if response.drag_stopped() {
            let drag = self.dragging.take()?;
            return (drag.now != drag.start).then(|| number_json(drag.now, &current));
        }
        if !response.dragged() {
            return None;
        }
        let fine = ui.input(|input| input.modifiers.shift);
        drag.moved += response.drag_delta().x;
        let width = response.rect.width();
        drag.now = node_card::dragged_value(drag.start, drag.moved, width, range, fine);
        let due = drag
            .sent
            .is_none_or(|(at, sent)| at.elapsed() >= SEND_EVERY && sent != drag.now);
        if let Some(node) = live
            && due
        {
            drag.sent = Some((Instant::now(), drag.now));
            let now = number_json(drag.now, &current);
            self.job = Some(panel::set_param(ui.ctx(), node, info, param, now));
        }
        None
    }

    fn start_typing(&mut self, node: &str, param: &str, text: String) {
        self.typing = Some(Typing {
            node: node.to_owned(),
            param: param.to_owned(),
            text,
            focused: false,
        });
    }

    /// The field while a value is typed: Enter (or a click elsewhere)
    /// keeps it, Escape does not.
    fn type_value(
        &mut self,
        ui: &mut egui::Ui,
        rect: Rect,
        info: &NodeInfo,
        param: &Param,
        live: Option<&Arc<Node>>,
        edit: Option<&mut ProjectGraph>,
    ) {
        let font = self.camera.font(12.0);
        let Some(typing) = self.typing.as_mut() else {
            return;
        };
        let id = ui
            .scope_id()
            .with(("graph_typing", &info.name, &param.name));
        let field = TextEdit::singleline(&mut typing.text)
            .id(id)
            .font(font)
            .desired_width(rect.width());
        let response = ui.put(rect, field);
        if !typing.focused {
            response.request_focus();
            typing.focused = true;
            return;
        }
        if response.has_focus() {
            return;
        }
        let cancelled = ui.input(|input| input.key_pressed(Key::Escape));
        let typed = typing.text.clone();
        self.typing = None;
        if cancelled || typed == panel::value_text(&param.value) {
            return;
        }
        let new = panel::parse_value(&typed, &param.value);
        self.commit(ui.ctx(), info, &param.name, new, live, edit);
    }

    /// Keeps the value `new` of `param`: set in the running node (`live`)
    /// and saved in robot.yaml.
    fn commit(
        &mut self,
        ctx: &egui::Context,
        info: &NodeInfo,
        param: &str,
        new: Json,
        live: Option<&Arc<Node>>,
        edit: Option<&mut ProjectGraph>,
    ) {
        let node = &info.name;
        if let Some(running) = live {
            self.job = Some(panel::set_param(ctx, running, info, param, new.clone()));
        }
        let key = (node.clone(), param.to_owned());
        self.pending.insert(key, (new.clone(), Instant::now()));
        let Some(edit) = edit.filter(|edit| edit.config(node).is_some()) else {
            return;
        };
        let shown = panel::value_text(&new);
        let change = Change::SetParam {
            node: node.clone(),
            param: param.to_owned(),
            value: new,
        };
        if live.is_some() {
            let done = format!("{node}.{param} = {shown}, saved in robot.yaml");
            edit.apply_live(&change, done);
        } else {
            let done = format!("{node}.{param} = {shown} in robot.yaml");
            edit.apply(&change, done);
        }
    }

    /// Removes `param` from robot.yaml: the node takes the value of its
    /// code (the running node gets it too, when its card gives it).
    fn reset(
        &mut self,
        ctx: &egui::Context,
        info: &NodeInfo,
        param: &Param,
        live: Option<&Arc<Node>>,
        edit: &mut ProjectGraph,
    ) {
        let node = &info.name;
        let change = Change::RemoveParam {
            node: node.clone(),
            param: param.name.clone(),
        };
        let default = param.about.as_ref().map(|about| &about.default);
        match (live, default) {
            (Some(running), Some(default)) => {
                let default = serde_json::to_value(default).unwrap_or(Json::Null);
                self.job = Some(panel::set_param(ctx, running, info, &param.name, default));
                let done = format!("{node}.{} back to the value of its code", param.name);
                edit.apply_live(&change, done);
            }
            _ => {
                let done = format!(
                    "{node}.{} removed from robot.yaml: the value of the code, from the next start",
                    param.name
                );
                edit.apply(&change, done);
            }
        }
    }

    /// A ● that starts a wire when dragged.
    fn socket(&mut self, ui: &egui::Ui, node: &str, port: &PortRow, output: bool, center: Pos2) {
        let id = ui
            .scope_id()
            .with(("graph_socket", node, output, &port.topic));
        let side = self.camera.size(node_card::SOCKET * 3.0).max(12.0);
        let hit = Rect::from_center_size(center, Vec2::splat(side));
        let hover = if output {
            "drag to the ● of another node: it will listen to this"
        } else {
            "drag to the ● of another node: this will listen to it · drag a wire off to remove it"
        };
        let response = ui.interact(hit, id, Sense::drag()).on_hover_text(hover);
        if !response.drag_started_by(PointerButton::Primary) {
            return;
        }
        let port = Port::new(node, &port.topic);
        self.wiring = Some(if output {
            Wiring::FromOutput(port)
        } else {
            // A wire into this input is taken off it.
            let from = self
                .wires
                .iter()
                .find(|wire| wire.input == port)
                .map(|wire| wire.output.clone());
            match from {
                Some(output) => Wiring::Detached {
                    output,
                    input: port,
                },
                None => Wiring::FromInput(port),
            }
        });
    }

    /// The wire being drawn, the sockets where it can go, and what
    /// happens when it is dropped.
    fn drop_wire(
        &mut self,
        ui: &egui::Ui,
        painter: &egui::Painter,
        cards: &[Card],
        nodes: &[NodeInfo],
        edit: &mut ProjectGraph,
    ) {
        let Some(wiring) = self.wiring.clone() else {
            return;
        };
        let pointer = ui.input(|input| input.pointer.latest_pos());
        // The end that stays, and the kind of ● to drop on.
        let (fixed, fixed_output) = match &wiring {
            Wiring::FromOutput(port) => (port, true),
            Wiring::FromInput(port) => (port, false),
            Wiring::Detached { output, .. } => (output, true),
        };
        let type_of = |node: &str, output: bool, topic: &str| {
            let card = cards.iter().find(|card| card.name == node)?;
            let ports = if output { &card.outputs } else { &card.inputs };
            let port = ports.iter().find(|port| port.topic == topic)?;
            Some(port.type_name.clone())
        };
        let fixed_type = type_of(&fixed.node, fixed_output, &fixed.topic).unwrap_or_default();
        let fits =
            |type_name: &str| type_name == fixed_type || type_name == "?" || fixed_type == "?";
        // The sockets a wire can go to: the other kind, on another node.
        let ends: Vec<(Port, Pos2, String)> = self
            .sockets
            .iter()
            .filter(|((node, output, _), _)| *output != fixed_output && *node != fixed.node)
            .map(|((node, output, topic), center)| {
                let type_name = type_of(node, *output, topic).unwrap_or_default();
                (Port::new(node, topic), *center, type_name)
            })
            .collect();
        let radius = self.camera.size(node_card::SOCKET);
        for (_, center, type_name) in ends.iter().filter(|end| fits(&end.2)) {
            node_card::paint_socket(painter, *center, radius, type_name, true);
        }
        let target = pointer.and_then(|at| {
            ends.iter()
                .map(|(port, center, _)| (port, center.distance(at)))
                .filter(|(_, distance)| *distance < DROP)
                .min_by(|a, b| a.1.total_cmp(&b.1))
                .map(|(port, _)| port.clone())
        });
        let start = self
            .sockets
            .get(&(fixed.node.clone(), fixed_output, fixed.topic.clone()));
        if let (Some(start), Some(end)) = (start, pointer) {
            let (from, to) = if fixed_output {
                (*start, end)
            } else {
                (end, *start)
            };
            let pull = ((to.x - from.x).abs() / 2.0).max(self.camera.size(40.0));
            painter.add(CubicBezierShape::from_points_stroke(
                [from, from + vec2(pull, 0.0), to - vec2(pull, 0.0), to],
                false,
                Color32::TRANSPARENT,
                Stroke::new(2.0, DRAWING),
            ));
        }
        if !ui.input(|input| input.pointer.primary_released()) {
            if !ui.input(|input| input.pointer.primary_down()) {
                self.wiring = None;
            }
            return;
        }
        self.wiring = None;
        let Some(robot) = edit.robot().cloned() else {
            return;
        };
        let result = match (&wiring, target) {
            (Wiring::FromOutput(output), Some(input)) => {
                Some(graph_edit::connect(&robot, nodes, output, &input))
            }
            (Wiring::FromInput(input), Some(output)) => {
                Some(graph_edit::connect(&robot, nodes, &output, input))
            }
            (Wiring::Detached { output, input }, target) if target.as_ref() != Some(input) => {
                // Taken off, and maybe dropped on another input.
                match graph_edit::disconnect(&robot, nodes, output, input) {
                    Ok((change, done)) => {
                        edit.apply(&change, done);
                        target.map(|other| graph_edit::connect(&robot, nodes, output, &other))
                    }
                    Err(why) => Some(Err(why)),
                }
            }
            _ => None,
        };
        match result {
            Some(Ok((change, done))) => edit.apply(&change, done),
            Some(Err(why)) => edit.message = Some(Err(why)),
            None => {}
        }
    }
}

/// The names of the topics of a card: hovering shows the latest message
/// in full; clicking shows the topic in the Topics tab.
fn port_labels(ui: &egui::Ui, card: &Card, spot: Spot<'_>, live: bool) -> Option<GraphAction> {
    let mut action = None;
    for (output, ports) in [(true, &card.outputs), (false, &card.inputs)] {
        for (index, port) in ports.iter().enumerate() {
            let rect = spot.rect(card.label(output, index));
            let id = ui
                .scope_id()
                .with(("graph_label", &card.name, output, &port.topic));
            let mut hover = format!("{} · {}", port.topic, port.type_name);
            if let Some(rate) = port.rate {
                hover.push_str(&format!(" · {}", rate.text()));
            }
            if let Some((_, full)) = port.value.as_ref().filter(|(_, full)| !full.is_empty()) {
                hover.push_str(&format!("\n\n{full}"));
            }
            if live {
                hover.push_str("\nclick: see its messages");
            }
            let response = ui.interact(rect, id, Sense::click()).on_hover_text(hover);
            if live && response.clicked() {
                action = Some(GraphAction::OpenTopic(port.topic.clone()));
            }
        }
    }
    action
}

/// The nodes, once each: two nodes of the same name (KD1104) are one
/// card.
fn unique_nodes(nodes: &[NodeInfo]) -> Vec<&NodeInfo> {
    let mut seen = BTreeSet::new();
    nodes
        .iter()
        .filter(|node| seen.insert(node.name.as_str()))
        .collect()
}

/// `number` as JSON: a whole number when `like` is one.
fn number_json(number: f64, like: &Json) -> Json {
    if (like.is_i64() || like.is_u64()) && number.fract() == 0.0 {
        Json::from(number as i64)
    } else {
        Json::from(number)
    }
}

/// How far the point `at` is from `curve`, in points.
fn distance(curve: &CubicBezierShape, at: Pos2) -> f32 {
    let points: Vec<Pos2> = (0..=24)
        .map(|step| curve.sample(step as f32 / 24.0))
        .collect();
    points
        .windows(2)
        .map(|segment| {
            let (a, b) = (segment[0], segment[1]);
            let along = b - a;
            let t = if along.length_sq() > 0.0 {
                ((at - a).dot(along) / along.length_sq()).clamp(0.0, 1.0)
            } else {
                0.0
            };
            (a + along * t).distance(at)
        })
        .fold(f32::INFINITY, f32::min)
}

/// Draws a wire. While messages go through it, dots move along it.
/// Returns whether it moves, to draw it again soon.
fn paint_wire(
    painter: &egui::Painter,
    camera: &Camera,
    wire: &DrawnWire,
    rate: Option<Rate>,
    hovered: bool,
    time: f64,
) -> bool {
    let mut curve = wire.curve.clone();
    let mut color = wire.color;
    let mut width = curve.stroke.width;
    let flowing = matches!(rate, Some(Rate::Hz(_) | Rate::Slow));
    if rate.is_some() && !flowing {
        // The robot runs, but nothing goes through: a pale wire.
        color = color.gamma_multiply(0.35);
    }
    if hovered {
        width += 1.5;
        color = color.lerp_to_gamma(Color32::WHITE, 0.3);
    }
    curve.stroke = Stroke::new(width, color).into();
    painter.add(curve.clone());
    if !flowing {
        return false;
    }
    let length: f32 = (0..16)
        .map(|step| {
            let a = curve.sample(step as f32 / 16.0);
            a.distance(curve.sample((step + 1) as f32 / 16.0))
        })
        .sum();
    let gap = camera.size(36.0).max(12.0);
    let dots = (length / gap).floor().max(1.0) as usize;
    // The dots move at 60 points per second.
    let phase = ((time * 60.0 / f64::from(length.max(1.0))) % 1.0) as f32;
    let radius = camera.size(2.2).max(1.2);
    let dot = color.lerp_to_gamma(Color32::WHITE, 0.6);
    for index in 0..dots {
        let t = (index as f32 + phase) / dots as f32;
        painter.circle_filled(curve.sample(t), radius, dot);
    }
    true
}

/// Type mismatches lose messages: they are errors. The rest are warnings.
fn level_color(warning: &Warning) -> Color32 {
    if warning.code == "KD1103" {
        ERROR
    } else {
        WARNING
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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

    /// The Graph tab in a window without screen.
    struct Window {
        ctx: egui::Context,
        time: f64,
        tab: GraphTab,
        nodes: Vec<NodeInfo>,
    }

    impl Window {
        /// The graph of `edit`, drawn twice: placed, then shown.
        fn new(edit: &mut ProjectGraph) -> Self {
            let nodes = edit.planned().unwrap().plan.nodes.clone();
            let mut window = Self {
                ctx: egui::Context::default(),
                time: 0.0,
                tab: GraphTab::default(),
                nodes,
            };
            window.frame(edit, Vec::new());
            window.frame(edit, Vec::new());
            window
        }

        /// One frame of the window, with these events.
        fn frame(&mut self, edit: &mut ProjectGraph, events: Vec<egui::Event>) {
            self.time += 0.05;
            let input = egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(1280.0, 800.0))),
                time: Some(self.time),
                events,
                ..Default::default()
            };
            let system = System {
                nodes: &self.nodes,
                watch: None,
                warnings: &[],
                showing: Showing::Stopped,
            };
            let tab = &mut self.tab;
            let mut output = self.ctx.run_ui(input, |ui| {
                tab.show(ui, &system, None, Some(&mut *edit));
            });
            // Nothing is drawn: the fonts' textures are not needed.
            output.textures_delta.clear();
        }

        /// Presses or releases the left button at `pos`.
        fn button(pos: Pos2, pressed: bool) -> egui::Event {
            egui::Event::PointerButton {
                pos,
                button: PointerButton::Primary,
                pressed,
                modifiers: egui::Modifiers::NONE,
            }
        }

        /// Drags with the left button from `from` to `to`.
        fn drag(&mut self, edit: &mut ProjectGraph, from: Pos2, to: Pos2) {
            self.frame(edit, vec![egui::Event::PointerMoved(from)]);
            self.frame(edit, vec![Self::button(from, true)]);
            for step in 1..=10 {
                let at = from + (to - from) * (step as f32 / 10.0);
                self.frame(edit, vec![egui::Event::PointerMoved(at)]);
            }
            self.frame(edit, vec![Self::button(to, false)]);
            self.frame(edit, Vec::new());
        }

        /// Clicks with the left button at `at`.
        fn click(&mut self, edit: &mut ProjectGraph, at: Pos2) {
            self.frame(edit, vec![egui::Event::PointerMoved(at)]);
            self.frame(edit, vec![Self::button(at, true)]);
            self.frame(edit, vec![Self::button(at, false)]);
            self.frame(edit, Vec::new());
        }
    }

    fn socket(tab: &GraphTab, node: &str, output: bool, topic: &str) -> Pos2 {
        tab.sockets[&(node.to_owned(), output, topic.to_owned())]
    }

    #[test]
    fn dragging_an_output_to_an_input_wires_them() {
        let (tmp, mut edit) = project();
        let mut window = Window::new(&mut edit);
        let from = socket(&window.tab, "brain", true, "/cmd_vel");
        let to = socket(&window.tab, "safety", false, "/cmd_vel/in");
        window.drag(&mut edit, from, to);

        assert_eq!(window.tab.wiring, None);
        // safety_stop publishes /cmd_vel: the output follows the input.
        assert_eq!(
            edit.message,
            Some(Ok(
                "`brain` now publishes on /cmd_vel/in (instead of /cmd_vel): restart to apply"
                    .to_owned()
            ))
        );
        let yaml = std::fs::read_to_string(tmp.path().join(FILE_NAME)).unwrap();
        assert!(yaml.contains("cmd_vel: cmd_vel/in"), "{yaml}");
    }

    #[test]
    fn the_wheel_zooms_and_the_background_moves() {
        let (_tmp, mut edit) = project();
        let mut window = Window::new(&mut edit);
        let before = window.tab.camera;
        let at = Pos2::new(640.0, 760.0);
        let wheel = egui::Event::MouseWheel {
            unit: egui::MouseWheelUnit::Line,
            delta: vec2(0.0, 2.0),
            phase: egui::TouchPhase::Move,
            source: egui::MouseWheelSource::Wheel,
            modifiers: egui::Modifiers::NONE,
        };
        window.frame(&mut edit, vec![egui::Event::PointerMoved(at)]);
        window.frame(&mut edit, vec![wheel]);
        let zoomed = window.tab.camera;
        assert!(zoomed.zoom > before.zoom, "{before:?} → {zoomed:?}");

        // Dragging the background, below the nodes, moves the view.
        window.frame(&mut edit, Vec::new());
        let brain = window.tab.cards["brain"];
        window.drag(&mut edit, at, at + vec2(-100.0, -50.0));
        let moved = window.tab.cards["brain"].min - brain.min;
        assert!((moved - vec2(-100.0, -50.0)).length() < 1.0, "{moved:?}");
    }

    #[test]
    fn dragging_a_field_changes_the_parameter() {
        let (tmp, mut edit) = project();
        let mut window = Window::new(&mut edit);
        let field = window.tab.fields[&("brain".to_owned(), "speed".to_owned())];
        // speed goes from 0 to 1 m/s across the field: from 0.3 to 0.4.
        let from = field.center();
        window.drag(&mut edit, from, from + vec2(field.width() / 10.0, 0.0));
        let yaml = std::fs::read_to_string(tmp.path().join(FILE_NAME)).unwrap();
        assert!(yaml.contains("speed: 0.4"), "{yaml}");
        assert_eq!(
            edit.message,
            Some(Ok("brain.speed = 0.4 in robot.yaml".to_owned()))
        );
    }

    #[test]
    fn folding_a_node_keeps_its_header() {
        let (_tmp, mut edit) = project();
        let mut window = Window::new(&mut edit);
        let open = window.tab.cards["safety"];
        let fold = open.min + vec2(14.0, 13.0) * window.tab.camera.zoom;
        window.click(&mut edit, fold);
        assert!(window.tab.folded.contains("safety"));
        let folded = window.tab.cards["safety"];
        assert!(
            folded.height() < open.height() / 3.0,
            "{open:?} → {folded:?}"
        );
        let field = ("safety".to_owned(), "stop_distance".to_owned());
        assert!(!window.tab.fields.contains_key(&field));
    }
}

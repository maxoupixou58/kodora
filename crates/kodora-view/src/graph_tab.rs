//! The Graph tab, a node editor: the nodes are cards in a space that can
//! be moved and zoomed ([`crate::canvas`]), and the wires are topics, from
//! what a node publishes (a pin on its right side) to what another
//! listens to (a pin on its left side). The wires turn at right angles
//! and go around the nodes, as in a block diagram ([`crate::wires`]):
//! feedback loops pass below the nodes, with the name of their topic.
//! Problems found by the diagnosis are listed above the graph, and their
//! nodes outlined.
//!
//! In a project, the graph can be changed (see [`crate::graph_edit`]), with
//! the keys of Blender's node editor: Shift+A (or a right click in the
//! background, or "+ Node") adds a ready-made node or a new Python node
//! under the mouse, dragging a pin to another draws a wire, dragging a
//! wire off an input removes it, X removes the nodes (or the wire)
//! selected, H folds them, and Ctrl+Z undoes. A click selects a node,
//! Shift+click several, and dragging one moves them all; where they are
//! is kept in the project (`.kodora/graph.json`). The parameters are
//! changed in the cards: while the robot runs, at once, and they are
//! saved in robot.yaml too. The other changes apply when the robot starts
//! or restarts: until then, the graph shows robot.yaml.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};

use eframe::egui::{
    self, Align2, Color32, Key, KeyboardShortcut, Modifiers, PointerButton, Pos2, Rect, RichText,
    Sense, Stroke, TextEdit, Vec2, pos2, vec2,
};
use kodora_core::Node;
use kodora_core::diagnose::Warning;
use kodora_core::graph::NodeInfo;
use kodora_project::catalog;
use kodora_project::config::FILE_NAME;
use kodora_project::edit::Change;
use serde_json::Value as Json;

use crate::canvas::{self, Camera};
use crate::graph_edit::{self, Arrangement, LiveParam, Port, ProjectGraph};
use crate::layout;
use crate::node_card::{self, Card, FieldLook, Param, PortRow, Range, Socket, Spot};
use crate::panel::{self, Job, NodePanel, PanelAction};
use crate::style::{ERROR, GOOD, MUTED, WARNING};
use crate::watch::{Rate, TopicWatch};
use crate::wires;

/// A wire being drawn.
const DRAWING: Color32 = Color32::from_rgb(230, 230, 230);
/// The radius of a wire's turns.
const TURN: f32 = 10.0;
/// How close to a pin the pointer must be to drop a wire on it, in points.
const DROP: f32 = 14.0;
/// While a field is dragged, the running node gets its value this often.
const SEND_EVERY: Duration = Duration::from_millis(100);
/// A value just set is shown this long, or until the node has it.
const PENDING: Duration = Duration::from_secs(3);
/// Wires with messages are drawn again this often, to move their dots.
const ANIMATE_EVERY: Duration = Duration::from_millis(33);
/// The keys that undo and redo a change. egui ignores a Shift that the
/// shortcut does not name: redo is looked for first.
pub(crate) const UNDO: KeyboardShortcut = KeyboardShortcut::new(Modifiers::COMMAND, Key::Z);
pub(crate) const REDO: [KeyboardShortcut; 2] = [
    KeyboardShortcut::new(Modifiers::COMMAND.plus(Modifiers::SHIFT), Key::Z),
    KeyboardShortcut::new(Modifiers::COMMAND, Key::Y),
];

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
    /// Its corners: in the graph, then on the screen once drawn.
    path: Vec<Pos2>,
    /// The color of its messages' type, red when the types differ.
    color: Color32,
    hover: String,
}

/// The Add menu (Shift+A), open where the mouse was.
struct Adding {
    /// Its top left corner, on the screen.
    at: Pos2,
    /// Where the new node goes, in the graph.
    place: Pos2,
    search: String,
    /// The search field was given the keyboard.
    focused: bool,
}

/// What the Add menu adds.
enum Added {
    ReadyMade(String),
    Python(String),
}

/// The wires of the graph, and what is drawn on them.
#[derive(Default)]
struct Wires {
    list: Vec<DrawnWire>,
    /// Where wires of the same output part: a dot.
    junctions: Vec<(Pos2, Color32)>,
    /// The name of a topic on the longest level line of an output's wires:
    /// (its first wire, the line).
    labels: Vec<(usize, wires::Label)>,
}

#[derive(Default)]
pub struct GraphTab {
    camera: Camera,
    /// The whole graph was shown once: from then on, the user moves.
    framed: bool,
    /// The top left corner of each node, in the graph.
    places: BTreeMap<String, Pos2>,
    folded: BTreeSet<String>,
    /// The nodes selected (a click, Shift+click for more): dragging one
    /// moves them all; X removes them, H folds them.
    selected: BTreeSet<String>,
    /// The node selected last: its details are in the side panel.
    active: Option<String>,
    /// The wire selected with a click: X removes it.
    selected_wire: Option<(Port, Port)>,
    /// The project whose arrangement was read from `.kodora/graph.json`.
    arranged: Option<PathBuf>,
    /// The user moved or folded nodes since the arrangement was saved.
    rearranged: bool,
    /// The Add menu, while it is open.
    adding: Option<Adding>,
    /// Undo (`false`) or redo (`true`) was clicked in the toolbar.
    asked_undo: Option<bool>,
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
    /// Where each pin was drawn at the last frame: (node, output, topic).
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
        self.selected = BTreeSet::from([name.to_owned()]);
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
        let root = edit
            .as_deref()
            .and_then(ProjectGraph::root)
            .map(Path::to_path_buf);
        self.keep_arrangement(ui, root.as_deref());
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
        match edit {
            Some(edit) => {
                let ctx = ui.ctx().clone();
                if self.library
                    && let Some(file) = self.library(&ctx, edit)
                {
                    action = Some(GraphAction::OpenFile(file));
                }
                if let Some(file) = self.add_menu(&ctx, edit) {
                    action = Some(GraphAction::OpenFile(file));
                }
            }
            None => self.adding = None,
        }
        action
    }

    /// Reads where the nodes of a project were left, the first time it is
    /// shown, and saves where they are once the user moved or folded some
    /// and released the mouse. The graph works without: a file that
    /// cannot be written is left.
    fn keep_arrangement(&mut self, ui: &egui::Ui, root: Option<&Path>) {
        let Some(root) = root else {
            return;
        };
        if self.arranged.as_deref() != Some(root) {
            let arrangement = Arrangement::load(root);
            self.places = arrangement.places;
            self.folded = arrangement.folded;
            self.framed = false;
            self.rearranged = false;
            self.arranged = Some(root.to_path_buf());
            return;
        }
        if self.rearranged && !ui.input(|input| input.pointer.any_down()) {
            self.rearranged = false;
            let arrangement = Arrangement {
                places: self.places.clone(),
                folded: self.folded.clone(),
            };
            let _ = arrangement.save(root);
        }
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
                let (can_undo, can_redo) = edit.can_undo();
                if ui
                    .add_enabled(can_undo, egui::Button::new("Undo"))
                    .on_hover_text("undo the last change of robot.yaml made here (Ctrl+Z)")
                    .clicked()
                {
                    self.asked_undo = Some(false);
                }
                if ui
                    .add_enabled(can_redo, egui::Button::new("Redo"))
                    .on_hover_text("make the change undone again (Ctrl+Shift+Z)")
                    .clicked()
                {
                    self.asked_undo = Some(true);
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
                self.rearranged = true;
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

    /// The Add menu (Shift+A), while it is open: a search, the ready-made
    /// nodes that match it, and a new Python node of the name typed. Enter
    /// adds the first; Escape or a click elsewhere closes it. Returns the
    /// file of a new Python node, to open it.
    fn add_menu(&mut self, ctx: &egui::Context, edit: &mut ProjectGraph) -> Option<PathBuf> {
        let adding = self.adding.as_mut()?;
        let first_frame = !adding.focused;
        let mut chosen = None;
        let mut close = false;
        let menu = egui::Area::new(egui::Id::unique("kodora_add_menu"))
            .order(egui::Order::Foreground)
            .fixed_pos(adding.at)
            .constrain(true)
            .show(ctx, |ui| {
                egui::Frame::menu(ui.style()).show(ui, |ui| {
                    ui.set_width(300.0);
                    ui.label(RichText::new("Add a node").strong());
                    let search = ui.add(
                        TextEdit::singleline(&mut adding.search)
                            .hint_text("search, or the name of a new node")
                            .desired_width(f32::INFINITY),
                    );
                    if first_frame {
                        search.request_focus();
                        adding.focused = true;
                    }
                    let enter = ui.input(|input| input.key_pressed(Key::Enter));
                    close |= ui.input(|input| input.key_pressed(Key::Escape));
                    let typed = adding.search.trim().to_owned();
                    let query = typed.to_lowercase();
                    let cards: Vec<&catalog::Card> = catalog::cards()
                        .iter()
                        .filter(|card| {
                            [&card.name, &card.title]
                                .iter()
                                .any(|text| text.to_lowercase().contains(&query))
                        })
                        .collect();
                    ui.add_space(2.0);
                    for (index, card) in cards.iter().enumerate() {
                        // Enter adds the first: it is lit.
                        let first = index == 0 && !query.is_empty();
                        let entry = egui::Button::new(&card.title)
                            .right_text(RichText::new(format!("use: {}", card.name)).weak())
                            .selected(first)
                            .frame_when_inactive(first)
                            .min_size(vec2(ui.available_width(), 0.0));
                        let clicked = ui.add(entry).on_hover_text(&card.summary).clicked();
                        if clicked || (enter && first) {
                            chosen = Some(Added::ReadyMade(card.name.clone()));
                        }
                    }
                    if cards.is_empty() {
                        ui.colored_label(MUTED, "no ready-made node matches");
                    }
                    ui.separator();
                    let valid = kodora_core::names::check_node_name(&typed);
                    let label = if typed.is_empty() {
                        "New Python node: type its name above".to_owned()
                    } else {
                        format!("New Python node `{typed}`")
                    };
                    let first = cards.is_empty() && valid.is_ok();
                    let entry = egui::Button::new(label)
                        .selected(first)
                        .frame_when_inactive(first)
                        .min_size(vec2(ui.available_width(), 0.0));
                    let response = ui.add_enabled(valid.is_ok(), entry);
                    let response = match &valid {
                        Ok(()) => response.on_hover_text(format!(
                            "creates nodes/{typed}.py and opens it in the Code tab"
                        )),
                        Err(err) if !typed.is_empty() => {
                            response.on_disabled_hover_text(err.to_string())
                        }
                        Err(_) => response,
                    };
                    let enter_here = enter && cards.is_empty();
                    if valid.is_ok() && (response.clicked() || enter_here) {
                        chosen = Some(Added::Python(typed.clone()));
                    }
                    // Enter with nothing to add: the search goes on.
                    if search.lost_focus() && enter && chosen.is_none() {
                        search.request_focus();
                    }
                });
            });
        let place = adding.place;
        if !first_frame && menu.response.clicked_elsewhere() {
            close = true;
        }
        let mut opened = None;
        match chosen {
            Some(Added::ReadyMade(card)) => {
                if let Some(name) = edit.add_ready_made(&card) {
                    self.placed_new(name, place);
                }
                close = true;
            }
            Some(Added::Python(name)) => {
                if let Some(file) = edit.add_python_node(&name) {
                    self.placed_new(name, place);
                    opened = Some(file);
                }
                close = true;
            }
            None => {}
        }
        if close {
            self.adding = None;
        }
        opened
    }

    /// The node `name`, just added, goes to `place`, selected.
    fn placed_new(&mut self, name: String, place: Pos2) {
        self.places.insert(name.clone(), place);
        self.selected = BTreeSet::from([name.clone()]);
        self.active = Some(name);
        self.selected_wire = None;
        self.rearranged = true;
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
        // The keys are the graph's when no text is typed, and no window is
        // open over it.
        let typing = ui.ctx().egui_wants_keyboard_input() || self.library || self.adding.is_some();
        let undo = self.asked_undo.take().or_else(|| {
            if typing {
                // Ctrl+Z belongs to the text being typed.
                return None;
            }
            ui.input_mut(|input| {
                if REDO.iter().any(|keys| input.consume_shortcut(keys)) {
                    Some(true)
                } else {
                    input.consume_shortcut(&UNDO).then_some(false)
                }
            })
        });
        if let (Some(redo), Some(edit)) = (undo, edit.as_deref_mut()) {
            self.undo(ui.ctx(), redo, system, live, edit);
        }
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
        let mut cards = self.cards(&infos, system, edit.as_deref());
        self.place_new(&infos, &cards);
        let mut wires = self.wires_of(&mut cards, system);
        // A wire selected that no longer is.
        if let Some((output, input)) = &self.selected_wire
            && !wires
                .list
                .iter()
                .any(|wire| &wire.output == output && &wire.input == input)
        {
            self.selected_wire = None;
        }
        let home = !typing && ui.input(|input| input.key_pressed(Key::Home));
        if !self.framed || home {
            self.frame_all(area, &cards, &wires);
        }
        self.camera.navigate(ui, area, &background);
        if !typing && ui.input(|input| input.key_pressed(Key::N)) {
            self.sidebar = !self.sidebar;
        }
        let can_change = edit.as_deref().is_some_and(|edit| edit.robot().is_some());
        if !typing {
            let pressed = |key: Key, modifiers: Modifiers| {
                ui.input(|input| input.key_pressed(key) && input.modifiers == modifiers)
            };
            if pressed(Key::H, Modifiers::NONE) {
                self.fold_selection();
            }
            if let Some(edit) = edit.as_deref_mut()
                && can_change
                && (pressed(Key::X, Modifiers::NONE) || pressed(Key::Delete, Modifiers::NONE))
            {
                self.remove_selection(system.nodes, edit);
            }
            let pointer = ui.input(|input| input.pointer.latest_pos());
            if let Some(at) = pointer.filter(|at| area.contains(*at))
                && can_change
                && pressed(Key::A, Modifiers::SHIFT)
            {
                self.open_add_menu(area, at);
            }
        }

        // How to use the graph, written under the wires and the nodes.
        let mut hint = vec![
            "wheel: zoom · drag the background: move · Home: see all · click: select (Shift: \
             more) · H: fold · N: details",
        ];
        if can_change {
            hint.push(
                "Shift+A or right click: add · drag a pin to another: connect · drag a field: \
                 change it · X: remove · Ctrl+Z: undo",
            );
        }
        for (line, text) in hint.iter().rev().enumerate() {
            painter.text(
                area.left_bottom() + vec2(8.0, -8.0 - 16.0 * line as f32),
                Align2::LEFT_BOTTOM,
                *text,
                egui::FontId::proportional(12.0),
                MUTED,
            );
        }

        // The wires, under the nodes, with their dots and names.
        let camera = self.camera;
        for wire in &mut wires.list {
            for point in &mut wire.path {
                *point = camera.to_screen(area, *point);
            }
            wire.path = rounded(&wire.path, camera.size(TURN));
        }
        let pointer = ui.input(|input| input.pointer.latest_pos());
        let over_a_node = pointer.is_some_and(|at| self.cards.values().any(|r| r.contains(at)));
        let hovered_wire = pointer
            .filter(|_| !over_a_node && background.hovered() && self.wiring.is_none())
            .and_then(|at| {
                wires
                    .list
                    .iter()
                    .position(|wire| distance(&wire.path, at) < 6.0)
            });
        let time = ui.input(|input| input.time);
        let mut animated = false;
        for (index, wire) in wires.list.iter().enumerate() {
            let rate = system.watch.map(|watch| watch.rate(&wire.output.topic));
            let selected = self
                .selected_wire
                .as_ref()
                .is_some_and(|(output, input)| &wire.output == output && &wire.input == input);
            let lit = Some(index) == hovered_wire || selected;
            animated |= paint_wire(&painter, &camera, wire, rate, lit, time);
        }
        if animated {
            ui.ctx().request_repaint_after(ANIMATE_EVERY);
        }
        for (at, color) in &wires.junctions {
            painter.circle_filled(camera.to_screen(area, *at), camera.size(3.5), *color);
        }
        let mut action = None;
        // The names of the topics: the shortest lines first, they have the
        // least room to choose from.
        let mut labels = wires.labels.clone();
        labels.sort_by(|a, b| a.1.room().total_cmp(&b.1.room()));
        let mut taken = Vec::new();
        for (index, label) in labels {
            let wire = &wires.list[index];
            let line = (
                camera.to_screen(area, label.left),
                camera.to_screen(area, label.right),
            );
            let clicked = self.wire_label(ui, &painter, wire, line, &mut taken);
            if clicked.is_some() && system.watch.is_some() {
                action = clicked;
            }
        }
        self.wires = wires.list;

        let shift = ui.input(|input| input.modifiers.shift);
        if let Some(index) = hovered_wire {
            let wire = &self.wires[index];
            let topic = wire.output.topic.clone();
            let mut hover = wire.hover.clone();
            if can_change {
                hover.push_str("\nclick: select it, then X: remove it");
            }
            let response = background.clone().on_hover_text_at_pointer(hover);
            if response.double_clicked() && system.watch.is_some() {
                action = Some(GraphAction::OpenTopic(topic));
            } else if response.clicked() {
                self.selected_wire = Some((wire.output.clone(), wire.input.clone()));
                self.selected.clear();
            }
        } else if background.double_clicked() {
            self.framed = false;
        }
        if background.clicked() && hovered_wire.is_none() && !shift {
            self.active = None;
            self.selected.clear();
            self.selected_wire = None;
        }
        if background.secondary_clicked()
            && can_change
            && let Some(at) = background.interact_pointer_pos()
        {
            self.open_add_menu(area, at);
        }

        // The nodes, each above the ones before.
        let mut dragged = None;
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
            if response.dragged_by(PointerButton::Primary) {
                dragged = Some((card.name.clone(), response.drag_delta() / camera.zoom));
            } else if response.dragged_by(PointerButton::Middle) {
                self.camera.offset += response.drag_delta();
            }
            if response.drag_started_by(PointerButton::Primary) {
                self.pick(&card.name, shift, false);
            } else if response.clicked() {
                self.pick(&card.name, shift, true);
            }
            if response.double_clicked() {
                self.sidebar = true;
            }
            let selected = self.selected.contains(&card.name);
            card.paint(&painter, spot, folded, selected);

            let fold = ui.interact(
                spot.rect(card.fold_button()),
                id.with("fold"),
                Sense::click(),
            );
            if fold.on_hover_text("fold or unfold (H)").clicked() {
                if folded {
                    self.folded.remove(&card.name);
                } else {
                    self.folded.insert(card.name.clone());
                }
                self.rearranged = true;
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
                    let place = (rect, card.kind.color());
                    self.field(ui, place, info, param, live, edit.as_deref_mut());
                }
            }
            for (output, ports) in [(true, &card.outputs), (false, &card.inputs)] {
                for (index, port) in ports.iter().enumerate() {
                    let center = spot.point(card.socket(folded, output, index));
                    sockets.insert((card.name.clone(), output, port.topic.clone()), center);
                    if can_change {
                        self.socket(ui, &card.name, port, output, center);
                    }
                }
            }
        }
        // Dragging a node moves the nodes selected with it.
        if let Some((name, moved)) = dragged
            && moved != Vec2::ZERO
        {
            let moving: Vec<String> = if self.selected.contains(&name) {
                self.selected.iter().cloned().collect()
            } else {
                vec![name]
            };
            for name in moving {
                if let Some(place) = self.places.get_mut(&name) {
                    *place += moved;
                }
            }
            self.rearranged = true;
        }
        self.cards = drawn;
        self.sockets = sockets;
        self.fields = fields;

        match edit {
            Some(edit) => self.drop_wire(ui, &painter, &cards, system.nodes, edit),
            None => self.wiring = None,
        }

        action
    }

    /// A click on the node `name` (`clicked`), or the start of its drag.
    /// Shift adds it to the selection, or takes it out on a click.
    fn pick(&mut self, name: &str, shift: bool, clicked: bool) {
        self.selected_wire = None;
        if shift && clicked && self.selected.contains(name) {
            self.selected.remove(name);
            if self.active.as_deref() == Some(name) {
                self.active = self.selected.iter().next_back().cloned();
            }
            return;
        }
        if !shift && (clicked || !self.selected.contains(name)) {
            self.selected.clear();
        }
        self.selected.insert(name.to_owned());
        self.active = Some(name.to_owned());
    }

    /// Folds the nodes selected, or unfolds them when they all are (H).
    fn fold_selection(&mut self) {
        let fold = self.selected.iter().any(|name| !self.folded.contains(name));
        for name in &self.selected {
            if fold {
                self.folded.insert(name.clone());
            } else {
                self.folded.remove(name);
            }
        }
        self.rearranged |= !self.selected.is_empty();
    }

    /// Removes the wire selected, or else the nodes selected, from
    /// robot.yaml (X), as one change to undo.
    fn remove_selection(&mut self, nodes: &[NodeInfo], edit: &mut ProjectGraph) {
        let Some(robot) = edit.robot().cloned() else {
            return;
        };
        if let Some((output, input)) = self.selected_wire.take() {
            match graph_edit::disconnect(&robot, nodes, &output, &input) {
                Ok((change, done)) => edit.apply(&change, done),
                Err(why) => edit.message = Some(Err(why)),
            }
            return;
        }
        let (removed, kept): (Vec<String>, Vec<String>) = self
            .selected
            .iter()
            .cloned()
            .partition(|name| edit.config(name).is_some());
        let mark = edit.undo_mark();
        for name in &removed {
            let change = Change::RemoveNode { name: name.clone() };
            edit.apply(&change, String::new());
            if matches!(edit.message, Some(Err(_))) {
                // Its error stays; the nodes removed before are one change.
                edit.join_since(mark);
                return;
            }
        }
        edit.join_since(mark);
        let mut said = Vec::new();
        match removed.as_slice() {
            [] => {}
            [one] => said.push(format!("removed `{one}` (its file stays) · Ctrl+Z: undo")),
            more => said.push(format!(
                "removed {} (their files stay) · Ctrl+Z: undo",
                graph_edit::names(more)
            )),
        }
        for name in &kept {
            said.push(if name == kodora_project::plan::SIMULATOR {
                "the simulator stays: it is the `simulator:` part of robot.yaml".to_owned()
            } else {
                format!("`{name}` stays: robot.yaml does not run it")
            });
        }
        if said.is_empty() {
            return;
        }
        let text = said.join("; ");
        edit.message = Some(if removed.is_empty() {
            Err(text)
        } else {
            Ok(text)
        });
        for name in &removed {
            self.selected.remove(name);
            if self.active.as_ref() == Some(name) {
                self.active = None;
            }
        }
    }

    /// Opens the Add menu at `at`, a point of `area` on the screen.
    fn open_add_menu(&mut self, area: Rect, at: Pos2) {
        // The mouse on the header of the new node.
        let place = self.camera.to_graph(area, at) - vec2(node_card::WIDTH / 2.0, 13.0);
        self.adding = Some(Adding {
            at,
            place,
            search: String::new(),
            focused: false,
        });
    }

    /// Undoes (or redoes, `redo`) the last change of robot.yaml; the
    /// running node gets the value of a parameter back.
    fn undo(
        &mut self,
        ctx: &egui::Context,
        redo: bool,
        system: &System<'_>,
        live: Option<&Arc<Node>>,
        edit: &mut ProjectGraph,
    ) {
        let live = live.filter(|_| system.showing == Showing::Running);
        let set = if redo {
            edit.redo(live.is_some())
        } else {
            edit.undo(live.is_some())
        };
        // The values just set are no longer the ones to show.
        self.pending.clear();
        let (Some((node, param, value)), Some(running)) = (set, live) else {
            return;
        };
        if let Some(info) = system.nodes.iter().find(|info| info.name == node) {
            self.job = Some(panel::set_param(ctx, running, info, &param, value.clone()));
            self.pending.insert((node, param), (value, Instant::now()));
        }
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
    fn frame_all(&mut self, area: Rect, cards: &[Card], wires: &Wires) {
        let rects = cards.iter().filter_map(|card| {
            let at = self.places.get(&card.name)?;
            let folded = self.folded.contains(&card.name);
            Some(Rect::from_min_size(*at, card.size(folded)))
        });
        // The lanes of the loops, below or above the nodes, too.
        let lines = wires
            .list
            .iter()
            .flat_map(|wire| &wire.path)
            .map(|point| Rect::from_center_size(*point, Vec2::ZERO));
        if let Some(all) = canvas::bounds(rects.chain(lines)) {
            self.camera.fit(area, all);
            self.framed = true;
        }
    }

    /// The wires between the cards, in the graph: from every node that
    /// publishes a topic to every other node that listens to it, around
    /// the nodes. The sockets of `cards` with a wire are marked connected.
    fn wires_of(&self, cards: &mut [Card], system: &System<'_>) -> Wires {
        let folded = |card: &Card| self.folded.contains(&card.name);
        let rects: Vec<Rect> = cards
            .iter()
            .map(|card| {
                let at = self.places.get(&card.name).copied().unwrap_or(Pos2::ZERO);
                Rect::from_min_size(at, card.size(folded(card)))
            })
            .collect();
        let mut requests = Vec::new();
        let mut list = Vec::new();
        let mut plugged = Vec::new();
        // A net per topic: its wires may share their way.
        let mut nets: BTreeMap<&str, usize> = BTreeMap::new();
        for (from_index, from) in cards.iter().enumerate() {
            for (out_index, out) in from.outputs.iter().enumerate() {
                let count = nets.len();
                let net = *nets.entry(out.topic.as_str()).or_insert(count);
                for (to_index, to) in cards.iter().enumerate() {
                    let Some(in_index) = to.inputs.iter().position(|i| i.topic == out.topic) else {
                        continue;
                    };
                    if to_index == from_index {
                        continue;
                    }
                    let input = &to.inputs[in_index];
                    let known = out.type_name != "?" && input.type_name != "?";
                    let mismatch = known && out.type_name != input.type_name;
                    let color = if mismatch {
                        ERROR
                    } else {
                        node_card::type_color(&out.type_name)
                    };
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
                    requests.push(wires::Wire {
                        net,
                        from: rects[from_index].min + from.socket(folded(from), true, out_index),
                        from_card: from_index,
                        to: rects[to_index].min + to.socket(folded(to), false, in_index),
                        to_card: to_index,
                    });
                    list.push(DrawnWire {
                        output: Port::new(&from.name, &out.topic),
                        input: Port::new(&to.name, &input.topic),
                        path: Vec::new(),
                        color,
                        hover,
                    });
                    plugged.push([(from_index, true, out_index), (to_index, false, in_index)]);
                }
            }
        }
        for (card, output, index) in plugged.into_iter().flatten() {
            let ports = if output {
                &mut cards[card].outputs
            } else {
                &mut cards[card].inputs
            };
            ports[index].connected = true;
        }
        let routes = wires::route(&rects, &requests);
        for (wire, path) in list.iter_mut().zip(routes.paths) {
            wire.path = path;
        }
        // The dots of a net take the color of its first wire.
        let first = |net: usize| requests.iter().position(|wire| wire.net == net);
        let junctions = routes
            .junctions
            .iter()
            .filter_map(|(net, at)| Some((*at, list[first(*net)?].color)))
            .collect();
        Wires {
            list,
            junctions,
            labels: routes.labels,
        }
    }

    /// The name of the topic of `wire`, written on it at `at` if it fits
    /// in `room` (on the screen). Returns the topic when it is clicked.
    /// The name of a wire's topic, on its line from `left` to `right`
    /// (on the screen): in the middle, or slid along the line away from
    /// the names already `taken`. Left out where there is no room.
    fn wire_label(
        &self,
        ui: &egui::Ui,
        painter: &egui::Painter,
        wire: &DrawnWire,
        (left, right): (Pos2, Pos2),
        taken: &mut Vec<Rect>,
    ) -> Option<GraphAction> {
        let font = self.camera.font(11.0);
        let text = painter.layout_no_wrap(wire.output.topic.clone(), font, wire.color);
        let size = text.size() + vec2(self.camera.size(14.0), self.camera.size(5.0));
        let space = self.camera.size(4.0);
        let rect = place_label((left, right), size, space, taken)?;
        taken.push(rect);
        let corner = (size.y / 2.0).min(255.0) as u8;
        painter.rect(
            rect,
            corner,
            canvas::BACKGROUND,
            Stroke::new(1.0, wire.color),
            egui::StrokeKind::Inside,
        );
        painter.galley(rect.center() - text.size() / 2.0, text, wire.color);
        let id = ui
            .scope_id()
            .with(("graph_wire_label", &wire.output.node, &wire.output.topic));
        let response = ui
            .interact(rect, id, Sense::click())
            .on_hover_text(&wire.hover);
        response
            .clicked()
            .then(|| GraphAction::OpenTopic(wire.output.topic.clone()))
    }

    /// The field of a parameter: dragged, clicked to type, or reset with
    /// a right click.
    fn field(
        &mut self,
        ui: &mut egui::Ui,
        (rect, accent): (Rect, Color32),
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
        let mut before = param.value.clone();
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
                    value: String::new(),
                    filled: None,
                    hovered,
                    arrows: false,
                    switch: Some(*on),
                    accent,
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
                    switch: None,
                    accent,
                }
            }
            Json::Number(number) => {
                let value = number.as_f64().unwrap_or_default();
                let range = Range::of(about, &param.value);
                if let Some((start, value)) =
                    self.drag_number(ui, &response, info, &param.name, (value, &range), live)
                {
                    before = start;
                    new = Some(value);
                }
                hover.push_str("drag: change it (Shift: finer) · click: type it");
                let unit = about.and_then(|about| about.unit.as_deref());
                let look = FieldLook {
                    name: &param.name,
                    value: node_card::number_text(value, range.integer, unit),
                    filled: range.filled(value),
                    hovered,
                    arrows: true,
                    switch: None,
                    accent,
                };
                if response.clicked() {
                    // ◂ and ▸ at the ends of the value's box change it by
                    // a step.
                    let at = response.interact_pointer_pos().unwrap_or(rect.center());
                    let value_box = node_card::value_box(ui.painter(), &self.camera, rect, &look);
                    let side = self.camera.size(node_card::ARROW + 2.0);
                    let step = range.step(value);
                    let inside = value_box.y_range().contains(at.y);
                    if inside && (value_box.min.x..value_box.min.x + side).contains(&at.x) {
                        new = Some(number_json(range.clamp(value - step), &param.value));
                    } else if inside && (value_box.max.x - side..value_box.max.x).contains(&at.x) {
                        new = Some(number_json(range.clamp(value + step), &param.value));
                    } else {
                        self.start_typing(node, &param.name, panel::value_text(&param.value));
                    }
                }
                look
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
                    switch: None,
                    accent,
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
            let values = (before, new);
            self.commit(
                ui.ctx(),
                info,
                &param.name,
                values,
                live,
                edit.as_deref_mut(),
            );
        }
        if reset && let Some(edit) = edit {
            self.reset(ui.ctx(), info, param, live, edit);
        }
    }

    /// Dragging a number field, which shows `value` in `range`. Returns
    /// the values before and after when the drag ends; meanwhile, the
    /// running node gets the value a few times a second.
    fn drag_number(
        &mut self,
        ui: &egui::Ui,
        response: &egui::Response,
        info: &NodeInfo,
        param: &str,
        (value, range): (f64, &Range),
        live: Option<&Arc<Node>>,
    ) -> Option<(Json, Json)> {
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
            let values = (
                number_json(drag.start, &current),
                number_json(drag.now, &current),
            );
            return (drag.now != drag.start).then_some(values);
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
        // Checked as the node checks it: a value that it would refuse is
        // neither sent nor saved in robot.yaml.
        match kodora_core::check_param_value(&info.name, &param.name, &param.value, new) {
            Ok(new) => {
                let values = (param.value.clone(), new);
                self.commit(ui.ctx(), info, &param.name, values, live, edit);
            }
            Err(error) => {
                let doing = format!("setting {}", param.name);
                self.job = Some(Job::done(doing, Err(panel::error_text(error))));
            }
        }
    }

    /// Keeps the value `new` of `param`, which was `before`: set in the
    /// running node (`live`) and saved in robot.yaml.
    fn commit(
        &mut self,
        ctx: &egui::Context,
        info: &NodeInfo,
        param: &str,
        (before, new): (Json, Json),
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
            value: new.clone(),
        };
        if live.is_some() {
            let done = format!("{node}.{param} = {shown}, saved in robot.yaml");
            let live = LiveParam {
                node: node.clone(),
                param: param.to_owned(),
                before,
                after: new,
            };
            edit.apply_live(&change, done, live);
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
                let set = panel::set_param(ctx, running, info, &param.name, default.clone());
                self.job = Some(set);
                let done = format!("{node}.{} back to the value of its code", param.name);
                let live = LiveParam {
                    node: node.clone(),
                    param: param.name.clone(),
                    before: param.value.clone(),
                    after: default,
                };
                edit.apply_live(&change, done, live);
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

    /// A pin that starts a wire when dragged.
    fn socket(&mut self, ui: &egui::Ui, node: &str, port: &PortRow, output: bool, center: Pos2) {
        let id = ui
            .scope_id()
            .with(("graph_socket", node, output, &port.topic));
        let side = self.camera.size(node_card::SOCKET * 3.0).max(12.0);
        let hit = Rect::from_center_size(center, Vec2::splat(side));
        let hover = if output {
            "drag to the pin of another node: it will listen to this"
        } else {
            "drag to the pin of another node: this will listen to it · drag a wire off to remove it"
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
        // The end that stays, and the kind of pin to drop on.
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
        for (_, center, type_name) in ends.iter().filter(|end| fits(&end.2)) {
            let socket = Socket {
                type_name,
                connected: true,
                lit: true,
            };
            node_card::paint_socket(painter, &self.camera, *center, &socket);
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
            // Out, across at the middle, in: as the wire will be.
            let middle = (from.x + to.x) / 2.0;
            let path = [from, pos2(middle, from.y), pos2(middle, to.y), to];
            let path = rounded(&path, self.camera.size(TURN));
            painter.add(egui::Shape::line(path, Stroke::new(2.0, DRAWING)));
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
        // Taken off and dropped elsewhere: two changes, undone together.
        let mark = edit.undo_mark();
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
        edit.join_since(mark);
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

/// Where a label of `size` goes on the level line from `left` to `right`:
/// in the middle, or slid along the line until it is `space` away from
/// every label `taken`. None where the line is too short or full.
fn place_label(
    (left, right): (Pos2, Pos2),
    size: Vec2,
    space: f32,
    taken: &[Rect],
) -> Option<Rect> {
    // Keep the ends of the line, where it turns, free.
    let room = 3.0 * space + size.x / 2.0;
    let (low, high) = (left.x + room, right.x - room);
    if low > high {
        return None;
    }
    let middle = (low + high) / 2.0;
    let step = size.x / 2.0 + space;
    (0..64)
        .map(|k| {
            let distance = ((k + 1) / 2) as f32 * step;
            if k % 2 == 0 {
                middle + distance
            } else {
                middle - distance
            }
        })
        .filter(|x| (low..=high).contains(x))
        .map(|x| Rect::from_center_size(pos2(x, left.y), size))
        .find(|rect| {
            let around = rect.expand(space * 0.75);
            !taken.iter().any(|other| other.intersects(around))
        })
}

/// How far the point `at` is from the line through `path`, in points.
fn distance(path: &[Pos2], at: Pos2) -> f32 {
    path.windows(2)
        .map(|line| {
            let (a, b) = (line[0], line[1]);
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

/// `path` with its corners rounded, as arcs of `radius` (smaller where
/// the lines are short).
fn rounded(path: &[Pos2], radius: f32) -> Vec<Pos2> {
    let Some((first, last)) = path.first().zip(path.last()) else {
        return Vec::new();
    };
    let mut points = vec![*first];
    for corner in path.windows(3) {
        let (before, at, after) = (corner[0], corner[1], corner[2]);
        let r = radius
            .min(before.distance(at) / 2.0)
            .min(at.distance(after) / 2.0);
        let start = at + (before - at).normalized() * r;
        let end = at + (after - at).normalized() * r;
        // A quadratic curve from `start` to `end`, pulled by the corner.
        for step in 0..=6 {
            let t = step as f32 / 6.0;
            let point = start.to_vec2() * (1.0 - t) * (1.0 - t)
                + at.to_vec2() * 2.0 * t * (1.0 - t)
                + end.to_vec2() * t * t;
            points.push(point.to_pos2());
        }
    }
    if path.len() > 1 {
        points.push(*last);
    }
    points
}

/// The part of `path` from `start` to `end`, counted along it.
fn part(path: &[Pos2], start: f32, end: f32) -> Vec<Pos2> {
    let mut points = Vec::new();
    let mut walked = 0.0;
    for line in path.windows(2) {
        let (a, b) = (line[0], line[1]);
        let length = a.distance(b);
        let (from, to) = (walked, walked + length);
        walked = to;
        if length <= 0.0 || to < start || from > end {
            continue;
        }
        let point = |at: f32| a + (b - a) * ((at - from) / length).clamp(0.0, 1.0);
        if points.is_empty() {
            points.push(point(start.max(from)));
        }
        points.push(point(end.min(to)));
    }
    points
}

/// Draws a wire. While messages go through it, short dashes run along
/// it. Returns whether it moves, to draw it again soon.
fn paint_wire(
    painter: &egui::Painter,
    camera: &Camera,
    wire: &DrawnWire,
    rate: Option<Rate>,
    lit: bool,
    time: f64,
) -> bool {
    let mut color = wire.color;
    let mut width = camera.size(2.5).max(1.5);
    let flowing = matches!(rate, Some(Rate::Hz(_) | Rate::Slow));
    if rate.is_some() && !flowing {
        // The robot runs, but nothing goes through: a pale wire.
        color = color.gamma_multiply(0.35);
    }
    if lit {
        width += 1.5;
        color = color.lerp_to_gamma(Color32::WHITE, 0.3);
    }
    painter.add(egui::Shape::line(
        wire.path.clone(),
        Stroke::new(width, color),
    ));
    if !flowing {
        return false;
    }
    let length = wires::length(&wire.path);
    let gap = camera.size(40.0).max(14.0);
    let dash = camera.size(8.0).max(4.0);
    // The dashes move at 50 units of the graph per second.
    let offset = (time * f64::from(camera.size(50.0))) % f64::from(gap);
    let light = Stroke::new(width + 0.5, color.lerp_to_gamma(Color32::WHITE, 0.45));
    let mut start = offset as f32 - gap;
    while start < length {
        let points = part(&wire.path, start.max(0.0), (start + dash).min(length));
        if points.len() > 1 {
            painter.add(egui::Shape::line(points, light));
        }
        start += gap;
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

    /// Reads robot.yaml again, as it is now.
    fn reread(tmp: &tempfile::TempDir, edit: &mut ProjectGraph) {
        let yaml = std::fs::read_to_string(tmp.path().join(FILE_NAME)).unwrap();
        let ctx = egui::Context::default();
        let deadline = Instant::now() + Duration::from_secs(10);
        while edit.planned().is_none_or(|planned| planned.yaml != yaml) {
            assert!(Instant::now() < deadline, "robot.yaml never read again");
            edit.refresh(&ctx);
            std::thread::sleep(Duration::from_millis(10));
        }
    }

    /// The Graph tab in a window without screen.
    struct Window {
        ctx: egui::Context,
        time: f64,
        tab: GraphTab,
        nodes: Vec<NodeInfo>,
        /// The keys held: Shift, Ctrl…
        modifiers: Modifiers,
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
                modifiers: Modifiers::NONE,
            };
            window.frame(edit, Vec::new());
            window.frame(edit, Vec::new());
            window
        }

        /// One frame of the window, with these events.
        fn frame(&mut self, edit: &mut ProjectGraph, events: Vec<egui::Event>) {
            self.time += 0.05;
            let mut events = events;
            events.insert(0, egui::Event::ModifiersChanged(self.modifiers));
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

        /// Presses `key` with `modifiers` held.
        fn key(&mut self, edit: &mut ProjectGraph, key: Key, modifiers: Modifiers) {
            self.modifiers = modifiers;
            let event = |pressed| egui::Event::Key {
                key,
                physical_key: None,
                pressed,
                repeat: false,
                modifiers,
            };
            self.frame(edit, vec![event(true)]);
            self.frame(edit, vec![event(false)]);
            self.modifiers = Modifiers::NONE;
            self.frame(edit, Vec::new());
        }

        /// Types `text`.
        fn type_text(&mut self, edit: &mut ProjectGraph, text: &str) {
            self.frame(edit, vec![egui::Event::Text(text.to_owned())]);
        }

        /// The middle of the header of the node `name`, on the screen.
        fn header(&self, name: &str) -> Pos2 {
            let card = self.tab.cards[name];
            pos2(card.center().x, card.min.y + 13.0 * self.tab.camera.zoom)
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

        /// Clicks at `at` with Shift held.
        fn shift_click(&mut self, edit: &mut ProjectGraph, at: Pos2) {
            self.modifiers = Modifiers::SHIFT;
            self.click(edit, at);
            self.modifiers = Modifiers::NONE;
        }
    }

    fn socket(tab: &GraphTab, node: &str, output: bool, topic: &str) -> Pos2 {
        tab.sockets[&(node.to_owned(), output, topic.to_owned())]
    }

    #[test]
    fn names_on_lanes_side_by_side_do_not_cover_each_other() {
        let size = vec2(60.0, 16.0);
        let line = |y: f32| (pos2(0.0, y), pos2(400.0, y));
        let mut taken = Vec::new();
        for y in [100.0, 110.0, 120.0] {
            let rect = place_label(line(y), size, 4.0, &taken).expect("room");
            assert!(taken.iter().all(|other: &Rect| !other.intersects(rect)));
            taken.push(rect);
        }
        // The first one is in the middle, the others beside it.
        assert_eq!(taken[0].center().x, 200.0);
        assert_ne!(taken[1].center().x, 200.0);
        // No name on a line too short for it.
        assert_eq!(
            place_label((pos2(0.0, 0.0), pos2(50.0, 0.0)), size, 4.0, &[]),
            None
        );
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

    #[test]
    fn x_removes_the_selected_node_and_ctrl_z_puts_it_back() {
        let (tmp, mut edit) = project();
        let original = std::fs::read_to_string(tmp.path().join(FILE_NAME)).unwrap();
        let mut window = Window::new(&mut edit);
        let safety = window.header("safety");
        window.click(&mut edit, safety);
        assert_eq!(window.tab.selected, BTreeSet::from(["safety".to_owned()]));
        window.key(&mut edit, Key::X, Modifiers::NONE);

        let yaml = std::fs::read_to_string(tmp.path().join(FILE_NAME)).unwrap();
        assert!(!yaml.contains("safety"), "{yaml}");
        assert_eq!(
            edit.message,
            Some(Ok(
                "removed `safety` (its file stays) · Ctrl+Z: undo".to_owned()
            ))
        );
        assert!(window.tab.selected.is_empty());

        window.key(&mut edit, Key::Z, Modifiers::COMMAND);
        let yaml = std::fs::read_to_string(tmp.path().join(FILE_NAME)).unwrap();
        assert_eq!(yaml, original);
        window.key(&mut edit, Key::Z, Modifiers::COMMAND.plus(Modifiers::SHIFT));
        let yaml = std::fs::read_to_string(tmp.path().join(FILE_NAME)).unwrap();
        assert!(!yaml.contains("safety"), "redone: {yaml}");
    }

    #[test]
    fn shift_click_selects_several_nodes_that_move_and_fold_together() {
        let (_tmp, mut edit) = project();
        let mut window = Window::new(&mut edit);
        let (brain, safety) = (window.header("brain"), window.header("safety"));
        window.click(&mut edit, brain);
        window.shift_click(&mut edit, safety);
        let both = BTreeSet::from(["brain".to_owned(), "safety".to_owned()]);
        assert_eq!(window.tab.selected, both);
        assert_eq!(window.tab.active.as_deref(), Some("safety"));

        // Dragging one moves both.
        let before = window.tab.places.clone();
        window.drag(&mut edit, brain, brain + vec2(60.0, 30.0));
        let zoom = window.tab.camera.zoom;
        for name in ["brain", "safety"] {
            let moved = window.tab.places[name] - before[name];
            assert!(
                (moved - vec2(60.0, 30.0) / zoom).length() < 0.5,
                "{name}: {moved:?}"
            );
        }
        assert_eq!(window.tab.selected, both);

        // H folds them, then unfolds them.
        window.key(&mut edit, Key::H, Modifiers::NONE);
        assert_eq!(window.tab.folded, both);
        window.key(&mut edit, Key::H, Modifiers::NONE);
        assert!(window.tab.folded.is_empty());

        // Shift+click on a node selected takes it out; a click in the
        // background takes them all out.
        let safety = window.header("safety");
        window.shift_click(&mut edit, safety);
        assert_eq!(window.tab.selected, BTreeSet::from(["brain".to_owned()]));
        window.click(&mut edit, pos2(640.0, 760.0));
        assert!(window.tab.selected.is_empty());
        assert_eq!(window.tab.active, None);
    }

    #[test]
    fn shift_a_adds_a_node_under_the_mouse() {
        let (tmp, mut edit) = project();
        let mut window = Window::new(&mut edit);
        let at = pos2(640.0, 700.0);
        window.frame(&mut edit, vec![egui::Event::PointerMoved(at)]);
        window.key(&mut edit, Key::A, Modifiers::SHIFT);
        assert!(window.tab.adding.is_some(), "the Add menu is open");
        window.type_text(&mut edit, "safety");
        window.key(&mut edit, Key::Enter, Modifiers::NONE);

        assert!(window.tab.adding.is_none(), "the Add menu is closed");
        let yaml = std::fs::read_to_string(tmp.path().join(FILE_NAME)).unwrap();
        assert!(
            yaml.contains("safety_stop:\n    use: safety_stop"),
            "{yaml}"
        );
        // Its header is under the mouse.
        let area = Rect::from_min_size(Pos2::ZERO, vec2(1280.0, 800.0));
        let place = window.tab.places["safety_stop"];
        let header = place + vec2(node_card::WIDTH / 2.0, 13.0);
        let pointer = window.tab.camera.to_graph(area, at);
        assert!(header.distance(pointer) < 40.0, "{header:?} {pointer:?}");
        assert_eq!(window.tab.active.as_deref(), Some("safety_stop"));

        // A right click in the background opens it too; a name that no
        // ready-made node has makes a new Python node; Escape closes it.
        window.frame(&mut edit, vec![egui::Event::PointerMoved(at)]);
        let right = |pressed| egui::Event::PointerButton {
            pos: at,
            button: PointerButton::Secondary,
            pressed,
            modifiers: Modifiers::NONE,
        };
        window.frame(&mut edit, vec![right(true)]);
        window.frame(&mut edit, vec![right(false)]);
        window.frame(&mut edit, Vec::new());
        assert!(window.tab.adding.is_some(), "the Add menu is open again");
        window.key(&mut edit, Key::Escape, Modifiers::NONE);
        assert!(window.tab.adding.is_none());
        // A click elsewhere closes it too, and Enter without a search adds
        // nothing.
        window.key(&mut edit, Key::A, Modifiers::SHIFT);
        window.key(&mut edit, Key::Enter, Modifiers::NONE);
        assert!(window.tab.adding.is_some(), "nothing chosen");
        window.click(&mut edit, pos2(100.0, 760.0));
        assert!(window.tab.adding.is_none(), "closed by a click elsewhere");
        let yaml = std::fs::read_to_string(tmp.path().join(FILE_NAME)).unwrap();
        assert_eq!(yaml.matches("use: avoid").count(), 1, "{yaml}");

        window.key(&mut edit, Key::A, Modifiers::SHIFT);
        window.type_text(&mut edit, "pilot");
        window.key(&mut edit, Key::Enter, Modifiers::NONE);
        assert!(tmp.path().join("nodes").join("pilot.py").is_file());
        let yaml = std::fs::read_to_string(tmp.path().join(FILE_NAME)).unwrap();
        assert!(yaml.contains("pilot:\n    run: nodes/pilot.py"), "{yaml}");
    }

    #[test]
    fn a_parameter_dragged_is_undone_with_ctrl_z() {
        let (tmp, mut edit) = project();
        let original = std::fs::read_to_string(tmp.path().join(FILE_NAME)).unwrap();
        let mut window = Window::new(&mut edit);
        let field = window.tab.fields[&("brain".to_owned(), "speed".to_owned())];
        let from = field.center();
        window.drag(&mut edit, from, from + vec2(field.width() / 10.0, 0.0));
        let yaml = std::fs::read_to_string(tmp.path().join(FILE_NAME)).unwrap();
        assert!(yaml.contains("speed: 0.4"), "{yaml}");

        window.key(&mut edit, Key::Z, Modifiers::COMMAND);
        let yaml = std::fs::read_to_string(tmp.path().join(FILE_NAME)).unwrap();
        assert_eq!(yaml, original);
        assert_eq!(
            edit.message,
            Some(Ok("undone: setting brain.speed to 0.4".to_owned()))
        );
    }

    #[test]
    fn a_typed_value_that_does_not_fit_is_neither_sent_nor_saved() {
        let (tmp, mut edit) = project();
        let read = || std::fs::read_to_string(tmp.path().join(FILE_NAME)).unwrap();
        let original = read();
        let mut window = Window::new(&mut edit);
        // Looked up each time: a message above the graph moves it down.
        let type_value = |window: &mut Window, edit: &mut ProjectGraph, text: &str| {
            let field = window.tab.fields[&("brain".to_owned(), "speed".to_owned())];
            window.click(edit, field.center());
            window.key(edit, Key::A, Modifiers::COMMAND);
            window.type_text(edit, text);
            window.key(edit, Key::Enter, Modifiers::NONE);
        };

        type_value(&mut window, &mut edit, "fast");
        assert_eq!(read(), original, "a text is not a speed");
        let job = window.tab.job.as_ref().expect("the refusal is shown");
        let error = job.outcome().unwrap().unwrap_err();
        assert!(
            error.starts_with("error[KD0907]: the parameter `speed` of node `brain` is a number"),
            "{error}"
        );

        // A number as people write it, with a decimal comma.
        type_value(&mut window, &mut edit, "0,5");
        assert!(read().contains("speed: 0.5"), "{}", read());
    }

    #[test]
    fn a_wire_clicked_is_selected_and_x_removes_it() {
        let (tmp, mut edit) = project();
        let mut window = Window::new(&mut edit);
        let from = socket(&window.tab, "brain", true, "/cmd_vel");
        let to = socket(&window.tab, "safety", false, "/cmd_vel/in");
        window.drag(&mut edit, from, to);
        reread(&tmp, &mut edit);
        let wired = std::fs::read_to_string(tmp.path().join(FILE_NAME)).unwrap();

        let mut window = Window::new(&mut edit);
        let wire = window.tab.wires[0].clone();
        assert_eq!(wire.input, Port::new("safety", "/cmd_vel/in"));
        // Just after the output: away from the nodes and the topic's name.
        let on_it = part(&wire.path, 24.0, 25.0)[0];
        window.click(&mut edit, on_it);
        assert_eq!(
            window.tab.selected_wire,
            Some((wire.output.clone(), wire.input.clone()))
        );
        window.key(&mut edit, Key::Delete, Modifiers::NONE);
        assert_eq!(
            edit.message,
            Some(Ok(
                "`safety` now listens to /safety/cmd_vel/in, and no longer hears `brain`: \
                 restart to apply"
                    .to_owned()
            ))
        );
        window.key(&mut edit, Key::Z, Modifiers::COMMAND);
        let yaml = std::fs::read_to_string(tmp.path().join(FILE_NAME)).unwrap();
        assert_eq!(yaml, wired);
    }

    #[test]
    fn where_the_nodes_were_left_is_kept() {
        let (tmp, mut edit) = project();
        let mut window = Window::new(&mut edit);
        let brain = window.header("brain");
        window.drag(&mut edit, brain, brain + vec2(-80.0, 120.0));
        let safety = window.tab.cards["safety"].min + vec2(14.0, 13.0) * window.tab.camera.zoom;
        window.click(&mut edit, safety);
        assert!(window.tab.folded.contains("safety"));
        assert!(tmp.path().join(".kodora").join("graph.json").is_file());

        // The project opened again: the nodes are where they were.
        let again = Window::new(&mut edit);
        for name in ["brain", "safety"] {
            let (before, now) = (window.tab.places[name], again.tab.places[name]);
            assert!(before.distance(now) < 1.0, "{name}: {before:?} → {now:?}");
        }
        assert_eq!(again.tab.folded, window.tab.folded);
    }
}

//! The Build tab: the robot made of parts, in 3D, with the library of
//! parts beside it. The first part dropped is the robot's base, the
//! reference the others are fixed on; each part dropped next is written
//! in robot.yaml's `parts:` where it was dropped (Ctrl+Z undoes it): on
//! the part under the pointer, against its face (see `placing`). A click
//! selects a part, a drag moves the part selected. The robot shown is the
//! one `kd run` builds from robot.yaml, so what is seen here is what is
//! simulated.

use std::collections::BTreeSet;
use std::path::Path;

use eframe::egui::{
    self, Color32, FontId, Key, Modifiers, Pos2, Rect, RichText, Sense, Stroke, Vec2,
    text::LayoutJob, vec2,
};
use kodora_core::msgs::Pose;
use kodora_parts::{
    Assembly, CATEGORIES, Entry, JointKind, Library, Material, Part, SHAPES, Sizes, shape_part,
};
use kodora_project::edit::Change;
use kodora_sim::{Block3, Frame3, RobotLook};

use crate::build_card::{self, CardAction};
use crate::graph_edit::{ProjectGraph, unique_name};
use crate::graph_tab::{REDO, UNDO};
use crate::parts_edit;
use crate::placing::{self, BASE, Hit, Target, key_for};
use crate::posing::{self, Handle, Posing};
use crate::robot::{BACKGROUND, FLOOR, parts_3d};
use crate::scene3d::{self, Camera, Floor, Scene, Vec3};
use crate::style::{ERROR, GOOD, MUTED, WARNING};

/// The floor under the robot, in meters (a square), and its grid.
const FLOOR_SIZE: f32 = 0.6;
const GRID_STEP: f32 = 0.05;
/// The part being placed is drawn in its colours mixed with this one.
const GHOST: Color32 = Color32::from_rgb(120, 230, 150);
/// The axis of the joint of the part selected.
const JOINT: Color32 = Color32::from_rgb(90, 170, 255);

/// What is dragged from the library.
#[derive(Debug, Clone, PartialEq)]
enum Dragged {
    /// A part of the library, by its id.
    Part(String),
    /// A basic shape: `box`, `cylinder`…
    Shape(&'static str),
}

impl Dragged {
    /// Its entry in `parts:` before it is placed, and its part. A basic
    /// shape gets sizes to start with: a plate for the base, smaller
    /// pieces on it.
    fn entry(&self, library: &Library, first: bool) -> Option<(Entry, Part)> {
        match self {
            Dragged::Part(id) => {
                let part = library.get(id)?;
                let entry = Entry {
                    part: Some(id.clone()),
                    ..Entry::default()
                };
                Some((entry, part.clone()))
            }
            Dragged::Shape(name) => {
                let sizes = start_sizes(name, first);
                let part = shape_part(name, &sizes, Material::default(), None).ok()?;
                let entry = Entry {
                    shape: Some((*name).to_owned()),
                    size: sizes.size,
                    radius: sizes.radius,
                    height: sizes.height,
                    tube: sizes.tube,
                    ..Entry::default()
                };
                Some((entry, part))
            }
        }
    }
}

/// The sizes a basic shape `name` starts with (m): the base of a robot
/// when it is the first part (a plate of a small car, the foot of an
/// arm), smaller when it goes on a robot.
fn start_sizes(name: &str, first: bool) -> Sizes {
    let mut sizes = Sizes::default();
    match (name, first) {
        ("box", true) => sizes.size = Some(vec![0.2, 0.15, 0.003]),
        ("box", false) => sizes.size = Some(vec![0.06, 0.02, 0.005]),
        ("pyramid", _) => sizes.size = Some(vec![0.05, 0.05, 0.04]),
        ("cylinder", true) => (sizes.radius, sizes.height) = (Some(0.05), Some(0.02)),
        ("cylinder", false) => (sizes.radius, sizes.height) = (Some(0.01), Some(0.05)),
        ("cone", _) => (sizes.radius, sizes.height) = (Some(0.02), Some(0.04)),
        ("torus", _) => (sizes.radius, sizes.tube) = (Some(0.03), Some(0.005)),
        _ => sizes.radius = Some(if first { 0.05 } else { 0.015 }),
    }
    sizes
}

/// A basic shape in the library: what it is called there.
fn shape_label(name: &str) -> &'static str {
    match name {
        "box" => "Box: a plate, a bar",
        "cylinder" => "Cylinder: a disc, a rod",
        "sphere" => "Ball",
        "torus" => "Ring",
        "pyramid" => "Pyramid",
        _ => "Cone",
    }
}

/// The robot of robot.yaml, as last read.
struct Built {
    /// The text of robot.yaml it was built from.
    yaml: String,
    /// The parts of the project and the library, or why they cannot be
    /// read.
    library: Result<Library, String>,
}

/// The entry of the part selected, being changed on its card.
struct Draft {
    key: String,
    /// The entry as robot.yaml has it.
    from: Entry,
    /// As the card changes it.
    entry: Entry,
}

/// Parts copied (Shift+D), carried under the pointer until a click puts
/// them down: the first goes where the pointer is, as a part dragged from
/// the library; the others are on it.
struct Carried {
    entries: Vec<(String, Entry)>,
    /// The part of the first.
    part: Part,
    /// How the first was turned, in the robot's frame: the copy stays so
    /// on a face that faces the same way.
    frame: Frame3,
}

/// What the user asked for in the tab, done once it is drawn.
#[derive(Debug, Clone, PartialEq)]
enum Action {
    /// Select this part (a click), or nothing.
    Select(Option<String>),
    /// Remove this part and the parts on it.
    Remove(String),
    /// Turn this part on itself by so many degrees.
    Turn(String, f64),
    /// Copy this part with the parts on it, to carry it.
    Copy(String),
    /// Add the mirror image of this part, with the parts on it.
    Mirror(String),
    /// Write the entry changed on the card.
    Commit,
    /// Add these entries to `parts:`; `done` says what it is.
    Add {
        entries: Vec<(String, Entry)>,
        done: String,
    },
    /// Start moving this part: the pointer pressed on it is dragged.
    Grab(String),
    /// The joint of this part, of this kind, moved by the pointer: its
    /// motions are now at these values.
    Pose {
        key: String,
        kind: JointKind,
        values: Vec<f64>,
    },
    /// The part moved was let go: its entry where it goes (boxed: an
    /// entry is large), or why it cannot go there.
    Moved {
        key: String,
        entry: Result<Box<Entry>, String>,
    },
    /// Wait for a click on the robot: where the link of this part is.
    PickLink(String),
    /// The link of this part is at this point of the part it is linked
    /// to, from its anchor.
    Linked { key: String, at: [f64; 3] },
    /// What was asked cannot be done, for this reason.
    Refused(String),
    /// Put the parts carried away, or the part moved back.
    Cancel,
}

#[derive(Default)]
pub struct BuildTab {
    /// The 3D camera, once the tab was shown.
    camera: Option<Camera>,
    /// Whether the camera was framed on robot.yaml's robot (once it was
    /// first read).
    framed: bool,
    /// The text typed in the library's search field.
    search: String,
    /// The types of parts opened in the library: `Sensors/Lidars`.
    open: BTreeSet<String>,
    /// The library, read again when robot.yaml changes.
    built: Option<Built>,
    /// The key of the part selected: drawn lit, its card open. Kept while
    /// robot.yaml is read again after it was added.
    selected: Option<String>,
    /// Its entry, changed on its card.
    draft: Option<Draft>,
    /// Parts copied, carried under the pointer.
    carried: Option<Carried>,
    /// The part being moved, dragged with the pointer.
    moving: Option<String>,
    /// The joint being moved, its part dragged with the pointer.
    posing: Option<Posing>,
    /// The part whose link's point is picked with the next click.
    picking: Option<String>,
}

impl BuildTab {
    /// The robot of the project followed by `edit`, and the library.
    pub fn show(&mut self, ui: &mut egui::Ui, edit: &mut ProjectGraph) {
        let Some(root) = edit.root().map(Path::to_path_buf) else {
            return;
        };
        let yaml = edit.planned().map(|planned| planned.yaml.clone());
        if let Some(yaml) = yaml
            && self.built.as_ref().is_none_or(|built| built.yaml != yaml)
        {
            let library = Library::load(&root).map_err(|err| err.to_string());
            self.built = Some(Built { yaml, library });
        }

        let mut actions = Vec::new();
        // Keys belong to the text being typed.
        if !ui.ctx().egui_wants_keyboard_input() {
            let undo = ui.input_mut(|input| {
                if REDO.iter().any(|keys| input.consume_shortcut(keys)) {
                    Some(true)
                } else {
                    input.consume_shortcut(&UNDO).then_some(false)
                }
            });
            match undo {
                Some(true) => {
                    edit.redo(false);
                }
                Some(false) => {
                    edit.undo(false);
                }
                None => {}
            }
            self.keys(ui, &mut actions);
        }
        // A copy of the robot of robot.yaml: robot.yaml changes while the
        // tab is drawn.
        let robot: Option<Assembly> = edit.robot().and_then(|robot| robot.parts.clone());
        self.follow(robot.as_ref());

        egui::Panel::top("build_status").show(ui, |ui| status_bar(ui, edit));
        // Borrowed field by field: the library is read while the search,
        // the camera and the card change.
        let Self {
            camera,
            framed,
            search,
            open,
            built,
            selected,
            draft,
            carried,
            moving,
            posing,
            picking,
        } = self;
        let library = built.as_ref().map(|built| &built.library);
        egui::Panel::left("build_library")
            .resizable(true)
            .default_size(250.0)
            .min_size(200.0)
            .show(ui, |ui| match library {
                Some(Ok(library)) => library_panel(ui, search, open, library),
                Some(Err(why)) => {
                    ui.colored_label(ERROR, why);
                }
                None => {
                    ui.colored_label(MUTED, "Reading the parts…");
                }
            });
        let library = library.and_then(|library| library.as_ref().ok());

        // The robot with the card's fields as they are now.
        let preview: Option<Result<Assembly, String>> = match (&*draft, &robot, library) {
            (Some(draft), Some(robot), Some(library)) if draft.entry != draft.from => {
                let mut entries = robot.entries.clone();
                entries.insert(draft.key.clone(), draft.entry.clone());
                Some(Assembly::build(&entries, library).map_err(|err| err.to_string()))
            }
            _ => None,
        };
        // Always there, so that the robot does not move on the screen when
        // a part is selected.
        let asked = egui::Panel::right("build_card")
            .resizable(true)
            .default_size(270.0)
            .min_size(230.0)
            .show(ui, |ui| match (&robot, draft.as_mut()) {
                (Some(robot), Some(draft)) => {
                    let problem = match &preview {
                        Some(Err(why)) => Some(why.as_str()),
                        _ => None,
                    };
                    let asked = build_card::card(ui, &draft.key, robot, &mut draft.entry, problem);
                    let key = draft.key.clone();
                    asked.map(|asked| match asked {
                        CardAction::Commit => Action::Commit,
                        CardAction::Remove => Action::Remove(key),
                        CardAction::Turn(degrees) => Action::Turn(key, degrees),
                        CardAction::Copy => Action::Copy(key),
                        CardAction::Mirror => Action::Mirror(key),
                        CardAction::PickLink => Action::PickLink(key),
                        CardAction::Close => Action::Select(None),
                    })
                }
                _ => {
                    ui.add_space(8.0);
                    ui.colored_label(
                        MUTED,
                        "Click a part of the robot to see what it is and change it: where it \
                         is, how it is turned, its sizes, what powers it.",
                    );
                    None
                }
            })
            .inner;
        actions.extend(asked);
        let shown = match &preview {
            Some(Ok(preview)) => Some(preview),
            _ => robot.as_ref(),
        };
        let view = View {
            robot: robot.as_ref(),
            shown,
            selected: selected.as_deref(),
            carried: carried.as_ref(),
            moving: moving.as_deref(),
            picking: picking.as_deref(),
        };
        let asked = egui::CentralPanel::no_frame()
            .show(ui, |ui| {
                scene(ui, (camera, framed), posing, edit, library, view)
            })
            .inner;
        actions.extend(asked);
        for action in actions {
            self.act(action, edit, robot.as_ref());
        }
    }

    /// The keys of the part selected: X (or Delete) removes it, R turns
    /// it (Shift+R: by 15°), Shift+D copies it, M mirrors it; Esc puts the
    /// copy carried away or the part moved back, or selects nothing.
    fn keys(&self, ui: &egui::Ui, actions: &mut Vec<Action>) {
        let pressed = |key: Key, modifiers: Modifiers| {
            ui.input(|input| input.key_pressed(key) && input.modifiers == modifiers)
        };
        if pressed(Key::Escape, Modifiers::NONE) {
            let busy = self.carried.is_some()
                || self.moving.is_some()
                || self.posing.is_some()
                || self.picking.is_some();
            actions.push(if busy {
                Action::Cancel
            } else {
                Action::Select(None)
            });
        }
        let Some(key) = self.selected.clone() else {
            return;
        };
        if pressed(Key::X, Modifiers::NONE) || pressed(Key::Delete, Modifiers::NONE) {
            actions.push(Action::Remove(key));
        } else if pressed(Key::R, Modifiers::NONE) {
            actions.push(Action::Turn(key, 90.0));
        } else if pressed(Key::R, Modifiers::SHIFT) {
            actions.push(Action::Turn(key, 15.0));
        } else if pressed(Key::D, Modifiers::SHIFT) {
            actions.push(Action::Copy(key));
        } else if pressed(Key::M, Modifiers::NONE) {
            actions.push(Action::Mirror(key));
        }
    }

    /// Opens the card of the part selected with its entry in robot.yaml,
    /// again when robot.yaml changed; closes it when the part is not
    /// there.
    fn follow(&mut self, robot: Option<&Assembly>) {
        let now = self
            .selected
            .as_ref()
            .and_then(|key| Some((key, robot?.entries.get(key)?)));
        match now {
            Some((key, entry)) => {
                if self
                    .draft
                    .as_ref()
                    .is_none_or(|draft| draft.key != *key || draft.from != *entry)
                {
                    self.draft = Some(Draft {
                        key: key.clone(),
                        from: entry.clone(),
                        entry: entry.clone(),
                    });
                }
            }
            None => self.draft = None,
        }
    }

    /// Does what was asked, to `robot` (robot.yaml's) through `edit`.
    fn act(&mut self, action: Action, edit: &mut ProjectGraph, robot: Option<&Assembly>) {
        let refused = |edit: &mut ProjectGraph, why: String| edit.message = Some(Err(why));
        // The names robot.yaml has, for the copies.
        let taken = |edit: &ProjectGraph, name: &str| {
            edit.robot()
                .is_some_and(|config| unique_name(config, name) != name)
        };
        match action {
            Action::Select(key) => self.selected = key,
            Action::Cancel => {
                (self.carried, self.moving, self.picking) = (None, None, None);
                // The joint goes back where robot.yaml has it.
                if self.posing.take().is_some()
                    && let Some(draft) = &mut self.draft
                {
                    draft.entry.joint = draft.from.joint.clone();
                }
            }
            Action::Grab(key) => self.moving = Some(key),
            Action::Pose { key, kind, values } => {
                if let Some(draft) = self.draft.as_mut().filter(|draft| draft.key == key) {
                    draft.entry = posing::posed(&draft.entry, kind, &values);
                }
            }
            Action::Moved { key, entry } => {
                self.moving = None;
                let entry = match entry {
                    Ok(entry) => entry,
                    Err(why) => return refused(edit, why),
                };
                let Some(now) = robot.and_then(|robot| robot.entries.get(&key)) else {
                    return;
                };
                let changes = parts_edit::changes(&key, now, &entry);
                if !changes.is_empty() {
                    apply_all(edit, &changes, format!("moved `{key}`"));
                }
            }
            Action::Refused(why) => refused(edit, why),
            Action::PickLink(key) => self.picking = Some(key),
            Action::Linked { key, at } => {
                self.picking = None;
                if let Some(link) = self
                    .draft
                    .as_mut()
                    .filter(|draft| draft.key == key)
                    .and_then(|draft| draft.entry.link.as_mut())
                {
                    link.at = (at != [0.0; 3]).then(|| at.to_vec());
                    self.act(Action::Commit, edit, robot);
                }
            }
            Action::Remove(key) => {
                let Some(robot) = robot else { return };
                let keys = parts_edit::subtree(robot, &key);
                // The links to them first, then those on it: every step
                // leaves robot.yaml valid.
                let unlinked = robot.entries.iter().filter(|(other, entry)| {
                    !keys.contains(other)
                        && entry
                            .link
                            .as_ref()
                            .is_some_and(|link| keys.contains(&link.to))
                });
                let changes: Vec<Change> = unlinked
                    .map(|(other, _)| Change::RemovePartField {
                        key: other.clone(),
                        field: "link".to_owned(),
                    })
                    .chain(
                        keys.iter()
                            .rev()
                            .map(|key| Change::RemovePart { key: key.clone() }),
                    )
                    .collect();
                let done = match keys.len() {
                    0 => return,
                    1 => format!("removed `{key}`"),
                    2 => format!("removed `{key}` and the part on it"),
                    count => format!("removed `{key}` and the {} parts on it", count - 1),
                };
                apply_all(edit, &changes, done);
                self.selected = None;
            }
            Action::Turn(key, degrees) => {
                let Some(robot) = robot else { return };
                let Some(entry) = robot.entries.get(&key) else {
                    return;
                };
                if key == robot.reference().key {
                    return refused(edit, reference_stays(&key));
                }
                let mut turned = entry.clone();
                turned.turn = parts_edit::turned_on_itself(entry, degrees);
                let changes = parts_edit::changes(&key, entry, &turned);
                apply_all(edit, &changes, format!("turned `{key}` by {degrees}°"));
            }
            Action::Copy(key) => {
                let Some(robot) = robot else { return };
                let Some(placed) = robot.placed(&key) else {
                    return;
                };
                if key == robot.reference().key {
                    return refused(edit, reference_stays(&key));
                }
                let entries = parts_edit::copy(robot, &key, &|name| taken(edit, name));
                self.carried = Some(Carried {
                    entries,
                    part: placed.part.clone(),
                    frame: placed.rest,
                });
            }
            Action::Mirror(key) => {
                let Some(robot) = robot else { return };
                match parts_edit::mirrored(robot, &key, &|name| taken(edit, name)) {
                    Ok(entries) => {
                        let names: Vec<String> = entries
                            .iter()
                            .map(|(name, _)| format!("`{name}`"))
                            .collect();
                        let done =
                            format!("added {}, the mirror image of `{key}`", names.join(", "));
                        self.act(Action::Add { entries, done }, edit, Some(robot));
                    }
                    Err(why) => refused(edit, why),
                }
            }
            Action::Commit => {
                let (Some(draft), Some(robot)) = (&self.draft, robot) else {
                    return;
                };
                let Some(now) = robot.entries.get(&draft.key) else {
                    return;
                };
                let changes = parts_edit::changes(&draft.key, now, &draft.entry);
                if !changes.is_empty() {
                    apply_all(edit, &changes, format!("changed `{}`", draft.key));
                }
            }
            Action::Add { entries, done } => {
                let changes: Vec<Change> = entries
                    .iter()
                    .map(|(key, entry)| Change::AddPart {
                        key: key.clone(),
                        fields: parts_edit::fields(entry),
                    })
                    .collect();
                apply_all(edit, &changes, done);
                if matches!(edit.message, Some(Ok(_))) {
                    self.carried = None;
                    self.selected = entries.first().map(|(key, _)| key.clone());
                }
            }
        }
    }
}

/// Why the reference is not turned, copied or mirrored.
fn reference_stays(key: &str) -> String {
    format!("`{key}` is the reference, the robot's frame: it stays as it is, the parts on it move")
}

/// Makes `changes` to robot.yaml, undone together; `done` says what they
/// do. Stops at the first that cannot be made.
fn apply_all(edit: &mut ProjectGraph, changes: &[Change], done: String) {
    let mark = edit.undo_mark();
    for change in changes {
        edit.apply(change, done.clone());
        if matches!(edit.message, Some(Err(_))) {
            break;
        }
    }
    edit.join_since(mark);
}

/// The search field, then the library: its categories, the types of
/// parts of each (Lidars, Servos…) with how many models it has, and the
/// models of the types opened, by their names. A click opens or closes a
/// type; a search opens every type it finds. A model can be dragged onto
/// the robot.
fn library_panel(
    ui: &mut egui::Ui,
    search: &mut String,
    open: &mut BTreeSet<String>,
    library: &Library,
) {
    ui.add_space(4.0);
    ui.add(
        egui::TextEdit::singleline(search)
            .hint_text("🔍 Search parts")
            .desired_width(f32::INFINITY),
    );
    ui.colored_label(MUTED, "Drag a part onto the robot.");
    ui.separator();
    let searching = !search.trim().is_empty();
    let found: Vec<&Part> = if searching {
        library.search(search)
    } else {
        library.parts().iter().collect()
    };
    let words = search.trim().to_lowercase();
    let shapes: Vec<&'static str> = SHAPES
        .iter()
        .copied()
        .filter(|name| {
            !searching
                || "shapes".contains(&words)
                || name.contains(&words)
                || shape_label(name).to_lowercase().contains(&words)
        })
        .collect();
    egui::ScrollArea::vertical().show(ui, |ui| {
        if found.is_empty() && shapes.is_empty() {
            ui.colored_label(MUTED, "No part matches.");
        }
        if !shapes.is_empty() {
            ui.add_space(6.0);
            ui.label(RichText::new("SHAPES").small().color(MUTED));
            for name in shapes {
                shape_row(ui, name);
            }
        }
        for category in CATEGORIES {
            let in_category: Vec<&Part> = found
                .iter()
                .copied()
                .filter(|part| part.category.first().map(String::as_str) == Some(category))
                .collect();
            if in_category.is_empty() {
                continue;
            }
            ui.add_space(6.0);
            ui.label(RichText::new(category.to_uppercase()).small().color(MUTED));
            // The types in the library's order (parts are sorted by them).
            let mut kinds: Vec<&str> = Vec::new();
            for part in &in_category {
                let kind = part_type(part);
                if !kinds.contains(&kind) {
                    kinds.push(kind);
                }
            }
            for kind in kinds {
                let models: Vec<&Part> = in_category
                    .iter()
                    .copied()
                    .filter(|part| part_type(part) == kind)
                    .collect();
                let key = format!("{category}/{kind}");
                let shown = searching || open.contains(&key);
                let row = type_row(ui, &key, kind, models.len(), shown);
                if row.clicked() && !searching && !open.remove(&key) {
                    open.insert(key.clone());
                }
                if shown {
                    ui.indent(&key, |ui| {
                        for part in models {
                            part_row(ui, part);
                        }
                    });
                }
            }
        }
    });
}

/// The type of a part, the second level of its category: `Lidars`.
fn part_type(part: &Part) -> &str {
    part.category.get(1).map_or("Other", String::as_str)
}

/// A type of parts in the library, with how many models it has: a click
/// opens or closes it.
fn type_row(ui: &mut egui::Ui, key: &str, kind: &str, count: usize, open: bool) -> egui::Response {
    let height = ui.spacing().interact_size.y;
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), height), Sense::hover());
    let response = ui.interact(rect, type_id(key), Sense::click());
    let visuals = ui.style().interact(&response);
    let painter = ui.painter();
    if response.hovered() {
        painter.rect_filled(rect, 3.0, visuals.weak_bg_fill);
        ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
    }
    // A small triangle: to the right when closed, down when open.
    let middle = rect.left_center() + vec2(9.0, 0.0);
    let corners = if open {
        [vec2(-4.0, -2.5), vec2(4.0, -2.5), vec2(0.0, 3.5)]
    } else {
        [vec2(-2.5, -4.0), vec2(3.5, 0.0), vec2(-2.5, 4.0)]
    };
    painter.add(egui::Shape::convex_polygon(
        corners.iter().map(|corner| middle + *corner).collect(),
        visuals.fg_stroke.color,
        Stroke::NONE,
    ));
    let font = egui::TextStyle::Body.resolve(ui.style());
    painter.text(
        rect.left_center() + vec2(20.0, 0.0),
        egui::Align2::LEFT_CENTER,
        kind,
        font.clone(),
        visuals.text_color(),
    );
    painter.text(
        rect.right_center() - vec2(6.0, 0.0),
        egui::Align2::RIGHT_CENTER,
        count.to_string(),
        font,
        MUTED,
    );
    response
}

/// What the 3D view shows of the robot.
struct View<'a> {
    /// The robot of robot.yaml.
    robot: Option<&'a Assembly>,
    /// The robot as the card changes it, or else robot.yaml's.
    shown: Option<&'a Assembly>,
    selected: Option<&'a str>,
    carried: Option<&'a Carried>,
    /// The part being moved.
    moving: Option<&'a str>,
    /// The part whose link's point is picked.
    picking: Option<&'a str>,
}

/// The camera that shows all of `robot`, standing on the middle of the
/// floor, from the front and a little to its right: as close as a car
/// needs for its parts to be seen, farther and aimed at its middle for a
/// bigger robot (an arm stretched out).
fn see_all(robot: Option<&Assembly>) -> Camera {
    let middle = FLOOR_SIZE / 2.0;
    let mut target = Vec3::new(middle, middle, 0.05);
    let close = FLOOR_SIZE * 0.6;
    let mut size = close;
    let points: Vec<[f64; 3]> = robot
        .map(|robot| {
            robot
                .look()
                .blocks
                .iter()
                .flat_map(Block3::points)
                .collect()
        })
        .unwrap_or_default();
    if let Some(&first) = points.first() {
        let (mut low, mut high) = (first, first);
        for point in &points {
            for axis in 0..3 {
                low[axis] = low[axis].min(point[axis]);
                high[axis] = high[axis].max(point[axis]);
            }
        }
        let extent = (0..3)
            .map(|axis| high[axis] - low[axis])
            .fold(0.0, f64::max) as f32
            * 1.3;
        // A robot that the close view holds keeps it, so that the view
        // does not jump while it is being built.
        if extent > close {
            let center = |axis: usize| ((low[axis] + high[axis]) / 2.0) as f32;
            target = Vec3::new(middle + center(0), middle + center(1), center(2));
            size = extent;
        }
    }
    let mut camera = Camera::around(target, size);
    camera.pitch = 0.6;
    camera
}

/// Parts being added or moved under the pointer, as they would be
/// written.
struct Adding {
    /// Their entries; the first is the one placed under the pointer.
    entries: Vec<(String, Entry)>,
    /// The parts drawn tinted: those added, or the part moved and the
    /// parts on it.
    tinted: Vec<String>,
    /// Where the first goes: `on: motor_left`.
    hint: String,
}

/// The key of the part each block of `robot`'s look belongs to, in the
/// order of its blocks (the spacers under casters belong to none).
fn owners(robot: &Assembly) -> Vec<&str> {
    robot
        .parts
        .iter()
        .flat_map(|placed| std::iter::repeat_n(placed.key.as_str(), placed.part.shape.len()))
        .collect()
}

/// The robot in 3D on a small floor, where parts are dropped against the
/// face under the pointer, selected with a click, moved by dragging them
/// once selected, and put down when copied. A drag elsewhere turns around
/// it, a right or middle drag (or Shift and a drag) moves, the wheel
/// zooms, a double-click shows it all again. Returns what the user asked
/// for.
fn scene(
    ui: &mut egui::Ui,
    (camera, framed): (&mut Option<Camera>, &mut bool),
    posing: &mut Option<Posing>,
    edit: &ProjectGraph,
    library: Option<&Library>,
    view: View,
) -> Option<Action> {
    let (area, painter) = ui.allocate_painter(ui.available_size(), Sense::hover());
    let response = ui.interact(area.rect, scene_id(), Sense::click_and_drag());
    let screen = response.rect;
    // The robot stands in the middle of the floor, facing +x.
    let middle = f64::from(FLOOR_SIZE) / 2.0;
    let pose = Pose::planar(middle, middle, 0.0);
    // The whole robot, framed again once robot.yaml's robot is first
    // known, and on a double-click.
    if !*framed && view.robot.is_some() {
        *framed = true;
        *camera = None;
    }
    let camera = camera.get_or_insert_with(|| see_all(view.robot));
    if response.double_clicked() {
        *camera = see_all(view.robot);
    }
    // A drag that starts on the part selected moves its joint, or moves
    // it (Ctrl, or when it has no joint); elsewhere it turns the view.
    let grab = match grabbed(ui, &response, camera, &pose, &view) {
        Some(Grip::Pose(started)) => {
            *posing = Some(started);
            None
        }
        Some(Grip::Move(key)) => Some(key),
        None => None,
    };
    if grab.is_none() && view.moving.is_none() && posing.is_none() {
        camera.steer(ui, &response);
    }
    let camera = *camera;

    let config = edit.robot();
    let problem = match edit.planned().map(|planned| &planned.robot) {
        Some(Err(err)) => Some(err.to_string()),
        _ => None,
    };
    let robot = view.robot;

    // What is dragged over the scene, carried or moved, and where it
    // would go.
    let pointer = ui.input(|input| input.pointer.latest_pos());
    let dragged = response.dnd_hover_payload::<Dragged>();
    let dropped = response.dnd_release_payload::<Dragged>();
    let held = dropped.clone().or(dragged);
    let from_library = held.is_some();
    let moving = view
        .moving
        .filter(|_| !from_library && view.carried.is_none());
    // The part moved and the parts on it: their faces are not under the
    // pointer, their mounts are free.
    let moved: Vec<String> = match (moving, robot) {
        (Some(key), Some(robot)) => parts_edit::subtree(robot, key),
        _ => Vec::new(),
    };
    let placing = from_library || view.carried.is_some() || moving.is_some();
    let hit = match (placing, robot, pointer) {
        (true, Some(robot), Some(at)) if screen.contains(at) => {
            face(&camera, screen, at, &pose, robot, &moved)
        }
        _ => None,
    };
    let target = Target {
        robot,
        hit: hit.as_ref(),
        moved: &moved,
        was: None,
    };
    let adding: Option<Result<Adding, String>> = match (held, view.carried, moving) {
        (Some(held), _, _) => Some(match (library, config) {
            (Some(library), Some(config)) if problem.is_none() => {
                match held.entry(library, robot.is_none()) {
                    Some((entry, part)) => {
                        let key = match robot {
                            Some(_) => unique_name(config, key_for(&part)),
                            None => unique_name(config, BASE),
                        };
                        placing::placement(entry, &part, key, &target).map(|placement| Adding {
                            hint: placement.hint(),
                            tinted: vec![placement.key.clone()],
                            entries: vec![(placement.key, placement.entry)],
                        })
                    }
                    None => Err("this part is not in the library".to_owned()),
                }
            }
            _ => Err(match &problem {
                Some(problem) => format!("robot.yaml has an error: {problem}"),
                None => "robot.yaml is still being read".to_owned(),
            }),
        }),
        (None, Some(carried), _) => carried.entries.first().map(|(key, first)| {
            // Placed again where the pointer is, as a part of the library,
            // turned as it was and with what powers it.
            let target = Target {
                was: Some(carried.frame),
                ..target
            };
            placing::again(first, &carried.part, key.clone(), &target).map(|placement| {
                let mut entries = vec![(placement.key.clone(), placement.entry.clone())];
                entries.extend(carried.entries.iter().skip(1).cloned());
                Adding {
                    hint: placement.hint(),
                    tinted: entries.iter().map(|(key, _)| key.clone()).collect(),
                    entries,
                }
            })
        }),
        (None, None, Some(key)) => robot.and_then(|robot| {
            let placed = robot.placed(key)?;
            let first = robot.entries.get(key)?;
            let target = Target {
                was: Some(placed.rest),
                ..target
            };
            Some(
                placing::again(first, &placed.part, key.to_owned(), &target).map(|placement| {
                    Adding {
                        hint: placement.hint(),
                        tinted: moved.clone(),
                        entries: vec![(placement.key, placement.entry)],
                    }
                }),
            )
        }),
        (None, None, None) => None,
    };
    // The robot with the parts added or moved, as it would be built.
    let ghost: Option<Result<(Adding, Assembly), String>> = adding.map(|adding| {
        let adding = adding?;
        let library = library.ok_or("the parts are still being read")?;
        let mut entries = robot.map(|robot| robot.entries.clone()).unwrap_or_default();
        for (key, entry) in &adding.entries {
            entries.insert(key.clone(), entry.clone());
        }
        let built = Assembly::build(&entries, library).map_err(|err| err.to_string())?;
        Ok((adding, built))
    });

    let mut scene = Scene {
        floor: Some(Floor {
            width: FLOOR_SIZE,
            height: FLOOR_SIZE,
            color: FLOOR,
            step: GRID_STEP,
        }),
        ..Scene::default()
    };
    let (drawn, tinted): (Option<&Assembly>, &[String]) = match &ghost {
        Some(Ok((adding, built))) => (Some(built), &adding.tinted),
        _ => (view.shown, &[]),
    };
    let owners = drawn.map(owners).unwrap_or_default();
    if let Some(drawn) = drawn {
        parts_3d(&mut scene, &pose, &drawn.look());
        for (index, (block, owner)) in scene.blocks.iter_mut().zip(&owners).enumerate() {
            if tinted.iter().any(|key| key == owner) {
                block.color = mix(block.color, GHOST);
            } else if Some(*owner) == view.selected {
                scene.selected.push(index);
            }
        }
    }
    // The face under the pointer: a dot, and a line out of it.
    if let Some(hit) = &hit {
        let at = Vec3::new(
            (hit.point[0] + middle) as f32,
            (hit.point[1] + middle) as f32,
            hit.point[2] as f32,
        );
        let [x, y, z] = hit.normal.map(|value| value as f32);
        let out = at + Vec3::new(x, y, z) * 0.02;
        scene.lines.push((at, out, Stroke::new(2.0, GOOD)));
        scene.dots.push((at, 3.5, GOOD));
    }

    // The joint of the part selected: its axis, or its plane.
    let joint = view
        .selected
        .and_then(|key| view.shown?.joints.iter().find(|joint| joint.key == key));
    if let Some(joint) = joint.filter(|_| ghost.is_none()) {
        let at = |point: [f64; 3]| {
            Vec3::new(
                (point[0] + middle) as f32,
                (point[1] + middle) as f32,
                point[2] as f32,
            )
        };
        let frame = &joint.frame;
        let axes: &[[f64; 3]] = match Handle::of(joint.kind) {
            Some(Handle::Plane { .. }) => &[frame.x, frame.y],
            Some(Handle::Turn { axis, .. } | Handle::Slide { axis, .. }) => {
                &[[frame.x, frame.y, frame.z][axis]]
            }
            None => &[],
        };
        for axis in axes {
            let end = |sign: f64| {
                at(std::array::from_fn(|i| {
                    frame.origin[i] + sign * 0.03 * axis[i]
                }))
            };
            scene
                .lines
                .push((end(-1.0), end(1.0), Stroke::new(2.0, JOINT)));
        }
        if !axes.is_empty() {
            scene.dots.push((at(frame.origin), 3.0, JOINT));
        }
    }
    // Where links close loops: blue, or orange where a loop is open.
    if let Some(shown) = view.shown.filter(|_| ghost.is_none()) {
        for link in &shown.links {
            let [x, y, z] = link.frame.origin;
            let at = Vec3::new((x + middle) as f32, (y + middle) as f32, z as f32);
            let color = if link.closed { JOINT } else { WARNING };
            scene.dots.push((at, 4.0, color));
        }
    }

    painter.rect_filled(screen, 0.0, BACKGROUND);
    let pointed = response
        .hover_pos()
        .filter(|_| ghost.is_none())
        .and_then(|at| scene3d::pick(&camera, &scene, screen, at));
    scene3d::paint(&painter, &camera, &scene, pointed);
    if robot.is_none() && problem.is_none() {
        painter.text(
            screen.center(),
            egui::Align2::CENTER_CENTER,
            "This robot is not made of parts yet: drag one here to start.\nThe first part is \
             the base the others go on: a chassis kit (Mechanics), or a box (Shapes).",
            FontId::proportional(15.0),
            MUTED,
        );
    }
    let help = if joint.is_some_and(|joint| Handle::of(joint.kind).is_some()) {
        "drag the part: move its joint · Ctrl+drag: move it onto any face · X: remove · R: turn \
         (Shift+R: 15°) · Shift+D: copy · M: mirror · Esc: done · drag around it: turn the view · \
         wheel: zoom · Ctrl+Z: undo"
    } else if view.selected.is_some() {
        "drag the part: move it onto any face · X: remove · R: turn (Shift+R: 15°) · Shift+D: \
         copy · M: mirror · Esc: done · drag around it: turn the view · wheel: zoom · Ctrl+Z: undo"
    } else {
        "drag a part from the library onto any face of the robot · click: select · drag: turn · \
         right drag: move · wheel: zoom · double-click: see all · Ctrl+Z: undo"
    };
    // On as many lines as the view needs.
    let help = painter.layout(
        help.to_owned(),
        FontId::proportional(11.0),
        MUTED,
        screen.width() - 16.0,
    );
    painter.galley(
        screen.left_bottom() + Vec2::new(8.0, -8.0 - help.size().y),
        help,
        MUTED,
    );
    // What the parts would be, by the pointer.
    if let (Some(ghost), Some(at)) = (&ghost, pointer) {
        let (text, color) = match ghost {
            Ok((adding, _)) => {
                let mut text = format!("{}  {}", adding.entries[0].0, adding.hint);
                if moving.is_some() {
                    text.push_str("\nlet go: put it here · Esc: leave it where it was");
                } else if !from_library {
                    text.push_str("\nclick: put it here · Esc: cancel");
                }
                (text, GOOD)
            }
            Err(why) => (why.clone(), WARNING),
        };
        note(&painter, at + Vec2::new(16.0, 16.0), &text, color);
    }
    if let Some(index) = pointed {
        response
            .clone()
            .on_hover_text_at_pointer(&scene.blocks[index].name);
    }

    if let Some(key) = grab {
        return Some(Action::Grab(key));
    }
    if let Some(joint) = posing {
        if response.drag_stopped() {
            *posing = None;
            return Some(Action::Commit);
        }
        if !response.dragged() {
            *posing = None;
            return Some(Action::Cancel);
        }
        let (eye, dir) = scene3d::ray(&camera, screen, pointer?);
        let eye = [
            f64::from(eye.x) - pose.position.x,
            f64::from(eye.y) - pose.position.y,
            f64::from(eye.z),
        ];
        let dir = [dir.x, dir.y, dir.z].map(f64::from);
        if joint.follow(eye, dir) {
            ui.ctx().request_repaint();
            return Some(Action::Pose {
                key: joint.key.clone(),
                kind: joint.kind,
                values: joint.values.clone(),
            });
        }
        return None;
    }
    if let Some(key) = moving {
        if response.drag_stopped() {
            let entry = match ghost {
                Some(Ok((mut adding, _))) => Ok(Box::new(adding.entries.swap_remove(0).1)),
                Some(Err(why)) => Err(why),
                None => Err("the robot is still being read".to_owned()),
            };
            return Some(Action::Moved {
                key: key.to_owned(),
                entry,
            });
        }
        if !response.dragged() {
            return Some(Action::Cancel);
        }
        return None;
    }
    if let Some(key) = view.picking {
        if response.clicked() {
            return Some(
                match picked_link(&camera, screen, pointer, &pose, view.shown, key) {
                    Some(at) => Action::Linked {
                        key: key.to_owned(),
                        at,
                    },
                    None => Action::Refused(
                        "click on a part of the robot, where the two parts are joined".to_owned(),
                    ),
                },
            );
        }
        if response.secondary_clicked() {
            return Some(Action::Cancel);
        }
        if let Some(at) = pointer.filter(|at| screen.contains(*at)) {
            note(
                &painter,
                at + Vec2::new(16.0, 16.0),
                "click where it is joined · Esc: cancel",
                GOOD,
            );
        }
        return None;
    }
    let put = dropped.is_some() || (view.carried.is_some() && response.clicked());
    if put {
        return match ghost {
            Some(Ok((adding, built))) => {
                let (key, _) = &adding.entries[0];
                let name = built
                    .placed(key)
                    .map(|placed| placed.part.name.clone())
                    .unwrap_or_default();
                let done = match adding.entries.len() {
                    1 => format!("added `{key}` ({name}) to robot.yaml"),
                    2 => format!("added `{key}` ({name}) and the part on it to robot.yaml"),
                    count => format!(
                        "added `{key}` ({name}) and the {} parts on it to robot.yaml",
                        count - 1
                    ),
                };
                Some(Action::Add {
                    entries: adding.entries,
                    done,
                })
            }
            Some(Err(why)) => Some(Action::Refused(why)),
            None => None,
        };
    }
    if view.carried.is_some() && response.secondary_clicked() {
        return Some(Action::Cancel);
    }
    if response.clicked() {
        let key = pointed
            .and_then(|index| owners.get(index))
            .map(|key| (*key).to_owned());
        return Some(Action::Select(key));
    }
    None
}

/// The point under the pointer `at` of `screen`, on any part of `robot`,
/// from the anchor of the part the link of `key` goes to, in its frame (m,
/// to the hundredth of a millimeter).
fn picked_link(
    camera: &Camera,
    screen: Rect,
    at: Option<Pos2>,
    pose: &Pose,
    robot: Option<&Assembly>,
    key: &str,
) -> Option<[f64; 3]> {
    let robot = robot?;
    let to = robot.entries.get(key)?.link.as_ref()?.to.clone();
    let other = robot.placed(&to)?;
    let hit = face(camera, screen, at?, pose, robot, &[])?;
    let local = other.frame.seen(&Frame3::standing(hit.point, 0.0)).origin;
    let anchor = other.part.anchor();
    Some(std::array::from_fn(|i| {
        parts_edit::round(local[i] - anchor[i])
    }))
}

/// What a drag started on the part selected does.
enum Grip {
    /// Moves its joint.
    Pose(Posing),
    /// Moves it onto another face.
    Move(String),
}

/// What a drag with the left button (without Shift) started on the part
/// selected does: it moves its joint, or, with Ctrl or when it has no
/// joint, the part itself. The reference, the robot's frame, stays.
fn grabbed(
    ui: &egui::Ui,
    response: &egui::Response,
    camera: &Camera,
    pose: &Pose,
    view: &View,
) -> Option<Grip> {
    let (shift, ctrl) = ui.input(|input| (input.modifiers.shift, input.modifiers.command));
    let starts = response.drag_started_by(egui::PointerButton::Primary)
        && !shift
        && view.carried.is_none()
        && view.moving.is_none();
    if !starts {
        return None;
    }
    let selected = view.selected?;
    let shown = view.shown?;
    if selected == shown.reference().key {
        return None;
    }
    let pressed = ui.input(|input| input.pointer.press_origin())?;
    let mut scene = Scene::default();
    parts_3d(&mut scene, pose, &shown.look());
    let index = scene3d::pick(camera, &scene, response.rect, pressed)?;
    if owners(shown).get(index) != Some(&selected) {
        return None;
    }
    let joint = shown.joints.iter().find(|joint| joint.key == selected);
    if let Some(joint) = joint.filter(|_| !ctrl) {
        let (eye, dir) = scene3d::ray(camera, response.rect, pressed);
        let eye = [
            f64::from(eye.x) - pose.position.x,
            f64::from(eye.y) - pose.position.y,
            f64::from(eye.z),
        ];
        let dir = [dir.x, dir.y, dir.z].map(f64::from);
        if let Some(posing) = Posing::start(joint, eye, dir) {
            return Some(Grip::Pose(posing));
        }
    }
    Some(Grip::Move(selected.to_owned()))
}

/// The face under `at`, a point of `screen`, on a part of `robot` but
/// those `moved`, in the robot's frame (the robot at `pose`, not turned).
fn face(
    camera: &Camera,
    screen: Rect,
    at: Pos2,
    pose: &Pose,
    robot: &Assembly,
    moved: &[String],
) -> Option<Hit> {
    let mut keys = Vec::new();
    let mut look = RobotLook::default();
    for placed in robot
        .parts
        .iter()
        .filter(|placed| !moved.contains(&placed.key))
    {
        for block in placed.blocks() {
            keys.push(placed.key.as_str());
            look.blocks.push(block);
        }
    }
    let mut scene = Scene::default();
    parts_3d(&mut scene, pose, &look);
    let hit = scene3d::pick_hit(camera, &scene, screen, at)?;
    let block: &Block3 = look.blocks.get(hit.index)?;
    let point = [hit.point.x, hit.point.y, hit.point.z].map(f64::from);
    Some(Hit {
        key: keys.get(hit.index)?.to_string(),
        block: block.clone(),
        point: [
            point[0] - pose.position.x,
            point[1] - pose.position.y,
            point[2],
        ],
        normal: cleaned([hit.normal.x, hit.normal.y, hit.normal.z]),
    })
}

/// `normal` of length 1, without the noise of the view's `f32`: a face
/// that faces up is written as facing up.
fn cleaned(normal: [f32; 3]) -> [f64; 3] {
    let normal = normal.map(|value| {
        let value = f64::from(value);
        if value.abs() < 1e-4 { 0.0 } else { value }
    });
    let length = normal.iter().map(|value| value * value).sum::<f64>().sqrt();
    if length < 1e-9 {
        [0.0, 0.0, 1.0]
    } else {
        normal.map(|value| value / length)
    }
}

/// The id of the 3D view, where parts are dropped.
fn scene_id() -> egui::Id {
    egui::Id::unique("kodora_build_scene")
}

/// The id of the type `key` (`Sensors/Lidars`) in the library.
fn type_id(key: &str) -> egui::Id {
    egui::Id::unique(("kodora_build_type", key))
}

/// The id of the basic shape `name` in the library.
fn shape_id(name: &str) -> egui::Id {
    egui::Id::unique(("kodora_build_shape", name))
}

/// The id of the part `id` in the library, dragged onto the robot.
fn part_id(id: &str) -> egui::Id {
    egui::Id::unique(("kodora_build_part", id))
}

/// A part of the library, in one line: its name, then what it is. It is
/// dragged onto the robot; the pointer on it shows its summary.
fn part_row(ui: &mut egui::Ui, part: &Part) {
    let style = ui.style();
    let mut job = LayoutJob::default();
    let font = egui::TextStyle::Body.resolve(style);
    job.append(
        &part.name,
        0.0,
        egui::TextFormat::simple(font.clone(), style.visuals.text_color()),
    );
    // Its type is the row above it: its price says more.
    if let Some(price) = part.price.typical() {
        job.append(
            &format!("  ~{price:.0} €"),
            0.0,
            egui::TextFormat::simple(font, MUTED),
        );
    }
    let label = ui.add(egui::Label::new(job).selectable(false).truncate());
    let response = ui.interact(label.rect, part_id(&part.id), Sense::drag());
    response.dnd_set_drag_payload(Dragged::Part(part.id.clone()));
    if response.dragged() {
        ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
    }
    response.on_hover_ui(|ui| {
        ui.set_max_width(320.0);
        ui.label(RichText::new(&part.name).strong());
        ui.label(&part.summary);
        if let Some(price) = part.price.typical() {
            ui.colored_label(MUTED, format!("about {price:.0} € · id: {}", part.id));
        }
        if !part.checked {
            ui.colored_label(
                WARNING,
                "values to check: nobody compared them with the datasheet yet",
            );
        }
    });
}

/// A basic shape of the library, dragged onto the robot: its sizes and
/// its material are written in robot.yaml.
fn shape_row(ui: &mut egui::Ui, name: &'static str) {
    let font = egui::TextStyle::Body.resolve(ui.style());
    let mut job = LayoutJob::default();
    job.append(
        shape_label(name),
        0.0,
        egui::TextFormat::simple(font, ui.style().visuals.text_color()),
    );
    let label = ui.add(egui::Label::new(job).selectable(false).truncate());
    let response = ui.interact(label.rect, shape_id(name), Sense::drag());
    response.dnd_set_drag_payload(Dragged::Shape(name));
    if response.dragged() {
        ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
    }
    response.on_hover_ui(|ui| {
        ui.set_max_width(320.0);
        ui.label(RichText::new(shape_label(name)).strong());
        ui.label(format!(
            "A basic {name}, printed, cut or bought as a plain piece. Its sizes and its \
             material (PLA, acrylic, aluminium…), which gives its mass, are in robot.yaml."
        ));
    });
}

/// robot.yaml's problem, or what the last change did.
fn status_bar(ui: &mut egui::Ui, edit: &mut ProjectGraph) {
    ui.horizontal(|ui| {
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let (can_undo, can_redo) = edit.can_undo();
            if ui
                .add_enabled(can_redo, egui::Button::new("↷"))
                .on_hover_text("redo (Ctrl+Shift+Z)")
                .clicked()
            {
                edit.redo(false);
            }
            if ui
                .add_enabled(can_undo, egui::Button::new("↶"))
                .on_hover_text("undo (Ctrl+Z)")
                .clicked()
            {
                edit.undo(false);
            }
            let has_parts = edit
                .robot()
                .is_some_and(|robot| robot.parts.as_ref().is_some_and(|p| !p.parts.is_empty()));
            if ui
                .add_enabled(has_parts, egui::Button::new("🛒 Shopping list"))
                .on_hover_text(
                    "write shopping-list.csv in the project: each part, how many, its price",
                )
                .clicked()
            {
                edit.message = Some(write_shopping_list(edit));
            }
            if edit.message.is_some() && ui.small_button("✕").on_hover_text("hide").clicked() {
                edit.message = None;
            }
            match edit.message.clone() {
                Some(Ok(done)) => {
                    ui.colored_label(GOOD, format!("✔ {done}"));
                }
                Some(Err(why)) => {
                    let first = why.lines().next().unwrap_or_default().to_owned();
                    ui.colored_label(ERROR, format!("✖ {first}"))
                        .on_hover_text(why);
                }
                None => {}
            }
            // What the robot is, in the width the buttons leave: cut
            // where it does not fit, whole under the pointer.
            ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), |ui| {
                ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Truncate);
                let robot = edit.planned().map(|planned| &planned.robot);
                match robot {
                    Some(Err(err)) => {
                        let text = err.to_string();
                        let first = text.lines().next().unwrap_or_default().to_owned();
                        ui.colored_label(ERROR, format!("✖ robot.yaml: {first}"))
                            .on_hover_text(text);
                    }
                    Some(Ok(robot)) => match &robot.parts {
                        Some(parts) => {
                            let count = parts.entries.len();
                            let mut text = format!("{count} entries in `parts:`");
                            if let Some(drive) = &parts.drive {
                                text.push_str(&format!(" · top speed {:.2} m/s", drive.max_speed));
                            }
                            ui.colored_label(MUTED, text);
                            mobility_label(ui, parts);
                            budget_label(ui, parts);
                            // Why it does not drive, or lean: the first note, all
                            // of them under the pointer.
                            if let Some(first) = parts.notes.first() {
                                ui.colored_label(WARNING, format!("⚠ {first}"))
                                    .on_hover_text(parts.notes.join("\n"));
                            }
                        }
                        None => {
                            ui.colored_label(MUTED, "no `parts:` in robot.yaml");
                        }
                    },
                    None => {
                        ui.colored_label(MUTED, "reading robot.yaml…");
                    }
                }
            });
        });
    });
}

/// What the robot weighs, costs and how long its battery lasts, then
/// how many problems the real robot would have (`kd parts --check`),
/// each under the pointer.
fn budget_label(ui: &mut egui::Ui, robot: &Assembly) {
    if robot.parts.is_empty() {
        return;
    }
    ui.colored_label(MUTED, format!("· {}", robot.budget().text()));
    let warnings = robot.checks();
    if warnings.is_empty() {
        ui.colored_label(GOOD, "✔ no problem found")
            .on_hover_text("voltages, currents, ports, addresses, servos and battery checked");
        return;
    }
    let count = warnings.len();
    let text = if count == 1 {
        "⚠ 1 problem".to_owned()
    } else {
        format!("⚠ {count} problems")
    };
    let list: Vec<String> = warnings.iter().map(ToString::to_string).collect();
    ui.colored_label(WARNING, text)
        .on_hover_text(list.join("\n\n"));
}

/// Writes the robot's shopping list in `shopping-list.csv`, in the
/// project folder: what the status bar says, done or why not.
fn write_shopping_list(edit: &ProjectGraph) -> Result<String, String> {
    let (Some(root), Some(robot)) = (
        edit.root(),
        edit.robot().and_then(|robot| robot.parts.as_ref()),
    ) else {
        return Err("no parts in robot.yaml: nothing to buy".to_owned());
    };
    let lines = robot.shopping_list();
    let path = root.join("shopping-list.csv");
    std::fs::write(&path, kodora_parts::csv(&lines))
        .map_err(|err| format!("could not write {}: {err}", path.display()))?;
    let count: usize = lines.iter().map(|line| line.quantity).sum();
    Ok(format!("wrote shopping-list.csv ({count} parts)"))
}

/// How free the robot is to move, once it has joints: its mobility and,
/// with loops, its degree of hyperstatism, how they are found under the
/// pointer.
fn mobility_label(ui: &mut egui::Ui, robot: &Assembly) {
    let mobility = robot.mobility;
    if mobility.motions == 0 {
        return;
    }
    let mut text = format!("· mobility {}", mobility.mobility());
    if !robot.links.is_empty() {
        text.push_str(&format!(" · hyperstatic {}", mobility.hyperstatism()));
    }
    let about = format!(
        "The joints let {} motions; the links that close loops give {} equations, of which {} \
         are independent (the rank r of their derivatives, where the robot is).\n\
         Mobility m = motions − r = {}: how many motions are left free, wheels and servos \
         included.\n\
         Hyperstatism h = equations − r = {}: equations that repeat others; a hyperstatic \
         mechanism needs precise parts (parallel axes…) or play to be built.",
        mobility.motions,
        mobility.equations,
        mobility.rank,
        mobility.mobility(),
        mobility.hyperstatism()
    );
    ui.colored_label(MUTED, text).on_hover_text(about);
}

/// `text` on a dark label at `at`, kept inside the painter's area.
fn note(painter: &egui::Painter, at: Pos2, text: &str, color: Color32) {
    let galley = painter.layout(text.to_owned(), FontId::proportional(13.0), color, 360.0);
    let area = painter.clip_rect();
    let size = galley.size() + Vec2::splat(12.0);
    let mut corner = at;
    corner.x = corner.x.min(area.right() - size.x).max(area.left());
    corner.y = corner.y.min(area.bottom() - size.y).max(area.top());
    let rect = Rect::from_min_size(corner, size);
    painter.rect_filled(rect, 4.0, Color32::from_black_alpha(200));
    painter.galley(rect.min + Vec2::splat(6.0), galley, color);
}

/// Half of `color`, half of `tint`.
fn mix(color: Color32, tint: Color32) -> Color32 {
    let half = |a: u8, b: u8| ((u16::from(a) + u16::from(b)) / 2) as u8;
    Color32::from_rgb(
        half(color.r(), tint.r()),
        half(color.g(), tint.g()),
        half(color.b(), tint.b()),
    )
}

#[cfg(test)]
mod tests {
    use std::time::{Duration, Instant};

    use eframe::egui::{Key, Modifiers, PointerButton, vec2};
    use kodora_parts::At;
    use kodora_project::config::FILE_NAME;

    use super::*;

    /// A robot of a chassis kit, its motors and wheels, and a node.
    const ROVER: &str = "name: rover
parts:
  base: { part: chassis-2wd-acrylic }
  motor_left: { part: tt-motor-1-48, at: motor_left }
  motor_right: { part: tt-motor-1-48, at: motor_right }
  wheel_left: { part: wheel-65mm, on: motor_left }
  wheel_right: { part: wheel-65mm, on: motor_right }
nodes:
  brain:
    use: avoid
";

    /// A robot that is not made of parts.
    const NO_PARTS: &str = "name: rover\nnodes:\n  brain:\n    use: avoid\n";

    /// A project with this robot.yaml, read by a [`ProjectGraph`].
    fn project(yaml: &str) -> (tempfile::TempDir, ProjectGraph) {
        let tmp = tempfile::tempdir().unwrap();
        std::fs::write(tmp.path().join(FILE_NAME), yaml).unwrap();
        let mut edit = ProjectGraph::default();
        edit.set_project(Some(tmp.path().to_path_buf()), None);
        reread(&tmp, &mut edit);
        assert!(
            edit.robot().is_some(),
            "{:?}",
            edit.planned().map(|p| &p.robot)
        );
        (tmp, edit)
    }

    /// Waits until `edit` has read robot.yaml as it is now.
    fn reread(tmp: &tempfile::TempDir, edit: &mut ProjectGraph) {
        let yaml = robot_yaml(tmp);
        let ctx = egui::Context::default();
        let deadline = Instant::now() + Duration::from_secs(10);
        while edit.planned().is_none_or(|planned| planned.yaml != yaml) {
            assert!(Instant::now() < deadline, "robot.yaml never read");
            edit.refresh(&ctx);
            std::thread::sleep(Duration::from_millis(10));
        }
    }

    fn robot_yaml(tmp: &tempfile::TempDir) -> String {
        std::fs::read_to_string(tmp.path().join(FILE_NAME)).unwrap()
    }

    /// The robot of robot.yaml, made of parts.
    fn assembly(edit: &ProjectGraph) -> Assembly {
        edit.robot().unwrap().parts.clone().unwrap()
    }

    /// The Build tab in a window without screen.
    struct Window {
        ctx: egui::Context,
        time: f64,
        tab: BuildTab,
        modifiers: Modifiers,
    }

    impl Window {
        /// The tab of `edit`, drawn twice: placed, then shown.
        fn new(edit: &mut ProjectGraph) -> Self {
            let mut window = Self {
                ctx: egui::Context::default(),
                time: 0.0,
                tab: BuildTab::default(),
                modifiers: Modifiers::NONE,
            };
            window.frame(edit, Vec::new());
            window.frame(edit, Vec::new());
            window
        }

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
            let tab = &mut self.tab;
            let mut output = self.ctx.run_ui(input, |ui| tab.show(ui, edit));
            // Nothing is drawn: the fonts' textures are not needed.
            output.textures_delta.clear();
        }

        fn button(pos: Pos2, pressed: bool) -> egui::Event {
            egui::Event::PointerButton {
                pos,
                button: PointerButton::Primary,
                pressed,
                modifiers: Modifiers::NONE,
            }
        }

        /// Drags with the left button from `from` to `to`, and lets go.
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

        /// Draws two frames: egui tells where a widget is a frame late.
        fn settle(&mut self, edit: &mut ProjectGraph) {
            self.frame(edit, Vec::new());
            self.frame(edit, Vec::new());
        }

        /// The middle of the widget `id`, if it was drawn.
        fn place(&self, id: egui::Id) -> Option<Pos2> {
            self.ctx.read_response(id).map(|row| row.rect.center())
        }

        /// The middle of the part `id` in the library, found by searching
        /// for it (types are closed, and the library is longer than the
        /// window).
        fn row(&mut self, edit: &mut ProjectGraph, id: &str) -> Pos2 {
            self.tab.search = id.to_owned();
            self.settle(edit);
            self.place(part_id(id)).expect(id)
        }

        /// The middle of the basic shape `name` in the library.
        fn shape(&mut self, edit: &mut ProjectGraph, name: &str) -> Pos2 {
            self.tab.search.clear();
            self.settle(edit);
            self.place(shape_id(name)).expect(name)
        }

        /// Clicks at `at`.
        fn click(&mut self, edit: &mut ProjectGraph, at: Pos2) {
            self.frame(edit, vec![egui::Event::PointerMoved(at)]);
            self.frame(edit, vec![Self::button(at, true)]);
            self.frame(edit, vec![Self::button(at, false)]);
            self.settle(edit);
        }

        /// The 3D view.
        fn screen(&self) -> Rect {
            self.ctx.read_response(scene_id()).unwrap().rect
        }

        /// Where the point `[x, y, z]` of the robot's frame is on the
        /// screen.
        fn on_screen(&self, [x, y, z]: [f64; 3]) -> Pos2 {
            let middle = FLOOR_SIZE / 2.0;
            let point = Vec3::new(x as f32 + middle, y as f32 + middle, z as f32);
            let camera = self.tab.camera.unwrap();
            camera.project(point, self.screen()).unwrap().0
        }

        /// The point `at` from the middle of the base's top, on the
        /// screen.
        fn on_top(&self, edit: &ProjectGraph, [x, y]: [f64; 2]) -> Pos2 {
            let top = assembly(edit).top();
            self.on_screen([top[0] + x, top[1] + y, top[2]])
        }
    }

    #[test]
    fn the_library_shows_types_then_their_models() {
        let (_tmp, mut edit) = project(ROVER);
        let mut window = Window::new(&mut edit);
        window.settle(&mut edit);
        // The basic shapes first, then types, closed: no model yet.
        assert!(window.place(shape_id("box")).is_some());
        assert!(window.place(shape_id("torus")).is_some());
        let lidars = window.place(type_id("Sensors/Lidars")).expect("Lidars");
        assert!(window.place(type_id("Motors/Servos")).is_some());
        assert_eq!(window.place(part_id("rplidar-a1")), None);
        // A click shows the lidars, by their names; another hides them.
        window.click(&mut edit, lidars);
        assert!(window.place(part_id("rplidar-a1")).is_some());
        assert!(window.place(part_id("ld19")).is_some());
        assert_eq!(window.place(part_id("mpu-6050")), None);
        window.click(&mut edit, lidars);
        assert_eq!(window.place(part_id("rplidar-a1")), None);
        // A search opens the types it finds.
        window.tab.search = "accelerometer".to_owned();
        window.settle(&mut edit);
        assert!(window.place(part_id("mpu-6050")).is_some());
        assert!(window.place(part_id("bno055")).is_some());
        assert_eq!(window.place(type_id("Sensors/Lidars")), None);
        assert_eq!(window.place(shape_id("box")), None);
        window.tab.search = "plate".to_owned();
        window.settle(&mut edit);
        assert!(window.place(shape_id("box")).is_some());
        assert_eq!(window.place(shape_id("sphere")), None);
        // Cleared: the types are as they were.
        window.tab.search.clear();
        window.settle(&mut edit);
        assert_eq!(window.place(part_id("mpu-6050")), None);
    }

    #[test]
    fn a_part_dropped_on_the_base_is_written_where_it_was_dropped() {
        let (tmp, mut edit) = project(ROVER);
        let mut window = Window::new(&mut edit);
        let target = window.on_top(&edit, [0.04, 0.0]);
        let row = window.row(&mut edit, "rplidar-a1");
        window.drag(&mut edit, row, target);

        let yaml = robot_yaml(&tmp);
        assert!(
            yaml.contains("  lidar: { part: rplidar-a1, at: [0.04, 0] }\n"),
            "{yaml}"
        );
        assert_eq!(
            edit.message,
            Some(Ok(
                "added `lidar` (Slamtec RPLIDAR A1) to robot.yaml".to_owned()
            ))
        );
        reread(&tmp, &mut edit);
        assert_eq!(assembly(&edit).lidars.len(), 1);

        // Ctrl+Z takes it away, Ctrl+Shift+Z puts it back.
        window.key(&mut edit, Key::Z, Modifiers::COMMAND);
        assert_eq!(robot_yaml(&tmp), ROVER);
        window.key(&mut edit, Key::Z, Modifiers::COMMAND | Modifiers::SHIFT);
        assert!(robot_yaml(&tmp).contains("lidar: { part: rplidar-a1"));
    }

    #[test]
    fn a_part_dropped_beside_the_base_is_refused() {
        let (tmp, mut edit) = project(ROVER);
        let mut window = Window::new(&mut edit);
        // The floor in front of the robot, away from it.
        let corner = window.on_screen([0.22, 0.0, 0.0]);
        assert!(window.screen().contains(corner));
        let row = window.row(&mut edit, "rplidar-a1");
        window.drag(&mut edit, row, corner);
        assert_eq!(robot_yaml(&tmp), ROVER);
        assert_eq!(
            edit.message,
            Some(Err(
                "drop it on a part of the robot: it goes against the face \
                      under the pointer"
                    .to_owned()
            ))
        );
    }

    #[test]
    fn a_robot_that_drives_in_five_drops() {
        let (tmp, mut edit) = project(NO_PARTS);
        let mut window = Window::new(&mut edit);
        // A plate: the first part dropped is the base.
        let middle = window.screen().center();
        let row = window.shape(&mut edit, "box");
        window.drag(&mut edit, row, middle);
        let yaml = robot_yaml(&tmp);
        assert!(
            yaml.starts_with(
                "name: rover\nparts:\n  base: { shape: box, size: [0.2, 0.15, 0.003] }\n"
            ),
            "{yaml}"
        );
        reread(&tmp, &mut edit);
        assert_eq!(assembly(&edit).parts.len(), 1);

        // Two motors standing on it, the right one turned around.
        for at in [[0.05, 0.06], [0.05, -0.06]] {
            let target = window.on_top(&edit, at);
            let row = window.row(&mut edit, "tt-motor-1-48");
            window.drag(&mut edit, row, target);
            reread(&tmp, &mut edit);
        }
        let yaml = robot_yaml(&tmp);
        assert!(
            yaml.contains(
                "  motor: { part: tt-motor-1-48, at: [0.05, 0.06, 0.011] }\n  \
                 motor_2: { part: tt-motor-1-48, at: [0.05, -0.06, 0.011], turn: 180 }\n"
            ),
            "{yaml}"
        );
        assert_eq!(assembly(&edit).drive, None);

        // A wheel goes on the motor it is dropped on: the right first.
        for motor in ["motor_2", "motor"] {
            let body = assembly(&edit)
                .placed(motor)
                .unwrap()
                .blocks()
                .next()
                .unwrap();
            let target = window.on_screen(body.center());
            let row = window.row(&mut edit, "wheel-65mm");
            window.drag(&mut edit, row, target);
            reread(&tmp, &mut edit);
        }
        let yaml = robot_yaml(&tmp);
        assert!(
            yaml.contains(
                "  wheel: { part: wheel-65mm, on: motor_2 }\n  \
                 wheel_2: { part: wheel-65mm, on: motor }\n"
            ),
            "{yaml}"
        );
        // It drives.
        let robot = assembly(&edit);
        let drive = robot.drive.as_ref().expect("a drive");
        assert!((drive.track - 0.12).abs() < 1e-9, "{}", drive.track);
        assert_eq!(robot.notes, Vec::<String>::new());
        assert_eq!(robot.nodes[0].name, "base");
    }

    #[test]
    fn a_part_of_the_library_starts_as_its_entry() {
        let library = Library::builtin();
        let (entry, chassis) = Dragged::Part("chassis-2wd-acrylic".to_owned())
            .entry(library, true)
            .unwrap();
        assert_eq!(chassis.kind, kodora_parts::Kind::Chassis);
        assert_eq!(entry.part.as_deref(), Some("chassis-2wd-acrylic"));
        // A basic shape starts with sizes: a plate as the base, a bar on
        // a robot.
        let (entry, plate) = Dragged::Shape("box").entry(library, true).unwrap();
        assert_eq!(plate.name, "box 200 × 150 × 3 mm, PLA");
        assert_eq!(entry.size, Some(vec![0.2, 0.15, 0.003]));
        let (_, bar) = Dragged::Shape("box").entry(library, false).unwrap();
        assert_eq!(key_for(&bar), "box");
        for name in SHAPES {
            assert!(
                Dragged::Shape(name).entry(library, false).is_some(),
                "{name}"
            );
            assert!(
                Dragged::Shape(name).entry(library, true).is_some(),
                "{name}"
            );
        }
    }

    #[test]
    fn a_part_gets_a_name_no_node_or_part_has() {
        let (tmp, mut edit) = project(ROVER);
        let mut window = Window::new(&mut edit);
        // `brain` is a node, `base` a part: a second lidar is `lidar_2`.
        // (The front one second: from the view, the first hides what is
        // behind it.)
        for at in [[-0.04, 0.0], [0.04, 0.0]] {
            let target = window.on_top(&edit, at);
            let row = window.row(&mut edit, "rplidar-a1");
            window.drag(&mut edit, row, target);
            reread(&tmp, &mut edit);
        }
        let yaml = robot_yaml(&tmp);
        assert!(
            yaml.contains("  lidar_2: { part: rplidar-a1, at: [0.04, 0] }"),
            "{yaml}"
        );
    }

    /// A plate with a block on it.
    const PLATE: &str = "name: rover
parts:
  plate: { shape: box, size: [0.2, 0.15, 0.003] }
  block: { shape: box, size: [0.04, 0.04, 0.02], at: [0.03, 0] }
nodes:
  brain:
    use: avoid
";

    #[test]
    fn a_click_selects_a_part_and_its_card_changes_it() {
        let (tmp, mut edit) = project(PLATE);
        let mut window = Window::new(&mut edit);
        // A click on the block selects it and opens its card.
        let robot = assembly(&edit);
        let block = robot.placed("block").unwrap().blocks().next().unwrap();
        let at = window.on_screen(block.center());
        window.click(&mut edit, at);
        assert_eq!(window.tab.selected.as_deref(), Some("block"));
        let field = window
            .place(build_card::field_id("size.x"))
            .expect("the card");

        // Its length dragged: the robot changes at once, robot.yaml once
        // the field is let go.
        window.frame(&mut edit, vec![egui::Event::PointerMoved(field)]);
        window.frame(&mut edit, vec![Window::button(field, true)]);
        for step in 1..=10 {
            let to = field + vec2(3.0 * step as f32, 0.0);
            window.frame(&mut edit, vec![egui::Event::PointerMoved(to)]);
        }
        let draft = window.tab.draft.as_ref().unwrap().entry.clone();
        let length = draft.size.as_ref().unwrap()[0];
        assert!(length > 0.05 && length <= 0.07, "{draft:?}");
        assert_eq!(robot_yaml(&tmp), PLATE);
        window.frame(
            &mut edit,
            vec![Window::button(field + vec2(30.0, 0.0), false)],
        );
        window.settle(&mut edit);
        let yaml = robot_yaml(&tmp);
        let written =
            format!("  block: {{ shape: box, size: [{length}, 0.04, 0.02], at: [0.03, 0] }}\n");
        assert!(yaml.contains(&written), "{yaml}");
        reread(&tmp, &mut edit);
        assert_eq!(assembly(&edit).entries["block"].size, draft.size);

        // Undone at once; a click beside the robot selects nothing.
        window.key(&mut edit, Key::Z, Modifiers::COMMAND);
        assert_eq!(robot_yaml(&tmp), PLATE);
        let beside = window.screen().left_top() + vec2(30.0, 30.0);
        window.click(&mut edit, beside);
        assert_eq!(window.tab.selected, None);
        assert_eq!(window.place(build_card::field_id("size.x")), None);
    }

    /// The left motor of a kit with its wheel, and a lidar.
    const HALF: &str = "name: rover
parts:
  base: { part: chassis-2wd-acrylic }
  motor_left: { part: tt-motor-1-48, at: motor_left }
  wheel_left: { part: wheel-65mm, on: motor_left }
  lidar: { part: rplidar-a1, at: [0.02, 0] }
nodes:
  brain:
    use: avoid
";

    #[test]
    fn keys_mirror_turn_copy_and_remove_the_part_selected() {
        let (tmp, mut edit) = project(HALF);
        let mut window = Window::new(&mut edit);
        let select = |window: &mut Window, edit: &mut ProjectGraph, key: &str| {
            window.tab.selected = Some(key.to_owned());
            window.settle(edit);
        };

        // M: the other motor, at the kit's other mount, with its wheel.
        select(&mut window, &mut edit, "motor_left");
        window.key(&mut edit, Key::M, Modifiers::NONE);
        let yaml = robot_yaml(&tmp);
        assert!(
            yaml.contains(
                "  motor_right: { part: tt-motor-1-48, at: motor_right }\n  \
                 wheel_right: { part: wheel-65mm, on: motor_right }\n"
            ),
            "{yaml}"
        );
        reread(&tmp, &mut edit);
        assert!(assembly(&edit).drive.is_some(), "it drives");
        assert_eq!(window.tab.selected.as_deref(), Some("motor_right"));
        // Undone in one step, and made again.
        window.key(&mut edit, Key::Z, Modifiers::COMMAND);
        assert_eq!(robot_yaml(&tmp), HALF);
        window.key(&mut edit, Key::Z, Modifiers::COMMAND | Modifiers::SHIFT);
        assert_eq!(robot_yaml(&tmp), yaml);
        reread(&tmp, &mut edit);

        // R turns the lidar on itself, Shift+R by 15°.
        select(&mut window, &mut edit, "lidar");
        window.key(&mut edit, Key::R, Modifiers::NONE);
        let yaml = robot_yaml(&tmp);
        assert!(
            yaml.contains("  lidar: { part: rplidar-a1, at: [0.02, 0], turn: 90 }\n"),
            "{yaml}"
        );
        reread(&tmp, &mut edit);
        window.key(&mut edit, Key::R, Modifiers::SHIFT);
        assert!(robot_yaml(&tmp).contains("turn: 105 }"));
        reread(&tmp, &mut edit);

        // Shift+D: a copy follows the pointer, turned as it was; a click
        // puts it down.
        window.key(&mut edit, Key::D, Modifiers::SHIFT);
        assert!(window.tab.carried.is_some());
        let target = window.on_top(&edit, [0.07, 0.03]);
        window.click(&mut edit, target);
        let yaml = robot_yaml(&tmp);
        assert!(
            yaml.contains("  lidar_2: { part: rplidar-a1, at: [0.07, 0.03], turn: 105 }\n"),
            "{yaml}"
        );
        assert!(window.tab.carried.is_none());
        assert_eq!(window.tab.selected.as_deref(), Some("lidar_2"));
        reread(&tmp, &mut edit);
        // Esc puts a copy away before it is put down.
        window.key(&mut edit, Key::D, Modifiers::SHIFT);
        assert!(window.tab.carried.is_some());
        window.key(&mut edit, Key::Escape, Modifiers::NONE);
        assert!(window.tab.carried.is_none());
        assert_eq!(robot_yaml(&tmp), yaml);

        // X removes a part with the parts on it, in one step.
        select(&mut window, &mut edit, "motor_right");
        window.key(&mut edit, Key::X, Modifiers::NONE);
        let removed = robot_yaml(&tmp);
        assert!(!removed.contains("_right"), "{removed}");
        assert_eq!(window.tab.selected, None);
        window.key(&mut edit, Key::Z, Modifiers::COMMAND);
        assert_eq!(robot_yaml(&tmp), yaml);
        reread(&tmp, &mut edit);

        // The reference stays as it is; Esc selects nothing.
        select(&mut window, &mut edit, "base");
        window.key(&mut edit, Key::R, Modifiers::NONE);
        assert_eq!(robot_yaml(&tmp), yaml);
        assert!(
            matches!(&edit.message, Some(Err(why)) if why.contains("the reference")),
            "{:?}",
            edit.message
        );
        window.key(&mut edit, Key::Escape, Modifiers::NONE);
        assert_eq!(window.tab.selected, None);
    }

    #[test]
    fn a_part_dropped_on_a_side_looks_out_of_it() {
        let (tmp, mut edit) = project(PLATE);
        let mut window = Window::new(&mut edit);
        // The front of the block, in its middle.
        let row = window.row(&mut edit, "hc-sr04");
        let block = assembly(&edit)
            .placed("block")
            .unwrap()
            .blocks()
            .next()
            .unwrap();
        let front = window.on_screen(block.frame.point([0.02, 0.0, 0.01]));
        window.drag(&mut edit, row, front);
        assert_eq!(
            edit.message,
            Some(Ok(
                "added `distance` (HC-SR04 ultrasonic distance sensor) to robot.yaml".to_owned()
            ))
        );
        reread(&tmp, &mut edit);
        let robot = assembly(&edit);
        let entry = &robot.entries["distance"];
        assert_eq!(entry.on.as_deref(), Some("block"));
        // Its board against the face (1 mm thick), from the block's top.
        assert_eq!(entry.at, Some(At::Point(vec![0.021, 0.0, -0.01])));
        assert_eq!(entry.turn, None);
        let sensor = robot.placed("distance").unwrap();
        assert!(sensor.frame.x[0] > 0.99, "it looks forward");
    }

    #[test]
    fn a_part_selected_is_moved_by_dragging_it() {
        let (tmp, mut edit) = project(HALF);
        let mut window = Window::new(&mut edit);
        window.tab.selected = Some("lidar".to_owned());
        window.settle(&mut edit);
        let lidar = |edit: &ProjectGraph| {
            let robot = assembly(edit);
            let block = robot.placed("lidar").unwrap().blocks().next().unwrap();
            block.center()
        };
        let camera = window.tab.camera;

        // Dragged from where it is to the back of the chassis: the view
        // does not turn, robot.yaml changes once it is let go.
        let from = window.on_screen(lidar(&edit));
        let to = window.on_top(&edit, [-0.04, 0.03]);
        window.drag(&mut edit, from, to);
        let yaml = robot_yaml(&tmp);
        assert!(
            yaml.contains("  lidar: { part: rplidar-a1, at: [-0.04, 0.03] }\n"),
            "{yaml}"
        );
        assert_eq!(edit.message, Some(Ok("moved `lidar`".to_owned())));
        assert_eq!(window.tab.camera, camera);
        assert_eq!(window.tab.moving, None);
        window.key(&mut edit, Key::Z, Modifiers::COMMAND);
        assert_eq!(robot_yaml(&tmp), HALF);
        reread(&tmp, &mut edit);

        // Let go beside the robot, it stays where it was.
        let from = window.on_screen(lidar(&edit));
        let floor = window.on_screen([0.22, 0.0, 0.0]);
        window.drag(&mut edit, from, floor);
        assert_eq!(robot_yaml(&tmp), HALF);
        assert!(matches!(&edit.message, Some(Err(_))), "{:?}", edit.message);

        // A drag that starts beside the part selected turns the view.
        let beside = window.screen().left_top() + vec2(40.0, 40.0);
        window.drag(&mut edit, beside, beside + vec2(60.0, 0.0));
        assert_ne!(window.tab.camera, camera);
        assert_eq!(robot_yaml(&tmp), HALF);
    }

    /// An arm on a plate, turning around its back end.
    const ARM: &str = "name: arm
parts:
  plate: { shape: box, size: [0.2, 0.15, 0.003] }
  arm: { shape: box, size: [0.1, 0.02, 0.01], at: [0.05, 0], joint: { at: [-0.05, 0, 0] } }
nodes:
  brain:
    use: avoid
";

    /// Where the arm's joint is, in robot.yaml.
    fn start(edit: &ProjectGraph) -> Option<f64> {
        let joint = assembly(edit).entries["arm"].joint.clone()?;
        match joint.start? {
            kodora_parts::Numbers::One(value) => Some(value),
            kodora_parts::Numbers::Each(_) => None,
        }
    }

    #[test]
    fn a_part_with_a_joint_dragged_moves_its_joint() {
        let (tmp, mut edit) = project(ARM);
        let mut window = Window::new(&mut edit);
        window.tab.selected = Some("arm".to_owned());
        window.settle(&mut edit);
        let camera = window.tab.camera;

        // From the arm's end, a quarter around its joint: it turns, the
        // view does not, and robot.yaml says where it is once let go.
        let robot = assembly(&edit);
        let joint = robot.joints[0].frame.origin;
        assert!(joint[0].abs() < 1e-9, "{joint:?}");
        let end = window.on_screen([0.09, 0.0, joint[2] + 0.01]);
        let left = window.on_screen([0.0, 0.09, joint[2]]);
        window.drag(&mut edit, end, left);
        reread(&tmp, &mut edit);
        let turned = start(&edit).expect("a joint moved");
        assert!((80.0..100.0).contains(&turned), "{turned}");
        assert_eq!(edit.message, Some(Ok("changed `arm`".to_owned())));
        assert_eq!(window.tab.camera, camera);
        assert_eq!(window.tab.posing, None);
        // Placed where it was: only its joint moved.
        let entry = &assembly(&edit).entries["arm"];
        assert_eq!(entry.at, Some(At::Point(vec![0.05, 0.0])));
        let arm = assembly(&edit).placed("arm").unwrap().frame;
        assert!(arm.origin[1] > 0.04, "{arm:?}");
        window.key(&mut edit, Key::Z, Modifiers::COMMAND);
        assert_eq!(robot_yaml(&tmp), ARM);
        reread(&tmp, &mut edit);

        // With Ctrl, the part itself moves, its joint as it was.
        let middle = window.on_screen([0.05, 0.0, joint[2] + 0.01]);
        let back = window.on_top(&edit, [-0.06, -0.04]);
        window.modifiers = Modifiers::COMMAND;
        window.drag(&mut edit, middle, back);
        window.modifiers = Modifiers::NONE;
        reread(&tmp, &mut edit);
        let entry = assembly(&edit).entries["arm"].clone();
        assert_ne!(entry.at, Some(At::Point(vec![0.05, 0.0])), "{entry:?}");
        let hinge = kodora_parts::JointSpec {
            at: Some(vec![-0.05, 0.0, 0.0]),
            ..Default::default()
        };
        assert_eq!(entry.joint, Some(hinge));
        assert_eq!(edit.message, Some(Ok("moved `arm`".to_owned())));
    }

    #[test]
    fn a_joint_is_moved_with_its_slider_on_the_card() {
        let (tmp, mut edit) = project(ARM);
        let mut window = Window::new(&mut edit);
        window.tab.selected = Some("arm".to_owned());
        window.settle(&mut edit);
        let rail = window
            .ctx
            .read_response(build_card::field_id("joint.turn z"))
            .expect("the joint's slider")
            .rect;
        let from = rail.left_center() + vec2(8.0, 0.0);
        let to = rail.left_center() + vec2(90.0, 0.0);
        window.frame(&mut edit, vec![egui::Event::PointerMoved(from)]);
        window.frame(&mut edit, vec![Window::button(from, true)]);
        for step in 1..=10 {
            let at = from + (to - from) * (step as f32 / 10.0);
            window.frame(&mut edit, vec![egui::Event::PointerMoved(at)]);
        }
        // The robot follows the slider; robot.yaml waits for it to be let
        // go.
        assert_eq!(robot_yaml(&tmp), ARM);
        let draft = window.tab.draft.as_ref().unwrap().entry.clone();
        assert!(draft.joint.as_ref().unwrap().start.is_some(), "{draft:?}");
        window.frame(&mut edit, vec![Window::button(to, false)]);
        window.settle(&mut edit);
        reread(&tmp, &mut edit);
        let turned = start(&edit).expect("written");
        assert!(turned > 0.0 && turned <= 180.0, "{turned}");
    }

    /// A parallelogram four-bar linkage: crank, coupler, rocker, the
    /// coupler linked to the rocker's top.
    const FOUR_BAR: &str = "name: linkage
parts:
  plate: { shape: box, size: [0.2, 0.15, 0.003] }
  crank: { shape: box, size: [0.04, 0.01, 0.005], at: [-0.05, 0.02], turn: 90, joint: { at: [-0.02, 0, 0] } }
  coupler: { shape: box, size: [0.1, 0.01, 0.005], on: crank, at: [0.02, -0.05], turn: -90, joint: { at: [-0.05, 0, 0] }, link: { to: rocker, at: [0.02, 0, 0] } }
  rocker: { shape: box, size: [0.04, 0.01, 0.005], at: [0.05, 0.02], turn: 90, joint: { at: [-0.02, 0, 0] } }
nodes:
  brain:
    use: avoid
";

    /// Where the joint of `key` is in the robot of robot.yaml.
    fn joint_value(edit: &ProjectGraph, key: &str) -> f64 {
        assembly(edit)
            .joints
            .iter()
            .find(|joint| joint.key == key)
            .unwrap()
            .values[0]
    }

    #[test]
    fn a_crank_dragged_moves_its_linkage() {
        let (tmp, mut edit) = project(FOUR_BAR);
        let robot = assembly(&edit);
        assert_eq!(robot.mobility.mobility(), 1);
        assert_eq!(robot.mobility.hyperstatism(), 3);
        let mut window = Window::new(&mut edit);
        window.tab.selected = Some("crank".to_owned());
        window.settle(&mut edit);
        // From the crank's middle, 30° around its joint.
        let (radius, angle) = (0.025_f64, 30_f64.to_radians());
        let from = window.on_screen([-0.05, radius, 0.008]);
        let to = window.on_screen([-0.05 - radius * angle.sin(), radius * angle.cos(), 0.003]);
        window.drag(&mut edit, from, to);
        reread(&tmp, &mut edit);
        let crank = joint_value(&edit, "crank");
        assert!((20.0..40.0).contains(&crank), "{crank}");
        // The rocker followed, its `start:` not written: the crank drives.
        assert!((joint_value(&edit, "rocker") - crank).abs() < 1e-3);
        assert!(
            assembly(&edit).entries["rocker"]
                .joint
                .as_ref()
                .unwrap()
                .start
                .is_none()
        );
        assert!(assembly(&edit).links[0].closed);
        assert_eq!(assembly(&edit).notes, Vec::<String>::new());
    }

    #[test]
    fn the_point_of_a_link_is_picked_on_the_robot() {
        let (tmp, mut edit) = project(FOUR_BAR);
        let mut window = Window::new(&mut edit);
        window.tab.selected = Some("coupler".to_owned());
        window.settle(&mut edit);
        let robot = assembly(&edit);
        window.tab.act(
            Action::PickLink("coupler".to_owned()),
            &mut edit,
            Some(&robot),
        );
        // A click on the rocker's middle: the link goes there, from the
        // rocker's anchor.
        let middle = window.on_screen([0.05, 0.02, 0.008]);
        window.click(&mut edit, middle);
        assert_eq!(window.tab.picking, None);
        reread(&tmp, &mut edit);
        let link = assembly(&edit).entries["coupler"].link.clone().unwrap();
        assert_eq!(link.to, "rocker");
        let at = link.at.unwrap_or_default();
        assert!(at.iter().all(|value| value.abs() < 0.002), "{at:?}");
        // The coupler's point that goes with it is the one there when
        // every joint is at 0: the loop is closed, the link drawn there.
        let built = assembly(&edit);
        assert!(built.links[0].closed);
        let rocker = built.placed("rocker").unwrap().frame;
        let middle = rocker.point([0.0, 0.0, 0.005]);
        let origin = built.links[0].frame.origin;
        assert!(
            (0..3).all(|i| (origin[i] - middle[i]).abs() < 0.002),
            "{origin:?}"
        );
        assert_eq!(built.mobility.mobility(), 1);
    }

    #[test]
    fn a_part_removed_takes_the_links_to_it_away() {
        let (tmp, mut edit) = project(FOUR_BAR);
        let mut window = Window::new(&mut edit);
        let robot = assembly(&edit);
        window
            .tab
            .act(Action::Remove("rocker".to_owned()), &mut edit, Some(&robot));
        let yaml = robot_yaml(&tmp);
        assert!(!yaml.contains("rocker"), "{yaml}");
        assert!(yaml.contains("  coupler: { shape: box"), "{yaml}");
        reread(&tmp, &mut edit);
        assert!(assembly(&edit).links.is_empty());
        // One step back.
        window.key(&mut edit, Key::Z, Modifiers::COMMAND);
        assert_eq!(robot_yaml(&tmp), FOUR_BAR);
    }

    #[test]
    fn the_status_bar_counts_problems_and_writes_the_shopping_list() {
        let (tmp, mut edit) = project(ROVER);
        // Nothing powers the motors yet.
        let warnings = assembly(&edit).checks();
        assert!(
            warnings.iter().any(|warning| warning.code == "KD1252"),
            "{warnings:?}"
        );
        // The status bar and its problems are drawn.
        let _window = Window::new(&mut edit);
        assert_eq!(
            write_shopping_list(&edit),
            Ok("wrote shopping-list.csv (5 parts)".to_owned())
        );
        let csv = std::fs::read_to_string(tmp.path().join("shopping-list.csv")).unwrap();
        assert!(
            csv.lines()
                .any(|line| line.starts_with("tt-motor-1-48,") && line.contains(",2,")),
            "{csv}"
        );
    }

    #[test]
    fn a_part_is_connected_to_the_ports_its_boards_have() {
        let (_tmp, edit) = project(
            "name: r
parts:
  base: { shape: box, size: [0.2, 0.15, 0.003] }
  pi: { part: raspberry-pi-4b }
  lidar: { part: rplidar-a1, at: [0.05, 0] }
  imu: { part: mpu-6050, at: [-0.05, 0] }
  arduino: { part: arduino-uno-r3, at: [0, 0.05] }
nodes:
  brain:
    use: avoid
",
        );
        let robot = assembly(&edit);
        let choices = |key: &str| {
            let placed = robot.placed(key).unwrap();
            build_card::port_choices(&robot, key, &placed.part)
        };
        assert_eq!(choices("lidar"), ["pi.usb"]);
        assert_eq!(choices("imu"), ["pi.i2c", "arduino.i2c"]);
        assert_eq!(choices("arduino"), ["pi.usb"]);
        assert_eq!(choices("pi"), Vec::<String>::new());
    }
}

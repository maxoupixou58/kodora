//! The Build tab: the robot made of parts, in 3D, with the library of
//! parts beside it. The first part dropped is the robot's base, the
//! reference the others are fixed on; each part dropped next is written
//! in robot.yaml's `parts:` where it was dropped (Ctrl+Z undoes it): on
//! the base's top, a motor on a free mount of a chassis kit, a wheel on
//! the shaft of the closest motor without one. The robot shown is the
//! one `kd run` builds from robot.yaml, so what is seen here is what is
//! simulated.

use std::collections::BTreeSet;
use std::path::Path;

use eframe::egui::{
    self, Color32, FontId, Pos2, Rect, RichText, Sense, Stroke, Vec2, text::LayoutJob, vec2,
};
use kodora_core::msgs::Pose;
use kodora_parts::{
    Assembly, At, CATEGORIES, Entry, Kind, Library, Material, Part, SHAPES, Sizes, Turn, shape_part,
};
use kodora_project::edit::Change;
use kodora_sim::geometry::{Point, polygon_contains};
use serde_json::{Value, json};

use crate::graph_edit::{ProjectGraph, unique_name};
use crate::graph_tab::{REDO, UNDO};
use crate::robot::{BACKGROUND, FLOOR, parts_3d};
use crate::scene3d::{self, Camera, Floor, Scene, Vec3};
use crate::style::{ERROR, GOOD, MUTED, WARNING};

/// The floor under the robot, in meters (a square), and its grid.
const FLOOR_SIZE: f32 = 0.6;
const GRID_STEP: f32 = 0.05;
/// Parts are placed on a grid of this many millimeters.
const SNAP_MM: f64 = 5.0;
/// The part being placed is drawn in its colours mixed with this one.
const GHOST: Color32 = Color32::from_rgb(120, 230, 150);
/// The name of the first part, the reference the others are fixed on.
const BASE: &str = "base";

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

/// Where a part dropped on the robot goes, as robot.yaml says it.
#[derive(Debug, Clone, PartialEq)]
struct Placement {
    /// Its name in `parts:`.
    key: String,
    /// Its entry: its part or its shape, and where it is.
    entry: Entry,
}

impl Placement {
    /// The fields of its line in robot.yaml, in the order they are
    /// written: `{ part: …, on: …, at: [x, y], turn: 180, power: … }`.
    fn fields(&self) -> Vec<(String, Value)> {
        let entry = &self.entry;
        let numbers = |values: &[f64]| Value::Array(values.iter().map(|v| number(*v)).collect());
        let mut fields = Vec::new();
        let mut add = |name: &str, value: Value| fields.push((name.to_owned(), value));
        if let Some(part) = &entry.part {
            add("part", json!(part));
        }
        if let Some(shape) = &entry.shape {
            add("shape", json!(shape));
        }
        if let Some(size) = &entry.size {
            add("size", numbers(size));
        }
        for (name, value) in [
            ("radius", entry.radius),
            ("height", entry.height),
            ("tube", entry.tube),
        ] {
            if let Some(value) = value {
                add(name, number(value));
            }
        }
        if let Some(on) = &entry.on {
            add("on", json!(on));
        }
        match &entry.at {
            Some(At::Point(at)) => add("at", numbers(at)),
            Some(At::Mount(mount)) => add("at", json!(mount)),
            None => {}
        }
        match entry.turn {
            Some(Turn::Around(degrees)) => add("turn", number(degrees)),
            Some(Turn::Angles(angles)) => add("turn", numbers(&angles)),
            None => {}
        }
        if let Some(power) = &entry.power {
            add("power", json!(power));
        }
        fields
    }

    /// Where it goes, as shown while it is dragged: `on: motor_left`,
    /// `at: [0.04, 0]  turn: 180`.
    fn hint(&self) -> String {
        let shown: Vec<String> = self
            .fields()
            .into_iter()
            .filter(|(name, _)| ["on", "at", "turn", "power"].contains(&name.as_str()))
            .map(|(name, value)| match value {
                Value::String(text) => format!("{name}: {text}"),
                value => format!("{name}: {}", value.to_string().replace(',', ", ")),
            })
            .collect();
        shown.join("  ")
    }
}

/// A length in meters for robot.yaml: `0` rather than `0.0`.
fn number(meters: f64) -> Value {
    if meters.fract() == 0.0 {
        json!(meters as i64)
    } else {
        json!(meters)
    }
}

/// `meters` on the grid of [`SNAP_MM`] millimeters. Counted in whole
/// millimeters, so that robot.yaml gets `0.045` and not `0.04500000001`.
fn snap(meters: f64) -> f64 {
    let millimeters = (meters * 1000.0 / SNAP_MM).round() * SNAP_MM;
    millimeters / 1000.0
}

/// A length in whole millimeters, rounded up, for robot.yaml.
fn millimeters(meters: f64) -> f64 {
    // Less a hair: 0.011 m is not 11.000000001 mm, so not 12.
    (meters * 1000.0 - 1e-6).ceil() / 1000.0
}

/// The name a part gets in `parts:`, before it is made unique.
fn key_for(part: &Part) -> &'static str {
    match part.kind {
        Kind::Computer => "computer",
        Kind::Microcontroller => "board",
        Kind::Lidar => "lidar",
        Kind::Distance => "distance",
        Kind::Imu => "imu",
        Kind::Line => "line_sensor",
        Kind::Bumper => "bumper",
        Kind::Camera => "camera",
        Kind::Motor => "motor",
        Kind::Servo => "servo",
        Kind::Driver => "driver",
        Kind::ServoDriver => "servo_driver",
        Kind::Battery => "battery",
        Kind::Regulator => "regulator",
        Kind::Chassis => "chassis",
        Kind::Wheel => "wheel",
        Kind::Caster => "caster",
        Kind::Shape => match part.id.as_str() {
            "sphere" => "ball",
            "torus" => "ring",
            "cylinder" => "cylinder",
            "pyramid" => "pyramid",
            "cone" => "cone",
            _ => "box",
        },
    }
}

/// Where the pointer is over the robot: the point under it on the plane
/// of its base's top, in the robot's frame, and whether it is over the
/// base.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Spot {
    point: Point,
    on_base: bool,
}

/// Where the part `part` of `entry` (before it is placed), named `key`,
/// goes when it is dropped on `robot` (`None`: robot.yaml has no parts
/// yet: it becomes the base), or why it cannot go there.
fn placement(
    entry: Entry,
    part: &Part,
    key: String,
    robot: Option<&Assembly>,
    spot: Option<Spot>,
) -> Result<Placement, String> {
    let Some(robot) = robot else {
        return Ok(Placement { key, entry });
    };
    let mut entry = entry;
    let base = robot.reference();
    // On the base's top, where it is dropped, standing on it.
    let on_top = |entry: &mut Entry| -> Result<f64, String> {
        let spot = spot
            .filter(|spot| spot.on_base)
            .ok_or_else(|| format!("drop it on `{}`, the base: parts go on its top", base.key))?;
        let top = robot.top();
        let (x, y) = (snap(spot.point.x - top[0]), snap(spot.point.y - top[1]));
        // A motor's origin is its shaft: it is lifted to stand on the top.
        let lift = millimeters(-lowest(part).min(0.0));
        entry.at = Some(At::Point(if lift > 0.0 {
            vec![x, y, lift]
        } else {
            vec![x, y]
        }));
        Ok(y)
    };
    match part.kind {
        Kind::Wheel => {
            let motor = free_motor(robot, spot).ok_or(
                "a wheel goes on the shaft of a motor that has none: put a motor on the robot \
                 first",
            )?;
            entry.on = Some(motor.to_owned());
        }
        Kind::Motor => {
            if let Some(mount) = free_mount(robot, "motor_", spot) {
                entry.at = Some(At::Mount(mount));
            } else if on_top(&mut entry)? < 0.0 {
                // On the right, its shaft points to the right.
                entry.turn = Some(Turn::Around(180.0));
            }
        }
        Kind::Caster => match free_mount(robot, "caster", spot) {
            Some(mount) => entry.at = Some(At::Mount(mount)),
            None => {
                on_top(&mut entry)?;
            }
        },
        _ => {
            on_top(&mut entry)?;
        }
    }
    entry.power = power_for(robot, part.kind);
    Ok(Placement { key, entry })
}

/// The lowest point of `part` from its origin (m): below 0 for a motor,
/// whose origin is its shaft.
fn lowest(part: &Part) -> f64 {
    part.shape
        .iter()
        .map(|block| {
            let (form, frame) = block.solid();
            let block = kodora_sim::Block3 {
                name: String::new(),
                form,
                frame,
                color: [0; 3],
            };
            block.bottom()
        })
        .fold(0.0, f64::min)
}

/// The motor of `robot` without a wheel closest to `spot` (the first one
/// without a spot).
fn free_motor(robot: &Assembly, spot: Option<Spot>) -> Option<&str> {
    let free = robot.parts.iter().filter(|placed| {
        placed.part.kind == Kind::Motor
            && !robot.parts.iter().any(|other| {
                other.part.kind == Kind::Wheel && other.on.as_deref() == Some(&placed.key)
            })
    });
    let distance = |placed: &&kodora_parts::Placed| {
        spot.map_or(0.0, |spot| {
            let [x, y, _] = placed.frame.origin;
            (x - spot.point.x).hypot(y - spot.point.y)
        })
    };
    free.min_by(|a, b| distance(a).total_cmp(&distance(b)))
        .map(|placed| placed.key.as_str())
}

/// The mount of the base whose name starts with `prefix` that no part
/// uses yet, closest to `spot` (the first one without a spot).
fn free_mount(robot: &Assembly, prefix: &str, spot: Option<Spot>) -> Option<String> {
    let base = robot.reference();
    let used = |name: &str| {
        robot.entries.values().any(|entry| {
            entry.at == Some(At::Mount(name.to_owned()))
                && entry.on.as_deref().is_none_or(|on| on == base.key)
        })
    };
    let distance = |at: [f64; 3]| {
        spot.map_or(0.0, |spot| {
            let [x, y, _] = base.frame.point(at);
            (x - spot.point.x).hypot(y - spot.point.y)
        })
    };
    base.part
        .mounts
        .iter()
        .filter(|(name, _)| name.starts_with(prefix) && !used(name))
        .min_by(|(_, a), (_, b)| distance(a.at()).total_cmp(&distance(b.at())))
        .map(|(name, _)| name.clone())
}

/// What powers a part of `kind` dropped on `robot`, when the robot has
/// only one part that can: a motor's driver, a driver's battery, a
/// servo's servo driver.
fn power_for(robot: &Assembly, kind: Kind) -> Option<String> {
    let sources: &[Kind] = match kind {
        Kind::Motor => &[Kind::Driver],
        Kind::Driver => &[Kind::Battery, Kind::Regulator],
        Kind::Servo => &[Kind::ServoDriver],
        _ => return None,
    };
    let mut found = robot
        .parts
        .iter()
        .filter(|placed| sources.contains(&placed.part.kind));
    match (found.next(), found.next()) {
        (Some(only), None) => Some(only.key.clone()),
        _ => None,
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

#[derive(Default)]
pub struct BuildTab {
    /// The 3D camera, once the tab was shown.
    camera: Option<Camera>,
    /// The text typed in the library's search field.
    search: String,
    /// The types of parts opened in the library: `Sensors/Lidars`.
    open: BTreeSet<String>,
    /// The library, read again when robot.yaml changes.
    built: Option<Built>,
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

        // Ctrl+Z belongs to the text being typed.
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
        }

        egui::Panel::top("build_status").show(ui, |ui| status_bar(ui, edit));
        // Borrowed field by field: the library is read while the search
        // and the camera change.
        let Self {
            camera,
            search,
            open,
            built,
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
        egui::CentralPanel::no_frame().show(ui, |ui| scene(ui, camera, edit, library));
    }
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

/// The robot in 3D on a small floor, where parts are dropped. A drag
/// turns around it, a right or middle drag (or Shift and a drag)
/// moves, the wheel zooms, a double-click shows it all again.
fn scene(
    ui: &mut egui::Ui,
    camera: &mut Option<Camera>,
    edit: &mut ProjectGraph,
    library: Option<&Library>,
) {
    let (area, painter) = ui.allocate_painter(ui.available_size(), Sense::hover());
    let response = ui.interact(area.rect, scene_id(), Sense::click_and_drag());
    let screen = response.rect;
    // The robot from the front, a little to its right, close enough
    // for its parts to be seen.
    let fit = || {
        let mut camera = Camera::fit(FLOOR_SIZE, FLOOR_SIZE);
        camera.target.z = 0.05;
        camera.yaw += 0.6;
        camera.pitch = 0.6;
        camera.distance *= 0.6;
        camera
    };
    let camera = camera.get_or_insert_with(fit);
    if response.double_clicked() {
        *camera = fit();
    }
    camera.steer(ui, &response);
    let camera = *camera;

    let config = edit.robot();
    let problem = match edit.planned().map(|planned| &planned.robot) {
        Some(Err(err)) => Some(err.to_string()),
        _ => None,
    };
    let robot: Option<&Assembly> = config.and_then(|config| config.parts.as_ref());
    // The robot stands in the middle of the floor, facing +x.
    let middle = f64::from(FLOOR_SIZE) / 2.0;
    let pose = Pose::planar(middle, middle, 0.0);

    // What is dragged over the scene, and where it would go.
    let pointer = ui.input(|input| input.pointer.latest_pos());
    let dragged = response.dnd_hover_payload::<Dragged>();
    let dropped = response.dnd_release_payload::<Dragged>();
    let held = dropped.clone().or(dragged);
    let proposal = match (held, library, config) {
        (Some(held), Some(library), Some(config)) if problem.is_none() => {
            held.entry(library, robot.is_none()).map(|(entry, part)| {
                let key = match robot {
                    Some(_) => unique_name(config, key_for(&part)),
                    None => unique_name(config, BASE),
                };
                let spot = pointer.and_then(|at| spot(&camera, screen, at, robot));
                placement(entry, &part, key, robot, spot)
            })
        }
        (Some(_), _, _) => Some(Err(match &problem {
            Some(problem) => format!("robot.yaml has an error: {problem}"),
            None => "robot.yaml is still being read".to_owned(),
        })),
        _ => None,
    };
    // The robot with the part, as it would be built.
    let ghost: Option<Result<(Placement, Assembly), String>> = match (&proposal, library) {
        (Some(Ok(placement)), Some(library)) => {
            let mut entries = robot.map(|robot| robot.entries.clone()).unwrap_or_default();
            entries.insert(placement.key.clone(), placement.entry.clone());
            Some(
                Assembly::build(&entries, library)
                    .map(|built| (placement.clone(), built))
                    .map_err(|err| err.to_string()),
            )
        }
        (Some(Err(why)), _) => Some(Err(why.clone())),
        _ => None,
    };

    let mut scene = Scene {
        floor: Some(Floor {
            width: FLOOR_SIZE,
            height: FLOOR_SIZE,
            color: FLOOR,
            step: GRID_STEP,
        }),
        ..Scene::default()
    };
    match &ghost {
        Some(Ok((placement, built))) => {
            parts_3d(&mut scene, &pose, &built.look());
            let new = format!("{} (", placement.key);
            for block in &mut scene.blocks {
                if block.name.starts_with(&new) {
                    block.color = mix(block.color, GHOST);
                }
            }
        }
        _ => {
            if let Some(robot) = robot {
                parts_3d(&mut scene, &pose, &robot.look());
            }
        }
    }
    // Where parts can go, while one is dragged: the base's top.
    if let (Some(_), Some(robot)) = (&ghost, robot) {
        let outline = robot.outline(&robot.reference().key);
        let height = robot.top()[2] as f32 + 0.001;
        let lift =
            |point: &Point| Vec3::new((point.x + middle) as f32, (point.y + middle) as f32, height);
        for (a, b) in outline.iter().zip(outline.iter().cycle().skip(1)) {
            scene.lines.push((lift(a), lift(b), Stroke::new(1.5, GOOD)));
        }
    }

    painter.rect_filled(screen, 0.0, BACKGROUND);
    let dragging = ghost.is_some();
    let pointed = response
        .hover_pos()
        .filter(|_| !dragging)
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
    painter.text(
        screen.left_bottom() + Vec2::new(8.0, -8.0),
        egui::Align2::LEFT_BOTTOM,
        "drag a part from the library onto the robot · drag: turn · right drag: move · \
             wheel: zoom · double-click: see all · Ctrl+Z: undo",
        FontId::proportional(11.0),
        MUTED,
    );
    // What the part would be, by the pointer.
    if let (Some(ghost), Some(at)) = (&ghost, pointer) {
        let (text, color) = match ghost {
            Ok((placement, _)) => (format!("{}  {}", placement.key, placement.hint()), GOOD),
            Err(why) => (why.clone(), WARNING),
        };
        note(&painter, at + Vec2::new(16.0, 16.0), &text, color);
    }
    if let Some(index) = pointed {
        response.on_hover_text_at_pointer(&scene.blocks[index].name);
    }

    if dropped.is_some() {
        match ghost {
            Some(Ok((placement, built))) => {
                let name = built
                    .parts
                    .iter()
                    .find(|placed| placed.key == placement.key)
                    .map(|placed| placed.part.name.clone())
                    .unwrap_or_default();
                edit.apply(
                    &Change::AddPart {
                        key: placement.key.clone(),
                        fields: placement.fields(),
                    },
                    format!("added `{}` ({name}) to robot.yaml", placement.key),
                );
            }
            Some(Err(why)) => edit.message = Some(Err(why)),
            None => {}
        }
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

/// Where `at`, a point of `screen`, is over the robot: the point under
/// it on the plane of the base's top, in the robot's frame, and whether
/// it is over the base.
fn spot(camera: &Camera, screen: Rect, at: Pos2, robot: Option<&Assembly>) -> Option<Spot> {
    if !screen.contains(at) {
        return None;
    }
    let robot = robot?;
    let top = robot.top();
    let hit = camera.on_plane(screen, at, top[2] as f32)?;
    let middle = f64::from(FLOOR_SIZE) / 2.0;
    let point = Point::new(f64::from(hit.x) - middle, f64::from(hit.y) - middle);
    let on_base = polygon_contains(&robot.outline(&robot.reference().key), point);
    Some(Spot { point, on_base })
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
        });
    });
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
        // A corner of the floor, far from the robot.
        let corner = window.on_screen([0.25, 0.25, 0.0]);
        let row = window.row(&mut edit, "rplidar-a1");
        window.drag(&mut edit, row, corner);
        assert_eq!(robot_yaml(&tmp), ROVER);
        assert_eq!(
            edit.message,
            Some(Err(
                "drop it on `base`, the base: parts go on its top".to_owned()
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

        // A wheel goes on the closest motor without one: the right first.
        for at in [[0.05, -0.09], [0.05, 0.09]] {
            let target = window.on_top(&edit, at);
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
    fn each_kind_of_part_has_its_place() {
        let (_tmp, edit) = project(ROVER);
        let robot = assembly(&edit);
        let library = Library::builtin();
        let part = |id: &str| library.get(id).unwrap();
        let place = |robot: &Assembly, id: &str, spot: Option<Spot>| {
            let (entry, part) = Dragged::Part(id.to_owned()).entry(library, false).unwrap();
            placement(entry, &part, key_for(&part).to_owned(), Some(robot), spot)
        };
        let top = robot.top();
        let on_base = |x: f64, y: f64| {
            Some(Spot {
                point: Point::new(top[0] + x, top[1] + y),
                on_base: true,
            })
        };
        let spot = on_base(-0.0412, 0.0274);

        // A board goes where it is dropped, on a grid of 5 mm.
        let pi = place(&robot, "raspberry-pi-4b", spot).unwrap();
        assert_eq!(pi.key, "computer");
        assert_eq!(pi.hint(), "at: [-0.04, 0.025]");
        assert_eq!(
            pi.fields(),
            vec![
                ("part".to_owned(), json!("raspberry-pi-4b")),
                ("at".to_owned(), json!([-0.04, 0.025])),
            ]
        );
        let refused = place(&robot, "raspberry-pi-4b", None).unwrap_err();
        assert_eq!(refused, "drop it on `base`, the base: parts go on its top");
        let beside = spot.map(|spot| Spot {
            on_base: false,
            ..spot
        });
        assert!(place(&robot, "raspberry-pi-4b", beside).is_err());
        // A caster goes on the chassis's caster mount, while it is free.
        let caster = place(&robot, "ball-caster", spot).unwrap();
        assert_eq!(caster.entry.at, Some(At::Mount("caster".to_owned())));
        // The motor mounts are taken: a motor stands on the top, turned
        // around on the right.
        let motor = place(&robot, "jga25-370-encoder", on_base(0.0, -0.05)).unwrap();
        assert_eq!(motor.hint(), "at: [0, -0.05, 0.013]  turn: 180");
        // Each motor has its wheel.
        let refused = place(&robot, "wheel-65mm", spot).unwrap_err();
        assert!(
            refused.starts_with("a wheel goes on the shaft of a motor"),
            "{refused}"
        );
        // Even a second chassis kit can go on the robot.
        assert!(place(&robot, "chassis-4wd-acrylic", spot).is_ok());

        // On the chassis alone, a motor takes the closest free mount, and
        // the robot's only driver powers it.
        let (_tmp, edit) = project(
            "name: rover\nparts:\n  base: { part: chassis-2wd-acrylic }\n  \
             driver: { part: l298n, at: [-0.06, 0] }\nnodes:\n  brain:\n    use: avoid\n",
        );
        let chassis = assembly(&edit);
        let top = chassis.top();
        let right = Some(Spot {
            point: Point::new(top[0], top[1] - 0.05),
            on_base: true,
        });
        let motor = place(&chassis, "tt-motor-1-48", right).unwrap();
        assert_eq!(motor.hint(), "at: motor_right  power: driver");
        let left = place(&chassis, "tt-motor-1-48", None).unwrap();
        assert_eq!(left.entry.at, Some(At::Mount("motor_left".to_owned())));

        // Without a robot, any part starts one, where it is.
        let (entry, chassis) = Dragged::Part("chassis-2wd-acrylic".to_owned())
            .entry(library, true)
            .unwrap();
        let first = placement(entry, &chassis, BASE.to_owned(), None, None).unwrap();
        assert_eq!(
            first.fields(),
            vec![("part".to_owned(), json!("chassis-2wd-acrylic"))]
        );
        assert_eq!(part("chassis-2wd-acrylic").kind, Kind::Chassis);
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
    fn lengths_are_written_as_people_write_them() {
        assert_eq!(snap(0.0412), 0.04);
        assert_eq!(snap(-0.0274), -0.025);
        assert_eq!(snap(0.0451), 0.045);
        assert_eq!(number(0.0).to_string(), "0");
        assert_eq!(number(snap(0.0451)).to_string(), "0.045");
        assert_eq!(millimeters(0.0105), 0.011);
        assert_eq!(millimeters(0.011), 0.011);
    }

    #[test]
    fn a_part_gets_a_name_no_node_or_part_has() {
        let (tmp, mut edit) = project(ROVER);
        let mut window = Window::new(&mut edit);
        // `brain` is a node, `base` a part: a second lidar is `lidar_2`.
        for at in [[0.04, 0.0], [-0.04, 0.0]] {
            let target = window.on_top(&edit, at);
            let row = window.row(&mut edit, "rplidar-a1");
            window.drag(&mut edit, row, target);
            reread(&tmp, &mut edit);
        }
        let yaml = robot_yaml(&tmp);
        assert!(
            yaml.contains("  lidar_2: { part: rplidar-a1, at: [-0.04, 0] }"),
            "{yaml}"
        );
    }
}

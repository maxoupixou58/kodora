//! The card of the part selected in the Build tab, on the right: what it
//! is and what it is on, where it is (millimeters and degrees), how it
//! moves on it (its joint, a slider for each motion), its sizes and
//! material for a basic shape, what powers it, and its specifications
//! with their sources. While a field is dragged, the robot
//! is shown changed; robot.yaml is written when the field is let go.

use eframe::egui::{self, DragValue, RichText};
use kodora_parts::{
    Assembly, At, Axis, Color, Entry, JointKind, JointSpec, Kind, LinkSpec, Material, Numbers,
    PITCH, Part, Placed,
};

use crate::parts_edit::{power_sources, round, turn_of};
use crate::posing;
use crate::style::{ERROR, MUTED, WARNING};

/// What the card asks for.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum CardAction {
    /// A field was let go: write the entry in robot.yaml.
    Commit,
    /// Remove the part and the parts on it (X).
    Remove,
    /// Turn it on itself by so many degrees (R).
    Turn(f64),
    /// Copy it with the parts on it, to put down somewhere else (Shift+D).
    Copy,
    /// Add its mirror image on the other side (M).
    Mirror,
    /// Wait for a click on the robot: where its link is.
    PickLink,
    /// Close the card: nothing is selected (Esc).
    Close,
}

/// The id of the card's field `name` (`at.x`, `turn.z`, `size.y`), where
/// a test finds it.
pub(crate) fn field_id(name: &str) -> egui::Id {
    egui::Id::unique(("kodora_card_field", name))
}

/// The card of the part `key` of `robot`, whose entry is being changed
/// (`entry`). `problem`: why the robot cannot be built as `entry` says.
pub(crate) fn card(
    ui: &mut egui::Ui,
    key: &str,
    robot: &Assembly,
    entry: &mut Entry,
    problem: Option<&str>,
) -> Option<CardAction> {
    let placed = robot.placed(key)?;
    let part = &placed.part;
    let reference = placed.on.is_none();
    let mut action = None;
    ui.add_space(4.0);
    ui.horizontal(|ui| {
        ui.label(RichText::new(key).strong().size(16.0));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            if ui.small_button("✕").on_hover_text("close (Esc)").clicked() {
                action = Some(CardAction::Close);
            }
        });
    });
    ui.label(&part.name);
    ui.colored_label(MUTED, part.category.join(" › "));
    match &placed.on {
        None => {
            ui.colored_label(MUTED, "The reference: the other parts are fixed on it.");
        }
        Some(on) => {
            let output = robot
                .placed(on)
                .is_some_and(|holder| matches!(holder.part.kind, Kind::Motor | Kind::Servo));
            let text = if output {
                format!("on `{on}`, on its output: it turns with it")
            } else {
                format!("on `{on}`")
            };
            ui.label(text);
        }
    }
    ui.add_space(4.0);
    ui.horizontal_wrapped(|ui| {
        let buttons = [
            (
                "⟲ 90°",
                "turn it on itself (R; Shift+R: 15°)",
                CardAction::Turn(90.0),
            ),
            (
                "Copy",
                "copy it with what is on it, then click where it goes (Shift+D)",
                CardAction::Copy,
            ),
            (
                "Mirror",
                "add its mirror image on the other side, with what is on it (M)",
                CardAction::Mirror,
            ),
        ];
        for (label, hint, chosen) in buttons {
            let button = ui
                .add_enabled(!reference, egui::Button::new(label))
                .on_hover_text(hint)
                .on_disabled_hover_text("the reference is the robot's frame: it stays as it is");
            if button.clicked() {
                action = Some(chosen);
            }
        }
        let hint = if reference {
            "remove every part of the robot (X)"
        } else {
            "remove it with what is on it (X)"
        };
        if ui.button("Remove").on_hover_text(hint).clicked() {
            action = Some(CardAction::Remove);
        }
    });
    if let Some(problem) = problem {
        ui.colored_label(ERROR, problem);
    }
    // What would go wrong with the real part: the checks of `kd parts
    // --check` that name it.
    for warning in robot
        .checks()
        .into_iter()
        .filter(|warning| warning.parts.iter().any(|part| part == key))
    {
        ui.colored_label(WARNING, format!("⚠ {}", warning.message))
            .on_hover_text(warning.code);
        ui.colored_label(MUTED, format!("fix: {}", warning.fix));
    }
    ui.separator();

    let mut done = false;
    egui::ScrollArea::vertical().show(ui, |ui| {
        if !reference {
            place_fields(ui, entry, &mut done);
            joint_fields(ui, robot, placed, entry, &mut done);
            if link_fields(ui, robot, placed, entry, &mut done) {
                action = Some(CardAction::PickLink);
            }
        }
        if entry.shape.is_some() {
            shape_fields(ui, entry, &mut done);
        }
        power_field(ui, robot, part, entry, &mut done);
        port_field(ui, robot, key, part, entry, &mut done);
        specs(ui, part);
    });
    if done && action.is_none() {
        action = Some(CardAction::Commit);
    }
    action
}

/// Whether the field of `response` was let go: its drag ended, the text
/// typed in it was entered, or it changed at once (a click on a list).
fn let_go(response: &egui::Response) -> bool {
    response.drag_stopped()
        || response.lost_focus()
        || (response.changed() && !response.dragged() && !response.has_focus())
}

/// Gives the field just drawn the id [`field_id`] of `name`, where a test
/// finds it.
fn remember(ui: &egui::Ui, response: &egui::Response, name: &str) {
    if cfg!(test) {
        ui.interact(response.rect, field_id(name), egui::Sense::hover());
    }
}

/// Three numbers in a row, `x`, `y` and `z`, each dragged or typed: the
/// field `name`. Returns whether one changed; `done`: one was let go.
fn three(
    ui: &mut egui::Ui,
    name: &str,
    values: &mut [f64; 3],
    unit: &str,
    done: &mut bool,
) -> bool {
    let mut changed = false;
    ui.horizontal(|ui| {
        ui.label(format!("{name:<5}"));
        for (value, axis) in values.iter_mut().zip(["x", "y", "z"]) {
            let response = ui.add(
                DragValue::new(value)
                    .speed(1.0)
                    .max_decimals(2)
                    .prefix(format!("{axis} "))
                    .suffix(unit),
            );
            remember(ui, &response, &format!("{name}.{axis}"));
            changed |= response.changed();
            *done |= let_go(&response);
        }
    });
    changed
}

/// Where the part is on the part it is on: `at` in millimeters from that
/// part's anchor (or the name of its mount), and `turn` in degrees.
fn place_fields(ui: &mut egui::Ui, entry: &mut Entry, done: &mut bool) {
    ui.label(RichText::new("Where").strong());
    match &entry.at {
        Some(At::Mount(mount)) => {
            ui.label(format!("at       its mount `{mount}`"));
        }
        at => {
            let mut millimeters = [0.0; 3];
            if let Some(At::Point(point)) = at {
                for (to, meters) in millimeters.iter_mut().zip(point) {
                    *to = meters * 1000.0;
                }
            }
            if three(ui, "at", &mut millimeters, " mm", done) {
                let meters = millimeters.map(|value| round(value / 1000.0));
                entry.at = match meters {
                    [x, y, z] if x == 0.0 && y == 0.0 && z == 0.0 => None,
                    [x, y, 0.0] => Some(At::Point(vec![x, y])),
                    point => Some(At::Point(point.to_vec())),
                };
            }
        }
    }
    let mut degrees = entry.turn.map_or([0.0; 3], kodora_parts::Turn::angles);
    if three(ui, "turn", &mut degrees, "°", done) {
        entry.turn = turn_of(degrees.map(|angle| (angle * 1000.0).round() / 1000.0));
    }
    ui.add_space(6.0);
}

/// How the part moves on the part it is on: its joint (fixed when it has
/// none), its axis and where it is on the part, and a slider for each
/// motion within its range. On a motor or a servo, it turns with its
/// output.
fn joint_fields(
    ui: &mut egui::Ui,
    robot: &Assembly,
    placed: &Placed,
    entry: &mut Entry,
    done: &mut bool,
) {
    ui.label(RichText::new("Joint").strong());
    let holder = placed.on.as_deref().and_then(|on| robot.placed(on));
    let output = holder.filter(|holder| matches!(holder.part.kind, Kind::Motor | Kind::Servo));
    let spec = entry.joint.clone().unwrap_or_default();
    let kind = match (output, &entry.joint) {
        (Some(_), _) => JointKind::Revolute,
        (None, Some(spec)) => spec.kind(),
        (None, None) => JointKind::Fixed,
    };
    if let Some(holder) = output {
        ui.label(format!(
            "revolute: it turns with the output of `{}`",
            holder.key
        ));
    } else {
        let mut chosen = kind;
        ui.horizontal(|ui| {
            ui.label("type ");
            egui::ComboBox::from_id_salt("kodora_card_joint")
                .selected_text(kind.label())
                .width(200.0)
                .show_ui(ui, |ui| {
                    for each in JointKind::ALL {
                        ui.selectable_value(&mut chosen, each, each.label());
                    }
                });
        });
        if chosen != kind {
            // Another joint: its own motions, from 0.
            entry.joint = (chosen != JointKind::Fixed).then(|| JointSpec {
                kind: Some(chosen),
                axis: spec.axis,
                at: spec.at.clone(),
                ..JointSpec::default()
            });
            *done = true;
            return;
        }
        if kind == JointKind::Fixed {
            ui.colored_label(MUTED, "It is fixed on it: choose a joint to make it move.");
            ui.add_space(6.0);
            return;
        }
        joint_axis(ui, entry, done);
    }

    // A slider for each motion, within its range.
    let motions = kind.motions();
    let count = motions.len();
    let written = spec.range.as_ref().and_then(|range| range.each(count));
    let found = robot
        .joints
        .iter()
        .find(|joint| joint.key == placed.key && joint.kind == kind);
    let ranges: Vec<[f64; 2]> = written
        .clone()
        .or(found.map(|joint| joint.ranges.clone()))
        .unwrap_or_else(|| motions.iter().map(|motion| motion.range()).collect());
    // Where it is: as written, or as a loop put it.
    let mut values = spec
        .start
        .as_ref()
        .and_then(|start| start.each(count))
        .or(found.map(|joint| joint.values.clone()))
        .unwrap_or_else(|| vec![0.0; count]);
    let mut moved = false;
    for ((motion, value), range) in motions.iter().zip(&mut values).zip(&ranges) {
        let name = motion.name();
        let (scale, unit) = if motion.turns() {
            (1.0, "°")
        } else {
            (1000.0, " mm")
        };
        let mut shown = *value * scale;
        let (low, high) = (range[0] * scale, range[1] * scale);
        let response = ui.add(
            egui::Slider::new(&mut shown, low.min(high)..=high.max(low))
                .text(&name)
                .suffix(unit)
                .max_decimals(1),
        );
        remember(ui, &response, &format!("joint.{name}"));
        if response.changed() {
            *value = shown / scale;
            moved = true;
        }
        *done |= let_go(&response);
    }
    if moved {
        *entry = posing::posed(entry, kind, &values);
    }
    if output.is_some() {
        ui.add_space(6.0);
        return;
    }

    // The limits of each motion, and a screw's pitch.
    let mut limits = ranges;
    let mut changed = false;
    for (motion, range) in motions.iter().zip(&mut limits) {
        let (scale, unit) = if motion.turns() {
            (1.0, "°")
        } else {
            (1000.0, " mm")
        };
        ui.horizontal(|ui| {
            ui.colored_label(MUTED, format!("{:<7}", motion.name()));
            for (bound, name) in range.iter_mut().zip(["min", "max"]) {
                let mut shown = *bound * scale;
                let response = ui.add(
                    DragValue::new(&mut shown)
                        .speed(if motion.turns() { 1.0 } else { 0.5 })
                        .max_decimals(1)
                        .prefix(format!("{name} "))
                        .suffix(unit),
                );
                if response.changed() {
                    *bound = if motion.turns() {
                        (shown * 10.0).round() / 10.0
                    } else {
                        round(shown / scale)
                    };
                    changed = true;
                }
                *done |= let_go(&response);
            }
        });
    }
    if changed {
        let defaults: Vec<[f64; 2]> = motions.iter().map(|motion| motion.range()).collect();
        let mut spec = entry.joint.clone().unwrap_or_default();
        spec.range = (limits != defaults).then(|| Numbers::of(limits));
        entry.joint = Some(spec);
    }
    if kind == JointKind::Helical {
        let mut spec = entry.joint.clone().unwrap_or_default();
        let mut millimeters = spec.pitch.unwrap_or(PITCH) * 1000.0;
        ui.horizontal(|ui| {
            ui.label("pitch");
            let response = ui.add(
                DragValue::new(&mut millimeters)
                    .speed(0.05)
                    .max_decimals(2)
                    .range(0.01..=100.0)
                    .suffix(" mm a turn"),
            );
            if response.changed() {
                spec.pitch = Some(round(millimeters / 1000.0));
                entry.joint = Some(spec);
            }
            *done |= let_go(&response);
        });
    }
    ui.add_space(6.0);
}

/// The part it is linked to, closing a loop (`link:`): which part, the
/// joint between them, its axis and its point on that part. Returns
/// whether its point is to be picked on the robot.
fn link_fields(
    ui: &mut egui::Ui,
    robot: &Assembly,
    placed: &Placed,
    entry: &mut Entry,
    done: &mut bool,
) -> bool {
    ui.label(RichText::new("Link").strong());
    let now = entry.link.as_ref().map(|link| link.to.clone());
    let mut picked = now.clone();
    let others: Vec<&str> = robot
        .parts
        .iter()
        .map(|other| other.key.as_str())
        .filter(|key| *key != placed.key)
        .collect();
    ui.horizontal(|ui| {
        ui.label("to   ");
        egui::ComboBox::from_id_salt("kodora_card_link")
            .selected_text(now.as_deref().unwrap_or("none"))
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut picked, None, "none");
                for other in &others {
                    ui.selectable_value(&mut picked, Some((*other).to_owned()), *other);
                }
            });
    });
    if picked != now {
        let before = entry.link.clone().unwrap_or_default();
        entry.link = picked.map(|to| LinkSpec { to, ..before });
        *done = true;
        return false;
    }
    let Some(link) = &mut entry.link else {
        ui.colored_label(
            MUTED,
            "To close a loop (a four-bar linkage, a crank and its slider), link it to another \
             part, where the two are joined when every joint is at 0.",
        );
        ui.add_space(6.0);
        return false;
    };
    let kind = link.kind();
    let mut chosen = kind;
    ui.horizontal(|ui| {
        ui.label("type ");
        egui::ComboBox::from_id_salt("kodora_card_link_type")
            .selected_text(kind.label())
            .width(200.0)
            .show_ui(ui, |ui| {
                for each in JointKind::ALL {
                    ui.selectable_value(&mut chosen, each, each.label());
                }
            });
    });
    if chosen != kind {
        link.kind = (chosen != JointKind::Revolute).then_some(chosen);
        if chosen != JointKind::Helical {
            link.pitch = None;
        }
        *done = true;
    }
    let axis = link.axis.unwrap_or_default();
    let mut turned = axis;
    let name = |axis: Axis| match axis {
        Axis::X => "x of the part linked to",
        Axis::Y => "y of the part linked to",
        Axis::Z => "z of the part linked to",
    };
    ui.horizontal(|ui| {
        ui.label("axis ");
        egui::ComboBox::from_id_salt("kodora_card_link_axis")
            .selected_text(name(axis))
            .show_ui(ui, |ui| {
                for each in [Axis::X, Axis::Y, Axis::Z] {
                    ui.selectable_value(&mut turned, each, name(each));
                }
            });
    });
    if turned != axis {
        link.axis = (turned != Axis::Z).then_some(turned);
        *done = true;
    }
    let mut millimeters = [0.0; 3];
    if let Some(at) = &link.at {
        for (to, meters) in millimeters.iter_mut().zip(at) {
            *to = meters * 1000.0;
        }
    }
    if three(ui, "point", &mut millimeters, " mm", done) {
        let meters = millimeters.map(|value| round(value / 1000.0));
        link.at = (meters != [0.0; 3]).then(|| meters.to_vec());
    }
    let pick = ui
        .button("Pick the point on the robot")
        .on_hover_text("then click where the two parts are joined")
        .clicked();
    if kind == JointKind::Helical {
        let mut millimeters = link.pitch.unwrap_or(PITCH) * 1000.0;
        ui.horizontal(|ui| {
            ui.label("pitch");
            let response = ui.add(
                DragValue::new(&mut millimeters)
                    .speed(0.05)
                    .max_decimals(2)
                    .range(0.01..=100.0)
                    .suffix(" mm a turn"),
            );
            if response.changed() {
                link.pitch = Some(round(millimeters / 1000.0));
            }
            *done |= let_go(&response);
        });
    }
    let open = robot
        .links
        .iter()
        .any(|found| found.key == placed.key && !found.closed);
    if open {
        ui.colored_label(
            WARNING,
            "The loop is open: the joints in it cannot reach (their range, or a `start:` too \
             far).",
        );
    }
    ui.add_space(6.0);
    pick
}

/// The axis of the joint written on `entry`, and where it is on the part
/// (`pivot`, in millimeters in the part's frame).
fn joint_axis(ui: &mut egui::Ui, entry: &mut Entry, done: &mut bool) {
    let Some(spec) = &mut entry.joint else {
        return;
    };
    let axis = spec.axis.unwrap_or_default();
    let mut picked = axis;
    let name = |axis: Axis| match axis {
        Axis::X => "x of the part",
        Axis::Y => "y of the part",
        Axis::Z => "z of the part",
    };
    ui.horizontal(|ui| {
        ui.label("axis ");
        egui::ComboBox::from_id_salt("kodora_card_joint_axis")
            .selected_text(name(axis))
            .show_ui(ui, |ui| {
                for each in [Axis::X, Axis::Y, Axis::Z] {
                    ui.selectable_value(&mut picked, each, name(each));
                }
            });
    });
    if picked != axis {
        spec.axis = (picked != Axis::Z).then_some(picked);
        *done = true;
    }
    let mut millimeters = [0.0; 3];
    if let Some(at) = &spec.at {
        for (to, meters) in millimeters.iter_mut().zip(at) {
            *to = meters * 1000.0;
        }
    }
    // Where the joint is on the part, in its frame: a lid turns around
    // its edge.
    if three(ui, "pivot", &mut millimeters, " mm", done) {
        let meters = millimeters.map(|value| round(value / 1000.0));
        spec.at = (meters != [0.0; 3]).then(|| meters.to_vec());
    }
}

/// A basic shape's sizes in millimeters, its material and its colour.
fn shape_fields(ui: &mut egui::Ui, entry: &mut Entry, done: &mut bool) {
    ui.label(RichText::new("Shape").strong());
    let length = |ui: &mut egui::Ui, name: &str, meters: &mut f64, done: &mut bool| {
        let mut millimeters = *meters * 1000.0;
        ui.horizontal(|ui| {
            ui.label(format!("{name:<7}"));
            let response = ui.add(
                DragValue::new(&mut millimeters)
                    .speed(0.5)
                    .max_decimals(2)
                    .range(0.5..=5000.0)
                    .suffix(" mm"),
            );
            remember(ui, &response, name);
            if response.changed() {
                *meters = round(millimeters / 1000.0);
            }
            *done |= let_go(&response);
        });
    };
    if let Some(size) = &mut entry.size {
        let mut millimeters = [0.0; 3];
        for (to, meters) in millimeters.iter_mut().zip(size.iter()) {
            *to = meters * 1000.0;
        }
        if three(ui, "size", &mut millimeters, " mm", done) {
            *size = millimeters
                .iter()
                .map(|value| round(value.max(0.5) / 1000.0))
                .collect();
        }
    }
    for (name, value) in [
        ("radius", &mut entry.radius),
        ("height", &mut entry.height),
        ("tube", &mut entry.tube),
    ] {
        if let Some(meters) = value {
            length(ui, name, meters, done);
        }
    }

    let material = entry.material.unwrap_or_default();
    let mut chosen = material;
    ui.horizontal(|ui| {
        ui.label("material");
        egui::ComboBox::from_id_salt("kodora_card_material")
            .selected_text(material.label())
            .show_ui(ui, |ui| {
                for each in Material::ALL {
                    ui.selectable_value(&mut chosen, each, each.label());
                }
            });
    });
    if chosen != material {
        entry.material = Some(chosen);
        *done = true;
    }

    let color = entry.color;
    let mut picked = color;
    let name = |color: Option<Color>| match color {
        Some(color) => color_name(color),
        None => format!("as {}", chosen.label()),
    };
    ui.horizontal(|ui| {
        ui.label("colour  ");
        egui::ComboBox::from_id_salt("kodora_card_color")
            .selected_text(name(color))
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut picked, None, name(None));
                for each in Color::ALL {
                    ui.selectable_value(&mut picked, Some(each), color_name(each));
                }
            });
    });
    if picked != color {
        entry.color = picked;
        *done = true;
    }
    ui.add_space(6.0);
}

/// The name robot.yaml gives `color`: `red`.
fn color_name(color: Color) -> String {
    serde_json::to_value(color)
        .ok()
        .and_then(|value| value.as_str().map(str::to_owned))
        .unwrap_or_default()
}

/// What powers a motor, a driver or a servo: one of the parts of `robot`
/// that can.
fn power_field(
    ui: &mut egui::Ui,
    robot: &Assembly,
    part: &Part,
    entry: &mut Entry,
    done: &mut bool,
) {
    let sources = power_sources(part.kind);
    if sources.is_empty() {
        return;
    }
    let candidates: Vec<&str> = robot
        .parts
        .iter()
        .filter(|placed| sources.contains(&placed.part.kind))
        .map(|placed| placed.key.as_str())
        .collect();
    let power = entry.power.clone();
    let mut picked = power.clone();
    ui.label(RichText::new("Power").strong());
    ui.horizontal(|ui| {
        ui.label("power");
        egui::ComboBox::from_id_salt("kodora_card_power")
            .selected_text(power.as_deref().unwrap_or("none"))
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut picked, None, "none");
                for candidate in &candidates {
                    ui.selectable_value(&mut picked, Some((*candidate).to_owned()), *candidate);
                }
            });
    });
    if candidates.is_empty() {
        let kinds: Vec<&str> = sources.iter().map(|kind| kind.label()).collect();
        ui.colored_label(MUTED, format!("add a {} to power it", kinds.join(" or a ")));
    }
    if picked != power {
        entry.power = picked;
        *done = true;
    }
    ui.add_space(6.0);
}

/// The ports of the boards of `robot` (its computers and
/// microcontrollers) that `part`, the part `key`, can be connected to:
/// `pi.usb`, `pi.i2c`, one for each way it talks that the board has.
pub(crate) fn port_choices(robot: &Assembly, key: &str, part: &Part) -> Vec<String> {
    let needs = &part.interface;
    let mut choices = Vec::new();
    for board in &robot.parts {
        let has = &board.part.ports;
        if board.key == key || has.is_empty() {
            continue;
        }
        let kinds = [
            ("usb", needs.usb > 0 && has.usb > 0),
            ("uart", needs.uart > 0 && has.uart > 0),
            ("i2c", !needs.i2c.is_empty() && has.i2c > 0),
            (
                "gpio",
                needs.gpio + needs.pwm + needs.analog > 0 && has.gpio + has.pwm + has.analog > 0,
            ),
            ("csi", needs.csi > 0 && has.csi > 0),
        ];
        for (kind, fits) in kinds {
            if fits {
                choices.push(format!("{}.{kind}", board.key));
            }
        }
    }
    choices
}

/// Which board and which of its ports a sensor, a driver or a servo is
/// connected to (`port: pi.usb`), for the checks of ports, addresses and
/// logic levels.
fn port_field(
    ui: &mut egui::Ui,
    robot: &Assembly,
    key: &str,
    part: &Part,
    entry: &mut Entry,
    done: &mut bool,
) {
    if part.interface.is_empty() {
        return;
    }
    let mut choices = port_choices(robot, key, part);
    let port = entry.port.clone();
    // A port written by hand stays a choice, even one the checks refuse.
    if let Some(port) = &port
        && !choices.contains(port)
    {
        choices.push(port.clone());
    }
    let mut picked = port.clone();
    ui.label(RichText::new("Connection").strong());
    ui.horizontal(|ui| {
        ui.label("port");
        egui::ComboBox::from_id_salt("kodora_card_port")
            .selected_text(port.as_deref().unwrap_or("none"))
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut picked, None, "none");
                for choice in &choices {
                    ui.selectable_value(&mut picked, Some(choice.clone()), choice);
                }
            });
    });
    if choices.is_empty() {
        ui.colored_label(MUTED, "add a computer or a microcontroller to connect it");
    }
    if picked != port {
        entry.port = picked;
        *done = true;
    }
    ui.add_space(6.0);
}

/// The part's price and specifications, each with its source under the
/// pointer.
fn specs(ui: &mut egui::Ui, part: &Part) {
    ui.label(RichText::new("Specifications").strong());
    egui::Grid::new("kodora_card_specs")
        .num_columns(2)
        .striped(true)
        .show(ui, |ui| {
            let price = std::iter::once(("price", &part.price));
            let specs = part.specs.iter().map(|(name, spec)| (name.as_str(), spec));
            for (name, spec) in price.chain(specs) {
                ui.colored_label(MUTED, name.replace('_', " "));
                let mut text = spec.text();
                if name == "price" {
                    text = text.replace(" EUR", " €");
                }
                let response = ui.label(text);
                let mut about = Vec::new();
                match spec.source.as_ref() {
                    Some(source) => about.push(format!(
                        "source: {}",
                        part.sources.get(source).unwrap_or(source)
                    )),
                    None if spec.estimated => about.push("estimated".to_owned()),
                    None => {}
                }
                about.extend(spec.note.clone());
                if !about.is_empty() {
                    response.on_hover_text(about.join("\n"));
                }
                ui.end_row();
            }
        });
    if !part.checked {
        ui.colored_label(
            WARNING,
            "values to check: nobody compared them with the datasheet yet",
        );
    }
}

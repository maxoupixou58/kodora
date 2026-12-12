//! A node of the graph, as a card: a header tinted by its sort and
//! underlined in its color (▾ folds it), then what it publishes
//! (outputs, with a pin on the right side), its parameters, and what it
//! listens to (inputs, with a pin on the left side). A pin is filled when
//! a wire is plugged in, hollow when not. Under each topic, its type; while
//! the robot runs, its rate and its latest message instead.
//!
//! Sizes are in units of the graph; [`Camera`] puts them on the screen.
//! A parameter is a field: its value is in a box on the right, with a
//! slider below when it has a range. Drag the field left or right to
//! change the value ([`dragged_value`]), click it to type it.

use std::sync::Arc;

use eframe::egui::{
    Align2, Color32, CornerRadius, FontId, Galley, Painter, Pos2, Rect, Stroke, StrokeKind, Vec2,
    pos2, text::LayoutJob, vec2,
};
use kodora_core::diagnose::Warning;
use kodora_core::graph::{NodeInfo, TopicInfo};
use kodora_core::text;
use kodora_project::catalog::{self, ParamCard};
use kodora_project::config::{NodeConfig, Program};
use kodora_project::plan;
use serde_json::Value as Json;

use crate::canvas::Camera;
use crate::style::{ERROR, MUTED, WARNING};
use crate::value_line;
use crate::watch::{Rate, TopicWatch};

/// Width of a node.
pub const WIDTH: f32 = 230.0;
const HEADER: f32 = 26.0;
const SUBTITLE: f32 = 20.0;
const PORT: f32 = 22.0;
/// The line of the latest message, under a port.
const VALUE: f32 = 15.0;
const FIELD: f32 = 28.0;
const BOTTOM: f32 = 8.0;
/// Space between the sides of the node and its text.
const INSIDE: f32 = 12.0;
/// Half the height of a socket: a pin on the side of the node.
pub const SOCKET: f32 = 6.0;
const CORNER: f32 = 8.0;
/// The line under the header, in the color of the node's sort.
const UNDERLINE: f32 = 2.0;

const BODY: Color32 = Color32::from_rgb(33, 37, 44);
const BORDER: Color32 = Color32::from_rgb(56, 63, 76);
/// The outline of the selected node.
const SELECTED: Color32 = Color32::from_rgb(120, 180, 255);
const TITLE: Color32 = Color32::from_rgb(240, 242, 246);
const LABEL: Color32 = Color32::from_rgb(205, 210, 218);
const VALUE_TEXT: Color32 = Color32::from_rgb(128, 136, 150);
const RUNNING: Color32 = Color32::from_rgb(90, 210, 120);
const NOT_RUNNING: Color32 = Color32::from_rgb(95, 102, 115);
const FIELD_HOVER: Color32 = Color32::from_rgb(42, 48, 58);
/// The box of a field's value.
const BOX: Color32 = Color32::from_rgb(47, 54, 66);
const BOX_HOVER: Color32 = Color32::from_rgb(60, 69, 84);
const TRACK: Color32 = Color32::from_rgb(60, 68, 82);

/// The sort of a node, which gives the colors of its header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Simulator,
    /// A part of a robot made of parts, run by the simulator (`parts:`).
    Part,
    /// A ready-made node of Kodora (`use:`).
    ReadyMade,
    /// The user's code (`run:`).
    Script,
    /// A node that is not in robot.yaml (started by hand).
    Other,
}

impl Kind {
    /// The color of the line under the header, and of the sliders.
    pub fn color(self) -> Color32 {
        match self {
            Self::Simulator | Self::Part => Color32::from_rgb(240, 160, 70),
            Self::ReadyMade => Color32::from_rgb(90, 160, 240),
            Self::Script => Color32::from_rgb(100, 200, 140),
            Self::Other => Color32::from_rgb(150, 158, 170),
        }
    }

    /// The header: a fifth of [`Self::color`] over a dark gray.
    pub fn header(self) -> Color32 {
        match self {
            Self::Simulator | Self::Part => Color32::from_rgb(82, 70, 59),
            Self::ReadyMade => Color32::from_rgb(52, 70, 93),
            Self::Script => Color32::from_rgb(54, 78, 73),
            Self::Other => Color32::from_rgb(64, 69, 79),
        }
    }
}

/// A topic of a node: an output (published) or an input (listened to).
#[derive(Debug, Clone, PartialEq)]
pub struct PortRow {
    pub topic: String,
    pub type_name: String,
    /// While the robot runs.
    pub rate: Option<Rate>,
    /// The latest message, on one line and in full, while the robot runs.
    pub value: Option<(String, String)>,
    /// A wire is plugged in.
    pub connected: bool,
}

/// A parameter of a node.
#[derive(Debug, Clone, PartialEq)]
pub struct Param {
    pub name: String,
    pub value: Json,
    /// What its card says (ready-made nodes).
    pub about: Option<ParamCard>,
}

/// A node, ready to be drawn.
#[derive(Debug, Clone, PartialEq)]
pub struct Card {
    pub name: String,
    pub kind: Kind,
    /// The title of its card, or its program.
    pub subtitle: String,
    pub outputs: Vec<PortRow>,
    pub params: Vec<Param>,
    pub inputs: Vec<PortRow>,
    /// The node runs.
    pub running: bool,
    /// Its problems: the color of the worst, and what they say.
    pub problems: Option<(Color32, String)>,
    /// Shown when the header is hovered.
    pub hover: String,
}

/// Where a card is drawn: its top left corner `at` in the graph, seen
/// through `camera` in `area`.
#[derive(Clone, Copy)]
pub struct Spot<'a> {
    pub camera: &'a Camera,
    pub area: Rect,
    pub at: Pos2,
}

impl Spot<'_> {
    /// A point of the card (from its top left) on the screen.
    pub fn point(&self, offset: Vec2) -> Pos2 {
        self.camera.to_screen(self.area, self.at + offset)
    }

    /// A rectangle of the card on the screen.
    pub fn rect(&self, rect: Rect) -> Rect {
        self.camera
            .rect_to_screen(self.area, rect.translate(self.at.to_vec2()))
    }
}

/// The vertical middle of each row of a card, from its top.
struct Rows {
    outputs: Vec<f32>,
    params: Vec<f32>,
    inputs: Vec<f32>,
    height: f32,
}

impl Card {
    /// The card of `info`. `config` is its entry in robot.yaml; `watch`,
    /// the rates and latest messages while the robot runs.
    pub fn new(
        info: &NodeInfo,
        config: Option<&NodeConfig>,
        watch: Option<&TopicWatch>,
        warnings: &[&Warning],
    ) -> Self {
        let ready_made = match config.map(|config| &config.program) {
            Some(Program::ReadyMade(name)) => catalog::card(name),
            _ => None,
        };
        let kind = if info.name == plan::SIMULATOR {
            Kind::Simulator
        } else if info.program.starts_with("part: ") || info.program.starts_with("drive: ") {
            Kind::Part
        } else {
            match config.map(|config| &config.program) {
                Some(Program::ReadyMade(_)) => Kind::ReadyMade,
                Some(Program::Script { .. }) => Kind::Script,
                None => Kind::Other,
            }
        };
        let subtitle = match (kind, ready_made) {
            (Kind::Simulator, _) => String::from("the simulated robot"),
            (_, Some(card)) => card.title.clone(),
            _ => info.program.clone(),
        };
        let ports = |topics: &[TopicInfo]| {
            let mut rows: Vec<PortRow> = Vec::new();
            for topic in topics {
                if rows.iter().any(|row| row.topic == topic.topic) {
                    continue;
                }
                rows.push(PortRow {
                    topic: topic.topic.clone(),
                    type_name: topic.type_name.clone(),
                    rate: watch.map(|watch| watch.rate(&topic.topic)),
                    value: watch.map(|watch| latest(watch, &topic.topic)),
                    connected: false,
                });
            }
            // The same order whether the robot runs or not.
            rows.sort_by(|a, b| a.topic.cmp(&b.topic));
            rows
        };
        let params = info
            .params
            .iter()
            .map(|(name, value)| Param {
                name: name.clone(),
                value: value.clone(),
                about: ready_made.and_then(|card| card.params.get(name)).cloned(),
            })
            .collect();
        let problems = (!warnings.is_empty()).then(|| {
            let color = if warnings.iter().any(|warning| warning.code == "KD1103") {
                ERROR
            } else {
                WARNING
            };
            let text: Vec<String> = warnings
                .iter()
                .map(|warning| format!("⚠ {}\n  {}", warning.message, warning.hint))
                .collect();
            (color, text.join("\n"))
        });
        let mut hover = if info.pid == 0 {
            format!("{} (not running)", info.program)
        } else {
            format!("{} (pid {})", info.program, info.pid)
        };
        if let Some(card) = ready_made {
            hover = format!("{}\n{hover}", card.summary);
        }
        if !info.services.is_empty() {
            let services: Vec<&str> = info.services.iter().map(|s| s.name.as_str()).collect();
            hover.push_str(&format!("\nservices: {} (N: details)", services.join(", ")));
        }
        Self {
            name: info.name.clone(),
            kind,
            subtitle,
            outputs: ports(&info.publishers),
            params,
            inputs: ports(&info.subscribers),
            running: info.pid != 0,
            problems,
            hover,
        }
    }

    /// Where the rows are. A topic has two lines: its name, then its
    /// latest message while the robot runs, else its type. So the card
    /// keeps its size when the robot starts.
    fn rows(&self) -> Rows {
        let value = VALUE;
        let mut y = HEADER + SUBTITLE;
        let mut outputs = Vec::new();
        for _ in &self.outputs {
            outputs.push(y + PORT / 2.0);
            y += PORT + value;
        }
        let mut params = Vec::new();
        for _ in &self.params {
            params.push(y + FIELD / 2.0);
            y += FIELD;
        }
        let mut inputs = Vec::new();
        for _ in &self.inputs {
            inputs.push(y + PORT / 2.0);
            y += PORT + value;
        }
        Rows {
            outputs,
            params,
            inputs,
            height: y + BOTTOM,
        }
    }

    /// The size of the card, folded or not.
    pub fn size(&self, folded: bool) -> Vec2 {
        if folded {
            vec2(WIDTH, HEADER)
        } else {
            vec2(WIDTH, self.rows().height)
        }
    }

    /// Where the socket of an output (or input) is, from the top left of
    /// the card. Folded, they all meet at the ends of the header.
    pub fn socket(&self, folded: bool, output: bool, index: usize) -> Vec2 {
        let x = if output { WIDTH } else { 0.0 };
        if folded {
            return vec2(x, HEADER / 2.0);
        }
        let rows = self.rows();
        let ys = if output { &rows.outputs } else { &rows.inputs };
        vec2(x, ys.get(index).copied().unwrap_or(HEADER / 2.0))
    }

    /// The header, from the top left of the card.
    pub fn header(&self) -> Rect {
        Rect::from_min_size(Pos2::ZERO, vec2(WIDTH, HEADER))
    }

    /// The ▾ that folds the card.
    pub fn fold_button(&self) -> Rect {
        Rect::from_min_size(pos2(4.0, 3.0), vec2(20.0, HEADER - 6.0))
    }

    /// The field of the parameter `index`.
    pub fn field(&self, index: usize) -> Rect {
        let y = self.rows().params.get(index).copied().unwrap_or(0.0);
        Rect::from_center_size(
            pos2(WIDTH / 2.0, y),
            vec2(WIDTH - 2.0 * INSIDE + 8.0, FIELD - 4.0),
        )
    }

    /// The name of the topic of an output (or input): clicking it shows
    /// its messages.
    pub fn label(&self, output: bool, index: usize) -> Rect {
        let rows = self.rows();
        let ys = if output { &rows.outputs } else { &rows.inputs };
        let y = ys.get(index).copied().unwrap_or(0.0);
        Rect::from_center_size(pos2(WIDTH / 2.0, y), vec2(WIDTH - 2.0 * INSIDE, PORT))
    }

    /// Draws the card with its top left corner at `at` (in the graph),
    /// but its fields (see [`paint_field`]).
    pub fn paint(&self, painter: &Painter, spot: Spot<'_>, folded: bool, selected: bool) {
        let camera = spot.camera;
        let on_screen = |rect: Rect| spot.rect(rect);
        let point = |offset: Vec2| spot.point(offset);
        let corner = radius(camera, CORNER);
        let card = on_screen(Rect::from_min_size(Pos2::ZERO, self.size(folded)));
        let header = on_screen(self.header());
        // The body, then the header over its top, underlined.
        painter.rect_filled(card, corner, BODY);
        let header_corners = if folded {
            CornerRadius::same(corner)
        } else {
            CornerRadius {
                nw: corner,
                ne: corner,
                sw: 0,
                se: 0,
            }
        };
        painter.rect_filled(header, header_corners, self.kind.header());
        // Folded, the corners are round below too: the line stops before.
        let inset = if folded { CORNER } else { 0.0 };
        let underline =
            Rect::from_min_max(pos2(inset, HEADER - UNDERLINE), pos2(WIDTH - inset, HEADER));
        painter.rect_filled(on_screen(underline), 0.0, self.kind.color());
        let (width, color) = match &self.problems {
            _ if selected => (1.5, SELECTED),
            Some((color, _)) => (1.5, *color),
            None => (1.0, BORDER),
        };
        painter.rect_stroke(
            card,
            corner,
            Stroke::new(camera.size(width).max(1.0), color),
            StrokeKind::Outside,
        );

        // ▾, the name, the problems and whether it runs.
        let middle = HEADER / 2.0;
        let arrow = if folded { "▸" } else { "▾" };
        painter.text(
            point(vec2(14.0, middle)),
            Align2::CENTER_CENTER,
            arrow,
            camera.font(13.0),
            TITLE,
        );
        let dot = point(vec2(WIDTH - 12.0, middle));
        let dot_color = if self.running { RUNNING } else { NOT_RUNNING };
        painter.circle_filled(dot, camera.size(4.0), dot_color);
        let mut title_end = WIDTH - 22.0;
        if let Some((color, _)) = &self.problems {
            painter.text(
                point(vec2(WIDTH - 26.0, middle)),
                Align2::CENTER_CENTER,
                "⚠",
                camera.font(13.0),
                *color,
            );
            title_end -= 16.0;
        }
        let title = elided(
            painter,
            &self.name,
            camera.font(14.0),
            TITLE,
            camera.size(title_end - 26.0),
        );
        painter.galley(
            point(vec2(26.0, middle)) - vec2(0.0, title.size().y / 2.0),
            title,
            TITLE,
        );
        if folded {
            self.paint_sockets(painter, spot, true);
            return;
        }

        let subtitle = elided(
            painter,
            &self.subtitle,
            camera.font(11.0),
            MUTED,
            camera.size(WIDTH - 2.0 * INSIDE),
        );
        painter.galley(
            point(vec2(INSIDE, HEADER + SUBTITLE / 2.0)) - vec2(0.0, subtitle.size().y / 2.0),
            subtitle,
            MUTED,
        );
        let rows = self.rows();
        for (output, ports, ys) in [
            (true, &self.outputs, &rows.outputs),
            (false, &self.inputs, &rows.inputs),
        ] {
            for (port, y) in ports.iter().zip(ys) {
                self.paint_port(painter, spot, port, *y, output);
            }
        }
        self.paint_sockets(painter, spot, false);
    }

    /// The name of a topic, its rate, and its latest message below.
    fn paint_port(&self, painter: &Painter, spot: Spot<'_>, port: &PortRow, y: f32, output: bool) {
        let camera = spot.camera;
        let point = |x: f32, y: f32| spot.point(vec2(x, y));
        let room = WIDTH - 2.0 * INSIDE;
        let rate = port.rate.map(Rate::text).unwrap_or_default();
        let rate = painter.layout_no_wrap(rate, camera.font(11.0), MUTED);
        let name_room = camera.size(room - 8.0) - rate.size().x;
        let name = elided(painter, &port.topic, camera.font(13.0), LABEL, name_room);
        let (name_at, rate_at) = if output {
            (
                point(WIDTH - INSIDE, y) - vec2(name.size().x, name.size().y / 2.0),
                point(INSIDE, y) - vec2(0.0, rate.size().y / 2.0),
            )
        } else {
            (
                point(INSIDE, y) - vec2(0.0, name.size().y / 2.0),
                point(WIDTH - INSIDE, y) - vec2(rate.size().x, rate.size().y / 2.0),
            )
        };
        painter.galley(name_at, name, LABEL);
        painter.galley(rate_at, rate, MUTED);
        // The latest message, or the type while the robot does not run.
        let line = match &port.value {
            Some((line, _)) => line.as_str(),
            None => port.type_name.as_str(),
        };
        let value = elided(
            painter,
            line,
            camera.font(10.5),
            VALUE_TEXT,
            camera.size(room),
        );
        let value_at = if output {
            point(WIDTH - INSIDE, y + PORT / 2.0) - vec2(value.size().x, 0.0)
        } else {
            point(INSIDE, y + PORT / 2.0)
        };
        painter.galley(value_at - vec2(0.0, camera.size(3.0)), value, VALUE_TEXT);
    }

    fn paint_sockets(&self, painter: &Painter, spot: Spot<'_>, folded: bool) {
        for (output, ports) in [(true, &self.outputs), (false, &self.inputs)] {
            for (index, port) in ports.iter().enumerate() {
                let center = spot.point(self.socket(folded, output, index));
                let socket = Socket {
                    type_name: &port.type_name,
                    connected: port.connected,
                    lit: false,
                };
                paint_socket(painter, spot.camera, center, &socket);
            }
        }
    }
}

/// The latest message of `topic`, on one line and in full.
fn latest(watch: &TopicWatch, topic: &str) -> (String, String) {
    let Some(message) = watch.latest(topic) else {
        return (String::from("no message yet"), String::new());
    };
    match message.decode() {
        Ok((schema, value)) => (
            value_line::line(&schema, &value),
            text::to_text(&schema, &value, Some(8)),
        ),
        Err(err) => (String::from("cannot read it"), err.to_string()),
    }
}

/// A socket to draw.
pub struct Socket<'a> {
    pub type_name: &'a str,
    /// A wire is plugged in: the pin is filled.
    pub connected: bool,
    /// A wire being drawn can go there: it is outlined.
    pub lit: bool,
}

/// A pin across the side of a node, centered on `center`, in the color of
/// its message type.
pub fn paint_socket(painter: &Painter, camera: &Camera, center: Pos2, socket: &Socket<'_>) {
    let color = type_color(socket.type_name);
    let pin = Rect::from_center_size(center, vec2(7.0, 2.0 * SOCKET) * camera.zoom);
    let corner = radius(camera, 2.0);
    let line = camera.size(1.5).max(1.0);
    if socket.lit {
        painter.rect_stroke(
            pin.expand(camera.size(3.0)),
            radius(camera, 4.0),
            Stroke::new(line, color),
            StrokeKind::Outside,
        );
    }
    if socket.connected && socket.type_name != "?" {
        painter.rect(
            pin,
            corner,
            color,
            Stroke::new(1.0, BODY),
            StrokeKind::Outside,
        );
    } else {
        painter.rect(
            pin,
            corner,
            BODY,
            Stroke::new(line, color),
            StrokeKind::Inside,
        );
    }
}

/// A corner radius of `size` in the graph, on the screen.
fn radius(camera: &Camera, size: f32) -> u8 {
    camera.size(size).round().clamp(0.0, 255.0) as u8
}

/// The color of the sockets and wires of a message type. The standard
/// messages have their own; the others get one from their name.
pub fn type_color(type_name: &str) -> Color32 {
    match type_name {
        "Twist" => Color32::from_rgb(120, 120, 230),
        "LaserScan" => Color32::from_rgb(90, 190, 170),
        "Odometry" => Color32::from_rgb(215, 205, 70),
        "Pose" => Color32::from_rgb(230, 140, 60),
        "Vector3" => Color32::from_rgb(160, 110, 220),
        "Empty" => Color32::from_rgb(110, 110, 110),
        "?" => Color32::from_rgb(140, 140, 140),
        other => {
            // FNV-1a: the same name always gets the same color.
            let hash = other.bytes().fold(0x811c_9dc5_u32, |hash, byte| {
                (hash ^ u32::from(byte)).wrapping_mul(0x0100_0193)
            });
            let hue = (hash % 360) as f32 / 360.0;
            eframe::egui::ecolor::Hsva::new(hue, 0.55, 0.85, 1.0).into()
        }
    }
}

/// How a parameter's field looks.
pub struct FieldLook<'a> {
    pub name: &'a str,
    /// The value as text, with its unit.
    pub value: String,
    /// How full the slider is, for numbers with a range.
    pub filled: Option<f32>,
    pub hovered: bool,
    /// ◂ ▸ in the box: numbers.
    pub arrows: bool,
    /// A switch instead of a value: yes or no.
    pub switch: Option<bool>,
    /// The color of the slider and the switch: the node's.
    pub accent: Color32,
}

/// The width of ◂ and ▸ in a value's box.
pub const ARROW: f32 = 11.0;

/// Where the box of a field's value is, on the screen: on the right of
/// the field `rect`, on the line of the name.
pub fn value_box(painter: &Painter, camera: &Camera, rect: Rect, look: &FieldLook<'_>) -> Rect {
    let width = if look.switch.is_some() {
        camera.size(26.0)
    } else {
        let text = painter.layout_no_wrap(look.value.clone(), camera.font(12.0), TITLE);
        let arrows = if look.arrows { 2.0 * ARROW } else { 0.0 };
        text.size().x + camera.size(12.0 + arrows)
    };
    let height = camera.size(17.0);
    let middle = text_line(camera, rect, look);
    Rect::from_min_size(
        pos2(rect.max.x - camera.size(4.0) - width, middle - height / 2.0),
        vec2(width, height),
    )
}

/// The middle of a field's line of text: above the slider, if any.
fn text_line(camera: &Camera, rect: Rect, look: &FieldLook<'_>) -> f32 {
    if look.filled.is_some() {
        rect.min.y + camera.size(10.0)
    } else {
        rect.center().y
    }
}

/// Draws a parameter's field at `rect` (on the screen): its name, its
/// value in a box, and the slider of numbers with a range.
pub fn paint_field(painter: &Painter, camera: &Camera, rect: Rect, look: &FieldLook<'_>) {
    if look.hovered {
        painter.rect_filled(rect, radius(camera, 4.0), FIELD_HOVER);
    }
    let pad = camera.size(6.0);
    let middle = text_line(camera, rect, look);
    let value_box = value_box(painter, camera, rect, look);
    let name_room = (value_box.min.x - rect.min.x - 2.0 * pad).max(0.0);
    let name = elided(painter, look.name, camera.font(12.0), LABEL, name_room);
    painter.galley(
        pos2(rect.min.x + pad, middle - name.size().y / 2.0),
        name,
        LABEL,
    );
    match look.switch {
        Some(on) => {
            let track = value_box.shrink2(vec2(camera.size(2.0), camera.size(3.0)));
            let fill = if on { look.accent } else { TRACK };
            painter.rect_filled(track, radius(camera, 6.0), fill);
            let knob = if on {
                track.right_center() - vec2(track.height() / 2.0, 0.0)
            } else {
                track.left_center() + vec2(track.height() / 2.0, 0.0)
            };
            painter.circle_filled(knob, track.height() / 2.0 - camera.size(1.5), TITLE);
        }
        None => {
            let fill = if look.hovered { BOX_HOVER } else { BOX };
            painter.rect_filled(value_box, radius(camera, 4.0), fill);
            painter.text(
                value_box.center(),
                Align2::CENTER_CENTER,
                &look.value,
                camera.font(12.0),
                TITLE,
            );
            if look.arrows && look.hovered {
                let font = camera.font(10.0);
                let side = camera.size(ARROW / 2.0 + 1.0);
                painter.text(
                    pos2(value_box.min.x + side, value_box.center().y),
                    Align2::CENTER_CENTER,
                    "◂",
                    font.clone(),
                    LABEL,
                );
                painter.text(
                    pos2(value_box.max.x - side, value_box.center().y),
                    Align2::CENTER_CENTER,
                    "▸",
                    font,
                    LABEL,
                );
            }
        }
    }
    if let Some(filled) = look.filled {
        // The slider: a thin track, full up to the value, and a knob.
        let y = rect.max.y - camera.size(5.0);
        let (start, end) = (rect.min.x + pad, rect.max.x - pad);
        let thick = camera.size(2.0).max(1.0);
        painter.line_segment([pos2(start, y), pos2(end, y)], Stroke::new(thick, TRACK));
        let at = start + (end - start) * filled.clamp(0.0, 1.0);
        painter.line_segment(
            [pos2(start, y), pos2(at, y)],
            Stroke::new(thick, look.accent),
        );
        painter.circle(
            pos2(at, y),
            camera.size(3.5),
            look.accent,
            Stroke::new(1.0, BODY),
        );
    }
}

/// Text on one line, cut with … to fit in `width`.
fn elided(painter: &Painter, text: &str, font: FontId, color: Color32, width: f32) -> Arc<Galley> {
    let mut job = LayoutJob::simple_singleline(text.to_owned(), font, color);
    job.wrap.max_width = width.max(1.0);
    job.wrap.max_rows = 1;
    job.wrap.break_anywhere = true;
    painter.layout_job(job)
}

/// The text of a number in its field: `0.30 m/s`.
pub fn number_text(value: f64, integer: bool, unit: Option<&str>) -> String {
    let number = if integer {
        format!("{value:.0}")
    } else if value.abs() >= 100.0 {
        format!("{value:.1}")
    } else {
        format!("{value:.2}")
    };
    match unit {
        Some(unit) => format!("{number} {unit}"),
        None => number,
    }
}

/// How a number field changes when dragged: its range, and whether it
/// takes whole numbers.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Range {
    pub min: Option<f64>,
    pub max: Option<f64>,
    pub integer: bool,
}

impl Range {
    pub fn of(about: Option<&ParamCard>, value: &Json) -> Self {
        Self {
            min: about.and_then(|about| about.min),
            max: about.and_then(|about| about.max),
            integer: value.is_i64() || value.is_u64(),
        }
    }

    /// How full the slider is, when the range has both ends.
    pub fn filled(&self, value: f64) -> Option<f32> {
        let (min, max) = (self.min?, self.max?);
        (max > min).then(|| ((value - min) / (max - min)) as f32)
    }

    /// What ◂ and ▸ add or remove: a hundredth of the range, or of the
    /// size of the value.
    pub fn step(&self, value: f64) -> f64 {
        if self.integer {
            return 1.0;
        }
        let span = match (self.min, self.max) {
            (Some(min), Some(max)) if max > min => (max - min) / 100.0,
            _ => 10f64.powf(floor_log10(value.abs().max(1.0))) / 100.0,
        };
        // A round step: 1, 2 or 5 times a power of ten.
        let power = 10f64.powf(floor_log10(span));
        let leading = span / power;
        let round = if leading < 2.0 {
            1.0
        } else if leading < 5.0 {
            2.0
        } else {
            5.0
        };
        round * power
    }

    /// `value` within the range, rounded as the field shows it.
    pub fn clamp(&self, value: f64) -> f64 {
        let mut value = value;
        if let Some(min) = self.min {
            value = value.max(min);
        }
        if let Some(max) = self.max {
            value = value.min(max);
        }
        if self.integer {
            value.round()
        } else {
            (value * 1000.0).round() / 1000.0
        }
    }
}

/// The power of ten of `number` (2 for 100 to 999), safe from rounding
/// errors (`log10(0.01)` may be a hair below -2).
fn floor_log10(number: f64) -> f64 {
    (number.log10() + 1e-9).floor()
}

/// The value of a number field that started at `start` and was dragged
/// `moved` points along a field `width` points wide. With a range,
/// dragging across the whole field goes from one end to the other; else
/// each point adds a quarter of a step. `fine` (Shift) moves ten times
/// slower.
pub fn dragged_value(start: f64, moved: f32, width: f32, range: &Range, fine: bool) -> f64 {
    let slow = if fine { 0.1 } else { 1.0 };
    let per_point = match (range.min, range.max) {
        (Some(min), Some(max)) if max > min && width > 0.0 => (max - min) / f64::from(width),
        _ => range.step(start) / 4.0,
    };
    range.clamp(start + f64::from(moved) * per_point * slow)
}

#[cfg(test)]
mod tests {
    use super::*;
    use kodora_core::graph::NodeInfo;
    use serde_json::json;

    fn topic(name: &str, type_name: &str) -> TopicInfo {
        TopicInfo {
            topic: name.to_owned(),
            type_name: type_name.to_owned(),
            signature: String::new(),
        }
    }

    fn avoid() -> NodeInfo {
        NodeInfo {
            name: "avoid".to_owned(),
            program: "nodes/avoid.py".to_owned(),
            publishers: vec![topic("/cmd_vel", "Twist")],
            subscribers: vec![topic("/scan", "LaserScan"), topic("/scan", "LaserScan")],
            params: [("speed".to_owned(), json!(0.3))].into(),
            ..NodeInfo::default()
        }
    }

    #[test]
    fn a_card_lists_outputs_then_parameters_then_inputs() {
        let card = Card::new(&avoid(), None, None, &[]);
        assert_eq!(card.kind, Kind::Other);
        assert_eq!(card.subtitle, "nodes/avoid.py");
        assert_eq!(card.outputs.len(), 1);
        assert_eq!(
            card.inputs.len(),
            1,
            "a topic listened to twice is one port"
        );
        assert!(!card.running);
        let output = card.socket(false, true, 0);
        let field = card.field(0).center();
        let input = card.socket(false, false, 0);
        assert_eq!(output.x, WIDTH);
        assert_eq!(input.x, 0.0);
        assert!(output.y < field.y && field.y < input.y);
        assert!(input.y < card.size(false).y);
        // Folded: only the header, and every wire meets at its ends.
        assert_eq!(card.size(true).y, HEADER);
        assert_eq!(card.socket(true, false, 0), vec2(0.0, HEADER / 2.0));
    }

    #[test]
    fn a_card_keeps_its_size_when_the_robot_starts() {
        let stopped = Card::new(&avoid(), None, None, &[]);
        let watch = TopicWatch::default();
        let running = Card::new(&avoid(), None, Some(&watch), &[]);
        assert_eq!(stopped.size(false), running.size(false));
        assert_eq!(
            running.outputs[0].value.as_ref().unwrap().0,
            "no message yet"
        );
    }

    #[test]
    fn ready_made_nodes_show_their_card() {
        let robot = kodora_project::config::Robot::parse(
            "name: r\nnodes:\n  avoid:\n    use: avoid\n",
            std::path::Path::new("."),
        )
        .unwrap();
        let card = Card::new(&avoid(), robot.nodes.first(), None, &[]);
        assert_eq!(card.kind, Kind::ReadyMade);
        assert_eq!(card.subtitle, "Avoid obstacles");
        let speed = card.params[0].about.as_ref().unwrap();
        assert_eq!(speed.unit.as_deref(), Some("m/s"));
    }

    #[test]
    fn number_fields_move_with_the_mouse() {
        let ranged = Range {
            min: Some(0.0),
            max: Some(1.0),
            integer: false,
        };
        // Across the whole field: from one end to the other.
        assert_eq!(dragged_value(0.0, 200.0, 200.0, &ranged, false), 1.0);
        assert_eq!(dragged_value(0.3, 20.0, 200.0, &ranged, false), 0.4);
        assert_eq!(dragged_value(0.3, 20.0, 200.0, &ranged, true), 0.31);
        assert_eq!(dragged_value(0.3, -500.0, 200.0, &ranged, false), 0.0);
        assert_eq!(ranged.filled(0.25), Some(0.25));
        assert_eq!(ranged.step(0.3), 0.01);

        let free = Range {
            min: None,
            max: None,
            integer: false,
        };
        assert_eq!(free.step(3.0), 0.01);
        assert_eq!(free.step(40.0), 0.1);
        assert_eq!(dragged_value(3.0, 40.0, 200.0, &free, false), 3.1);
        assert_eq!(free.filled(3.0), None);

        let count = Range {
            min: Some(1.0),
            max: None,
            integer: true,
        };
        assert_eq!(count.step(5.0), 1.0);
        assert_eq!(dragged_value(5.0, 10.0, 200.0, &count, false), 8.0);
        assert_eq!(dragged_value(5.0, -100.0, 200.0, &count, false), 1.0);
    }

    #[test]
    fn numbers_in_fields() {
        assert_eq!(number_text(0.3, false, Some("m/s")), "0.30 m/s");
        assert_eq!(number_text(4.0, true, None), "4");
        assert_eq!(number_text(250.0, false, None), "250.0");
    }

    #[test]
    fn every_type_has_a_steady_color() {
        assert_eq!(type_color("Chatter"), type_color("Chatter"));
        assert_ne!(type_color("Twist"), type_color("LaserScan"));
    }
}

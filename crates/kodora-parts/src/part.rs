//! A part, as its YAML file describes it, and the checks every file must
//! pass.

use indexmap::IndexMap;
use serde::{Deserialize, Serialize};

use kodora_sim::{Form3, Frame3};

use crate::library::Origin;

/// The first level of the library's tree, in the order it is shown. The
/// second level is a generic type, plural (`Lidars`, `Servos`), where the
/// models are listed by their names.
pub const CATEGORIES: &[&str] = &[
    "Computers",
    "Sensors",
    "Motors",
    "Drivers",
    "Power",
    "Mechanics",
];

/// A specification a part may give: its name in the file, the unit its
/// value must be in, and what it means.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpecInfo {
    pub name: &'static str,
    pub unit: &'static str,
    pub about: &'static str,
}

const fn spec(name: &'static str, unit: &'static str, about: &'static str) -> SpecInfo {
    SpecInfo { name, unit, about }
}

/// Every specification a part may give. One unit per specification, so
/// that values can be compared and used without conversions.
pub const SPECS: &[SpecInfo] = &[
    spec("mass", "kg", "mass"),
    spec("supply_voltage", "V", "supply voltage"),
    spec("current", "A", "current drawn, typically"),
    spec("current_peak", "A", "most current drawn (starting, moving)"),
    spec("logic_level", "V", "voltage of its signals"),
    spec("pin_current", "A", "most current one of its pins gives"),
    spec("output_voltage", "V", "voltage it gives"),
    spec(
        "output_current",
        "A",
        "most current it gives (per channel for a driver)",
    ),
    spec("voltage", "V", "nominal voltage"),
    spec("capacity", "mAh", "charge it holds"),
    spec("range_min", "m", "closest distance measured"),
    spec("range_max", "m", "farthest distance measured"),
    spec("field_of_view", "deg", "angle it sees"),
    spec("rate", "Hz", "measures (or turns) per second"),
    spec("samples", "1/s", "distances measured per second"),
    spec("accuracy", "m", "error of a distance"),
    spec(
        "accuracy_relative",
        "%",
        "error of a distance, relative to it",
    ),
    spec("gyro_range", "deg/s", "fastest turn measured"),
    spec("accel_range", "g", "largest acceleration measured"),
    spec("sensors", "1", "number of sensors"),
    spec("sensing_distance", "m", "farthest distance to the floor"),
    spec("resolution", "MP", "pixels of an image"),
    spec("rated_voltage", "V", "voltage the motor is made for"),
    spec("no_load_speed", "rpm", "speed of the output shaft, free"),
    spec("no_load_current", "A", "current drawn, free"),
    spec("stall_current", "A", "current drawn, blocked"),
    spec("stall_torque", "kg·cm", "torque, blocked"),
    spec(
        "gear_ratio",
        "1",
        "turns of the motor per turn of the shaft",
    ),
    spec(
        "encoder_counts",
        "counts/rev",
        "encoder counts per turn of the shaft",
    ),
    spec("speed", "s/60°", "time to turn 60 degrees"),
    spec("travel", "deg", "angle it can turn"),
    spec("channels", "1", "number of outputs"),
    spec("voltage_drop", "V", "voltage lost in the driver"),
    spec("on_resistance", "ohm", "resistance of an output, on"),
    spec("efficiency", "%", "power out per power in"),
    spec("diameter", "m", "diameter"),
    spec("width", "m", "width"),
    spec("height", "m", "height"),
    spec("load", "kg", "most mass it carries"),
];

/// What a part is, which says what the simulator does with it and which
/// specifications it must give.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Kind {
    Computer,
    Microcontroller,
    Lidar,
    Distance,
    Imu,
    Line,
    Bumper,
    Camera,
    Motor,
    Servo,
    Driver,
    ServoDriver,
    Battery,
    Regulator,
    Chassis,
    Wheel,
    Caster,
    /// A basic shape of robot.yaml (a plate, a bar, a ball…): no file.
    Shape,
}

impl Kind {
    /// The specifications a part of this kind must give.
    pub fn required(self) -> &'static [&'static str] {
        match self {
            Kind::Computer | Kind::Microcontroller => {
                &["supply_voltage", "current", "logic_level", "mass"]
            }
            Kind::Lidar => &[
                "range_min",
                "range_max",
                "rate",
                "samples",
                "supply_voltage",
                "current",
                "mass",
            ],
            Kind::Distance => &[
                "range_min",
                "range_max",
                "field_of_view",
                "supply_voltage",
                "current",
            ],
            Kind::Imu => &["supply_voltage", "gyro_range", "accel_range"],
            Kind::Line => &["supply_voltage", "sensors", "sensing_distance"],
            Kind::Bumper => &[],
            Kind::Camera => &["field_of_view", "rate"],
            Kind::Motor => &[
                "rated_voltage",
                "no_load_speed",
                "no_load_current",
                "stall_current",
            ],
            Kind::Servo => &["supply_voltage", "stall_torque", "speed", "travel"],
            Kind::Driver => &["supply_voltage", "output_current", "logic_level"],
            Kind::ServoDriver => &["supply_voltage", "channels"],
            Kind::Battery => &["voltage", "capacity"],
            Kind::Regulator => &["supply_voltage", "output_voltage", "output_current"],
            Kind::Chassis => &["mass"],
            Kind::Wheel => &["diameter", "width"],
            Kind::Caster => &["height"],
            Kind::Shape => &["mass"],
        }
    }

    /// A few words for people: "lidar", "motor driver".
    pub fn label(self) -> &'static str {
        match self {
            Kind::Computer => "computer board",
            Kind::Microcontroller => "I/O board",
            Kind::Lidar => "lidar",
            Kind::Distance => "distance sensor",
            Kind::Imu => "IMU",
            Kind::Line => "line sensor",
            Kind::Bumper => "bumper",
            Kind::Camera => "camera",
            Kind::Motor => "motor",
            Kind::Servo => "servo",
            Kind::Driver => "motor driver",
            Kind::ServoDriver => "servo driver",
            Kind::Battery => "battery",
            Kind::Regulator => "voltage regulator",
            Kind::Chassis => "chassis",
            Kind::Wheel => "wheel",
            Kind::Caster => "caster",
            Kind::Shape => "basic shape",
        }
    }
}

/// A value of a part, with its unit and where it comes from: one value
/// (`value`) or a range (`min` and `max`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Spec {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub value: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max: Option<f64>,
    pub unit: String,
    /// The name of a link of the part's `sources`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
    /// The value is not given by a source, or the sources disagree: it is
    /// our best estimate.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub estimated: bool,
    /// What to know about the value: a condition, another version.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

impl Spec {
    /// The value to compute with: the value, or the middle of the range.
    pub fn typical(&self) -> Option<f64> {
        match (self.value, self.min, self.max) {
            (Some(value), _, _) => Some(value),
            (None, Some(min), Some(max)) => Some((min + max) / 2.0),
            _ => None,
        }
    }

    /// The value for people: `5.5 Hz`, `4.9 to 5.5 V`, `about 0.17 kg`.
    pub fn text(&self) -> String {
        let number = match (self.value, self.min, self.max) {
            (Some(value), _, _) => value.to_string(),
            (None, Some(min), Some(max)) => format!("{min} to {max}"),
            _ => String::from("?"),
        };
        let unit = match self.unit.as_str() {
            "1" => String::new(),
            "1/s" => String::from("/s"),
            unit => format!(" {unit}"),
        };
        let about = if self.estimated { "about " } else { "" };
        format!("{about}{number}{unit}")
    }
}

/// How a part connects to a board: what it needs of the board's ports.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Interface {
    pub usb: u32,
    pub uart: u32,
    /// Its I²C addresses: the first one is the default; the others can be
    /// chosen (a pin or a setting).
    pub i2c: Vec<u16>,
    pub gpio: u32,
    pub pwm: u32,
    /// Analog inputs it needs (an analog output to read).
    pub analog: u32,
    /// Camera connectors.
    pub csi: u32,
}

impl Interface {
    pub fn is_empty(&self) -> bool {
        *self == Interface::default()
    }
}

/// What a board offers to connect parts to.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Ports {
    pub usb: u32,
    pub uart: u32,
    /// I²C buses.
    pub i2c: u32,
    pub gpio: u32,
    pub pwm: u32,
    pub analog: u32,
    pub csi: u32,
}

impl Ports {
    pub fn is_empty(&self) -> bool {
        *self == Ports::default()
    }
}

/// The colours of the blocks.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Color {
    Green,
    Blue,
    Black,
    Dark,
    Gray,
    Silver,
    White,
    Red,
    Yellow,
    Orange,
    Purple,
    Gold,
    /// Clear acrylic.
    Clear,
    Brown,
}

impl Color {
    /// Every colour, for a list to choose from.
    pub const ALL: [Color; 14] = [
        Color::Green,
        Color::Blue,
        Color::Black,
        Color::Dark,
        Color::Gray,
        Color::Silver,
        Color::White,
        Color::Red,
        Color::Yellow,
        Color::Orange,
        Color::Purple,
        Color::Gold,
        Color::Clear,
        Color::Brown,
    ];

    /// Red, green and blue, from 0 to 255.
    pub fn rgb(self) -> [u8; 3] {
        match self {
            Color::Green => [38, 110, 62],
            Color::Blue => [40, 90, 170],
            Color::Black => [30, 30, 32],
            Color::Dark => [62, 64, 70],
            Color::Gray => [140, 142, 148],
            Color::Silver => [190, 194, 200],
            Color::White => [230, 230, 226],
            Color::Red => [190, 50, 45],
            Color::Yellow => [225, 190, 50],
            Color::Orange => [220, 120, 40],
            Color::Purple => [110, 60, 150],
            Color::Gold => [200, 160, 70],
            Color::Clear => [170, 205, 215],
            Color::Brown => [150, 105, 60],
        }
    }
}

/// The axis of a cylinder: `z` stands up, `x` points forward, `y` to the
/// left (a wheel).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Axis {
    X,
    Y,
    #[default]
    Z,
}

impl Axis {
    /// The direction of the axis, of length 1.
    pub fn direction(self) -> [f64; 3] {
        match self {
            Axis::X => [1.0, 0.0, 0.0],
            Axis::Y => [0.0, 1.0, 0.0],
            Axis::Z => [0.0, 0.0, 1.0],
        }
    }
}

/// A block of a part's shape. `at` is the block's center, in meters, from
/// the part's origin: the middle of its base, x forward, z up.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum Block {
    Box {
        size: [f64; 3],
        #[serde(default)]
        at: [f64; 3],
        /// Turn around the vertical axis, in degrees.
        #[serde(default)]
        yaw: f64,
        color: Color,
    },
    Cylinder {
        radius: f64,
        height: f64,
        #[serde(default)]
        at: [f64; 3],
        #[serde(default)]
        axis: Axis,
        color: Color,
    },
    /// A ball.
    Sphere {
        radius: f64,
        #[serde(default)]
        at: [f64; 3],
        color: Color,
    },
    /// A ring around `axis`: `radius` from its center to the middle of its
    /// tube, whose radius is `tube`.
    Torus {
        radius: f64,
        tube: f64,
        #[serde(default)]
        at: [f64; 3],
        #[serde(default)]
        axis: Axis,
        color: Color,
    },
    /// A pyramid on a rectangle of `size[0]` × `size[1]`, its tip `size[2]`
    /// above.
    Pyramid {
        size: [f64; 3],
        #[serde(default)]
        at: [f64; 3],
        /// Turn around the vertical axis, in degrees.
        #[serde(default)]
        yaw: f64,
        color: Color,
    },
    /// A cone along `axis`, its tip toward the axis's end.
    Cone {
        radius: f64,
        height: f64,
        #[serde(default)]
        at: [f64; 3],
        #[serde(default)]
        axis: Axis,
        color: Color,
    },
}

impl Block {
    /// Its form, and where it is in the part's frame.
    pub fn solid(&self) -> (Form3, Frame3) {
        // The middle of its base, `half` below its center along `axis`.
        let base = |at: &[f64; 3], axis: [f64; 3], half: f64| {
            std::array::from_fn(|i| at[i] - axis[i] * half)
        };
        let up = Axis::Z.direction();
        match *self {
            Block::Box { size, at, yaw, .. } => (
                Form3::Box { size },
                Frame3::standing(base(&at, up, size[2] / 2.0), yaw.to_radians()),
            ),
            Block::Pyramid { size, at, yaw, .. } => (
                Form3::Pyramid { size },
                Frame3::standing(base(&at, up, size[2] / 2.0), yaw.to_radians()),
            ),
            Block::Cylinder {
                radius,
                height,
                at,
                axis,
                ..
            } => (
                Form3::Cylinder { radius, height },
                Frame3::along(base(&at, axis.direction(), height / 2.0), axis.direction()),
            ),
            Block::Cone {
                radius,
                height,
                at,
                axis,
                ..
            } => (
                Form3::Cone { radius, height },
                Frame3::along(base(&at, axis.direction(), height / 2.0), axis.direction()),
            ),
            Block::Sphere { radius, at, .. } => (
                Form3::Sphere { radius },
                Frame3::standing(base(&at, up, radius), 0.0),
            ),
            Block::Torus {
                radius,
                tube,
                at,
                axis,
                ..
            } => (
                Form3::Torus { radius, tube },
                Frame3::along(base(&at, axis.direction(), tube), axis.direction()),
            ),
        }
    }

    pub fn color(&self) -> Color {
        match *self {
            Block::Box { color, .. }
            | Block::Cylinder { color, .. }
            | Block::Sphere { color, .. }
            | Block::Torus { color, .. }
            | Block::Pyramid { color, .. }
            | Block::Cone { color, .. } => color,
        }
    }
}

/// The mount of a motor or a servo where the parts it turns go: a motor's
/// is its origin (the middle of a wheel on its shaft), a servo's the top of
/// its horn.
pub const OUTPUT: &str = "output";

/// A turn, in degrees: one number turns around z (the vertical), three
/// turn around x, then y, then z.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum Turn {
    Around(f64),
    Angles([f64; 3]),
}

impl Turn {
    /// The angles around x, y and z, in degrees.
    pub fn angles(self) -> [f64; 3] {
        match self {
            Turn::Around(z) => [0.0, 0.0, z],
            Turn::Angles(angles) => angles,
        }
    }
}

/// A mount of a part: a point, in meters from the part's origin, and how
/// a part placed there is turned (the right motor of a kit is turned
/// around, its shaft outward).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum Mount {
    Point([f64; 3]),
    Turned { at: [f64; 3], turn: Turn },
}

impl Mount {
    /// Where it is, in meters from the part's origin.
    pub fn at(self) -> [f64; 3] {
        match self {
            Mount::Point(at) | Mount::Turned { at, .. } => at,
        }
    }

    /// How a part placed there is turned, in degrees around x, y and z.
    pub fn turn(self) -> [f64; 3] {
        match self {
            Mount::Point(_) => [0.0; 3],
            Mount::Turned { turn, .. } => turn.angles(),
        }
    }
}

/// A part of the library or of a project.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Part {
    /// What robot.yaml writes after `part:`; also the file's name.
    pub id: String,
    pub name: String,
    /// Its place in the library: a category and a type, `[Sensors,
    /// Lidars]`.
    pub category: Vec<String>,
    pub kind: Kind,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub maker: Option<String>,
    /// What it is, in a sentence.
    pub summary: String,
    /// An indicative price, in euros.
    pub price: Spec,
    /// A person checked every value against its source.
    #[serde(default)]
    pub checked: bool,
    /// The links the values come from, by a name the values use.
    #[serde(default)]
    pub sources: IndexMap<String, String>,
    #[serde(default)]
    pub specs: IndexMap<String, Spec>,
    #[serde(default, skip_serializing_if = "Interface::is_empty")]
    pub interface: Interface,
    #[serde(default, skip_serializing_if = "Ports::is_empty")]
    pub ports: Ports,
    pub shape: Vec<Block>,
    /// Named points of the part where others go (a chassis: `top`,
    /// `motor_left`, `caster`; a servo: `output`), in meters from its
    /// origin, maybe turned.
    #[serde(default, skip_serializing_if = "IndexMap::is_empty")]
    pub mounts: IndexMap<String, Mount>,
    /// Where the part comes from.
    #[serde(skip)]
    pub origin: Origin,
}

impl Part {
    /// Where the parts placed on it go, from its origin: its mount
    /// `output` (a servo's horn), a motor's origin (its shaft), its mount
    /// `top`, or else the top of its blocks above its origin.
    pub fn anchor(&self) -> [f64; 3] {
        if let Some(output) = self.mounts.get(OUTPUT) {
            return output.at();
        }
        if self.kind == Kind::Motor {
            return [0.0; 3];
        }
        if let Some(top) = self.mounts.get("top") {
            return top.at();
        }
        let top = self
            .shape
            .iter()
            .map(|block| {
                let (form, frame) = block.solid();
                let block = kodora_sim::Block3 {
                    name: String::new(),
                    form,
                    frame,
                    color: [0; 3],
                };
                block.top()
            })
            .fold(0.0, f64::max);
        [0.0, 0.0, top]
    }

    /// The specification `name`, if the part gives it.
    pub fn spec(&self, name: &str) -> Option<&Spec> {
        self.specs.get(name)
    }

    /// What is wrong with the part, in sentences; nothing when it is
    /// valid. `stem` is its file name without `.yaml`.
    pub fn problems(&self, stem: &str) -> Vec<String> {
        let mut problems = Vec::new();
        let id_ok = !self.id.is_empty()
            && self
                .id
                .chars()
                .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '-');
        if !id_ok {
            problems.push(format!(
                "id `{}`: use lowercase letters, digits and dashes",
                self.id
            ));
        }
        if self.id != stem {
            problems.push(format!(
                "id `{}` differs from the file's name `{stem}.yaml`",
                self.id
            ));
        }
        if self.name.trim().is_empty() {
            problems.push(String::from("the name is empty"));
        }
        if self.summary.trim().is_empty() {
            problems.push(String::from("the summary is empty"));
        }
        match self.category.as_slice() {
            [first, kind] => {
                if !CATEGORIES.contains(&first.as_str()) {
                    problems.push(format!(
                        "category `{first}`: the first level is one of {}",
                        CATEGORIES.join(", ")
                    ));
                }
                if kind.trim().is_empty() {
                    problems.push(String::from("the category's type is empty"));
                }
            }
            _ => problems.push(String::from(
                "the category has two levels, a category and a type: `[Sensors, Lidars]`",
            )),
        }
        for (name, link) in &self.sources {
            if !link.starts_with("https://") {
                problems.push(format!("source `{name}`: a link starts with https://"));
            }
        }
        self.check_spec("price", &self.price, "EUR", &mut problems);
        for (name, value) in &self.specs {
            match SPECS.iter().find(|info| info.name == name) {
                Some(info) => self.check_spec(name, value, info.unit, &mut problems),
                None => problems.push(format!(
                    "unknown specification `{name}` (known: {})",
                    SPECS
                        .iter()
                        .map(|info| info.name)
                        .collect::<Vec<_>>()
                        .join(", ")
                )),
            }
        }
        for name in self.kind.required() {
            if !self.specs.contains_key(*name) {
                problems.push(format!("a {} gives `{name}`", self.kind.label()));
            }
        }
        if self.kind == Kind::Driver
            && !self.specs.contains_key("voltage_drop")
            && !self.specs.contains_key("on_resistance")
        {
            problems.push(String::from(
                "a motor driver gives `voltage_drop` or `on_resistance`",
            ));
        }
        if matches!(self.kind, Kind::Computer | Kind::Microcontroller) && self.ports.is_empty() {
            problems.push(format!("a {} gives its `ports`", self.kind.label()));
        }
        if self.kind == Kind::Chassis {
            if !self.mounts.contains_key("top") {
                problems.push(String::from(
                    "a chassis gives the mount `top`, where parts go",
                ));
            }
            let motors = self.mounts.keys().filter(|name| name.starts_with("motor_"));
            if motors.count() < 2 {
                problems.push(String::from(
                    "a chassis gives at least two mounts `motor_…`, where the motors go",
                ));
            }
        }
        if self.kind == Kind::Servo && !self.mounts.contains_key(OUTPUT) {
            problems.push(String::from(
                "a servo gives the mount `output`: the top of its horn, where parts go",
            ));
        }
        if self.shape.is_empty() {
            problems.push(String::from("the shape has no block"));
        }
        for (index, block) in self.shape.iter().enumerate() {
            if block
                .solid()
                .0
                .sizes()
                .iter()
                .any(|size| !size.is_finite() || *size <= 0.0)
            {
                problems.push(format!("block {}: sizes are above 0", index + 1));
            }
        }
        problems
    }

    fn check_spec(&self, name: &str, spec: &Spec, unit: &str, problems: &mut Vec<String>) {
        if spec.unit != unit {
            problems.push(format!("`{name}` is in {unit}, not in {}", spec.unit));
        }
        match (spec.value, spec.min, spec.max) {
            (Some(value), None, None) if value.is_finite() => {}
            (None, Some(min), Some(max)) if min.is_finite() && max.is_finite() && min <= max => {}
            _ => problems.push(format!(
                "`{name}`: give `value`, or `min` and `max` (min ≤ max)"
            )),
        }
        match &spec.source {
            Some(source) if !self.sources.contains_key(source) => problems.push(format!(
                "`{name}`: its source `{source}` is not in `sources`"
            )),
            None if !spec.estimated => problems.push(format!(
                "`{name}`: give its `source`, or mark it `estimated: true`"
            )),
            _ => {}
        }
    }
}

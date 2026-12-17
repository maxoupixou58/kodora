//! The checks of a robot made of parts: what would go wrong with the real
//! robot, as warnings (the simulated robot still runs), what it weighs,
//! costs and draws, and its shopping list.
//!
//! | Code   | Warning                                                         |
//! |--------|-----------------------------------------------------------------|
//! | KD1250 | a part gets more volts than it takes                            |
//! | KD1251 | a part gets fewer volts than it needs                           |
//! | KD1252 | nothing powers a part that needs power (`power:`)               |
//! | KD1253 | an adjustable regulator whose voltage is not set (`voltage:`)   |
//! | KD1254 | a source asked for more current than it gives                   |
//! | KD1255 | more motors or servos on a driver than its outputs              |
//! | KD1256 | a port that cannot be (`port:`): unknown, wrong, all taken      |
//! | KD1257 | two parts at the same I²C address on a bus                      |
//! | KD1258 | signals at voltages that do not match (3.3 V and 5 V)           |
//! | KD1259 | a part that talks, not connected to a board                     |
//! | KD1260 | a servo too weak for what it carries                            |
//! | KD1261 | a battery that lasts less than a quarter of an hour             |
//! | KD1262 | a motor powered without a driver: nothing controls it           |

use std::f64::consts::PI;
use std::fmt;

use indexmap::IndexMap;
use kodora_sim::Form3;
use serde::Serialize;

use crate::{Assembly, Kind, Part, Placed, Spec};

/// Standard gravity (m/s²).
const G: f64 = 9.806_65;
/// A servo holds well up to about this share of its stall torque.
const SERVO_SHARE: f64 = 0.5;
/// A battery that lasts less than this (hours) is a warning.
const SHORT_LIFE: f64 = 0.25;
/// A motor runs hot above its rated voltage times this.
const MOTOR_OVERVOLT: f64 = 1.25;
/// A part given one voltage (a Raspberry Pi: 5.1 V) takes this much more
/// or less.
const TOLERANCE: f64 = 0.05;
/// How far toward its stall current a motor draws while the robot drives
/// (an estimate, for the battery's life).
const MOTOR_LOAD: f64 = 0.25;

/// A problem of the robot as it is built: the real one would not work as
/// the simulated one does. The robot still runs.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Warning {
    pub code: &'static str,
    /// The keys of the parts it is about, the first one first.
    pub parts: Vec<String>,
    pub message: String,
    pub fix: String,
}

impl fmt::Display for Warning {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "warning[{}]: {}\n  fix: {}",
            self.code, self.message, self.fix
        )
    }
}

/// What the robot weighs, costs and draws.
#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub struct Budget {
    /// Its mass (kg), and how many parts give none.
    pub mass: f64,
    pub unknown_mass: usize,
    /// Its price (EUR, indicative) and how many parts have none (the
    /// basic shapes are made, not bought).
    pub price: f64,
    pub unknown_price: usize,
    /// Its battery, the current it draws from it while it drives (A, an
    /// estimate), and how long it lasts (hours).
    pub battery: Option<String>,
    pub current: f64,
    pub hours: Option<f64>,
}

impl Budget {
    /// One line for people: "0.62 kg, about 183 EUR, the battery lasts
    /// about 1.4 h".
    pub fn text(&self) -> String {
        let mut parts = vec![format!("{:.2} kg", self.mass)];
        if self.price > 0.0 {
            parts.push(format!("about {:.0} EUR", self.price));
        }
        if let (Some(battery), Some(hours)) = (&self.battery, self.hours) {
            parts.push(format!(
                "`{battery}` lasts about {} ({:.1} A)",
                duration(hours),
                self.current
            ));
        }
        parts.join(", ")
    }
}

/// A line of the shopping list: one part of the library, how many.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Line {
    /// Its id in the library (`rplidar-a1`), or the shape and its sizes.
    pub part: String,
    pub name: String,
    pub quantity: usize,
    /// Its price each (EUR); `None` for what is made, not bought.
    pub price: Option<f64>,
    /// The price is our estimate (`estimated`).
    pub estimated: bool,
    /// The keys of the parts of robot.yaml it is.
    pub keys: Vec<String>,
}

/// The shopping list as CSV: a header, a line per part, and the total.
pub fn csv(lines: &[Line]) -> String {
    let quote = |text: &str| {
        if text.contains([',', '"', '\n']) {
            format!("\"{}\"", text.replace('"', "\"\""))
        } else {
            text.to_owned()
        }
    };
    let mut out = String::from("part,name,quantity,price_each_eur,total_eur,parts\n");
    let mut total = 0.0;
    for line in lines {
        let (each, sum) = match line.price {
            Some(price) => {
                total += price * line.quantity as f64;
                (
                    format!("{price:.2}"),
                    format!("{:.2}", price * line.quantity as f64),
                )
            }
            None => (String::new(), String::new()),
        };
        out.push_str(&format!(
            "{},{},{},{each},{sum},{}\n",
            quote(&line.part),
            quote(&line.name),
            line.quantity,
            quote(&line.keys.join(" "))
        ));
    }
    out.push_str(&format!("total,,,,{total:.2},\n"));
    out
}

/// "1.4 h", "35 min".
fn duration(hours: f64) -> String {
    if hours >= 1.0 {
        format!("{hours:.1} h")
    } else {
        format!("{:.0} min", hours * 60.0)
    }
}

/// The typical value of the specification `name` of `part`.
fn value(part: &Part, name: &str) -> Option<f64> {
    part.spec(name).and_then(Spec::typical)
}

/// The range a specification allows: its `min` and `max`, or its value
/// give or take `tolerance` (a share of it).
fn range(spec: &Spec, tolerance: f64) -> Option<(f64, f64)> {
    match (spec.value, spec.min, spec.max) {
        (_, Some(min), Some(max)) => Some((min, max)),
        (Some(value), _, _) => Some((value * (1.0 - tolerance), value * (1.0 + tolerance))),
        _ => None,
    }
}

/// "4.9 to 5.5 V", "5.1 V".
fn volts_text(spec: &Spec) -> String {
    spec.text().replace("about ", "")
}

/// The current a part draws, typically and at most (A). A motor draws
/// between its no-load and stall currents; a board does not count what
/// its USB devices draw (they are added to it).
fn draw(part: &Part) -> (f64, f64) {
    let typical = value(part, "current").or_else(|| {
        let free = value(part, "no_load_current")?;
        let stall = value(part, "stall_current").unwrap_or(free);
        Some(free + MOTOR_LOAD * (stall - free))
    });
    let peak = value(part, "current_peak")
        .or_else(|| value(part, "stall_current"))
        .or(typical)
        .unwrap_or_default();
    (typical.unwrap_or_default(), peak)
}

/// The volume of a form (m³), to weigh a part's blocks.
fn volume(form: &Form3) -> f64 {
    match *form {
        Form3::Box { size } => size[0] * size[1] * size[2],
        Form3::Pyramid { size } => size[0] * size[1] * size[2] / 3.0,
        Form3::Cylinder { radius, height } => PI * radius * radius * height,
        Form3::Cone { radius, height } => PI * radius * radius * height / 3.0,
        Form3::Sphere { radius } => 4.0 / 3.0 * PI * radius.powi(3),
        Form3::Torus { radius, tube } => 2.0 * PI * PI * radius * tube * tube,
    }
}

/// Where the mass of a placed part is, in the robot's frame: the middle
/// of its blocks, each weighed by its volume.
fn center_of_mass(placed: &Placed) -> [f64; 3] {
    let mut sum = [0.0; 3];
    let mut total = 0.0;
    for block in placed.blocks() {
        let weight = volume(&block.form).max(1e-12);
        let center = block.center();
        for (axis, value) in sum.iter_mut().enumerate() {
            *value += weight * center[axis];
        }
        total += weight;
    }
    if total == 0.0 {
        return placed.frame.point([0.0; 3]);
    }
    sum.map(|value| value / total)
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}

/// What a port of `port:` is: `pi.usb` is the board `pi`, its USB ports.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PortKind {
    Usb,
    Uart,
    I2c,
    Csi,
    /// Its pins: GPIO, PWM and analog inputs.
    Pins,
}

impl PortKind {
    fn parse(name: &str) -> Option<Self> {
        Some(match name {
            "usb" => Self::Usb,
            "uart" => Self::Uart,
            "i2c" => Self::I2c,
            "csi" => Self::Csi,
            "gpio" | "pwm" | "analog" | "pins" => Self::Pins,
            _ => return None,
        })
    }

    fn label(self) -> &'static str {
        match self {
            Self::Usb => "USB",
            Self::Uart => "UART",
            Self::I2c => "I²C",
            Self::Csi => "camera (CSI)",
            Self::Pins => "pins",
        }
    }
}

/// A part connected to a board.
struct Connected<'a> {
    key: &'a str,
    part: &'a Part,
    board: &'a str,
    kind: PortKind,
}

impl Assembly {
    /// The placed part `key`'s part.
    fn part_of(&self, key: &str) -> Option<&Part> {
        self.placed(key).map(|placed| &placed.part)
    }

    /// The voltage the part `key` gets from its `power:` and where it
    /// comes from ("the battery `battery`"); `None` when nothing powers
    /// it, or when an adjustable regulator on the way is not set.
    pub fn volts_at(&self, key: &str) -> Option<(f64, String)> {
        self.volts_through(key, 0)
    }

    fn volts_through(&self, key: &str, depth: usize) -> Option<(f64, String)> {
        // `power:` can name a part that names it back: stop there.
        if depth > 8 {
            return None;
        }
        let source_key = self.entries.get(key)?.power.as_deref()?;
        let source = self.part_of(source_key)?;
        let named = format!("the {} `{source_key}`", source.kind.label());
        match source.kind {
            Kind::Battery => Some((value(source, "voltage")?, named)),
            Kind::Regulator => {
                let volts = self.entries[source_key]
                    .voltage
                    .or_else(|| source.spec("output_voltage")?.value)?;
                Some((volts, named))
            }
            Kind::Driver => {
                let (volts, _) = self.volts_through(source_key, depth + 1)?;
                let drop = value(source, "voltage_drop").unwrap_or_else(|| {
                    // Two switches of the H-bridge carry the current.
                    let current = self.part_of(key).map_or(0.0, |part| draw(part).0);
                    2.0 * value(source, "on_resistance").unwrap_or_default() * current
                });
                Some(((volts - drop).max(0.0), named))
            }
            Kind::ServoDriver => {
                let (volts, _) = self.volts_through(source_key, depth + 1)?;
                Some((volts, named))
            }
            _ => None,
        }
    }

    /// The parts `power:` names `source` for.
    fn powered_by(&self, source: &str) -> Vec<&Placed> {
        self.parts
            .iter()
            .filter(|placed| self.entries[placed.key.as_str()].power.as_deref() == Some(source))
            .collect()
    }

    /// The parts connected to boards (`port:`), whose port can be.
    fn connected(&self, warnings: &mut Vec<Warning>) -> Vec<Connected<'_>> {
        let mut connected = Vec::new();
        for placed in &self.parts {
            let key = placed.key.as_str();
            let Some(port) = self.entries[key].port.as_deref() else {
                continue;
            };
            let (board, kind) = port.split_once('.').unwrap_or((port, ""));
            let wrong = |message: String, fix: String| Warning {
                code: "KD1256",
                parts: vec![key.to_owned()],
                message: format!("`{key}` is on `port: {port}`, but {message}"),
                fix,
            };
            let Some(board_part) = self.part_of(board) else {
                let boards = self.boards().join("`, `");
                warnings.push(wrong(
                    format!("there is no part `{board}`"),
                    if boards.is_empty() {
                        "add a computer board (Raspberry Pi) or an I/O board (Arduino), \
                         then connect the part to it"
                            .to_owned()
                    } else {
                        format!("name a board of the robot: `{boards}`")
                    },
                ));
                continue;
            };
            if board_part.ports.is_empty() {
                warnings.push(wrong(
                    format!("`{board}` is a {} without ports", board_part.kind.label()),
                    "connect it to a computer board or an I/O board".to_owned(),
                ));
                continue;
            }
            let Some(kind) = PortKind::parse(kind) else {
                warnings.push(wrong(
                    format!("`{kind}` is not a kind of port"),
                    format!(
                        "write `{board}.usb`, `{board}.uart`, `{board}.i2c`, `{board}.gpio` \
                         or `{board}.csi`"
                    ),
                ));
                continue;
            };
            let interface = &placed.part.interface;
            let uses = match kind {
                PortKind::Usb => interface.usb > 0,
                PortKind::Uart => interface.uart > 0,
                PortKind::I2c => !interface.i2c.is_empty(),
                PortKind::Csi => interface.csi > 0,
                PortKind::Pins => interface.gpio + interface.pwm + interface.analog > 0,
            };
            if !uses {
                let ways = interface_kinds(&placed.part);
                warnings.push(wrong(
                    format!(
                        "the {} does not connect by {}",
                        placed.part.name,
                        kind.label()
                    ),
                    if ways.is_empty() {
                        "remove its `port:`: it does not connect to a board".to_owned()
                    } else {
                        format!("connect it by {}: `{board}.{}`", ways[0].0, ways[0].1)
                    },
                ));
                continue;
            }
            connected.push(Connected {
                key,
                part: &placed.part,
                board,
                kind,
            });
        }
        connected
    }

    /// The keys of the boards: the parts with ports.
    fn boards(&self) -> Vec<&str> {
        self.parts
            .iter()
            .filter(|placed| !placed.part.ports.is_empty())
            .map(|placed| placed.key.as_str())
            .collect()
    }

    /// What would go wrong with the real robot, part by part.
    pub fn checks(&self) -> Vec<Warning> {
        let mut warnings = Vec::new();
        self.check_power(&mut warnings);
        self.check_currents(&mut warnings);
        self.check_ports(&mut warnings);
        self.check_servos(&mut warnings);
        if let Some(hours) = self.budget().hours.filter(|hours| *hours < SHORT_LIFE) {
            let budget = self.budget();
            let battery = budget.battery.unwrap_or_default();
            warnings.push(Warning {
                code: "KD1261",
                parts: vec![battery.clone()],
                message: format!(
                    "the battery `{battery}` lasts about {} : the robot draws about {:.1} A",
                    duration(hours),
                    budget.current
                ),
                fix: "use a battery of more capacity (mAh), or parts that draw less".to_owned(),
            });
        }
        warnings
    }

    /// Voltages: each part gets what it takes, from a source that can
    /// control it.
    fn check_power(&self, warnings: &mut Vec<Warning>) {
        for placed in &self.parts {
            let key = placed.key.as_str();
            let part = &placed.part;
            let entry = &self.entries[key];
            let Some(source_key) = entry.power.as_deref() else {
                let needs = matches!(
                    part.kind,
                    Kind::Motor | Kind::Servo | Kind::Computer | Kind::Driver
                );
                // A board's USB devices are powered by it.
                let by_usb = entry
                    .port
                    .as_deref()
                    .is_some_and(|port| port.ends_with(".usb"));
                if needs && !by_usb {
                    let fix = match part.kind {
                        Kind::Motor => "power it from a motor driver: `power: driver`",
                        Kind::Servo => {
                            "power it from a battery, a regulator (5 to 6 V) or a servo driver"
                        }
                        _ => "power it from a battery or a regulator: `power: battery`",
                    };
                    warnings.push(Warning {
                        code: "KD1252",
                        parts: vec![key.to_owned()],
                        message: format!(
                            "nothing powers `{key}` ({}): `power:` is not set",
                            part.name
                        ),
                        fix: fix.to_owned(),
                    });
                }
                continue;
            };
            let Some(source) = self.part_of(source_key) else {
                continue;
            };
            if part.kind == Kind::Motor && matches!(source.kind, Kind::Battery | Kind::Regulator) {
                warnings.push(Warning {
                    code: "KD1262",
                    parts: vec![key.to_owned(), source_key.to_owned()],
                    message: format!(
                        "`{key}` is powered by the {} `{source_key}` directly: nothing \
                         controls its speed or its direction",
                        source.kind.label()
                    ),
                    fix: "power it from a motor driver (`power: driver`), itself powered \
                          by the battery"
                        .to_owned(),
                });
            }
            let Some((volts, from)) = self.volts_at(key) else {
                if self.unset_regulator(source_key) {
                    warnings.push(Warning {
                        code: "KD1253",
                        parts: vec![source_key.to_owned(), key.to_owned()],
                        message: format!(
                            "the voltage of the regulator `{source_key}` is not set: \
                             it can give {}",
                            source
                                .spec("output_voltage")
                                .map_or_else(String::new, volts_text)
                        ),
                        fix: format!(
                            "set it to what `{key}` takes, for example `voltage: 5` on \
                             `{source_key}`"
                        ),
                    });
                }
                continue;
            };
            let (allowed, what) = match (part.spec("supply_voltage"), part.kind) {
                // A servo driver's `power:` goes to its servos' terminal:
                // its chip is powered by the board it is connected to.
                (_, Kind::ServoDriver) => (None, String::new()),
                (Some(spec), _) => (range(spec, TOLERANCE), volts_text(spec)),
                (None, Kind::Motor) => match value(part, "rated_voltage") {
                    Some(rated) => (
                        Some((0.0, rated * MOTOR_OVERVOLT)),
                        format!("its rated {rated} V"),
                    ),
                    None => (None, String::new()),
                },
                _ => (None, String::new()),
            };
            let Some((min, max)) = allowed else {
                continue;
            };
            if volts > max + 1e-9 {
                warnings.push(Warning {
                    code: "KD1250",
                    parts: vec![key.to_owned(), source_key.to_owned()],
                    message: format!(
                        "`{key}` ({}) gets {volts:.1} V from {from}, more than {what}: \
                         it may burn",
                        part.name
                    ),
                    fix: if part.kind == Kind::Motor {
                        "use motors made for this voltage, or a battery of lower voltage".to_owned()
                    } else {
                        format!(
                            "power it through a regulator set to {what} (an LM2596, \
                             `voltage:`)"
                        )
                    },
                });
            } else if volts < min - 1e-9 {
                warnings.push(Warning {
                    code: "KD1251",
                    parts: vec![key.to_owned(), source_key.to_owned()],
                    message: format!(
                        "`{key}` ({}) gets {volts:.1} V from {from}, less than {what}: \
                         it may not work, or reset when the battery runs down",
                        part.name
                    ),
                    fix: "power it from a source of higher voltage, or through a \
                          regulator set to its voltage"
                        .to_owned(),
                });
            }
        }
    }

    /// The regulator `key` is adjustable and `voltage:` does not set it.
    fn unset_regulator(&self, key: &str) -> bool {
        let Some(part) = self.part_of(key) else {
            return false;
        };
        part.kind == Kind::Regulator
            && self.entries[key].voltage.is_none()
            && part
                .spec("output_voltage")
                .is_some_and(|spec| spec.value.is_none())
    }

    /// The current a source gives to the parts on it, typically and at
    /// most (A); a regulator draws what it gives, converted to its input
    /// voltage.
    fn load(&self, source: &str, depth: usize) -> (f64, f64) {
        if depth > 8 {
            return (0.0, 0.0);
        }
        let mut total = (0.0, 0.0);
        for placed in self.powered_by(source) {
            let key = placed.key.as_str();
            let part = &placed.part;
            let (typical, peak) = match part.kind {
                Kind::Regulator | Kind::Driver | Kind::ServoDriver => {
                    let (typical, peak) = self.load(key, depth + 1);
                    let own = draw(part);
                    match part.kind {
                        Kind::Regulator => {
                            // It gives `out` volts from `input`: it draws
                            // less current than it gives, less its losses.
                            let out = self.volts_through_source(key).unwrap_or_default();
                            let input = self.volts_through_source(source).unwrap_or(out);
                            let efficiency = value(part, "efficiency").unwrap_or(100.0) / 100.0;
                            let scale = out / input.max(1e-9) / efficiency.max(0.1);
                            (typical * scale + own.0, peak * scale + own.1)
                        }
                        _ => (typical + own.0, peak + own.1),
                    }
                }
                _ => {
                    let (typical, peak) = draw(part);
                    // A board's USB devices draw from it: typically, on
                    // top of what it draws (its peak already allows
                    // for them).
                    let devices: f64 = self
                        .parts
                        .iter()
                        .filter(|other| {
                            self.entries[other.key.as_str()]
                                .port
                                .as_deref()
                                .is_some_and(|port| port == format!("{key}.usb"))
                                && self.entries[other.key.as_str()].power.is_none()
                        })
                        .map(|other| draw(&other.part).0)
                        .sum();
                    (typical + devices, peak.max(typical + devices))
                }
            };
            total.0 += typical;
            total.1 += peak;
        }
        total
    }

    /// The voltage a source gives: a battery's, or a regulator's.
    fn volts_through_source(&self, source: &str) -> Option<f64> {
        let part = self.part_of(source)?;
        match part.kind {
            Kind::Battery => value(part, "voltage"),
            Kind::Regulator => self.entries[source]
                .voltage
                .or_else(|| part.spec("output_voltage")?.value),
            _ => self.volts_at(source).map(|(volts, _)| volts),
        }
    }

    /// Currents: each source gives what the parts on it draw at most;
    /// each driver has an output for each motor.
    fn check_currents(&self, warnings: &mut Vec<Warning>) {
        for placed in &self.parts {
            let key = placed.key.as_str();
            let part = &placed.part;
            let on: Vec<&Placed> = self.powered_by(key);
            match part.kind {
                Kind::Driver | Kind::ServoDriver => {
                    let kind = if part.kind == Kind::Driver {
                        Kind::Motor
                    } else {
                        Kind::Servo
                    };
                    let driven: Vec<&&Placed> = on
                        .iter()
                        .filter(|placed| placed.part.kind == kind)
                        .collect();
                    if let Some(channels) = value(part, "channels")
                        && driven.len() as f64 > channels
                    {
                        warnings.push(Warning {
                            code: "KD1255",
                            parts: std::iter::once(key.to_owned())
                                .chain(driven.iter().map(|placed| placed.key.clone()))
                                .collect(),
                            message: format!(
                                "{} {}s are on `{key}` ({}), which has {channels} outputs",
                                driven.len(),
                                kind.label(),
                                part.name
                            ),
                            fix: format!("add another {} for the others", part.kind.label()),
                        });
                    }
                    if part.kind == Kind::Driver
                        && let Some(each) = value(part, "output_current")
                    {
                        for motor in driven {
                            let (_, peak) = draw(&motor.part);
                            if peak > each + 1e-9 {
                                warnings.push(Warning {
                                    code: "KD1254",
                                    parts: vec![motor.key.clone(), key.to_owned()],
                                    message: format!(
                                        "`{}` draws up to {peak:.1} A when it is blocked; \
                                         `{key}` ({}) gives up to {each} A per motor: it \
                                         heats and cuts out",
                                        motor.key, part.name
                                    ),
                                    fix: "use a driver that gives more current (a BTS7960 \
                                          gives 40 A), or motors that draw less"
                                        .to_owned(),
                                });
                            }
                        }
                    }
                }
                Kind::Battery | Kind::Regulator => {
                    let Some(most) = value(part, "output_current") else {
                        continue;
                    };
                    let (_, peak) = self.load(key, 0);
                    if peak > most + 1e-9 {
                        let names: Vec<String> = on
                            .iter()
                            .map(|placed| format!("`{}`", placed.key))
                            .collect();
                        warnings.push(Warning {
                            code: "KD1254",
                            parts: std::iter::once(key.to_owned())
                                .chain(on.iter().map(|placed| placed.key.clone()))
                                .collect(),
                            message: format!(
                                "the parts on the {} `{key}` ({}) may draw {peak:.1} A \
                                 together; it gives up to {most} A",
                                part.kind.label(),
                                names.join(", ")
                            ),
                            fix: format!(
                                "power some of them from another source, or use a {} \
                                 that gives more current",
                                part.kind.label()
                            ),
                        });
                    }
                }
                _ => {}
            }
        }
    }

    /// Ports: each part that talks is on a port its board has, at an I²C
    /// address of its own, with signals at the board's voltage.
    fn check_ports(&self, warnings: &mut Vec<Warning>) {
        let connected = self.connected(warnings);
        // Parts that talk without a board.
        let boards = self.boards();
        let talkers: Vec<&Placed> = self
            .parts
            .iter()
            .filter(|placed| {
                let entry = &self.entries[placed.key.as_str()];
                // A servo on a servo driver gets its signal from it.
                let driven = entry
                    .power
                    .as_deref()
                    .and_then(|power| self.part_of(power))
                    .is_some_and(|power| power.kind == Kind::ServoDriver);
                !placed.part.interface.is_empty()
                    && placed.part.ports.is_empty()
                    && entry.port.is_none()
                    && !driven
            })
            .collect();
        if boards.is_empty() {
            if !talkers.is_empty() {
                warnings.push(Warning {
                    code: "KD1259",
                    parts: talkers.iter().map(|placed| placed.key.clone()).collect(),
                    message: "the robot has no computer: nothing reads its sensors or \
                              drives its motors"
                        .to_owned(),
                    fix: "add a computer board (Raspberry Pi) and connect the parts to it \
                          (`port: pi.usb`)"
                        .to_owned(),
                });
            }
        } else {
            for placed in talkers {
                let ways = interface_kinds(&placed.part);
                let example = ways.first().map_or_else(String::new, |(_, port)| {
                    format!("`port: {}.{port}`", boards[0])
                });
                warnings.push(Warning {
                    code: "KD1259",
                    parts: vec![placed.key.clone()],
                    message: format!(
                        "`{}` ({}) is not connected to a board: the code cannot talk to it",
                        placed.key, placed.part.name
                    ),
                    fix: format!("connect it to a board: {example}"),
                });
            }
        }
        // How many ports each board has left.
        let mut by_board: IndexMap<&str, Vec<&Connected>> = IndexMap::new();
        for part in &connected {
            by_board.entry(part.board).or_default().push(part);
        }
        for (board, parts) in &by_board {
            let Some(board_part) = self.part_of(board) else {
                continue;
            };
            let ports = &board_part.ports;
            let count = |kind: PortKind, need: &dyn Fn(&Part) -> u32| -> (u32, Vec<String>) {
                let on: Vec<&&Connected> = parts.iter().filter(|part| part.kind == kind).collect();
                (
                    on.iter().map(|part| need(part.part)).sum(),
                    on.iter().map(|part| part.key.to_owned()).collect(),
                )
            };
            // What the parts need of each kind of port, and what the board has.
            let checks = [
                (
                    "USB ports",
                    count(PortKind::Usb, &|part| part.interface.usb),
                    ports.usb,
                ),
                (
                    "UARTs",
                    count(PortKind::Uart, &|part| part.interface.uart),
                    ports.uart,
                ),
                (
                    "camera connectors",
                    count(PortKind::Csi, &|part| part.interface.csi),
                    ports.csi,
                ),
                (
                    "GPIO pins",
                    count(PortKind::Pins, &|part| part.interface.gpio),
                    ports.gpio,
                ),
                (
                    "PWM outputs",
                    count(PortKind::Pins, &|part| part.interface.pwm),
                    ports.pwm,
                ),
                (
                    "analog inputs",
                    count(PortKind::Pins, &|part| part.interface.analog),
                    ports.analog,
                ),
            ];
            for (what, (needed, keys), has) in checks {
                if needed > has {
                    let names: Vec<String> = keys.iter().map(|key| format!("`{key}`")).collect();
                    warnings.push(Warning {
                        code: "KD1256",
                        parts: keys.clone(),
                        message: format!(
                            "{} need {needed} {what} of `{board}` ({}), which has {has}",
                            names.join(", "),
                            board_part.name
                        ),
                        fix: "connect some of them to another board, or use a hub (USB) \
                              or an expander (I²C GPIO or PWM board)"
                            .to_owned(),
                    });
                }
            }
            // I²C: an address for each part of the bus.
            let on_bus: Vec<&&Connected> = parts
                .iter()
                .filter(|part| part.kind == PortKind::I2c)
                .collect();
            if ports.i2c == 0 && !on_bus.is_empty() {
                warnings.push(Warning {
                    code: "KD1256",
                    parts: on_bus.iter().map(|part| part.key.to_owned()).collect(),
                    message: format!("`{board}` ({}) has no I²C bus", board_part.name),
                    fix: "connect them to a board with an I²C bus".to_owned(),
                });
            }
            check_addresses(board, &on_bus, warnings);
            // Signals at the board's voltage.
            let Some(board_level) = board_part.spec("logic_level").and_then(|s| range(s, 0.0))
            else {
                continue;
            };
            for part in parts.iter().filter(|part| part.kind != PortKind::Usb) {
                let Some(level) = part.part.spec("logic_level").and_then(|s| range(s, 0.0)) else {
                    continue;
                };
                let overlap = level.0 <= board_level.1 + 1e-9 && board_level.0 <= level.1 + 1e-9;
                if !overlap {
                    let higher = if level.0 > board_level.1 {
                        format!("its {} V signals can damage the pins of `{board}`", level.0)
                    } else {
                        format!("the {} V signals of `{board}` can damage it", board_level.1)
                    };
                    warnings.push(Warning {
                        code: "KD1258",
                        parts: vec![part.key.to_owned(), board.to_string()],
                        message: format!(
                            "`{}` ({}) works at {}, `{board}` at {}: {higher}",
                            part.key,
                            part.part.name,
                            part.part
                                .spec("logic_level")
                                .map_or_else(String::new, volts_text),
                            board_part
                                .spec("logic_level")
                                .map_or_else(String::new, volts_text),
                        ),
                        fix: "add a level shifter between them (or a divider of two \
                              resistors on a signal toward the 3.3 V side)"
                            .to_owned(),
                    });
                }
            }
        }
    }

    /// Servos: each holds what it carries, at its distance, at the worst
    /// angle of its turn.
    fn check_servos(&self, warnings: &mut Vec<Warning>) {
        for placed in &self.parts {
            if placed.part.kind != Kind::Servo {
                continue;
            }
            let Some((needed, mass, reach)) = self.servo_load(&placed.key) else {
                continue;
            };
            let Some(stall) = value(&placed.part, "stall_torque") else {
                continue;
            };
            // kg·cm, as servos are sold.
            let needed_kgcm = needed / G * 100.0;
            if needed_kgcm > stall * SERVO_SHARE + 1e-9 {
                let how = if needed_kgcm > stall {
                    "it cannot hold it"
                } else {
                    "it holds it, but more than half its stall torque wears it and slows it"
                };
                warnings.push(Warning {
                    code: "KD1260",
                    parts: vec![placed.key.clone()],
                    message: format!(
                        "`{}` ({}) holds {stall} kg·cm blocked; what it carries needs up \
                         to {needed_kgcm:.1} kg·cm ({mass:.2} kg, its middle {:.0} cm from \
                         the axis, at the worst angle): {how}",
                        placed.key,
                        placed.part.name,
                        reach * 100.0
                    ),
                    fix: "use a stronger servo (an MG996R holds 9.4 kg·cm), shorten what it \
                          carries, or make it lighter"
                        .to_owned(),
                });
            }
        }
    }

    /// The torque (N·m) the servo `key` needs to hold what it carries at
    /// the worst angle of its turn, the mass it carries (kg), and how far
    /// from its axis that mass's middle is (m). `None` when it carries
    /// nothing.
    pub fn servo_load(&self, key: &str) -> Option<(f64, f64, f64)> {
        // Its axis: the joint of a part on its output.
        let joint = self.joints.iter().find(|joint| {
            joint.output
                && self
                    .placed(&joint.key)
                    .and_then(|placed| placed.on.as_deref())
                    == Some(key)
        })?;
        let axis = joint.frame.direction([0.0, 0.0, 1.0]);
        let point = joint.frame.point([0.0; 3]);
        let carried = self.carried_by(key);
        let mut moment = [0.0; 3];
        let mut mass = 0.0;
        for placed in carried {
            let Some(m) = value(&placed.part, "mass") else {
                continue;
            };
            let d = sub(center_of_mass(placed), point);
            let along = dot(d, axis);
            for i in 0..3 {
                moment[i] += m * (d[i] - along * axis[i]);
            }
            mass += m;
        }
        if mass == 0.0 {
            return None;
        }
        // Gravity turns it most when the lever is level; an axis upright
        // feels none of it.
        let tilt = (1.0 - axis[2] * axis[2]).max(0.0).sqrt();
        let reach = norm(moment) / mass;
        Some((G * norm(moment) * tilt, mass, reach))
    }

    /// The parts on `key`, and the parts on them, and so on.
    fn carried_by(&self, key: &str) -> Vec<&Placed> {
        let mut carried: Vec<&Placed> = Vec::new();
        let mut holders = vec![key.to_owned()];
        while let Some(holder) = holders.pop() {
            for placed in &self.parts {
                if placed.on.as_deref() == Some(holder.as_str())
                    && !carried.iter().any(|other| other.key == placed.key)
                {
                    carried.push(placed);
                    holders.push(placed.key.clone());
                }
            }
        }
        carried
    }

    /// What the robot weighs, costs and draws.
    pub fn budget(&self) -> Budget {
        let mut budget = Budget::default();
        for placed in &self.parts {
            match value(&placed.part, "mass") {
                Some(mass) => budget.mass += mass,
                None => budget.unknown_mass += 1,
            }
            match placed.part.price.typical() {
                Some(price) if placed.part.kind != Kind::Shape => budget.price += price,
                _ if placed.part.kind == Kind::Shape => {}
                _ => budget.unknown_price += 1,
            }
        }
        let battery = self.parts.iter().find(|placed| {
            placed.part.kind == Kind::Battery && !self.powered_by(&placed.key).is_empty()
        });
        if let Some(battery) = battery {
            let (typical, _) = self.load(&battery.key, 0);
            budget.battery = Some(battery.key.clone());
            budget.current = typical;
            if let Some(capacity) = value(&battery.part, "capacity")
                && typical > 0.0
            {
                budget.hours = Some(capacity / 1000.0 / typical);
            }
        }
        budget
    }

    /// The parts to buy: one line per part of the library, with how many,
    /// in the order of robot.yaml; the basic shapes last, made, not bought.
    pub fn shopping_list(&self) -> Vec<Line> {
        let mut lines: Vec<Line> = Vec::new();
        let mut shapes: Vec<Line> = Vec::new();
        for placed in &self.parts {
            let part = &placed.part;
            // Shapes of the same sizes and material are the same piece.
            let (list, id) = if part.kind == Kind::Shape {
                (&mut shapes, part.id.clone())
            } else {
                (&mut lines, part.id.clone())
            };
            match list
                .iter_mut()
                .find(|line| line.part == id && line.name == part.name)
            {
                Some(line) => {
                    line.quantity += 1;
                    line.keys.push(placed.key.clone());
                }
                None => list.push(Line {
                    part: id,
                    name: part.name.clone(),
                    quantity: 1,
                    price: (part.kind != Kind::Shape)
                        .then(|| part.price.typical())
                        .flatten(),
                    estimated: part.price.estimated,
                    keys: vec![placed.key.clone()],
                }),
            }
        }
        lines.extend(shapes);
        lines
    }
}

/// How a part connects to a board, by kind of port: ("USB", "usb").
fn interface_kinds(part: &Part) -> Vec<(&'static str, &'static str)> {
    let interface = &part.interface;
    let mut kinds = Vec::new();
    if interface.usb > 0 {
        kinds.push(("USB", "usb"));
    }
    if !interface.i2c.is_empty() {
        kinds.push(("I²C", "i2c"));
    }
    if interface.uart > 0 {
        kinds.push(("UART", "uart"));
    }
    if interface.gpio + interface.pwm + interface.analog > 0 {
        kinds.push(("its pins", "gpio"));
    }
    if interface.csi > 0 {
        kinds.push(("its camera cable", "csi"));
    }
    kinds
}

/// Gives each part on the I²C bus of `board` an address of its own, the
/// first of its addresses it can; warns where two would share one.
fn check_addresses(board: &str, on_bus: &[&&Connected], warnings: &mut Vec<Warning>) {
    let mut taken: Vec<(u16, &str)> = Vec::new();
    for part in on_bus {
        let addresses = &part.part.interface.i2c;
        let Some(&default) = addresses.first() else {
            continue;
        };
        if let Some(&free) = addresses
            .iter()
            .find(|address| !taken.iter().any(|(used, _)| used == *address))
        {
            if free != default {
                let other = taken
                    .iter()
                    .find(|(used, _)| *used == default)
                    .map_or("", |(_, key)| key);
                warnings.push(Warning {
                    code: "KD1257",
                    parts: vec![part.key.to_owned(), other.to_owned()],
                    message: format!(
                        "`{}` and `{other}` are both at 0x{default:02x} on the I²C bus of \
                         `{board}`, as they come",
                        part.key
                    ),
                    fix: format!(
                        "set `{}` to 0x{free:02x} (an address pin or a setting of the {})",
                        part.key, part.part.name
                    ),
                });
            }
            taken.push((free, part.key));
        } else {
            let other = taken
                .iter()
                .find(|(used, _)| *used == default)
                .map_or("", |(_, key)| key);
            warnings.push(Warning {
                code: "KD1257",
                parts: vec![part.key.to_owned(), other.to_owned()],
                message: format!(
                    "`{}` cannot have an I²C address of its own on the bus of `{board}`: \
                     its addresses are taken",
                    part.key
                ),
                fix: "connect it to another board's I²C bus, or add an I²C multiplexer \
                      (TCA9548A)"
                    .to_owned(),
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Entry, Library};

    /// The car of the mobile-robot template, as a real one would be wired.
    const CAR: &str = "
base:        { part: chassis-2wd-acrylic }
motor_left:  { part: jga25-370-encoder, at: motor_left, power: driver }
motor_right: { part: jga25-370-encoder, at: motor_right, power: driver }
wheel_left:  { part: wheel-65mm, on: motor_left }
wheel_right: { part: wheel-65mm, on: motor_right }
caster:      { part: ball-caster, at: caster }
lidar:       { part: rplidar-a1, at: [0.055, 0, 0], port: pi.usb }
pi:          { part: raspberry-pi-4b, at: [-0.05, 0.035, 0], power: regulator }
driver:      { part: l298n, at: [-0.06, -0.045, 0], power: battery, port: pi.gpio }
battery:     { part: holder-2x18650, at: [-0.035, 0, -0.003], turn: [180, 0, 0] }
regulator:   { part: lm2596, at: [0.0, -0.055, -0.003], turn: [180, 0, 0], power: battery, voltage: 5.1 }
";

    fn build(yaml: &str) -> Assembly {
        let entries: IndexMap<String, Entry> = serde_saphyr::from_str(yaml).unwrap();
        Assembly::build(&entries, Library::builtin()).unwrap()
    }

    fn codes(robot: &Assembly) -> Vec<&'static str> {
        robot.checks().iter().map(|warning| warning.code).collect()
    }

    #[test]
    fn a_car_wired_as_it_should_has_no_warning() {
        let robot = build(CAR);
        assert_eq!(robot.checks(), Vec::new(), "{:#?}", robot.checks());
        let budget = robot.budget();
        assert!((0.5..1.0).contains(&budget.mass), "{budget:?}");
        assert_eq!(budget.unknown_mass, 0);
        assert!(budget.price > 150.0, "{budget:?}");
        assert_eq!(budget.battery.as_deref(), Some("battery"));
        // Motors at a quarter of their stall current, the Pi and the
        // lidar through the regulator: about 1.7 A, 1.5 h.
        let hours = budget.hours.unwrap();
        assert!((1.0..2.0).contains(&hours), "{budget:?}");
        assert!(
            budget.text().contains("`battery` lasts about 1."),
            "{}",
            budget.text()
        );
    }

    #[test]
    fn voltages_too_high_or_too_low_are_warnings() {
        // The Pi straight on the battery, motors made for 3 V.
        let robot = build(&CAR.replace("power: regulator }", "power: battery }"));
        let warnings = robot.checks();
        assert_eq!(codes(&robot), ["KD1250"]);
        assert_eq!(warnings[0].parts, ["pi", "battery"]);
        assert!(
            warnings[0]
                .message
                .contains("`pi` (Raspberry Pi 4 Model B) gets 7.2 V from the battery `battery`"),
            "{}",
            warnings[0]
        );
        assert!(warnings[0].fix.contains("regulator"), "{}", warnings[0]);

        let robot = build(&CAR.replace("voltage: 5.1", "voltage: 4"));
        assert_eq!(codes(&robot), ["KD1251"]);
        // An adjustable regulator not set.
        let robot = build(&CAR.replace(", voltage: 5.1", ""));
        assert_eq!(codes(&robot), ["KD1253"]);
    }

    #[test]
    fn motors_need_a_driver_and_parts_need_power() {
        let robot = build(&CAR.replace(
            "motor_left:  { part: jga25-370-encoder, at: motor_left, power: driver }",
            "motor_left:  { part: jga25-370-encoder, at: motor_left, power: battery }",
        ));
        // 7.2 V on 6 V motors: they run hot, not yet too hot.
        assert_eq!(codes(&robot), ["KD1262"]);
        let robot = build(&CAR.replace(
            "motor_left:  { part: jga25-370-encoder, at: motor_left, power: driver }",
            "motor_left:  { part: jga25-370-encoder, at: motor_left }",
        ));
        assert_eq!(codes(&robot), ["KD1252"]);
        assert!(robot.checks()[0].fix.contains("motor driver"));
    }

    #[test]
    fn currents_and_outputs_are_counted() {
        // A third motor on the driver; the second Pi is too much for the
        // regulator.
        let yaml = format!(
            "{CAR}motor_3: {{ part: jga25-370-encoder, power: driver }}\n\
             pi_2: {{ part: raspberry-pi-4b, at: [0.0, -0.03, 0], power: regulator }}\n"
        );
        let robot = build(&yaml);
        let warnings = robot.checks();
        assert_eq!(codes(&robot), ["KD1255", "KD1254"], "{warnings:#?}");
        assert!(
            warnings[0].message.starts_with("3 motors are on `driver`"),
            "{}",
            warnings[0]
        );
        assert!(
            warnings[1]
                .message
                .contains("may draw 6.0 A together; it gives up to 3 A"),
            "{}",
            warnings[1]
        );
        // A motor that draws more than the driver gives.
        let robot = build(
            &CAR.replace("jga25-370-encoder", "tt-motor-1-48")
                .replace("l298n", "tb6612fng"),
        );
        assert!(codes(&robot).iter().all(|code| *code != "KD1250"));
    }

    #[test]
    fn ports_addresses_and_signal_levels_are_checked() {
        let yaml = format!(
            "{CAR}imu:   {{ part: mpu-6050, port: pi.i2c }}\n\
             imu_2: {{ part: mpu-6050, port: pi.i2c }}\n\
             imu_3: {{ part: mpu-6050, port: pi.i2c }}\n\
             sonar: {{ part: hc-sr04, port: pi.gpio }}\n\
             camera: {{ part: pi-camera-3, port: pi.usb }}\n\
             lidar_2: {{ part: rplidar-a1, port: arduino.usb }}\n"
        );
        let robot = build(&yaml);
        let warnings = robot.checks();
        let found: Vec<(&str, &str)> = warnings
            .iter()
            .map(|warning| (warning.code, warning.parts[0].as_str()))
            .collect();
        assert_eq!(
            found,
            [
                ("KD1256", "camera"),
                ("KD1256", "lidar_2"),
                ("KD1257", "imu_2"),
                ("KD1257", "imu_3"),
                ("KD1258", "sonar"),
            ],
            "{warnings:#?}"
        );
        assert!(
            warnings[0].message.contains("does not connect by USB"),
            "{}",
            warnings[0]
        );
        assert!(warnings[0].fix.contains("`pi.csi`"), "{}", warnings[0]);
        assert!(
            warnings[2].fix.contains("set `imu_2` to 0x69"),
            "{}",
            warnings[2]
        );
        assert!(warnings[3].fix.contains("multiplexer"), "{}", warnings[3]);
        assert!(
            warnings[4]
                .message
                .contains("its 5 V signals can damage the pins of `pi`"),
            "{}",
            warnings[4]
        );
        // A part that talks, not connected.
        let robot = build(&CAR.replace(", port: pi.usb", ""));
        assert_eq!(codes(&robot), ["KD1259"]);
        assert!(robot.checks()[0].fix.contains("`port: pi.usb`"));
    }

    #[test]
    fn servos_on_a_servo_driver_are_driven_by_it() {
        // The PCA9685 drives the servo (no `port:` for it) and powers it
        // from its terminal: its chip takes 3.3 to 5 V from the Pi, the
        // AA cells' 6 V go to the servo.
        let robot = build(
            "plate: { shape: box, size: [0.2, 0.15, 0.004] }\n\
             pan: { part: sg90, power: servos }\n\
             servos: { part: pca9685, at: [-0.06, 0, 0], power: cells, port: pi.i2c }\n\
             cells: { part: holder-4xaa, at: [0, 0.05, 0] }\n\
             pi: { part: raspberry-pi-4b, at: [0, -0.05, 0], power: regulator }\n\
             regulator: { part: lm2596, at: [0.06, 0.05, 0], power: battery, voltage: 5.1 }\n\
             battery: { part: holder-2x18650, at: [-0.06, 0.05, -0.002], turn: [180, 0, 0] }\n",
        );
        assert_eq!(codes(&robot), Vec::<&str>::new(), "{:#?}", robot.checks());
        // 7.2 V on the servos' terminal: too much for SG90s.
        let robot = build(
            "plate: { shape: box, size: [0.2, 0.15, 0.004] }\n\
             pan: { part: sg90, power: servos }\n\
             servos: { part: pca9685, at: [-0.06, 0, 0], power: battery, port: pi.i2c }\n\
             pi: { part: raspberry-pi-4b, at: [0, -0.05, 0], power: regulator }\n\
             regulator: { part: lm2596, at: [0.06, 0.05, 0], power: battery, voltage: 5.1 }\n\
             battery: { part: holder-2x18650, at: [-0.06, 0.05, -0.002], turn: [180, 0, 0] }\n",
        );
        assert_eq!(codes(&robot), ["KD1250"]);
        assert!(
            robot.checks()[0]
                .message
                .starts_with("`pan` (SG90 micro servo) gets 7.2 V")
        );
    }

    #[test]
    fn a_servo_holds_what_it_carries_or_says_so() {
        let arm = |servo: &str, length: f64| {
            format!(
                "base: {{ shape: cylinder, radius: 0.05, height: 0.02 }}\n\
                 shoulder: {{ part: {servo}, at: [0, 0, 0], turn: [90, 0, 0], power: battery }}\n\
                 arm: {{ shape: box, size: [{length}, 0.02, 0.005], on: shoulder, at: [{}, 0, 0] }}\n\
                 battery: {{ part: holder-4xaa, at: [0.03, 0, 0] }}\n",
                length / 2.0
            )
        };
        // A short PLA arm: an SG90 holds it.
        // (The arm has no computer: only its servo is looked at here.)
        let servo = |robot: &Assembly| -> Vec<Warning> {
            robot
                .checks()
                .into_iter()
                .filter(|warning| warning.code == "KD1260")
                .collect()
        };
        let robot = build(&arm("sg90", 0.1));
        assert_eq!(servo(&robot), Vec::new());
        let (torque, mass, reach) = robot.servo_load("shoulder").unwrap();
        assert!((mass - 0.1 * 0.02 * 0.005 * 1240.0).abs() < 1e-6, "{mass}");
        assert!((reach - 0.05).abs() < 0.01, "{reach}");
        assert!((torque - G * mass * reach).abs() < 1e-3, "{torque}");
        // Four times as long and a battery on its end: too heavy.
        let robot = build(&format!(
            "{}weight: {{ part: holder-2x18650, on: arm, at: [0.2, 0, 0] }}\n",
            arm("sg90", 0.4)
        ));
        let warnings = servo(&robot);
        assert_eq!(warnings.len(), 1, "{warnings:#?}");
        assert!(
            warnings[0].message.contains("it cannot hold it"),
            "{}",
            warnings[0]
        );
        // A servo whose axis is upright holds nothing up.
        let robot = build(&arm("sg90", 0.4).replace("turn: [90, 0, 0], ", ""));
        assert_eq!(
            robot.servo_load("shoulder").map(|load| load.0 < 1e-9),
            Some(true)
        );
    }

    #[test]
    fn a_battery_that_does_not_last_is_a_warning() {
        let yaml = "
base:   { part: chassis-2wd-acrylic }
servos: { part: pca9685, power: aa }
s1: { part: mg996r, power: servos, at: [0.05, 0, 0] }
s2: { part: mg996r, power: servos, at: [-0.05, 0, 0] }
s3: { part: mg996r, power: servos, at: [0, 0.05, 0] }
s4: { part: mg996r, power: servos, at: [0, -0.05, 0] }
aa: { part: holder-4xaa, at: [0, 0, 0] }
";
        let robot = build(yaml);
        let found = codes(&robot);
        assert!(found.contains(&"KD1254"), "{found:?}");
        assert!(found.contains(&"KD1261") || robot.budget().hours.unwrap() >= SHORT_LIFE);
    }

    #[test]
    fn the_shopping_list_counts_each_part() {
        let robot = build(&format!(
            "{CAR}plate: {{ shape: box, size: [0.1, 0.05, 0.003], material: acrylic, at: [0, 0, 0.05] }}\n\
             bar: {{ shape: box, size: [0.1, 0.01, 0.003], material: acrylic, on: plate }}\n\
             twin: {{ shape: box, size: [0.1, 0.01, 0.003], material: acrylic, on: plate, at: [0, 0.02, 0] }}\n"
        ));
        let lines = robot.shopping_list();
        let motors = lines
            .iter()
            .find(|line| line.part == "jga25-370-encoder")
            .unwrap();
        assert_eq!(motors.quantity, 2);
        assert_eq!(motors.keys, ["motor_left", "motor_right"]);
        // Shapes of the same sizes and material are counted together.
        let shapes: Vec<(&str, &str, usize)> = lines
            .iter()
            .filter(|line| line.price.is_none())
            .map(|line| (line.part.as_str(), line.name.as_str(), line.quantity))
            .collect();
        assert_eq!(
            shapes,
            [
                ("box", "box 100 × 50 × 3 mm, acrylic", 1),
                ("box", "box 100 × 10 × 3 mm, acrylic", 2)
            ]
        );
        let text = csv(&lines);
        assert!(text.starts_with("part,name,quantity,price_each_eur,total_eur,parts\n"));
        assert!(text.contains("\njga25-370-encoder,"), "{text}");
        let total: f64 = lines
            .iter()
            .filter_map(|line| Some(line.price? * line.quantity as f64))
            .sum();
        assert!(text.ends_with(&format!("total,,,,{total:.2},\n")), "{text}");
        assert!((total - robot.budget().price).abs() < 1e-9);
    }
}

//! A robot made of parts: the `parts:` section of robot.yaml, turned into
//! what the simulator and the window need.
//!
//! ```yaml
//! parts:
//!   chassis: { part: chassis-2wd-acrylic }
//!   base:    { drive: differential, motors: jga25-370-encoder, wheels: wheel-65mm, driver: driver }
//!   driver:  { part: l298n, at: [-0.06, 0, 0], power: battery }
//!   battery: { part: holder-2x18650, at: [-0.02, 0.04, 0] }
//!   caster:  { part: ball-caster, at: caster }
//!   lidar:   { part: rplidar-a1, at: [0.04, 0, 0.05], topics: { scan: front/scan } }
//! ```
//!
//! - Every robot starts with one chassis. `at` is in meters from the middle
//!   of its top (its `top` mount), x forward, y to the left, z up; or the
//!   name of one of its mounts (`at: caster`). `yaw` turns a part, in
//!   degrees.
//! - A drive is not a part: it puts one motor on each `motor_…` mount of
//!   the chassis, with a wheel on it. Its top speed comes from the motors
//!   under the voltage they really get: the battery of the driver (`power:`)
//!   less what the driver loses, at the no-load speed (a real robot,
//!   loaded, goes a little slower).
//! - The robot's frame, used by the simulator: the origin on the floor,
//!   under the middle of the drive's wheels (the point it turns around).
//! - A lidar's `accuracy` is taken as the standard deviation of its noise.

use std::f64::consts::{PI, TAU};

use indexmap::IndexMap;
use kodora_core::names::{check_node_name, did_you_mean, normalize_topic};
use kodora_sim::geometry::{Point, convex_hull};
use kodora_sim::{
    Block3, Encoders, Footprint, LidarConfig, LidarMount, RobotConfig, RobotLook, RobotTopics,
    ScanTopic, Shape3, SimConfig,
};
use serde::Deserialize;

use crate::{Axis, Block, Kind, Library, Part, PartError, Spec};

/// The only kind of drive for now: two sides of wheels, each turned by its
/// own motors (a "differential drive").
pub const DIFFERENTIAL: &str = "differential";

/// The color of the spacers drawn between a caster and the chassis.
const SPACER: [u8; 3] = [170, 170, 175];

/// One entry of `parts:`: a part, or a drive.
#[derive(Debug, Clone, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Entry {
    /// The part, by its id (`kd parts` lists them).
    pub part: Option<String>,
    /// A drive instead of a part: `differential`.
    pub drive: Option<String>,
    /// For a drive: the id of its motors.
    pub motors: Option<String>,
    /// For a drive: the id of its wheels.
    pub wheels: Option<String>,
    /// For a drive: the key of its motor driver in `parts:`.
    pub driver: Option<String>,
    /// Where the part is: `[x, y]` or `[x, y, z]` in meters from the middle
    /// of the top of the chassis, or the name of a mount of the chassis.
    pub at: Option<At>,
    /// How much the part is turned around the vertical, in degrees.
    #[serde(default)]
    pub yaw: f64,
    /// The key of the battery or regulator that powers it.
    pub power: Option<String>,
    /// The output voltage an adjustable regulator is set to (V).
    pub voltage: Option<f64>,
    /// The port of a board it is connected to: `pi.usb`.
    pub port: Option<String>,
    /// Renamed topics, as for nodes: `{ scan: front/scan }`.
    #[serde(default)]
    pub topics: IndexMap<String, String>,
}

/// Where a part is: a point, or a mount of the chassis.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(untagged)]
pub enum At {
    Point(Vec<f64>),
    Mount(String),
}

/// A place and a heading in the robot's frame (meters, radians).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Pose3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub yaw: f64,
}

impl Pose3 {
    /// The point `[x, y, z]` of the part, in the robot's frame.
    pub fn apply(&self, [x, y, z]: [f64; 3]) -> [f64; 3] {
        let (sin, cos) = self.yaw.sin_cos();
        [
            self.x + x * cos - y * sin,
            self.y + x * sin + y * cos,
            self.z + z,
        ]
    }
}

/// A part where it is on the robot.
#[derive(Debug, Clone, PartialEq)]
pub struct Placed {
    /// Its key in `parts:`; the motors and wheels of a drive are
    /// `base.motor_left`, `base.wheel_left`...
    pub key: String,
    pub part: Part,
    /// Where its origin is, in the robot's frame.
    pub pose: Pose3,
}

/// The drive of the robot, and how fast it goes.
#[derive(Debug, Clone, PartialEq)]
pub struct Drive {
    /// Its key in `parts:`: the name of its node.
    pub key: String,
    pub motors: Part,
    pub wheels: Part,
    /// Distance between the left and right wheels (m).
    pub track: f64,
    pub wheel_diameter: f64,
    /// The voltage the motors get (V), and how it was found, in words.
    pub voltage: f64,
    pub voltage_why: String,
    /// The motors' speed under that voltage, without load (rpm).
    pub rpm: f64,
    /// Fastest speed (m/s) and turn (rad/s).
    pub max_speed: f64,
    pub max_turn: f64,
    /// How far a wheel goes for one count of the encoders (m); `None`:
    /// the motors have no encoders, so the robot has no odometry.
    pub encoder_step: Option<f64>,
    topics: IndexMap<String, String>,
}

/// A lidar of the robot.
#[derive(Debug, Clone, PartialEq)]
pub struct Lidar {
    /// Its key in `parts:`: the name of its node.
    pub key: String,
    pub part: Part,
    /// Where it is in the robot's frame, and where its angle 0 points.
    pub at: Point,
    pub yaw: f64,
    /// The height of the plane it scans (m): the middle of its highest
    /// block, its turning head.
    pub height: f64,
    pub config: LidarConfig,
    topics: IndexMap<String, String>,
}

/// A part that is a node of the graph: what it publishes and listens to.
#[derive(Debug, Clone, PartialEq)]
pub struct PartNode {
    /// Its key in `parts:`.
    pub name: String,
    /// What it is, shown on its card: `part: rplidar-a1`.
    pub program: String,
    /// Topic (`/scan`) and message type of each publisher.
    pub publishers: Vec<(String, String)>,
    pub subscribers: Vec<(String, String)>,
}

/// A robot made of parts.
#[derive(Debug, Clone, PartialEq)]
pub struct Assembly {
    /// Every part where it is, the motors and wheels of the drive
    /// included, in the order of robot.yaml.
    pub parts: Vec<Placed>,
    pub drive: Option<Drive>,
    pub lidars: Vec<Lidar>,
    /// The outline of the robot seen from above (counter-clockwise).
    pub footprint: Vec<Point>,
    /// The parts that are nodes, in the order of robot.yaml.
    pub nodes: Vec<PartNode>,
    /// The `parts:` section it was built from.
    pub entries: IndexMap<String, Entry>,
    /// Where the bottom of the chassis is (z in the robot's frame), for the
    /// spacers drawn above casters.
    chassis_bottom: f64,
    /// Where `at: [0, 0, 0]` is, in the robot's frame.
    top: [f64; 3],
}

impl Assembly {
    /// Builds the robot of `entries` (the `parts:` section of robot.yaml)
    /// from the parts of `library`.
    pub fn build(entries: &IndexMap<String, Entry>, library: &Library) -> Result<Self, PartError> {
        let keys: Vec<&str> = entries.keys().map(String::as_str).collect();
        // The part of each entry (`None` for a drive), checked.
        let mut parts: IndexMap<&str, Option<&Part>> = IndexMap::new();
        for (key, entry) in entries {
            check_node_name(key).map_err(|err| {
                PartError::new("KD1204", format!("in robot.yaml, `parts:`: {err}"))
                    .with_fix("a part's name is in snake_case, like `front_lidar`")
            })?;
            parts.insert(key, check_entry(key, entry, library)?);
        }
        for (key, entry) in entries {
            if let Some(power) = &entry.power {
                let source = reference(key, "power", power, &keys, &parts)?;
                if !matches!(source.kind, Kind::Battery | Kind::Regulator) {
                    return Err(wrong_kind(
                        key,
                        "power",
                        power,
                        source,
                        "a battery or a regulator",
                    ));
                }
            }
        }

        let chassis: Vec<(&str, &Part)> = parts
            .iter()
            .filter_map(|(key, part)| {
                part.filter(|part| part.kind == Kind::Chassis)
                    .map(|part| (*key, part))
            })
            .collect();
        let (chassis_key, chassis) = match chassis.as_slice() {
            [one] => *one,
            [] => {
                return Err(
                    PartError::new("KD1206", "the robot in `parts:` has no chassis").with_fix(
                        "every robot made of parts starts with a chassis, for example \
                         `chassis: { part: chassis-2wd-acrylic }` (`kd parts --search chassis`)",
                    ),
                );
            }
            more => {
                let names: Vec<String> = more.iter().map(|(key, _)| format!("`{key}`")).collect();
                return Err(PartError::new(
                    "KD1206",
                    format!(
                        "the robot in `parts:` has {} chassis: {}",
                        more.len(),
                        names.join(", ")
                    ),
                )
                .with_fix("keep one: the other parts are placed on it"));
            }
        };
        let top = chassis.mounts.get("top").copied().unwrap_or_default();

        // The drive first: its wheels set where the floor is.
        let drives: Vec<&str> = entries
            .iter()
            .filter(|(_, entry)| entry.drive.is_some())
            .map(|(key, _)| key.as_str())
            .collect();
        if drives.len() > 1 {
            return Err(PartError::new(
                "KD1206",
                format!(
                    "the robot in `parts:` has {} drives: `{}`",
                    drives.len(),
                    drives.join("`, `")
                ),
            )
            .with_fix("keep one: it puts motors on every motor mount of the chassis"));
        }
        let mut drive = None;
        let mut drive_parts: Vec<Placed> = Vec::new();
        let mut origin = [0.0, 0.0, 0.0];
        if let Some(key) = drives.first() {
            let (built, placed, center) = build_drive(
                key,
                &entries[*key],
                chassis,
                entries,
                &keys,
                &parts,
                library,
            )?;
            drive = Some(built);
            drive_parts = placed;
            origin = center;
        }

        // Every part in the chassis's frame, then in the robot's.
        let mut placed: Vec<Placed> = Vec::new();
        for (key, entry) in entries {
            if entry.drive.is_some() {
                placed.append(&mut drive_parts);
                continue;
            }
            let Some(Some(part)) = parts.get(key.as_str()) else {
                continue;
            };
            let pose = if *key == chassis_key {
                Pose3::default()
            } else {
                place(key, entry, chassis, top)?
            };
            placed.push(Placed {
                key: key.clone(),
                part: (*part).clone(),
                pose,
            });
        }
        if drive.is_none() {
            // Without wheels, the robot stands on its lowest point.
            let lowest = placed
                .iter()
                .flat_map(|placed| {
                    placed
                        .part
                        .shape
                        .iter()
                        .map(move |block| block_bottom(placed, block))
                })
                .fold(f64::INFINITY, f64::min);
            origin = [0.0, 0.0, if lowest.is_finite() { lowest } else { 0.0 }];
        }
        for placed in &mut placed {
            placed.pose.x -= origin[0];
            placed.pose.y -= origin[1];
            placed.pose.z -= origin[2];
            // Casters stand on the floor.
            if placed.part.kind == Kind::Caster {
                placed.pose.z = 0.0;
            }
        }

        let lidars = placed
            .iter()
            .filter(|placed| placed.part.kind == Kind::Lidar)
            .map(|placed| {
                let topics = topics(&placed.key, &entries[placed.key.as_str()].topics, &["scan"])?;
                let height = placed
                    .part
                    .shape
                    .iter()
                    .max_by(|a, b| block_top(placed, a).total_cmp(&block_top(placed, b)))
                    .map_or(placed.pose.z, |block| block_place(placed, block).0[2]);
                Ok(Lidar {
                    key: placed.key.clone(),
                    part: placed.part.clone(),
                    at: Point::new(placed.pose.x, placed.pose.y),
                    yaw: placed.pose.yaw,
                    height,
                    config: lidar_config(&placed.part),
                    topics,
                })
            })
            .collect::<Result<Vec<_>, PartError>>()?;

        let mut outline = Vec::new();
        for placed in &placed {
            for block in &placed.part.shape {
                outline.extend(block_outline(placed, block));
            }
        }
        let mut assembly = Self {
            footprint: convex_hull(&outline),
            parts: placed,
            drive,
            lidars,
            nodes: Vec::new(),
            entries: entries.clone(),
            chassis_bottom: -origin[2],
            top: [top[0] - origin[0], top[1] - origin[1], top[2] - origin[2]],
        };
        assembly.nodes = keys.iter().filter_map(|key| assembly.node(key)).collect();
        Ok(assembly)
    }

    /// Where `at: [0, 0, 0]` is in the robot's frame: the middle of the
    /// top of the chassis, where parts are placed from.
    pub fn top(&self) -> [f64; 3] {
        self.top
    }

    /// The chassis, where it is.
    pub fn chassis(&self) -> Option<&Placed> {
        self.parts
            .iter()
            .find(|placed| placed.part.kind == Kind::Chassis)
    }

    /// The outline of the part `key` seen from above, in the robot's
    /// frame: the convex hull of its blocks (empty for an unknown key).
    pub fn outline(&self, key: &str) -> Vec<Point> {
        let points: Vec<Point> = self
            .parts
            .iter()
            .filter(|placed| placed.key == key)
            .flat_map(|placed| {
                placed
                    .part
                    .shape
                    .iter()
                    .flat_map(move |block| block_outline(placed, block))
            })
            .collect();
        convex_hull(&points)
    }

    /// The node of the part `key`, if it is one.
    fn node(&self, key: &str) -> Option<PartNode> {
        if let Some(lidar) = self.lidars.iter().find(|lidar| lidar.key == key) {
            return Some(PartNode {
                name: key.to_owned(),
                program: format!("part: {}", lidar.part.id),
                publishers: vec![(lidar.topic("scan"), "LaserScan".to_owned())],
                subscribers: Vec::new(),
            });
        }
        let drive = self.drive.as_ref().filter(|drive| drive.key == key)?;
        let mut publishers = Vec::new();
        if drive.encoder_step.is_some() {
            publishers.push((drive.topic("odom"), "Odometry".to_owned()));
        }
        Some(PartNode {
            name: key.to_owned(),
            program: format!("drive: {} + {}", drive.motors.id, drive.wheels.id),
            publishers,
            subscribers: vec![(drive.topic("cmd_vel"), "Twist".to_owned())],
        })
    }

    /// The settings of the simulator for this robot.
    pub fn sim_config(&self, noise: bool) -> SimConfig {
        let robot = match &self.drive {
            Some(drive) => RobotConfig {
                footprint: Footprint::Polygon {
                    corners: self.footprint.clone(),
                },
                wheel_separation: drive.track,
                max_speed: drive.max_speed,
                max_turn: drive.max_turn,
                encoders: drive.encoder_step.map(|step| Encoders { step }),
            },
            // Without motors, the robot does not move.
            None => RobotConfig {
                footprint: Footprint::Polygon {
                    corners: self.footprint.clone(),
                },
                wheel_separation: 1.0,
                max_speed: 0.0,
                max_turn: 0.0,
                encoders: None,
            },
        };
        SimConfig {
            robot,
            lidars: self
                .lidars
                .iter()
                .map(|lidar| LidarMount {
                    config: lidar.config.clone(),
                    at: lidar.at,
                    yaw: lidar.yaw,
                })
                .collect(),
            noise,
            seed: None,
        }
    }

    /// The topics the window follows.
    pub fn topics(&self) -> RobotTopics {
        RobotTopics {
            scans: self
                .lidars
                .iter()
                .map(|lidar| ScanTopic {
                    topic: lidar.topic("scan"),
                    at: lidar.at,
                    yaw: lidar.yaw,
                    height: lidar.height,
                })
                .collect(),
            odom: self
                .drive
                .as_ref()
                .filter(|drive| drive.encoder_step.is_some())
                .map(|drive| drive.topic("odom")),
        }
    }

    /// The blocks of every part, for the window, and spacers where a caster
    /// does not reach the chassis.
    pub fn look(&self) -> RobotLook {
        let mut blocks = Vec::new();
        for placed in &self.parts {
            let name = format!("{} ({})", placed.key, placed.part.name);
            for block in &placed.part.shape {
                blocks.push(block3(placed, block, &name));
            }
            if placed.part.kind == Kind::Caster {
                let top = placed
                    .part
                    .shape
                    .iter()
                    .map(|block| block_top(placed, block))
                    .fold(0.0, f64::max);
                let gap = self.chassis_bottom - top;
                if gap > 0.002 {
                    blocks.push(Block3 {
                        name: format!("{}: spacers of {:.0} mm", placed.key, gap * 1000.0),
                        shape: Shape3::Cylinder {
                            center: [placed.pose.x, placed.pose.y, top + gap / 2.0],
                            radius: 0.003,
                            length: gap,
                            axis: [0.0, 0.0, 1.0],
                        },
                        color: SPACER,
                    });
                }
            }
        }
        RobotLook {
            footprint: self.footprint.clone(),
            blocks,
        }
    }
}

impl Drive {
    /// The topic the drive uses for `name` (`cmd_vel`, `odom`), renamed
    /// by robot.yaml.
    pub fn topic(&self, name: &str) -> String {
        renamed(&self.topics, name)
    }

    /// How its top speed is found, in one sentence.
    pub fn explain(&self) -> String {
        format!(
            "{}: {:.0} rpm × π × {:.3} m = {:.2} m/s",
            self.voltage_why, self.rpm, self.wheel_diameter, self.max_speed
        )
    }
}

impl Lidar {
    /// The topic the lidar publishes on, renamed by robot.yaml.
    pub fn topic(&self, name: &str) -> String {
        renamed(&self.topics, name)
    }
}

/// `/name`, or what robot.yaml renames it to.
fn renamed(topics: &IndexMap<String, String>, name: &str) -> String {
    let standard = format!("/{name}");
    topics.get(&standard).cloned().unwrap_or(standard)
}

/// Checks the entry `key` alone; returns its part (`None` for a drive).
fn check_entry<'a>(
    key: &str,
    entry: &Entry,
    library: &'a Library,
) -> Result<Option<&'a Part>, PartError> {
    let invalid = |message: String, fix: &str| {
        PartError::new(
            "KD1204",
            format!("in robot.yaml, `parts: {key}`: {message}"),
        )
        .with_fix(fix.to_owned())
    };
    if let Some(At::Point(numbers)) = &entry.at
        && !(2..=3).contains(&numbers.len())
    {
        return Err(invalid(
            format!("`at:` has {} numbers", numbers.len()),
            "write `at: [x, y]` or `at: [x, y, z]`, in meters from the middle of the top of the chassis",
        ));
    }
    match (&entry.part, &entry.drive) {
        (Some(_), Some(_)) => Err(invalid(
            "it has both `part:` and `drive:`".to_owned(),
            "keep one: `part:` is a part of the library, `drive:` puts motors and wheels on the chassis",
        )),
        (None, None) => Err(invalid(
            "it says neither which part it is (`part:`) nor which drive (`drive:`)".to_owned(),
            "add `part:` and the id of a part (`kd parts` lists them)",
        )),
        (Some(id), None) => {
            let part = library.find(id).map_err(|err| in_entry(key, err))?;
            for field in [&entry.motors, &entry.wheels, &entry.driver] {
                if field.is_some() {
                    return Err(invalid(
                        "`motors:`, `wheels:` and `driver:` are for a drive".to_owned(),
                        "remove them, or make this entry a drive: `drive: differential`",
                    ));
                }
            }
            Ok(Some(part))
        }
        (None, Some(drive)) => {
            if drive != DIFFERENTIAL {
                return Err(invalid(
                    format!("there is no `{drive}` drive"),
                    "write `drive: differential` (two sides of wheels, each with its motors)",
                ));
            }
            if entry.motors.is_none() || entry.wheels.is_none() {
                return Err(invalid(
                    "a drive needs `motors:` and `wheels:`".to_owned(),
                    "for example `motors: jga25-370-encoder, wheels: wheel-65mm` \
                     (`kd parts --search motor`)",
                ));
            }
            if entry.at.is_some() {
                return Err(invalid(
                    "a drive has no `at:`".to_owned(),
                    "its motors go on the motor mounts of the chassis: remove `at:`",
                ));
            }
            Ok(None)
        }
    }
}

/// The error `err` about the entry `key`.
fn in_entry(key: &str, err: PartError) -> PartError {
    PartError {
        message: format!("in robot.yaml, `parts: {key}`: {}", err.message),
        ..err
    }
}

/// The part of the entry `name`, named by the field `field` of the entry
/// `key`.
fn reference<'a>(
    key: &str,
    field: &str,
    name: &str,
    keys: &[&str],
    parts: &IndexMap<&str, Option<&'a Part>>,
) -> Result<&'a Part, PartError> {
    match parts.get(name) {
        Some(Some(part)) => Ok(part),
        Some(None) => Err(PartError::new(
            "KD1205",
            format!("in robot.yaml, `parts: {key}`: `{field}: {name}` names the drive"),
        )
        .with_fix(format!("`{field}:` names a part of `parts:`"))),
        None => {
            let fix = match did_you_mean(name, keys.iter().copied()) {
                Some(close) => format!("did you mean `{close}`?"),
                None => format!("`{field}:` names a part of `parts:`: {}", keys.join(", ")),
            };
            Err(PartError::new(
                "KD1207",
                format!(
                    "in robot.yaml, `parts: {key}`: there is no part `{name}` (`{field}: {name}`)"
                ),
            )
            .with_fix(fix))
        }
    }
}

fn wrong_kind(key: &str, field: &str, name: &str, part: &Part, expected: &str) -> PartError {
    PartError::new(
        "KD1205",
        format!(
            "in robot.yaml, `parts: {key}`: `{field}: {name}` is a {} ({}), not {expected}",
            part.kind.label(),
            part.id
        ),
    )
    .with_fix(format!(
        "`kd parts --search {}` lists them",
        field.trim_end_matches('s')
    ))
}

/// The drive `key`: its speed, its motors and wheels where they are, and
/// the point it turns around on the floor (in the chassis's frame).
#[allow(clippy::too_many_arguments)]
fn build_drive(
    key: &str,
    entry: &Entry,
    chassis: &Part,
    entries: &IndexMap<String, Entry>,
    keys: &[&str],
    parts: &IndexMap<&str, Option<&Part>>,
    library: &Library,
) -> Result<(Drive, Vec<Placed>, [f64; 3]), PartError> {
    let find = |field: &str, id: &Option<String>, kind: Kind, expected: &str| {
        let id = id.as_deref().unwrap_or_default();
        let part = library.find(id).map_err(|err| in_entry(key, err))?;
        if part.kind == kind {
            Ok(part)
        } else {
            Err(wrong_kind(key, field, id, part, expected))
        }
    };
    let motors = find("motors", &entry.motors, Kind::Motor, "a motor")?;
    let wheels = find("wheels", &entry.wheels, Kind::Wheel, "a wheel")?;
    let value =
        |part: &Part, name: &str| part.spec(name).and_then(Spec::typical).unwrap_or_default();
    let diameter = value(wheels, "diameter");

    let mounts: Vec<(&String, [f64; 3])> = chassis
        .mounts
        .iter()
        .filter(|(name, _)| name.starts_with("motor_"))
        .map(|(name, at)| (name, *at))
        .collect();
    let side = |left: bool| {
        let ys: Vec<f64> = mounts
            .iter()
            .map(|(_, at)| at[1])
            .filter(|y| (*y > 0.0) == left)
            .collect();
        ys.iter().sum::<f64>() / ys.len().max(1) as f64
    };
    let track = side(true) - side(false);
    let count = mounts.len().max(1) as f64;
    let mean = |i: usize| mounts.iter().map(|(_, at)| at[i]).sum::<f64>() / count;
    let center = [mean(0), mean(1), mean(2) - diameter / 2.0];

    // The voltage the motors get.
    let rated = value(motors, "rated_voltage");
    let (voltage, why) = match &entry.driver {
        None => (
            rated,
            format!("no motor driver (`driver:`): the motors get their rated {rated} V"),
        ),
        Some(name) => {
            let driver = reference(key, "driver", name, keys, parts)?;
            if driver.kind != Kind::Driver {
                return Err(wrong_kind(key, "driver", name, driver, "a motor driver"));
            }
            let current = value(motors, "no_load_current");
            let drop = match (driver.spec("voltage_drop"), driver.spec("on_resistance")) {
                (Some(drop), _) => drop.typical().unwrap_or_default(),
                // Two switches of the H-bridge carry the current.
                (None, Some(resistance)) => {
                    2.0 * resistance.typical().unwrap_or_default() * current
                }
                (None, None) => 0.0,
            };
            match source_voltage(&entries[name.as_str()], entries, parts) {
                Some((volts, source)) => {
                    let voltage = (volts - drop).max(0.0);
                    (
                        voltage,
                        format!(
                            "{volts} V from {source} less {drop:.1} V lost in the {} = {voltage:.1} V \
                             on {rated} V motors",
                            driver.name
                        ),
                    )
                }
                None => (
                    rated,
                    format!(
                        "no battery powers the driver `{name}` (`power:`): \
                         the motors get their rated {rated} V"
                    ),
                ),
            }
        }
    };
    let rpm = if rated > 0.0 {
        value(motors, "no_load_speed") * voltage / rated
    } else {
        0.0
    };
    let max_speed = rpm * PI * diameter / 60.0;
    let max_turn = if track > 0.0 {
        2.0 * max_speed / track
    } else {
        0.0
    };
    let encoder_step = motors
        .spec("encoder_counts")
        .and_then(Spec::typical)
        .filter(|counts| *counts > 0.0)
        .map(|counts| PI * diameter / counts);

    let mut placed = Vec::new();
    for (mount, at) in &mounts {
        // A motor's shaft points to its left: turned around on the right.
        let yaw = if at[1] < 0.0 { PI } else { 0.0 };
        let pose = Pose3 {
            x: at[0],
            y: at[1],
            z: at[2],
            yaw,
        };
        let wheel = mount.replacen("motor_", "wheel_", 1);
        placed.push(Placed {
            key: format!("{key}.{mount}"),
            part: motors.clone(),
            pose,
        });
        placed.push(Placed {
            key: format!("{key}.{wheel}"),
            part: wheels.clone(),
            pose,
        });
    }
    let drive = Drive {
        key: key.to_owned(),
        motors: motors.clone(),
        wheels: wheels.clone(),
        track,
        wheel_diameter: diameter,
        voltage,
        voltage_why: why,
        rpm,
        max_speed,
        max_turn,
        encoder_step,
        topics: topics(key, &entry.topics, &["cmd_vel", "odom"])?,
    };
    Ok((drive, placed, center))
}

/// The voltage the part of `entry` gets from its `power:`, and the name of
/// that source, if it is known.
fn source_voltage(
    entry: &Entry,
    entries: &IndexMap<String, Entry>,
    parts: &IndexMap<&str, Option<&Part>>,
) -> Option<(f64, String)> {
    let name = entry.power.as_deref()?;
    let source = (*parts.get(name)?)?;
    let volts = match source.kind {
        Kind::Battery => source.spec("voltage")?.typical()?,
        // An adjustable regulator gives what it is set to.
        Kind::Regulator => entries[name]
            .voltage
            .or_else(|| source.spec("output_voltage")?.value)?,
        _ => return None,
    };
    Some((volts, format!("the {} `{name}`", source.kind.label())))
}

/// Where the part of `entry` is, in the chassis's frame.
fn place(key: &str, entry: &Entry, chassis: &Part, top: [f64; 3]) -> Result<Pose3, PartError> {
    let yaw = entry.yaw.to_radians();
    let [x, y, z] = match &entry.at {
        None => top,
        Some(At::Point(numbers)) => {
            let get = |i: usize| numbers.get(i).copied().unwrap_or_default();
            [top[0] + get(0), top[1] + get(1), top[2] + get(2)]
        }
        Some(At::Mount(mount)) => match chassis.mounts.get(mount) {
            Some(at) => *at,
            None => {
                let names: Vec<&str> = chassis.mounts.keys().map(String::as_str).collect();
                return Err(PartError::new(
                    "KD1207",
                    format!("in robot.yaml, `parts: {key}`: the chassis has no mount `{mount}`"),
                )
                .with_fix(format!(
                    "its mounts are {}; or write `at: [x, y, z]`",
                    names.join(", ")
                )));
            }
        },
    };
    Ok(Pose3 { x, y, z, yaw })
}

/// The topics renamed by the entry `key`, each name checked and written
/// with its `/`; `names` are the topics the part has.
fn topics(
    key: &str,
    renames: &IndexMap<String, String>,
    names: &[&str],
) -> Result<IndexMap<String, String>, PartError> {
    let mut topics = IndexMap::new();
    for (from, to) in renames {
        let invalid = |message: String| {
            PartError::new(
                "KD1204",
                format!("in robot.yaml, `parts: {key}`: {message}"),
            )
            .with_fix(format!(
                "under `topics:`, write `name_of_the_part: name_to_use`; its topics are `{}`",
                names.join("`, `")
            ))
        };
        let from = normalize_topic(from).map_err(|err| invalid(err.to_string()))?;
        if !names.iter().any(|name| from == format!("/{name}")) {
            return Err(invalid(format!("it has no topic `{}`", &from[1..])));
        }
        let to = normalize_topic(to).map_err(|err| invalid(err.to_string()))?;
        topics.insert(from, to);
    }
    Ok(topics)
}

/// The settings of the simulated lidar, from the part's values.
fn lidar_config(part: &Part) -> LidarConfig {
    let value = |name: &str| part.spec(name).and_then(Spec::typical);
    let defaults = LidarConfig::default();
    let rate = value("rate")
        .filter(|rate| *rate > 0.0)
        .unwrap_or(defaults.rate);
    let samples = value("samples").unwrap_or(rate * defaults.rays as f64);
    let noise = value("accuracy").unwrap_or_default();
    let noise_relative = value("accuracy_relative").unwrap_or_default() / 100.0;
    LidarConfig {
        rays: (samples / rate).round().max(2.0) as usize,
        range_min: value("range_min").unwrap_or(defaults.range_min),
        range_max: value("range_max").unwrap_or(defaults.range_max),
        field_of_view: value("field_of_view").map_or(TAU, f64::to_radians),
        noise: if noise == 0.0 && noise_relative == 0.0 {
            defaults.noise
        } else {
            noise
        },
        noise_relative,
        rate,
    }
}

/// The center of a block, its heading and the direction of its axis (for
/// a cylinder), in the robot's frame.
fn block_place(placed: &Placed, block: &Block) -> ([f64; 3], f64, [f64; 3]) {
    let (sin, cos) = placed.pose.yaw.sin_cos();
    match block {
        Block::Box { at, yaw, .. } => (
            placed.pose.apply(*at),
            placed.pose.yaw + yaw.to_radians(),
            [0.0, 0.0, 1.0],
        ),
        Block::Cylinder { at, axis, .. } => {
            let axis = match axis {
                Axis::X => [cos, sin, 0.0],
                Axis::Y => [-sin, cos, 0.0],
                Axis::Z => [0.0, 0.0, 1.0],
            };
            (placed.pose.apply(*at), placed.pose.yaw, axis)
        }
    }
}

/// The lowest point of a block (z in the frame of `placed`).
fn block_bottom(placed: &Placed, block: &Block) -> f64 {
    let ([_, _, z], _, axis) = block_place(placed, block);
    z - half_height(block, axis)
}

/// The highest point of a block.
fn block_top(placed: &Placed, block: &Block) -> f64 {
    let ([_, _, z], _, axis) = block_place(placed, block);
    z + half_height(block, axis)
}

fn half_height(block: &Block, axis: [f64; 3]) -> f64 {
    match block {
        Block::Box { size, .. } => size[2] / 2.0,
        Block::Cylinder { radius, height, .. } => {
            if axis[2] > 0.5 {
                height / 2.0
            } else {
                *radius
            }
        }
    }
}

/// The outline of a block seen from above, as points.
fn block_outline(placed: &Placed, block: &Block) -> Vec<Point> {
    let ([x, y, _], yaw, axis) = block_place(placed, block);
    let center = Point::new(x, y);
    match block {
        Block::Box { size, .. } => {
            let (w, h) = (size[0] / 2.0, size[1] / 2.0);
            [(-w, -h), (w, -h), (w, h), (-w, h)]
                .into_iter()
                .map(|(dx, dy)| center + Point::new(dx, dy).rotated(yaw))
                .collect()
        }
        Block::Cylinder { radius, height, .. } => {
            if axis[2] > 0.5 {
                (0..12)
                    .map(|k| center + Point::from_angle(k as f64 * TAU / 12.0) * *radius)
                    .collect()
            } else {
                let along = Point::new(axis[0], axis[1]) * (height / 2.0);
                let across = Point::new(-axis[1], axis[0]) * *radius;
                vec![
                    center + along + across,
                    center + along - across,
                    center - along - across,
                    center - along + across,
                ]
            }
        }
    }
}

/// A block of a part, for the window.
fn block3(placed: &Placed, block: &Block, name: &str) -> Block3 {
    let (center, yaw, axis) = block_place(placed, block);
    match block {
        Block::Box { size, color, .. } => Block3 {
            name: name.to_owned(),
            shape: Shape3::Box {
                center,
                size: *size,
                yaw,
            },
            color: color.rgb(),
        },
        Block::Cylinder {
            radius,
            height,
            color,
            ..
        } => Block3 {
            name: name.to_owned(),
            shape: Shape3::Cylinder {
                center,
                radius: *radius,
                length: *height,
                axis,
            },
            color: color.rgb(),
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The robot of the module's example, with a Raspberry Pi.
    const ROBOT: &str = "
chassis: { part: chassis-2wd-acrylic }
base:    { drive: differential, motors: jga25-370-encoder, wheels: wheel-65mm, driver: driver }
driver:  { part: l298n, at: [-0.06, 0, 0], power: battery }
battery: { part: holder-2x18650, at: [-0.02, 0.04, 0] }
caster:  { part: ball-caster, at: caster }
pi:      { part: raspberry-pi-4b, at: [0, -0.03, 0.03] }
lidar:   { part: rplidar-a1, at: [0.04, 0, 0.05], topics: { scan: front/scan } }
";

    fn entries(yaml: &str) -> IndexMap<String, Entry> {
        serde_saphyr::from_str(yaml).unwrap()
    }

    fn build(yaml: &str) -> Result<Assembly, PartError> {
        Assembly::build(&entries(yaml), Library::builtin())
    }

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-6
    }

    #[test]
    fn the_top_speed_comes_from_the_battery_the_driver_and_the_motors() {
        let robot = build(ROBOT).unwrap();
        let drive = robot.drive.as_ref().unwrap();
        // 7.2 V battery - 1.8 V lost in the L298N = 5.4 V on 6 V motors of
        // 108 rpm: 97.2 rpm, with 65 mm wheels 0.3308 m/s; 0.18 m between
        // the wheels: 3.68 rad/s.
        assert!(close(drive.voltage, 5.4), "{}", drive.voltage);
        assert!(close(drive.rpm, 97.2));
        assert!(close(drive.max_speed, 97.2 * PI * 0.065 / 60.0));
        assert!(close(drive.track, 0.18));
        assert!(close(drive.max_turn, 2.0 * drive.max_speed / 0.18));
        assert_eq!(
            drive.explain(),
            "7.2 V from the battery `battery` less 1.8 V lost in the L298N dual motor driver \
             (board) = 5.4 V on 6 V motors: 97 rpm × π × 0.065 m = 0.33 m/s"
        );
        // 2464 counts per turn of a 65 mm wheel.
        assert!(close(drive.encoder_step.unwrap(), PI * 0.065 / 2464.0));
    }

    #[test]
    fn the_robot_turns_around_the_middle_of_its_wheels_on_the_floor() {
        let robot = build(ROBOT).unwrap();
        let pose = |key: &str| {
            robot
                .parts
                .iter()
                .find(|placed| placed.key == key)
                .unwrap()
                .pose
        };
        // The motor mounts are 0.045 m in front of the chassis's middle,
        // 0.0115 m under it; the wheels' radius is 0.0325 m.
        let left = pose("base.wheel_left");
        assert!(close(left.x, 0.0) && close(left.y, 0.09) && close(left.z, 0.0325));
        assert!(close(pose("base.motor_right").yaw, PI), "turned around");
        let chassis = pose("chassis");
        assert!(close(chassis.x, -0.045) && close(chassis.z, 0.044));
        // The lidar: 0.04 m in front of the middle of the chassis's top.
        let lidar = &robot.lidars[0];
        assert!(close(lidar.at.x, -0.005) && close(lidar.at.y, 0.0));
        assert!(close(pose("lidar").z, 0.044 + 0.003 + 0.05));
        // It scans in its turning head, 0.0425 m above its base.
        assert!(close(lidar.height, 0.044 + 0.003 + 0.05 + 0.0425));
        assert_eq!(pose("caster").z, 0.0, "on the floor");
        // Parts are placed from the middle of the chassis's top.
        let top = robot.top();
        assert!(close(top[0], -0.045) && close(top[1], 0.0) && close(top[2], 0.047));
        assert_eq!(robot.chassis().unwrap().key, "chassis");
        assert_eq!(robot.entries.len(), 7);
        // The chassis's plate, 0.21 × 0.15 m, seen from above.
        let plate = robot.outline("chassis");
        assert_eq!(plate.len(), 4);
        let xs = plate.iter().map(|point| point.x);
        let (min, max) = xs.fold((f64::MAX, f64::MIN), |(lo, hi), x| (lo.min(x), hi.max(x)));
        assert!(close(min, -0.045 - 0.105) && close(max, -0.045 + 0.105));
        assert!(robot.outline("nothing").is_empty());
    }

    #[test]
    fn the_outline_holds_every_part() {
        let robot = build(ROBOT).unwrap();
        let (min, max) = robot.footprint.iter().fold(
            (
                Point::new(f64::MAX, f64::MAX),
                Point::new(f64::MIN, f64::MIN),
            ),
            |(min, max), p| {
                (
                    Point::new(min.x.min(p.x), min.y.min(p.y)),
                    Point::new(max.x.max(p.x), max.y.max(p.y)),
                )
            },
        );
        // The plate: 0.21 m long, from -0.15 to 0.06 around the wheels.
        assert!(close(min.x, -0.15) && close(max.x, 0.06), "{min:?} {max:?}");
        // The wheels stick out: 0.09 + 0.01325 (half of their 26.5 mm hub)
        // on each side.
        assert!(
            close(max.y, 0.10325) && close(min.y, -0.10325),
            "{min:?} {max:?}"
        );
        let config = robot.sim_config(false);
        assert!(close(
            config.robot.max_speed,
            robot.drive.as_ref().unwrap().max_speed
        ));
        assert_eq!(config.lidars.len(), 1);
    }

    #[test]
    fn a_lidar_takes_its_values() {
        let robot = build(ROBOT).unwrap();
        let config = &robot.lidars[0].config;
        // 8000 measures a second at 5.5 turns a second.
        assert_eq!(config.rays, 1455);
        assert_eq!(
            (config.range_min, config.range_max, config.rate),
            (0.15, 12.0, 5.5)
        );
        assert!(close(config.noise_relative, 0.01));
        assert_eq!(config.field_of_view, TAU);
    }

    #[test]
    fn part_nodes_have_the_standard_topics_renamed_by_robot_yaml() {
        let robot = build(ROBOT).unwrap();
        let nodes: Vec<(&str, &str)> = robot
            .nodes
            .iter()
            .map(|node| (node.name.as_str(), node.program.as_str()))
            .collect();
        assert_eq!(
            nodes,
            [
                ("base", "drive: jga25-370-encoder + wheel-65mm"),
                ("lidar", "part: rplidar-a1")
            ]
        );
        assert_eq!(
            robot.nodes[0].subscribers,
            [("/cmd_vel".to_owned(), "Twist".to_owned())]
        );
        assert_eq!(
            robot.nodes[0].publishers,
            [("/odom".to_owned(), "Odometry".to_owned())]
        );
        assert_eq!(
            robot.nodes[1].publishers,
            [("/front/scan".to_owned(), "LaserScan".to_owned())]
        );
        let topics = robot.topics();
        assert_eq!(topics.scans[0].topic, "/front/scan");
        assert_eq!(topics.odom.as_deref(), Some("/odom"));
    }

    #[test]
    fn motors_without_encoders_give_no_odometry() {
        let robot = build(
            "chassis: { part: chassis-2wd-acrylic }\n\
             base: { drive: differential, motors: tt-motor-1-48, wheels: wheel-65mm }\n",
        )
        .unwrap();
        let drive = robot.drive.as_ref().unwrap();
        assert_eq!(drive.encoder_step, None);
        assert!(
            drive.voltage_why.starts_with("no motor driver"),
            "{}",
            drive.voltage_why
        );
        assert!(close(drive.voltage, 6.0));
        assert_eq!(robot.nodes[0].publishers, []);
        assert_eq!(robot.topics().odom, None);
        assert_eq!(robot.sim_config(true).robot.encoders, None);
    }

    #[test]
    fn a_caster_that_does_not_reach_the_chassis_gets_spacers() {
        let robot = build(ROBOT).unwrap();
        let look = robot.look();
        let spacer = look
            .blocks
            .iter()
            .find(|block| block.name.starts_with("caster: spacers"))
            .unwrap();
        // The floor is 0.044 m under the chassis; the caster is 0.0208 m high
        // (its plate's top): about 23 mm of spacers.
        assert_eq!(spacer.name, "caster: spacers of 23 mm");
        assert!(
            look.blocks
                .iter()
                .any(|block| block.name == "lidar (Slamtec RPLIDAR A1)")
        );
    }

    fn error(yaml: &str) -> PartError {
        build(yaml).unwrap_err()
    }

    #[test]
    fn mistakes_are_explained() {
        let err = error("lidar: { part: rplidar-a1 }\n");
        assert_eq!(err.code, "KD1206");
        assert!(err.to_string().contains("starts with a chassis"), "{err}");

        let err = error("chassis: { part: chassis-2wd-acrylic }\nlidar: { part: rplidar-a2 }\n");
        assert_eq!(err.code, "KD1203");
        assert!(
            err.message.starts_with("in robot.yaml, `parts: lidar`: "),
            "{err}"
        );

        let err = error(
            "chassis: { part: chassis-2wd-acrylic }\n\
             base: { drive: differential, motors: rplidar-a1, wheels: wheel-65mm }\n",
        );
        assert_eq!(err.code, "KD1205");
        assert!(
            err.message
                .contains("`motors: rplidar-a1` is a lidar (rplidar-a1), not a motor"),
            "{err}"
        );

        let err = error(
            "chassis: { part: chassis-2wd-acrylic }\n\
             base: { drive: differential, motors: tt-motor-1-48, wheels: wheel-65mm, driver: drvier }\n\
             driver: { part: l298n }\n",
        );
        assert_eq!(err.code, "KD1207");
        assert_eq!(err.fix.as_deref(), Some("did you mean `driver`?"));

        let err = error(
            "chassis: { part: chassis-2wd-acrylic }\ncaster: { part: ball-caster, at: back }\n",
        );
        assert_eq!(err.code, "KD1207");
        assert!(
            err.to_string()
                .contains("top, motor_left, motor_right, caster"),
            "{err}"
        );

        let err = error(
            "chassis: { part: chassis-2wd-acrylic }\nlidar: { part: rplidar-a1, topics: { scn: front } }\n",
        );
        assert_eq!(err.code, "KD1204");
        assert!(err.to_string().contains("it has no topic `scn`"), "{err}");

        let err = error("chassis: { part: chassis-2wd-acrylic }\nbase: { drive: tracks }\n");
        assert!(
            err.to_string().contains("there is no `tracks` drive"),
            "{err}"
        );

        let err =
            error("chassis: { part: chassis-2wd-acrylic }\nfront-lidar: { part: rplidar-a1 }\n");
        assert_eq!(err.code, "KD1204");

        let err = error(
            "chassis: { part: chassis-2wd-acrylic }\npi: { part: raspberry-pi-4b, power: chassis }\n",
        );
        assert_eq!(err.code, "KD1205");
    }

    #[test]
    fn an_adjustable_regulator_gives_the_voltage_it_is_set_to() {
        let robot = build(
            "chassis: { part: chassis-2wd-acrylic }\n\
             base: { drive: differential, motors: tt-motor-1-48, wheels: wheel-65mm, driver: driver }\n\
             driver: { part: tb6612fng, power: regulator }\n\
             battery: { part: lipo-2s-2200 }\n\
             regulator: { part: lm2596, power: battery, voltage: 6 }\n",
        )
        .unwrap();
        let drive = robot.drive.unwrap();
        // 6 V less 2 × 0.5 Ω × 0.16 A = 5.84 V on 6 V motors.
        assert!(
            close(drive.voltage, 6.0 - 2.0 * 0.5 * 0.16),
            "{}",
            drive.voltage
        );
    }
}

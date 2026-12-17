//! A robot made of parts: the `parts:` section of robot.yaml, turned into
//! what the simulator and the window need.
//!
//! ```yaml
//! parts:
//!   base:        { part: chassis-2wd-acrylic }
//!   motor_left:  { part: jga25-370-encoder, at: motor_left, power: driver }
//!   motor_right: { part: jga25-370-encoder, at: motor_right, power: driver }
//!   wheel_left:  { part: wheel-65mm, on: motor_left }
//!   wheel_right: { part: wheel-65mm, on: motor_right }
//!   driver:      { part: l298n, at: [-0.06, 0, 0], power: battery }
//!   battery:     { part: holder-2x18650, at: [-0.02, 0.04, 0] }
//!   caster:      { part: ball-caster, at: caster }
//!   lidar:       { part: rplidar-a1, at: [0.04, 0, 0.05], topics: { scan: front/scan } }
//! ```
//!
//! - The first part is the reference: the others are placed on it, as on
//!   the fixed part of an assembly in CAD. Each part is fixed `on:` another
//!   (the reference when it says nothing). `at:` is in meters from the
//!   middle of that part's top, along its own axes (x forward, y to the
//!   left, z up), or the name of one of its mounts (`at: caster`); `turn:`
//!   turns the part, in degrees (`turn: 90` around z; `turn: [90, 0, 0]`
//!   around x, then y, then z). A part on a motor or a servo is on its
//!   output: a wheel on a motor's shaft, an arm on a servo's horn.
//! - A basic shape is written beside the parts: `shape: box`, its sizes and
//!   its `material:` (see [`crate::shape_part`]).
//! - The drive is found, not written: wheels on motors, on both sides,
//!   their axles across the robot, touching the floor. Its top speed comes
//!   from the motors under the voltage they really get: the battery of
//!   their driver (`power:`) less what the driver loses, at the no-load
//!   speed (a real robot, loaded, goes a little slower). The reference
//!   drives: its node listens to `/cmd_vel`.
//! - The robot's frame, used by the simulator: the origin on the floor,
//!   under the middle of the driven wheels (the point it turns around), or
//!   under the reference's origin without a drive. Casters reach the floor,
//!   spacers fill the gap above them.
//! - A lidar's `accuracy` is taken as the standard deviation of its noise.

use std::f64::consts::{PI, TAU};

use indexmap::IndexMap;
use kodora_core::names::{check_node_name, did_you_mean, normalize_topic};
use kodora_sim::geometry::{Point, convex_hull};
use kodora_sim::{
    Block3, Encoders, Footprint, Form3, Frame3, LidarConfig, LidarMount, RobotConfig, RobotLook,
    RobotTopics, ScanTopic, Servo, Servos, SimConfig, Turning,
};
use serde::Deserialize;

use crate::joint::{JointKind, JointSpec, LinkSpec, Motion, PITCH, axes_along};
use crate::mechanism::{Closed, Closing, Joint, Link, Mobility, Moving, Tree};
use crate::shape::{Material, Sizes, shape_part};
use crate::{Axis, Color, Kind, Library, OUTPUT, Part, PartError, Spec, Turn};

/// The color of the spacers drawn between a caster and what holds it.
const SPACER: [u8; 3] = [170, 170, 175];

/// How far a wheel may be from the floor and still drive (m).
const TOUCHES: f64 = 0.003;

/// One entry of `parts:`: a part of the library, or a basic shape.
#[derive(Debug, Clone, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Entry {
    /// The part, by its id (`kd parts` lists them).
    pub part: Option<String>,
    /// A basic shape instead of a part: `box`, `cylinder`, `sphere`,
    /// `torus`, `pyramid` or `cone`.
    pub shape: Option<String>,
    /// A box's or a pyramid's sizes along x, y and z (m).
    pub size: Option<Vec<f64>>,
    /// A cylinder's, a ball's, a ring's or a cone's radius (m).
    pub radius: Option<f64>,
    /// A cylinder's or a cone's height (m).
    pub height: Option<f64>,
    /// The radius of a ring's tube (m).
    pub tube: Option<f64>,
    /// What a basic shape is made of: PLA when not said.
    pub material: Option<Material>,
    /// The colour of a basic shape, if not its material's.
    pub color: Option<Color>,
    /// The key of the part it is fixed on: the reference (the first part)
    /// when not said.
    pub on: Option<String>,
    /// Where it is on that part: `[x, y]` or `[x, y, z]` in meters from
    /// the middle of its top, or the name of one of its mounts.
    pub at: Option<At>,
    /// How it is turned, in degrees.
    pub turn: Option<Turn>,
    /// How it moves on the part it is on (see [`JointSpec`]): fixed when
    /// not said, but on the output of a motor or a servo.
    pub joint: Option<JointSpec>,
    /// A joint with another part than the one it is on, which closes a
    /// loop (see [`LinkSpec`]).
    pub link: Option<LinkSpec>,
    /// The key of the battery, regulator or driver that powers it.
    pub power: Option<String>,
    /// The output voltage an adjustable regulator is set to (V).
    pub voltage: Option<f64>,
    /// The port of a board it is connected to: `pi.usb`.
    pub port: Option<String>,
    /// Renamed topics, as for nodes: `{ scan: front/scan }`.
    #[serde(default)]
    pub topics: IndexMap<String, String>,
}

impl Entry {
    /// Its fields, in the order robot.yaml writes them.
    pub const FIELDS: &[&str] = &[
        "part", "shape", "size", "radius", "height", "tube", "material", "color", "on", "at",
        "turn", "joint", "link", "power", "voltage", "port", "topics",
    ];

    /// The sizes of its basic shape.
    fn sizes(&self) -> Sizes {
        Sizes {
            size: self.size.clone(),
            radius: self.radius,
            height: self.height,
            tube: self.tube,
        }
    }

    /// Its fields of a basic shape that it gives, by name.
    fn shape_fields(&self) -> Vec<&'static str> {
        let given = [
            ("size", self.size.is_some()),
            ("radius", self.radius.is_some()),
            ("height", self.height.is_some()),
            ("tube", self.tube.is_some()),
            ("material", self.material.is_some()),
            ("color", self.color.is_some()),
        ];
        given
            .into_iter()
            .filter(|(_, given)| *given)
            .map(|(name, _)| name)
            .collect()
    }
}

/// Where a part is: a point, or a mount of the part it is on.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(untagged)]
pub enum At {
    Point(Vec<f64>),
    Mount(String),
}

/// A part where it is on the robot.
#[derive(Debug, Clone, PartialEq)]
pub struct Placed {
    /// Its key in `parts:`.
    pub key: String,
    pub part: Part,
    /// The key of the part it is on; `None` for the reference.
    pub on: Option<String>,
    /// Where its origin is and how it is turned, in the robot's frame.
    pub frame: Frame3,
    /// Where `at:` and `turn:` put it on the part it is on (where that
    /// part is), before its joint moves it: its `frame` when it has no
    /// joint, or when its joint is at 0.
    pub rest: Frame3,
}

impl Placed {
    /// Its blocks where they are, in the robot's frame.
    pub fn blocks(&self) -> impl Iterator<Item = Block3> + '_ {
        let name = format!("{} ({})", self.key, self.part.name);
        self.part.shape.iter().map(move |block| {
            let (form, frame) = block.solid();
            Block3 {
                name: name.clone(),
                form,
                frame: self.frame.then(&frame),
                color: block.color().rgb(),
            }
        })
    }

    /// Where `at: [0, 0, 0]` is on it: the middle of its top, or its
    /// output, in the robot's frame.
    pub fn anchor(&self) -> Frame3 {
        self.frame.then(&Frame3::standing(self.part.anchor(), 0.0))
    }

    /// Its lowest point (m above the floor).
    fn bottom(&self) -> f64 {
        self.blocks()
            .map(|block| block.bottom())
            .fold(f64::INFINITY, f64::min)
    }

    /// Its highest point (m above the floor).
    fn top(&self) -> f64 {
        self.blocks()
            .map(|block| block.top())
            .fold(f64::NEG_INFINITY, f64::max)
    }
}

/// The drive of the robot, and how fast it goes.
#[derive(Debug, Clone, PartialEq)]
pub struct Drive {
    /// The key of the reference: the name of the node that drives.
    pub key: String,
    /// The keys of the wheels that drive, on motors.
    pub driven: Vec<String>,
    /// The motors and the wheels (those of the slowest wheel).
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

/// A sensor of the robot that casts rays: a lidar, or a distance sensor
/// (a few rays across its field of view, the closest is its measure).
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
    /// On a servo (a turret): the turnings of [`Assembly::servos`] that
    /// move it, the outer one first, and its frame as built.
    pub moved_by: Vec<usize>,
    pub frame: Frame3,
    topics: IndexMap<String, String>,
}

/// An inertial measurement unit (IMU) of the robot.
#[derive(Debug, Clone, PartialEq)]
pub struct ImuSensor {
    /// Its key in `parts:`: the name of its node.
    pub key: String,
    pub part: Part,
    /// How many measures it publishes per second (Hz).
    pub rate: f64,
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

/// A part as the code of `main.py` sees it (`robot.lidar`): what it is
/// and the topics it talks on, by their standard names.
#[derive(Debug, Clone, PartialEq, serde::Serialize)]
pub struct Handle {
    /// Its key in `parts:`.
    pub name: String,
    /// Its part in the library (`rplidar-a1`), or its shape (`box`).
    pub part: String,
    pub kind: Kind,
    /// Its topics: the standard name (`scan`, `cmd_vel`, `odom`) and the
    /// topic it is on, renamed by robot.yaml (`/front/scan`).
    pub topics: IndexMap<String, String>,
    /// Its top speed (m/s) and turn (rad/s), when it drives the robot.
    pub max_speed: Option<f64>,
    pub max_turn: Option<f64>,
    /// How far a servo turns each way (degrees).
    pub min_angle: Option<f64>,
    pub max_angle: Option<f64>,
}

/// A robot made of parts.
#[derive(Debug, Clone, PartialEq)]
pub struct Assembly {
    /// Every part where it is, in the order of robot.yaml: the reference
    /// first.
    pub parts: Vec<Placed>,
    /// The joints of the parts that move on the part they are on, where
    /// they are: those written (`joint:`), and the turn of what is on a
    /// motor or a servo.
    pub joints: Vec<Joint>,
    /// The links that close loops, where they are.
    pub links: Vec<Link>,
    /// How free the robot is to move: its joints' motions, its links'
    /// equations, and their rank.
    pub mobility: Mobility,
    pub drive: Option<Drive>,
    pub lidars: Vec<Lidar>,
    /// Its distance sensors, on `range`.
    pub rangers: Vec<Lidar>,
    /// Its IMUs, on `imu`.
    pub imus: Vec<ImuSensor>,
    /// The outline of the robot seen from above (counter-clockwise).
    pub footprint: Vec<Point>,
    /// The parts that are nodes, in the order of robot.yaml.
    pub nodes: Vec<PartNode>,
    /// The `parts:` section it was built from.
    pub entries: IndexMap<String, Entry>,
    /// What the robot does not do as it may seem, and why: wheels that do
    /// not drive, a lidar that leans.
    pub notes: Vec<String>,
    /// Its servos, in the order of robot.yaml, and the parts they turn.
    pub servos: Servos,
    /// For each part (in the order of `parts`), the turnings of `servos`
    /// that move it, the outer one first.
    moved_by: Vec<Vec<usize>>,
    /// Spacers drawn above casters, to what holds them.
    spacers: Vec<Block3>,
}

impl Assembly {
    /// Builds the robot of `entries` (the `parts:` section of robot.yaml)
    /// from the parts of `library`.
    pub fn build(entries: &IndexMap<String, Entry>, library: &Library) -> Result<Self, PartError> {
        let keys: Vec<&str> = entries.keys().map(String::as_str).collect();
        let Some(&reference) = keys.first() else {
            return Err(
                PartError::new("KD1206", "`parts:` in robot.yaml is empty").with_fix(
                    "add a part: the first one is the reference the others are placed on, \
                     for example `base: { part: chassis-2wd-acrylic }` or \
                     `plate: { shape: box, size: [0.2, 0.15, 0.003] }`",
                ),
            );
        };
        // The part of each entry, checked.
        let mut parts: IndexMap<&str, Part> = IndexMap::new();
        for (key, entry) in entries {
            check_node_name(key).map_err(|err| {
                PartError::new("KD1204", format!("in robot.yaml, `parts:`: {err}"))
                    .with_fix("a part's name is in snake_case, like `front_lidar`")
            })?;
            parts.insert(key, check_entry(key, entry, library, key == reference)?);
        }
        for (key, entry) in entries {
            if let Some(on) = &entry.on {
                reference_to(key, "on", on, &keys, &parts)?;
            }
            if let Some(power) = &entry.power {
                let source = reference_to(key, "power", power, &keys, &parts)?;
                let kind = parts[key.as_str()].kind;
                let fits = match source.kind {
                    Kind::Battery | Kind::Regulator => true,
                    Kind::Driver => kind == Kind::Motor,
                    Kind::ServoDriver => kind == Kind::Servo,
                    _ => false,
                };
                if !fits {
                    let expected = match kind {
                        Kind::Motor => "a battery, a regulator or a motor driver",
                        Kind::Servo => "a battery, a regulator or a servo driver",
                        _ => "a battery or a regulator",
                    };
                    return Err(wrong_kind(key, "power", power, source, expected));
                }
            }
        }

        // Every part on what holds it, in the reference's frame.
        let mut frames: IndexMap<&str, Frame3> = IndexMap::new();
        for key in &keys {
            frame_of(
                key,
                reference,
                entries,
                &parts,
                &mut frames,
                &mut Vec::new(),
            )?;
        }
        // The same parts, each after the part it is on, moved by its joint.
        let mut tree = Tree::default();
        for key in frames.keys() {
            let entry = &entries[*key];
            if *key == reference {
                tree.push(key, None, Frame3::default(), None);
                continue;
            }
            let on = holder_of(entry, entries, reference);
            let holder = &parts[on];
            let local = attach(key, entry, on, holder)?;
            let joint = joint_of(key, entry, on, holder, local)?;
            tree.push(key, tree.index(on), local, joint);
        }
        // The links, each with the part it closes a loop with.
        for (key, entry) in entries {
            let Some(link) = &entry.link else { continue };
            let other = reference_to(key, "link", &link.to, &keys, &parts)?;
            let (Some(part), Some(to)) = (tree.index(key), tree.index(&link.to)) else {
                continue;
            };
            tree.link(Closing {
                key: key.clone(),
                to_key: link.to.clone(),
                part,
                to,
                on_to: link_frame(key, link, other)?,
                on_part: Frame3::default(),
                kind: link.kind(),
                pitch: link.pitch.unwrap_or(PITCH),
            });
        }
        let (values, closed) = tree.close();
        let mut notes = Vec::new();
        let posed = tree.frames(&values);
        let rests = tree.rests(&posed);
        let frame_at = |key: &str| tree.index(key).map_or(Frame3::default(), |at| posed[at]);
        let rest_at = |key: &str| tree.index(key).map_or(Frame3::default(), |at| rests[at]);
        let mut placed: Vec<Placed> = keys
            .iter()
            .map(|key| Placed {
                key: (*key).to_owned(),
                part: parts[key].clone(),
                on: (*key != reference)
                    .then(|| holder_of(&entries[*key], entries, reference).to_owned()),
                frame: frame_at(key),
                rest: rest_at(key),
            })
            .collect();

        // The floor: the lowest point of the robot, casters apart (they
        // are brought down to it).
        let lowest = placed
            .iter()
            .filter(|placed| placed.part.kind != Kind::Caster)
            .map(Placed::bottom)
            .fold(f64::INFINITY, f64::min);
        let lowest = if lowest.is_finite() { lowest } else { 0.0 };
        let found = find_drive(&placed, lowest, &mut notes);
        let origin = match &found {
            Some(found) => found.center,
            None => [0.0, 0.0, lowest],
        };
        let shift = origin.map(|value| -value);
        for placed in &mut placed {
            placed.frame = placed.frame.moved(shift);
            placed.rest = placed.rest.moved(shift);
        }
        let shifted: Vec<Frame3> = posed.iter().map(|frame| frame.moved(shift)).collect();
        let joints = tree.joints(&values, &shifted);
        let links = tree.link_frames(&shifted);
        let mobility = tree.mobility(&values);
        match closed {
            Closed::Yes => {}
            Closed::Moved => notes.push(
                "the loops are closed, but only by moving joints away from their `start:`: in \
                 a loop, write `start:` on the joints that drive it only"
                    .to_owned(),
            ),
            Closed::No => {
                for link in links.iter().filter(|link| !link.closed) {
                    notes.push(format!(
                        "{}: its link to `{}` does not close the loop: the joints in it cannot \
                         reach (their `range:`, or a `start:` too far); its parts are shown \
                         where their joints start",
                        link.key, link.to
                    ));
                }
            }
        }

        // Casters stand on the floor, with spacers up to what holds them.
        let mut spacers = Vec::new();
        for index in 0..placed.len() {
            if placed[index].part.kind != Kind::Caster {
                continue;
            }
            let bottom = placed[index].bottom();
            placed[index].frame = placed[index].frame.moved([0.0, 0.0, -bottom]);
            placed[index].rest = placed[index].rest.moved([0.0, 0.0, -bottom]);
            let caster = &placed[index];
            if bottom < -0.002 {
                notes.push(format!(
                    "{}: it goes {:.0} mm below the floor the robot stands on: the real \
                     robot would lean on it; take a lower caster, or fix it higher",
                    caster.key,
                    -bottom * 1000.0
                ));
            }
            let holder = caster
                .on
                .as_deref()
                .and_then(|on| placed.iter().find(|placed| placed.key == on));
            let top = caster.top();
            if let Some(holder) = holder {
                let gap = holder.bottom() - top;
                if gap > 0.002 {
                    let [x, y, _] = caster.frame.origin;
                    spacers.push(Block3 {
                        name: format!("{}: spacers of {:.0} mm", caster.key, gap * 1000.0),
                        form: Form3::Cylinder {
                            radius: 0.003,
                            height: gap,
                        },
                        frame: Frame3::standing([x, y, top], 0.0),
                        color: SPACER,
                    });
                }
            }
        }

        let mut drive = found
            .and_then(|found| build_drive(reference, found, &placed, entries, &parts, &mut notes));

        let (servos, moved_by) = servos_of(&placed, &joints, &links, &mut notes);

        let mut lidars = Vec::new();
        for (index, placed) in placed.iter().enumerate() {
            if placed.part.kind != Kind::Lidar {
                continue;
            }
            if placed.frame.z[2] < 0.98 {
                notes.push(format!(
                    "{}: it leans, but the simulator scans a flat plane all the same",
                    placed.key
                ));
            }
            let height = placed
                .blocks()
                .max_by(|a, b| a.top().total_cmp(&b.top()))
                .map_or(placed.frame.origin[2], |block| block.center()[2]);
            lidars.push(Lidar {
                key: placed.key.clone(),
                part: placed.part.clone(),
                at: Point::new(placed.frame.origin[0], placed.frame.origin[1]),
                yaw: placed.frame.yaw(),
                height,
                config: lidar_config(&placed.part),
                moved_by: moved_by[index].clone(),
                frame: placed.frame,
                topics: topics(&placed.key, &entries[placed.key.as_str()].topics, &["scan"])?,
            });
        }

        // Distance sensors look along their x, as lidars; IMUs feel how the
        // robot moves.
        let mut rangers = Vec::new();
        let mut imus = Vec::new();
        for (index, placed) in placed.iter().enumerate() {
            let renames = &entries[placed.key.as_str()].topics;
            match placed.part.kind {
                Kind::Distance => rangers.push(Lidar {
                    key: placed.key.clone(),
                    part: placed.part.clone(),
                    at: Point::new(placed.frame.origin[0], placed.frame.origin[1]),
                    yaw: placed.frame.yaw(),
                    height: placed.frame.origin[2],
                    config: range_config(&placed.part),
                    moved_by: moved_by[index].clone(),
                    frame: placed.frame,
                    // A robot often has several: each on its own topic.
                    topics: {
                        let mut renamed = topics(&placed.key, renames, &["range"])?;
                        (renamed.entry("/range".to_owned()))
                            .or_insert_with(|| format!("/{}/range", placed.key));
                        renamed
                    },
                }),
                Kind::Imu => imus.push(ImuSensor {
                    key: placed.key.clone(),
                    part: placed.part.clone(),
                    rate: (placed.part.spec("rate").and_then(Spec::typical))
                        .filter(|rate| *rate > 0.0)
                        .unwrap_or(IMU_RATE),
                    topics: topics(&placed.key, renames, &["imu"])?,
                }),
                _ => {}
            }
        }

        // The topics each part has, renamed by robot.yaml: a lidar's
        // `scan`, the reference's `cmd_vel` and `odom` (it drives, once it
        // has wheels on motors).
        for (key, entry) in entries {
            let mut names = Vec::new();
            match parts[key.as_str()].kind {
                Kind::Lidar => names.push("scan"),
                Kind::Servo => names.push("angle"),
                Kind::Distance => names.push("range"),
                Kind::Imu => names.push("imu"),
                _ => {}
            }
            if key == reference {
                names.extend(["cmd_vel", "odom"]);
            }
            let renamed = topics(key, &entry.topics, &names)?;
            if let Some(drive) = drive.as_mut().filter(|_| key == reference) {
                drive.topics = renamed;
            }
        }

        let outline: Vec<Point> = placed
            .iter()
            .flat_map(Placed::blocks)
            .flat_map(|block| block.outline())
            .collect();
        let mut assembly = Self {
            footprint: convex_hull(&outline),
            parts: placed,
            joints,
            links,
            mobility,
            drive,
            lidars,
            rangers,
            imus,
            nodes: Vec::new(),
            entries: entries.clone(),
            notes,
            servos,
            moved_by,
            spacers,
        };
        assembly.nodes = keys.iter().filter_map(|key| assembly.node(key)).collect();
        Ok(assembly)
    }

    /// The reference: the first part, the others are placed on it.
    pub fn reference(&self) -> &Placed {
        // `build` refuses an empty `parts:`.
        &self.parts[0]
    }

    /// The part `key`, where it is.
    pub fn placed(&self, key: &str) -> Option<&Placed> {
        self.parts.iter().find(|placed| placed.key == key)
    }

    /// Where `at: [0, 0, 0]` is on the reference, in the robot's frame:
    /// the middle of its top.
    pub fn top(&self) -> [f64; 3] {
        self.reference().anchor().origin
    }

    /// The outline of the part `key` seen from above, in the robot's
    /// frame: the convex hull of its blocks (empty for an unknown key).
    pub fn outline(&self, key: &str) -> Vec<Point> {
        let points: Vec<Point> = self
            .placed(key)
            .into_iter()
            .flat_map(Placed::blocks)
            .flat_map(|block| block.outline())
            .collect();
        convex_hull(&points)
    }

    /// The node of the part `key`, if it is one: a lidar, or the
    /// reference when the robot drives.
    fn node(&self, key: &str) -> Option<PartNode> {
        let placed = self.placed(key)?;
        let mut publishers = Vec::new();
        let mut subscribers = Vec::new();
        let mut program = match placed.part.kind {
            Kind::Shape => format!("shape: {}", placed.part.id),
            _ => format!("part: {}", placed.part.id),
        };
        if let Some(lidar) = self.lidars.iter().find(|lidar| lidar.key == key) {
            publishers.push((lidar.topic("scan"), "LaserScan".to_owned()));
        }
        if let Some(ranger) = self.rangers.iter().find(|ranger| ranger.key == key) {
            publishers.push((ranger.topic("range"), "Range".to_owned()));
        }
        if let Some(imu) = self.imus.iter().find(|imu| imu.key == key) {
            publishers.push((imu.topic("imu"), "Imu".to_owned()));
        }
        if let Some(topic) = self.servo_topic(key) {
            subscribers.push((topic, "Float64".to_owned()));
        }
        if let Some(drive) = self.drive.as_ref().filter(|drive| drive.key == key) {
            if drive.encoder_step.is_some() {
                publishers.push((drive.topic("odom"), "Odometry".to_owned()));
            }
            subscribers.push((drive.topic("cmd_vel"), "Twist".to_owned()));
            program = format!("drive: {} + {}", drive.motors.id, drive.wheels.id);
        }
        if publishers.is_empty() && subscribers.is_empty() {
            return None;
        }
        Some(PartNode {
            name: key.to_owned(),
            program,
            publishers,
            subscribers,
        })
    }

    /// The settings of the simulator for this robot.
    pub fn sim_config(&self, noise: bool) -> SimConfig {
        let footprint = Footprint::Polygon {
            corners: self.footprint.clone(),
        };
        let robot = match &self.drive {
            Some(drive) => RobotConfig {
                footprint,
                wheel_separation: drive.track,
                max_speed: drive.max_speed,
                max_turn: drive.max_turn,
                encoders: drive.encoder_step.map(|step| Encoders { step }),
            },
            // Without a drive, the robot does not move.
            None => RobotConfig {
                footprint,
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
                    moved_by: lidar.moved_by.clone(),
                    frame: lidar.frame,
                })
                .collect(),
            rangers: (self.rangers.iter())
                .map(|ranger| LidarMount {
                    config: ranger.config.clone(),
                    at: ranger.at,
                    yaw: ranger.yaw,
                    moved_by: ranger.moved_by.clone(),
                    frame: ranger.frame,
                })
                .collect(),
            servos: self.servos.clone(),
            noise,
            seed: None,
        }
    }

    /// The topic the servo `key` is asked its angle on (`/shoulder/angle`,
    /// renamed by robot.yaml); `None` if `key` is not a servo.
    pub fn servo_topic(&self, key: &str) -> Option<String> {
        self.servos.index(key)?;
        let entry = self.entries.get(key)?;
        // `build` checked the names: they are valid.
        let renamed = topics(key, &entry.topics, &["angle"]).ok()?;
        Some(
            renamed
                .get("/angle")
                .cloned()
                .unwrap_or_else(|| format!("/{key}/angle")),
        )
    }

    /// Every part as the code sees it, in the order of robot.yaml.
    pub fn handles(&self) -> Vec<Handle> {
        self.parts
            .iter()
            .map(|placed| {
                let mut topics = IndexMap::new();
                let (mut max_speed, mut max_turn) = (None, None);
                if let Some(drive) = self.drive.as_ref().filter(|drive| drive.key == placed.key) {
                    topics.insert("cmd_vel".to_owned(), drive.topic("cmd_vel"));
                    if drive.encoder_step.is_some() {
                        topics.insert("odom".to_owned(), drive.topic("odom"));
                    }
                    max_speed = Some(drive.max_speed);
                    max_turn = Some(drive.max_turn);
                }
                if let Some(lidar) = self.lidars.iter().find(|lidar| lidar.key == placed.key) {
                    topics.insert("scan".to_owned(), lidar.topic("scan"));
                }
                if let Some(ranger) = self.rangers.iter().find(|r| r.key == placed.key) {
                    topics.insert("range".to_owned(), ranger.topic("range"));
                }
                if let Some(imu) = self.imus.iter().find(|imu| imu.key == placed.key) {
                    topics.insert("imu".to_owned(), imu.topic("imu"));
                }
                let (mut min_angle, mut max_angle) = (None, None);
                if let Some(topic) = self.servo_topic(&placed.key) {
                    topics.insert("angle".to_owned(), topic);
                    topics.insert("joint_states".to_owned(), JOINT_STATES.to_owned());
                    if let Some(servo) = self.servos.servos.iter().find(|s| s.name == placed.key) {
                        min_angle = Some(servo.min.to_degrees());
                        max_angle = Some(servo.max.to_degrees());
                    }
                }
                Handle {
                    name: placed.key.clone(),
                    part: placed.part.id.clone(),
                    kind: placed.part.kind,
                    topics,
                    max_speed,
                    max_turn,
                    min_angle,
                    max_angle,
                }
            })
            .collect()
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
                    moved_by: lidar.moved_by.clone(),
                    frame: lidar.frame,
                })
                .collect(),
            ranges: (self.rangers.iter())
                .map(|ranger| ScanTopic {
                    topic: ranger.topic("range"),
                    at: ranger.at,
                    yaw: ranger.yaw,
                    height: ranger.height,
                    moved_by: ranger.moved_by.clone(),
                    frame: ranger.frame,
                })
                .collect(),
            odom: self
                .drive
                .as_ref()
                .filter(|drive| drive.encoder_step.is_some())
                .map(|drive| drive.topic("odom")),
            joints: (!self.servos.is_empty()).then(|| JOINT_STATES.to_owned()),
            still: self.drive.is_none(),
        }
    }

    /// The blocks of every part, for the window, and the spacers above
    /// casters.
    pub fn look(&self) -> RobotLook {
        let mut blocks: Vec<Block3> = Vec::new();
        let mut moved_by: Vec<Vec<usize>> = Vec::new();
        for (index, placed) in self.parts.iter().enumerate() {
            for block in placed.blocks() {
                blocks.push(block);
                moved_by.push(self.moved_by.get(index).cloned().unwrap_or_default());
            }
        }
        blocks.extend(self.spacers.iter().cloned());
        RobotLook {
            footprint: self.footprint.clone(),
            blocks,
            servos: self.servos.clone(),
            moved_by,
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

impl ImuSensor {
    /// The topic the IMU publishes on, renamed by robot.yaml.
    pub fn topic(&self, name: &str) -> String {
        renamed(&self.topics, name)
    }
}

/// The topic the simulator publishes the servos' angles on.
pub const JOINT_STATES: &str = "/joint_states";

/// A servo's speed when its part does not say (rad/s): 60° in 0.15 s.
const SERVO_SPEED: f64 = PI / 3.0 / 0.15;

/// The servos of the robot (`placed`, with its `joints` and `links`), and
/// for each part, the turnings of the servos that move it, the outer one
/// first. A servo in a closed loop is not turned: the loop would open.
fn servos_of(
    placed: &[Placed],
    joints: &[Joint],
    links: &[Link],
    notes: &mut Vec<String>,
) -> (Servos, Vec<Vec<usize>>) {
    let mut servos = Servos::default();
    for part in placed.iter().filter(|part| part.part.kind == Kind::Servo) {
        let travel = part
            .part
            .spec("travel")
            .and_then(Spec::typical)
            .unwrap_or(180.0)
            .to_radians();
        let speed = part
            .part
            .spec("speed")
            .and_then(Spec::typical)
            .filter(|seconds| *seconds > 0.0)
            .map_or(SERVO_SPEED, |seconds| (PI / 3.0) / seconds);
        servos.servos.push(Servo {
            name: part.key.clone(),
            start: 0.0,
            min: -travel / 2.0,
            max: travel / 2.0,
            speed,
        });
    }
    // The turning of each part on a servo's output, by part.
    let holder = |key: &str| {
        placed
            .iter()
            .find(|part| part.key == key)
            .and_then(|part| part.on.clone())
    };
    let mut turning_of: IndexMap<String, usize> = IndexMap::new();
    for joint in joints.iter().filter(|joint| joint.output) {
        let Some(on) = holder(&joint.key) else {
            continue;
        };
        let Some(servo) = servos.index(&on) else {
            continue;
        };
        let start = joint
            .values
            .first()
            .copied()
            .unwrap_or_default()
            .to_radians();
        if !turning_of
            .values()
            .any(|index| servos.turnings[*index].servo == servo)
        {
            servos.servos[servo].start = start;
        }
        turning_of.insert(joint.key.clone(), servos.turnings.len());
        servos.turnings.push(Turning {
            servo,
            point: joint.frame.origin,
            axis: joint.frame.z,
            start,
        });
    }
    // The chain of each part: its own turning and those of the parts that
    // carry it, up to the reference.
    let chain = |key: &str| {
        let mut chain = Vec::new();
        let mut at = Some(key.to_owned());
        let mut steps = 0;
        while let Some(key) = at {
            if let Some(index) = turning_of.get(&key) {
                chain.push(*index);
            }
            at = holder(&key);
            steps += 1;
            if steps > placed.len() {
                break;
            }
        }
        chain.reverse();
        chain
    };
    let mut moved_by: Vec<Vec<usize>> = placed.iter().map(|part| chain(&part.key)).collect();
    // In a loop, a servo stays where it was built.
    let mut stuck: Vec<usize> = Vec::new();
    for link in links {
        for key in [&link.key, &link.to] {
            for index in chain(key) {
                let servo = servos.turnings[index].servo;
                if !stuck.contains(&servo) {
                    stuck.push(servo);
                    notes.push(format!(
                        "{}: it is in a closed loop (the link of `{}`): the simulator \
                         does not turn it",
                        servos.servos[servo].name, link.key
                    ));
                }
            }
        }
    }
    if !stuck.is_empty() {
        for chain in &mut moved_by {
            chain.retain(|index| !stuck.contains(&servos.turnings[*index].servo));
        }
    }
    (servos, moved_by)
}

/// `/name`, or what robot.yaml renames it to.
fn renamed(topics: &IndexMap<String, String>, name: &str) -> String {
    let standard = format!("/{name}");
    topics.get(&standard).cloned().unwrap_or(standard)
}

/// Checks the entry `key` alone; returns its part (a part of the library,
/// or its basic shape).
fn check_entry(
    key: &str,
    entry: &Entry,
    library: &Library,
    is_reference: bool,
) -> Result<Part, PartError> {
    let invalid = |message: String, fix: String| {
        PartError::new(
            "KD1204",
            format!("in robot.yaml, `parts: {key}`: {message}"),
        )
        .with_fix(fix)
    };
    if let Some(At::Point(numbers)) = &entry.at
        && !(2..=3).contains(&numbers.len())
    {
        return Err(invalid(
            format!("`at:` has {} numbers", numbers.len()),
            "write `at: [x, y]` or `at: [x, y, z]`, in meters from the middle of the top \
             of the part it is on"
                .to_owned(),
        ));
    }
    if is_reference {
        for (field, given) in [
            ("on", entry.on.is_some()),
            ("at", entry.at.is_some()),
            ("turn", entry.turn.is_some()),
            ("joint", entry.joint.is_some()),
            ("link", entry.link.is_some()),
        ] {
            if given {
                return Err(invalid(
                    format!("it is the reference (the first part), so it has no `{field}:`"),
                    format!(
                        "the reference does not move: the others are placed on it. Remove \
                         `{field}:`, or put another part first"
                    ),
                ));
            }
        }
    }
    if entry.on.as_deref() == Some(key) {
        return Err(PartError::new(
            "KD1208",
            format!("in robot.yaml, `parts: {key}`: it is on itself (`on: {key}`)"),
        )
        .with_fix("name the part it is fixed on, or remove `on:` to put it on the reference"));
    }
    match (&entry.part, &entry.shape) {
        (Some(_), Some(_)) => Err(invalid(
            "it has both `part:` and `shape:`".to_owned(),
            "keep one: `part:` is a part of the library, `shape:` a basic shape".to_owned(),
        )),
        (None, None) => Err(invalid(
            "it says neither which part it is (`part:`) nor which basic shape (`shape:`)"
                .to_owned(),
            "add `part:` and the id of a part (`kd parts` lists them), or `shape: box` \
             and its `size:`"
                .to_owned(),
        )),
        (Some(id), None) => {
            if let Some(field) = entry.shape_fields().first() {
                return Err(invalid(
                    format!("`{field}:` is for a basic shape (`shape:`)"),
                    "remove it: a part of the library has its own shape".to_owned(),
                ));
            }
            library.find(id).cloned().map_err(|err| in_entry(key, err))
        }
        (None, Some(name)) => shape_part(
            name,
            &entry.sizes(),
            entry.material.unwrap_or_default(),
            entry.color,
        )
        .map_err(|(message, fix)| invalid(message, fix)),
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
fn reference_to<'a>(
    key: &str,
    field: &str,
    name: &str,
    keys: &[&str],
    parts: &'a IndexMap<&str, Part>,
) -> Result<&'a Part, PartError> {
    parts.get(name).ok_or_else(|| {
        let fix = match did_you_mean(name, keys.iter().copied()) {
            Some(close) => format!("did you mean `{close}`?"),
            None => format!("`{field}:` names a part of `parts:`: {}", keys.join(", ")),
        };
        PartError::new(
            "KD1207",
            format!("in robot.yaml, `parts: {key}`: there is no part `{name}` (`{field}: {name}`)"),
        )
        .with_fix(fix)
    })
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
    .with_fix(format!("`{field}:` names {expected} of `parts:`"))
}

/// Where the part `key` is in the reference's frame: on the part it is
/// on, itself placed first. `path` holds the parts being placed, to find
/// a loop.
fn frame_of<'a>(
    key: &'a str,
    reference: &'a str,
    entries: &'a IndexMap<String, Entry>,
    parts: &IndexMap<&str, Part>,
    frames: &mut IndexMap<&'a str, Frame3>,
    path: &mut Vec<&'a str>,
) -> Result<Frame3, PartError> {
    if let Some(frame) = frames.get(key) {
        return Ok(*frame);
    }
    if key == reference {
        frames.insert(key, Frame3::default());
        return Ok(Frame3::default());
    }
    if let Some(start) = path.iter().position(|placing| *placing == key) {
        let mut round: Vec<String> = path[start..].iter().map(|key| format!("`{key}`")).collect();
        round.push(format!("`{key}`"));
        return Err(PartError::new(
            "KD1208",
            format!(
                "in robot.yaml, `parts:`: the parts are on each other in a loop: {}",
                round.join(" on ")
            ),
        )
        .with_fix(format!(
            "every part is on another down to the reference `{reference}`: change an `on:` \
             of the loop"
        )));
    }
    path.push(key);
    let entry = &entries[key];
    let on = match &entry.on {
        Some(on) => entries
            .get_key_value(on.as_str())
            .map_or(reference, |(key, _)| key.as_str()),
        None => reference,
    };
    let holder = frame_of(on, reference, entries, parts, frames, path)?;
    path.pop();
    let local = attach(key, entry, on, &parts[on])?;
    let frame = holder.then(&local);
    frames.insert(key, frame);
    Ok(frame)
}

/// Where the part `key` is on the part `on` (`holder`), in its frame.
fn attach(key: &str, entry: &Entry, on: &str, holder: &Part) -> Result<Frame3, PartError> {
    let turn = entry.turn.map_or([0.0; 3], Turn::angles);
    let anchor = holder.anchor();
    match &entry.at {
        None => Ok(Frame3::turned(anchor, turn)),
        Some(At::Point(numbers)) => {
            let get = |i: usize| numbers.get(i).copied().unwrap_or_default();
            let at = [anchor[0] + get(0), anchor[1] + get(1), anchor[2] + get(2)];
            Ok(Frame3::turned(at, turn))
        }
        Some(At::Mount(name)) => match holder.mounts.get(name) {
            Some(mount) => {
                Ok(Frame3::turned(mount.at(), mount.turn()).then(&Frame3::turned([0.0; 3], turn)))
            }
            None => {
                let names: Vec<&str> = holder.mounts.keys().map(String::as_str).collect();
                let fix = if names.is_empty() {
                    "it has no mounts: write `at: [x, y, z]`, in meters from the middle of \
                     its top"
                        .to_owned()
                } else {
                    format!(
                        "its mounts are {}; or write `at: [x, y, z]`",
                        names.join(", ")
                    )
                };
                Err(PartError::new(
                    "KD1207",
                    format!(
                        "in robot.yaml, `parts: {key}`: `{on}` ({}) has no mount `{name}`",
                        holder.name
                    ),
                )
                .with_fix(fix))
            }
        },
    }
}

/// The key of the part `entry` is on: its `on:`, or the reference.
fn holder_of<'a>(
    entry: &Entry,
    entries: &'a IndexMap<String, Entry>,
    reference: &'a str,
) -> &'a str {
    match &entry.on {
        Some(on) => entries
            .get_key_value(on.as_str())
            .map_or(reference, |(key, _)| key.as_str()),
        None => reference,
    }
}

/// The joint of the part `key` (`entry`), placed at `local` on the part
/// `on` (`holder`): its `joint:`, or the turn of the output it is on.
fn joint_of(
    key: &str,
    entry: &Entry,
    on: &str,
    holder: &Part,
    local: Frame3,
) -> Result<Option<Moving>, PartError> {
    let wrong = |message: String, fix: &str| {
        PartError::new(
            "KD1209",
            format!("in robot.yaml, `parts: {key}`, `joint:`: {message}"),
        )
        .with_fix(fix.to_owned())
    };
    let output = matches!(holder.kind, Kind::Motor | Kind::Servo);
    let spec = match (&entry.joint, output) {
        (None, false) => return Ok(None),
        (Some(spec), _) => spec.clone(),
        (None, true) => JointSpec::default(),
    };
    let kind = spec.kind();
    let (pivot, ranges) = if output {
        if kind != JointKind::Revolute {
            return Err(wrong(
                format!(
                    "it is on the output of `{on}` ({}), so it turns with it: a revolute \
                     joint, not {kind}",
                    holder.name
                ),
                "remove `type:`; to make it move another way, put a part between them",
            ));
        }
        if spec.axis.is_some() || spec.at.is_some() {
            return Err(wrong(
                format!("it turns around the output of `{on}`: its axis is the output's"),
                "remove `axis:` and `at:` from `joint:`; to turn around another axis, put \
                 the part on another part with a joint",
            ));
        }
        // A servo's horn turns around its own z; a motor's shaft is its
        // y, through its origin.
        let pivot = match holder.mounts.get(OUTPUT) {
            Some(mount) => Frame3::turned(mount.at(), mount.turn()),
            None => axes_along(Axis::Y),
        };
        let range = match (holder.kind, holder.spec("travel").and_then(Spec::typical)) {
            (Kind::Servo, Some(travel)) => [-travel / 2.0, travel / 2.0],
            (Kind::Servo, None) => [-90.0, 90.0],
            _ => Motion::Turn(2).range(),
        };
        (pivot, vec![range])
    } else {
        let axis = spec.axis.unwrap_or_default();
        let at = match spec.at.as_deref() {
            None => [0.0; 3],
            Some(at) if at.len() <= 3 => {
                let get = |i: usize| at.get(i).copied().unwrap_or_default();
                [get(0), get(1), get(2)]
            }
            Some(_) => {
                return Err(wrong(
                    "`at:` has more than three numbers".to_owned(),
                    "write `at: [x, y, z]`, in meters in the part's own frame",
                ));
            }
        };
        let ranges = kind.motions().iter().map(|motion| motion.range()).collect();
        let pivot = local
            .then(&Frame3::standing(at, 0.0))
            .then(&axes_along(axis));
        (pivot, ranges)
    };
    let motions = kind.motions();
    let count = motions.len();
    let names: Vec<String> = motions.iter().map(|motion| motion.name()).collect();
    let each = match count {
        1 => "one".to_owned(),
        count => format!("one per motion ({count}: {})", names.join(", ")),
    };
    let ranges = match &spec.range {
        None => ranges,
        Some(range) => range.each(count).ok_or_else(|| {
            wrong(
                format!("`range:` does not give {each}"),
                "write `range: [min, max]` for a joint that moves one way, or a list of \
                 `[min, max]` in the order of its motions; degrees for a turn, meters for a \
                 slide",
            )
        })?,
    };
    for (range, name) in ranges.iter().zip(&names) {
        // Not `range[0] >= range[1]`: a range of NaN is empty too.
        if range[0].partial_cmp(&range[1]) != Some(std::cmp::Ordering::Less) {
            return Err(wrong(
                format!(
                    "the range of `{name}`, [{}, {}], is empty",
                    range[0], range[1]
                ),
                "write the smallest value first: `[min, max]`",
            ));
        }
    }
    let start = match &spec.start {
        None => vec![0.0; count],
        Some(start) => start.each(count).ok_or_else(|| {
            wrong(
                format!("`start:` does not give {each}"),
                "write one number for a joint that moves one way, or a list in the order of \
                 its motions",
            )
        })?,
    };
    for ((value, range), (name, motion)) in start.iter().zip(&ranges).zip(names.iter().zip(motions))
    {
        let unit = if motion.turns() { "°" } else { " m" };
        if *value < range[0] - 1e-9 || *value > range[1] + 1e-9 {
            return Err(wrong(
                format!(
                    "`{name}` starts at {value}{unit}, outside its range [{}, {}]",
                    range[0], range[1]
                ),
                "change `start:`, or widen `range:`",
            ));
        }
    }
    if spec.pitch.is_some() && kind != JointKind::Helical {
        return Err(wrong(
            format!("`pitch:` is for a helical joint, and this one is {kind}"),
            "remove `pitch:`, or write `type: helical`",
        ));
    }
    Ok(Some(Moving {
        kind,
        pivot,
        pitch: spec.pitch.unwrap_or(PITCH),
        ranges,
        start,
        output,
        held: spec.start.is_some(),
    }))
}

/// The frame of the link of the part `key`, on the part it is linked to
/// (`other`), in that part's frame: at `at:` from its anchor, its z along
/// `axis:`.
fn link_frame(key: &str, link: &LinkSpec, other: &Part) -> Result<Frame3, PartError> {
    let wrong = |message: String, fix: &str| {
        PartError::new(
            "KD1210",
            format!("in robot.yaml, `parts: {key}`, `link:`: {message}"),
        )
        .with_fix(fix.to_owned())
    };
    if link.to == key {
        return Err(wrong(
            "it links the part to itself".to_owned(),
            "`to:` names another part, the one it is linked to",
        ));
    }
    let kind = link.kind();
    if link.pitch.is_some() && kind != JointKind::Helical {
        return Err(wrong(
            format!("`pitch:` is for a helical joint, and this one is {kind}"),
            "remove `pitch:`, or write `type: helical`",
        ));
    }
    let at = match link.at.as_deref() {
        None => [0.0; 3],
        Some(at) if at.len() <= 3 => {
            let get = |i: usize| at.get(i).copied().unwrap_or_default();
            [get(0), get(1), get(2)]
        }
        Some(_) => {
            return Err(wrong(
                "`at:` has more than three numbers".to_owned(),
                "write `at: [x, y, z]`, in meters from the anchor of the part it is linked to",
            ));
        }
    };
    let anchor = other.anchor();
    let point = [anchor[0] + at[0], anchor[1] + at[1], anchor[2] + at[2]];
    Ok(Frame3::standing(point, 0.0).then(&axes_along(link.axis.unwrap_or_default())))
}

/// The wheels that drive, found before the robot's frame is known.
struct Found {
    /// The indexes in `placed` of the driven wheels, and of their motors.
    wheels: Vec<(usize, usize)>,
    /// The middle of the driven wheels on the floor: the point the robot
    /// turns around (in the reference's frame).
    center: [f64; 3],
    track: f64,
}

/// The wheels that drive the robot: wheels on motors, touching the floor
/// (`lowest`), their axles across the robot, on both sides. What keeps
/// wheels from driving goes to `notes`.
fn find_drive(placed: &[Placed], lowest: f64, notes: &mut Vec<String>) -> Option<Found> {
    let index_of = |key: &str| placed.iter().position(|placed| placed.key == key);
    let mut wheels = Vec::new();
    for (index, wheel) in placed.iter().enumerate() {
        if wheel.part.kind != Kind::Wheel {
            continue;
        }
        let Some(motor) = wheel.on.as_deref().and_then(index_of) else {
            continue;
        };
        if placed[motor].part.kind != Kind::Motor {
            continue;
        }
        // A motor's shaft points along its y.
        let axle = placed[motor].frame.y;
        let above = wheel.bottom() - lowest;
        if axle[1].abs() < 0.98 {
            notes.push(format!(
                "{}: its axle does not point across the robot, so it does not drive: \
                 turn `{}` so that its shaft points to the left or to the right",
                wheel.key, placed[motor].key
            ));
        } else if above > TOUCHES {
            notes.push(format!(
                "{}: it is {:.0} mm above the floor (the lowest point of the robot), so it \
                 does not drive",
                wheel.key,
                above * 1000.0
            ));
        } else {
            wheels.push((index, motor));
        }
    }
    if wheels.is_empty() {
        return None;
    }
    let y = |&(wheel, _): &(usize, usize)| placed[wheel].frame.origin[1];
    let middle = wheels.iter().map(y).sum::<f64>() / wheels.len() as f64;
    let (left, right): (Vec<_>, Vec<_>) = wheels.iter().partition(|wheel| y(wheel) > middle);
    if left.is_empty() || right.is_empty() {
        let keys: Vec<String> = wheels
            .iter()
            .map(|&(wheel, _)| format!("`{}`", placed[wheel].key))
            .collect();
        notes.push(format!(
            "the wheels on motors ({}) are on one side only: the robot drives with wheels on \
             motors on both sides",
            keys.join(", ")
        ));
        return None;
    }
    let mean = |side: &[&(usize, usize)], axis: usize| {
        side.iter()
            .map(|&&(wheel, _)| placed[wheel].frame.origin[axis])
            .sum::<f64>()
            / side.len() as f64
    };
    let x = wheels
        .iter()
        .map(|&(wheel, _)| placed[wheel].frame.origin[0])
        .sum::<f64>()
        / wheels.len() as f64;
    let (left_y, right_y) = (mean(&left, 1), mean(&right, 1));
    let floor = wheels
        .iter()
        .map(|&(wheel, _)| placed[wheel].bottom())
        .fold(f64::INFINITY, f64::min);
    Some(Found {
        wheels,
        center: [x, (left_y + right_y) / 2.0, floor],
        track: left_y - right_y,
    })
}

/// The drive of the robot from its driven wheels: how fast it goes.
fn build_drive(
    reference: &str,
    found: Found,
    placed: &[Placed],
    entries: &IndexMap<String, Entry>,
    parts: &IndexMap<&str, Part>,
    notes: &mut Vec<String>,
) -> Option<Drive> {
    let value =
        |part: &Part, name: &str| part.spec(name).and_then(Spec::typical).unwrap_or_default();
    // Each wheel turns at the speed of its motor; the robot goes as fast
    // as the slowest.
    let mut slowest: Option<Slowest> = None;
    for &(wheel, motor) in &found.wheels {
        let (voltage, voltage_why) = motor_voltage(&placed[motor], entries, parts);
        let motors = &placed[motor].part;
        let rated = value(motors, "rated_voltage");
        let rpm = if rated > 0.0 {
            value(motors, "no_load_speed") * voltage / rated
        } else {
            0.0
        };
        let speed = rpm * PI * value(&placed[wheel].part, "diameter") / 60.0;
        if slowest.as_ref().is_none_or(|slowest| speed < slowest.speed) {
            slowest = Some(Slowest {
                speed,
                wheel,
                motor,
                voltage,
                voltage_why,
                rpm,
            });
        }
    }
    let slowest = slowest?;
    let (wheel, motor) = (&placed[slowest.wheel], &placed[slowest.motor]);
    let same = found.wheels.iter().all(|&(other_wheel, other_motor)| {
        placed[other_wheel].part.id == wheel.part.id && placed[other_motor].part.id == motor.part.id
    });
    if !same {
        notes.push(format!(
            "the driving wheels and motors are not all the same: the robot goes as fast as \
             its slowest wheel, `{}`",
            wheel.key
        ));
    }
    let diameter = value(&wheel.part, "diameter");
    // Odometry needs the encoders of every driving motor.
    let counts: Vec<Option<f64>> = found
        .wheels
        .iter()
        .map(|&(_, motor)| {
            placed[motor]
                .part
                .spec("encoder_counts")
                .and_then(Spec::typical)
                .filter(|counts| *counts > 0.0)
        })
        .collect();
    let encoder_step = match counts.iter().copied().collect::<Option<Vec<f64>>>() {
        Some(_) => value(&motor.part, "encoder_counts"),
        None => {
            if counts.iter().any(Option::is_some) {
                notes.push(
                    "only some of the driving motors have encoders: the robot has no odometry"
                        .to_owned(),
                );
            }
            0.0
        }
    };
    let max_speed = slowest.speed;
    Some(Drive {
        key: reference.to_owned(),
        driven: found
            .wheels
            .iter()
            .map(|&(wheel, _)| placed[wheel].key.clone())
            .collect(),
        motors: motor.part.clone(),
        wheels: wheel.part.clone(),
        track: found.track,
        wheel_diameter: diameter,
        voltage: slowest.voltage,
        voltage_why: slowest.voltage_why,
        rpm: slowest.rpm,
        max_speed,
        max_turn: if found.track > 0.0 {
            2.0 * max_speed / found.track
        } else {
            0.0
        },
        encoder_step: (encoder_step > 0.0).then(|| PI * diameter / encoder_step),
        topics: IndexMap::new(),
    })
}

/// The slowest driving wheel, and why.
struct Slowest {
    speed: f64,
    wheel: usize,
    motor: usize,
    voltage: f64,
    voltage_why: String,
    rpm: f64,
}

/// The voltage the motor `motor` gets, and how it was found, in words.
fn motor_voltage(
    motor: &Placed,
    entries: &IndexMap<String, Entry>,
    parts: &IndexMap<&str, Part>,
) -> (f64, String) {
    let rated = motor
        .part
        .spec("rated_voltage")
        .and_then(Spec::typical)
        .unwrap_or_default();
    let entry = &entries[motor.key.as_str()];
    // `build` checked that `power:` names a part of `parts:`.
    let Some((name, source)) = entry
        .power
        .as_deref()
        .and_then(|name| Some((name, parts.get(name)?)))
    else {
        return (
            rated,
            format!(
                "nothing powers `{}` (`power:`): the motors get their rated {rated} V",
                motor.key
            ),
        );
    };
    if source.kind != Kind::Driver {
        return match source_voltage(entry, entries, parts) {
            Some((volts, source)) => (
                volts,
                format!("{volts} V from {source}, without a driver, on {rated} V motors"),
            ),
            None => (rated, format!("the motors get their rated {rated} V")),
        };
    }
    let current = motor
        .part
        .spec("no_load_current")
        .and_then(Spec::typical)
        .unwrap_or_default();
    let drop = match (source.spec("voltage_drop"), source.spec("on_resistance")) {
        (Some(drop), _) => drop.typical().unwrap_or_default(),
        // Two switches of the H-bridge carry the current.
        (None, Some(resistance)) => 2.0 * resistance.typical().unwrap_or_default() * current,
        (None, None) => 0.0,
    };
    match source_voltage(&entries[name], entries, parts) {
        Some((volts, battery)) => {
            let voltage = (volts - drop).max(0.0);
            (
                voltage,
                format!(
                    "{volts} V from {battery} less {drop:.1} V lost in the {} = {voltage:.1} V \
                     on {rated} V motors",
                    source.name
                ),
            )
        }
        None => (
            rated,
            format!(
                "no battery powers the driver `{name}` (`power:`): the motors get their \
                 rated {rated} V"
            ),
        ),
    }
}

/// The voltage the part of `entry` gets from its `power:`, and the name of
/// that source, if it is a battery or a regulator.
fn source_voltage(
    entry: &Entry,
    entries: &IndexMap<String, Entry>,
    parts: &IndexMap<&str, Part>,
) -> Option<(f64, String)> {
    let name = entry.power.as_deref()?;
    let source = parts.get(name)?;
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

/// The settings of the simulated lidar, from the part's values.
/// How many measures an IMU publishes per second when its part does not
/// say (Hz): the simulator's own rate.
const IMU_RATE: f64 = 50.0;

/// The rays of a distance sensor across its field of view: the closest
/// is its measure.
const RANGE_RAYS: usize = 5;

/// A distance sensor as the simulator casts it: a few rays across its
/// field of view (15° when its part does not say), at its rate (20 Hz).
fn range_config(part: &Part) -> LidarConfig {
    let value = |name: &str| part.spec(name).and_then(Spec::typical);
    let noise = value("accuracy").unwrap_or_default();
    let noise_relative = value("accuracy_relative").unwrap_or_default() / 100.0;
    LidarConfig {
        rays: RANGE_RAYS,
        range_min: value("range_min").unwrap_or(0.02),
        range_max: value("range_max").unwrap_or(2.0),
        field_of_view: value("field_of_view").unwrap_or(15.0).to_radians(),
        noise: if noise == 0.0 && noise_relative == 0.0 {
            0.01
        } else {
            noise
        },
        noise_relative,
        rate: value("rate").filter(|rate| *rate > 0.0).unwrap_or(20.0),
    }
}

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
            .with_fix(if names.is_empty() {
                "it has no topics: only lidars (`scan`), distance sensors (`range`), IMUs \
                 (`imu`), servos (`angle`) and the reference, the first part (`cmd_vel`, \
                 `odom`, once it drives), have topics; remove `topics:`"
                    .to_owned()
            } else {
                format!(
                    "under `topics:`, write `name_of_the_part: name_to_use`; its topics are `{}`",
                    names.join("`, `")
                )
            })
        };
        let from = normalize_topic(from).map_err(|err| invalid(err.to_string()))?;
        if names.is_empty() {
            return Err(invalid("it has no topics".to_owned()));
        }
        if !names.iter().any(|name| from == format!("/{name}")) {
            return Err(invalid(format!("it has no topic `{}`", &from[1..])));
        }
        let to = normalize_topic(to).map_err(|err| invalid(err.to_string()))?;
        topics.insert(from, to);
    }
    Ok(topics)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The robot of the module's example, with a Raspberry Pi.
    const ROBOT: &str = "
base:        { part: chassis-2wd-acrylic }
motor_left:  { part: jga25-370-encoder, at: motor_left, power: driver }
motor_right: { part: jga25-370-encoder, at: motor_right, power: driver }
wheel_left:  { part: wheel-65mm, on: motor_left }
wheel_right: { part: wheel-65mm, on: motor_right }
driver:  { part: l298n, at: [-0.06, 0, 0], power: battery }
battery: { part: holder-2x18650, at: [-0.02, 0.04, 0] }
caster:  { part: ball-caster, at: caster }
pi:      { part: raspberry-pi-4b, at: [0, -0.03, 0.03] }
lidar:   { part: rplidar-a1, at: [0.04, 0, 0.05], topics: { scan: front/scan } }
";

    /// A plate with two motors on its top, their wheels beside it.
    const PLATE: &str = "
plate:       { shape: box, size: [0.2, 0.15, 0.003], material: acrylic }
motor_left:  { part: tt-motor-1-48, at: [0.05, 0.07, 0] }
motor_right: { part: tt-motor-1-48, at: [0.05, -0.07, 0], turn: 180 }
wheel_left:  { part: wheel-65mm, on: motor_left }
wheel_right: { part: wheel-65mm, on: motor_right }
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

    fn close3(a: [f64; 3], b: [f64; 3]) -> bool {
        (0..3).all(|i| close(a[i], b[i]))
    }

    fn origin(robot: &Assembly, key: &str) -> [f64; 3] {
        robot.placed(key).unwrap().frame.origin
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
        // The wheels on the motors drive; the reference is the node that
        // drives.
        assert_eq!(drive.driven, ["wheel_left", "wheel_right"]);
        assert_eq!(drive.key, "base");
        assert_eq!(robot.notes, Vec::<String>::new());
    }

    #[test]
    fn the_robot_turns_around_the_middle_of_its_wheels_on_the_floor() {
        let robot = build(ROBOT).unwrap();
        // The motor mounts are 0.045 m in front of the chassis's middle,
        // 0.0115 m under it; the wheels' radius is 0.0325 m.
        assert!(close3(origin(&robot, "wheel_left"), [0.0, 0.09, 0.0325]));
        assert!(close3(origin(&robot, "wheel_right"), [0.0, -0.09, 0.0325]));
        // The mount `motor_right` turns its motor around: its shaft out.
        let right = robot.placed("motor_right").unwrap().frame;
        assert!(close3(right.x, [-1.0, 0.0, 0.0]) && close3(right.y, [0.0, -1.0, 0.0]));
        assert_eq!(
            robot.placed("wheel_right").unwrap().on.as_deref(),
            Some("motor_right")
        );
        assert_eq!(robot.placed("lidar").unwrap().on.as_deref(), Some("base"));
        assert!(close3(origin(&robot, "base"), [-0.045, 0.0, 0.044]));
        // The lidar: 0.04 m in front of the middle of the chassis's top.
        let lidar = &robot.lidars[0];
        assert!(close(lidar.at.x, -0.005) && close(lidar.at.y, 0.0));
        assert!(close(origin(&robot, "lidar")[2], 0.044 + 0.003 + 0.05));
        // It scans in its turning head, 0.0425 m above its base.
        assert!(close(lidar.height, 0.044 + 0.003 + 0.05 + 0.0425));
        assert!(close(origin(&robot, "caster")[2], 0.0), "on the floor");
        // Parts are placed from the middle of the reference's top.
        assert!(close3(robot.top(), [-0.045, 0.0, 0.047]));
        assert_eq!(robot.reference().key, "base");
        assert_eq!(robot.reference().on, None);
        assert_eq!(robot.entries.len(), 10);
        // The chassis's plate, 0.21 × 0.15 m, seen from above.
        let plate = robot.outline("base");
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
    fn each_part_is_a_handle_for_the_code() {
        let robot = build(ROBOT).unwrap();
        let handles = robot.handles();
        let names: Vec<&str> = handles.iter().map(|handle| handle.name.as_str()).collect();
        assert_eq!(
            names,
            robot.entries.keys().map(String::as_str).collect::<Vec<_>>()
        );
        let base = &handles[0];
        assert_eq!(base.part, "chassis-2wd-acrylic");
        assert_eq!(base.topics["cmd_vel"], "/cmd_vel");
        assert_eq!(base.topics["odom"], "/odom");
        assert!(base.max_speed.unwrap() > 0.1);
        let lidar = handles
            .iter()
            .find(|handle| handle.name == "lidar")
            .unwrap();
        assert_eq!(lidar.kind, Kind::Lidar);
        assert_eq!(lidar.topics["scan"], "/front/scan");
        let pi = handles.iter().find(|handle| handle.name == "pi").unwrap();
        assert_eq!(pi.kind, Kind::Computer);
        assert!(pi.topics.is_empty() && pi.max_speed.is_none());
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

        let mut yaml = ROBOT.replace(
            "base:        { part: chassis-2wd-acrylic }",
            "base: { part: chassis-2wd-acrylic, topics: { cmd_vel: drive/cmd } }",
        );
        let robot = build(&yaml).unwrap();
        assert_eq!(robot.nodes[0].subscribers[0].0, "/drive/cmd");
        // Without its wheels, the reference does not drive: its renamed
        // topics wait for them.
        yaml = yaml.replace("wheel_right: { part: wheel-65mm, on: motor_right }\n", "");
        let robot = build(&yaml).unwrap();
        assert_eq!(robot.drive, None);
        assert_eq!(robot.nodes[0].name, "lidar");
    }

    #[test]
    fn motors_without_encoders_give_no_odometry() {
        let robot = build(PLATE).unwrap();
        let drive = robot.drive.as_ref().unwrap();
        assert_eq!(drive.encoder_step, None);
        assert_eq!(
            drive.voltage_why,
            "nothing powers `motor_left` (`power:`): the motors get their rated 6 V"
        );
        assert!(close(drive.voltage, 6.0));
        assert_eq!(robot.nodes[0].name, "plate");
        assert_eq!(robot.nodes[0].program, "drive: tt-motor-1-48 + wheel-65mm");
        assert_eq!(robot.nodes[0].publishers, []);
        assert_eq!(robot.topics().odom, None);
        assert_eq!(robot.sim_config(true).robot.encoders, None);
        // A basic shape is a part like the others, its mass from its
        // material.
        let plate = &robot.reference().part;
        assert_eq!(plate.name, "box 200 × 150 × 3 mm, acrylic");
        assert_eq!(plate.kind, Kind::Shape);
        // The motors on the plate's top, 0.07 m from its middle: the
        // wheels 0.14 m apart, the plate 0.0325 m above the floor.
        assert!(close(drive.track, 0.14));
        assert!(close3(
            origin(&robot, "plate"),
            [-0.05, 0.0, 0.0325 - 0.003]
        ));
    }

    #[test]
    fn wheels_drive_only_on_both_sides_touching_the_floor_across_the_robot() {
        // One wheel on a motor: the robot does not move, and says why.
        let one = PLATE.replace("wheel_right: { part: wheel-65mm, on: motor_right }\n", "");
        let robot = build(&one).unwrap();
        assert_eq!(robot.drive, None);
        assert_eq!(robot.nodes, []);
        assert!(close(robot.sim_config(false).robot.max_speed, 0.0));
        assert_eq!(robot.notes.len(), 1);
        assert!(
            robot.notes[0].contains("(`wheel_left`) are on one side only"),
            "{:?}",
            robot.notes
        );
        // Without a drive, the robot stands on its lowest point: here, its
        // wheel.
        assert!(close(robot.placed("wheel_left").unwrap().bottom(), 0.0));

        // Motors raised on the plate: their wheels do not reach the floor.
        let raised = PLATE.replace("0.07, 0]", "0.07, 0.0395]");
        let robot = build(&raised).unwrap();
        assert_eq!(robot.drive, None);
        assert_eq!(
            robot.notes[0],
            "wheel_left: it is 10 mm above the floor (the lowest point of the robot), so it \
             does not drive"
        );

        // A motor stood up: its wheel lies flat.
        let upright = PLATE.replace(
            "at: [0.05, 0.07, 0] }",
            "at: [0.05, 0.07, 0], turn: [90, 0, 0] }",
        );
        let robot = build(&upright).unwrap();
        assert_eq!(robot.drive, None);
        assert!(
            robot.notes[0].starts_with("wheel_left: its axle does not point across the robot"),
            "{:?}",
            robot.notes
        );
    }

    #[test]
    fn a_caster_reaches_the_floor() {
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

        // A caster lower than the wheels: the real robot would lean.
        let low = format!("{PLATE}caster: {{ part: ball-caster, at: [-0.08, 0, -0.0535] }}\n");
        let robot = build(&low).unwrap();
        assert!(close(origin(&robot, "caster")[2], 0.0));
        assert_eq!(robot.notes.len(), 1);
        assert!(
            robot.notes[0].starts_with("caster: it goes 21 mm below the floor"),
            "{:?}",
            robot.notes
        );
    }

    #[test]
    fn an_arm_on_a_servo_is_on_its_horn() {
        let robot = build(
            "base:     { shape: cylinder, radius: 0.05, height: 0.02 }\n\
             shoulder: { part: mg996r, turn: 90 }\n\
             arm:      { shape: box, size: [0.12, 0.02, 0.005], on: shoulder, at: [0.06, 0, 0] }\n",
        )
        .unwrap();
        // The servo stands on the base's top, turned a quarter; its horn
        // is 0.01 m in front of its origin and 0.042 m above it.
        let shoulder = robot.placed("shoulder").unwrap();
        assert!(close3(shoulder.frame.origin, [0.0, 0.0, 0.02]));
        assert!(close3(shoulder.anchor().origin, [0.0, 0.01, 0.062]));
        // The arm turns with the servo: along y, from its horn.
        let arm = robot.placed("arm").unwrap();
        assert!(close3(arm.frame.origin, [0.0, 0.07, 0.062]));
        assert!(close3(arm.frame.x, [0.0, 1.0, 0.0]));
        assert_eq!(arm.part.name, "box 120 × 20 × 5 mm, PLA");
        // Nothing drives: the arm stays where it is.
        assert_eq!(robot.drive, None);
        assert_eq!(robot.notes, Vec::<String>::new());
        assert!(close(robot.sim_config(false).robot.max_turn, 0.0));
        // The servo is a node: it is asked its angle.
        assert_eq!(
            robot.nodes,
            [PartNode {
                name: "shoulder".to_owned(),
                program: "part: mg996r".to_owned(),
                publishers: vec![],
                subscribers: vec![("/shoulder/angle".to_owned(), "Float64".to_owned())],
            }]
        );
        assert_eq!(robot.topics().joints.as_deref(), Some("/joint_states"));
    }

    #[test]
    fn a_part_on_a_servo_turns_with_its_horn() {
        let robot = build(
            "base:     { shape: cylinder, radius: 0.05, height: 0.02 }\n\
             shoulder: { part: sg90 }\n\
             arm:      { shape: box, size: [0.1, 0.02, 0.004], on: shoulder, at: [0.05, 0, 0], \
                         joint: { start: 90 } }\n\
             hand:     { shape: box, size: [0.02, 0.02, 0.02], on: arm, at: [0.05, 0, 0] }\n",
        )
        .unwrap();
        // The horn's top is 0.0055 m in front of the servo and 0.0265 m
        // above it; the arm, turned a quarter around it, points left.
        let arm = robot.placed("arm").unwrap().frame;
        assert!(close3(arm.origin, [0.0055, 0.05, 0.0465]), "{arm:?}");
        assert!(close3(arm.x, [0.0, 1.0, 0.0]));
        // Placed, it pointed forward.
        let rest = robot.placed("arm").unwrap().rest;
        assert!(close3(rest.origin, [0.0555, 0.0, 0.0465]) && close3(rest.x, [1.0, 0.0, 0.0]));
        // The hand goes with it, on its top.
        assert!(close3(origin(&robot, "hand"), [0.0055, 0.1, 0.0505]));
        // One joint, not written: the servo's, within its travel.
        assert_eq!(robot.joints.len(), 1);
        let joint = &robot.joints[0];
        assert_eq!(joint.key, "arm");
        assert_eq!(joint.kind, JointKind::Revolute);
        assert!(joint.output);
        assert_eq!(joint.ranges, [[-90.0, 90.0]]);
        assert_eq!(joint.values, [90.0]);
        assert!(close3(joint.frame.origin, [0.0055, 0.0, 0.0465]));
        assert!(close3(joint.frame.z, [0.0, 0.0, 1.0]));
        // The simulator turns it: 180° of travel, 60° in 0.1 s.
        let servo = &robot.servos.servos[0];
        assert_eq!(servo.name, "shoulder");
        assert!(close(servo.start, PI / 2.0) && close(servo.max, PI / 2.0));
        assert!(close(servo.speed, PI / 3.0 / 0.1));
        // At 0, the arm and the hand are back where they were placed.
        let look = robot.look();
        let posed = look.posed(&[0.0]);
        let arm = robot.placed("arm").unwrap();
        // The hand has no joint: it stays on the arm as it is now.
        let hand = robot.placed("hand").unwrap();
        let hand_rest = arm.rest.then(&arm.frame.seen(&hand.frame));
        for (key, rest) in [("arm", arm.rest), ("hand", hand_rest)] {
            let placed = robot.placed(key).unwrap();
            let rest = Placed {
                frame: rest,
                ..placed.clone()
            };
            let at_rest: Vec<Block3> = rest.blocks().collect();
            let moved: Vec<&Block3> = posed
                .iter()
                .filter(|block| block.name.starts_with(&format!("{key} ")))
                .collect();
            assert_eq!(moved.len(), at_rest.len());
            for (moved, rest) in moved.iter().zip(&at_rest) {
                assert!(close3(moved.frame.origin, rest.frame.origin), "{key}");
                assert!(close3(moved.frame.x, rest.frame.x), "{key}");
            }
        }
        // The base and the servo do not move.
        assert!(look.moved_by[0].is_empty());
        // In the code: `robot.shoulder.angle`.
        let handle = robot
            .handles()
            .into_iter()
            .find(|handle| handle.name == "shoulder")
            .unwrap();
        assert_eq!(handle.topics["angle"], "/shoulder/angle");
        assert_eq!(handle.topics["joint_states"], "/joint_states");
        assert_eq!(
            (handle.min_angle, handle.max_angle),
            (Some(-90.0), Some(90.0))
        );
    }

    #[test]
    fn a_lidar_on_a_servo_is_a_turret() {
        let robot = build(
            "base:   { shape: box, size: [0.2, 0.15, 0.003] }\n\
             turret: { part: sg90, at: [0.05, 0, 0] }\n\
             lidar:  { part: ld19, on: turret, topics: { scan: front } }\n",
        )
        .unwrap();
        let lidar = &robot.lidars[0];
        assert_eq!(lidar.moved_by, [0]);
        let config = robot.sim_config(false);
        assert_eq!(config.lidars[0].moved_by, [0]);
        assert_eq!(config.servos.servos[0].name, "turret");
        // Renamed, as for any part.
        let robot = build(
            "base:   { shape: box, size: [0.2, 0.15, 0.003] }\n\
             turret: { part: sg90, at: [0.05, 0, 0], topics: { angle: head/turn } }\n",
        )
        .unwrap();
        assert_eq!(robot.servo_topic("turret").as_deref(), Some("/head/turn"));
        assert_eq!(robot.servo_topic("base"), None);
    }

    #[test]
    fn distance_sensors_and_imus_are_nodes() {
        let robot = build(
            "base:  { shape: box, size: [0.2, 0.15, 0.003] }\n\
             sonar: { part: hc-sr04, at: [0.1, 0, 0] }\n\
             tof:   { part: vl53l0x, at: [0, 0.07, 0], turn: [0, 0, 90], \
                      topics: { range: left/range } }\n\
             imu:   { part: mpu-6050 }\n",
        )
        .unwrap();
        // The sonar as its datasheet says: 2 cm to 4 m in a cone of 15°.
        let sonar = &robot.rangers[0];
        assert_eq!(sonar.key, "sonar");
        assert_eq!(
            (sonar.config.range_min, sonar.config.range_max),
            (0.02, 4.0)
        );
        assert!((sonar.config.field_of_view - 15f64.to_radians()).abs() < 1e-12);
        assert_eq!(sonar.config.rate, 16.0);
        // The other looks to the left.
        let tof = &robot.rangers[1];
        assert!((tof.yaw - PI / 2.0).abs() < 1e-9, "{}", tof.yaw);
        assert_eq!(tof.topic("range"), "/left/range");
        assert_eq!(robot.imus[0].rate, IMU_RATE);
        let config = robot.sim_config(false);
        assert_eq!(config.rangers.len(), 2);
        // One node each.
        let nodes: Vec<(&str, &str, &str)> = robot
            .nodes
            .iter()
            .map(|node| {
                let (topic, kind) = &node.publishers[0];
                (node.name.as_str(), topic.as_str(), kind.as_str())
            })
            .collect();
        assert_eq!(
            nodes,
            [
                ("sonar", "/sonar/range", "Range"),
                ("tof", "/left/range", "Range"),
                ("imu", "/imu", "Imu"),
            ]
        );
        let handles = robot.handles();
        assert_eq!(handles[1].topics["range"], "/sonar/range");
        assert_eq!(handles[3].topics["imu"], "/imu");
    }

    #[test]
    fn a_lid_turns_around_its_edge_and_a_drawer_slides() {
        let robot = build(
            "box:    { shape: box, size: [0.1, 0.08, 0.1] }\n\
             lid:    { shape: box, size: [0.1, 0.08, 0.003], \
                       joint: { axis: y, at: [-0.05, 0, 0], start: -90 } }\n\
             drawer: { shape: box, size: [0.08, 0.06, 0.02], at: [0, 0, -0.05], \
                       joint: { type: prismatic, axis: x, range: [0, 0.06], start: 0.04 } }\n",
        )
        .unwrap();
        // The lid stands up on the back edge of the box's top.
        let lid = robot.placed("lid").unwrap().frame;
        assert!(close3(lid.origin, [-0.05, 0.0, 0.15]), "{lid:?}");
        assert!(close3(lid.x, [0.0, 0.0, 1.0]));
        // The drawer is 4 cm out.
        assert!(close3(origin(&robot, "drawer"), [0.04, 0.0, 0.05]));
        let kinds: Vec<JointKind> = robot.joints.iter().map(|joint| joint.kind).collect();
        assert_eq!(kinds, [JointKind::Revolute, JointKind::Prismatic]);
        let lid = &robot.joints[0];
        assert!(!lid.output);
        assert_eq!(lid.ranges, [crate::TURN]);
        assert!(close3(lid.frame.origin, [-0.05, 0.0, 0.1]));
        assert!(close3(lid.frame.z, [0.0, 1.0, 0.0]));
        assert_eq!(robot.joints[1].ranges, [[0.0, 0.06]]);
        // At 0, as placed: the lid lies on the box.
        let shut = build(
            "box: { shape: box, size: [0.1, 0.08, 0.1] }\n\
             lid: { shape: box, size: [0.1, 0.08, 0.003], joint: { axis: y, at: [-0.05, 0, 0] } }\n",
        )
        .unwrap();
        assert!(close3(origin(&shut, "lid"), [0.0, 0.0, 0.1]));
    }

    #[test]
    fn wheels_turn_with_their_motors() {
        let robot = build(PLATE).unwrap();
        let keys: Vec<&str> = robot
            .joints
            .iter()
            .map(|joint| joint.key.as_str())
            .collect();
        assert_eq!(keys, ["wheel_left", "wheel_right"]);
        for joint in &robot.joints {
            assert!(joint.output && joint.kind == JointKind::Revolute);
            assert_eq!(joint.values, [0.0]);
        }
        // Around the shaft: the motor's y, through its origin.
        let motor = robot.placed("motor_left").unwrap().frame;
        let joint = &robot.joints[0];
        assert!(close3(joint.frame.origin, motor.origin));
        assert!(close3(joint.frame.z, motor.y));
    }

    #[test]
    fn mistakes_in_a_joint_are_explained() {
        let arm = "base:     { shape: cylinder, radius: 0.05, height: 0.02 }\n\
                   shoulder: { part: sg90 }\n";
        let on_horn = |joint: &str| {
            error(&format!(
                "{arm}arm: {{ shape: box, size: [0.1, 0.02, 0.004], on: shoulder, joint: {joint} }}\n"
            ))
        };
        let err = on_horn("prismatic");
        assert_eq!(err.code, "KD1209");
        assert!(
            err.message.starts_with(
                "in robot.yaml, `parts: arm`, `joint:`: it is on the output of `shoulder`"
            ),
            "{err}"
        );
        assert_eq!(on_horn("{ axis: x }").code, "KD1209");
        let err = on_horn("{ start: 120 }");
        assert!(
            err.message
                .contains("`turn z` starts at 120°, outside its range [-90, 90]"),
            "{err}"
        );

        let lid = |joint: &str| {
            error(&format!(
                "box: {{ shape: box, size: [0.1, 0.08, 0.1] }}\n\
                 lid: {{ shape: box, size: [0.1, 0.08, 0.003], joint: {joint} }}\n"
            ))
        };
        let err = lid("{ type: cylindrical, range: [[0, 90]] }");
        assert_eq!(err.code, "KD1209");
        assert!(
            err.message
                .contains("does not give one per motion (2: turn z, slide z)"),
            "{err}"
        );
        let err = lid("{ range: [10, -10] }");
        assert!(
            err.message
                .contains("the range of `turn z`, [10, -10], is empty"),
            "{err}"
        );
        let err = lid("{ type: revolute, pitch: 0.002 }");
        assert!(
            err.message.contains("`pitch:` is for a helical joint"),
            "{err}"
        );
        let err = lid("{ at: [0, 0, 0, 1] }");
        assert!(err.message.contains("more than three numbers"), "{err}");
        let err = lid("{ start: [1, 2] }");
        assert!(err.message.contains("`start:` does not give one"), "{err}");

        // The reference does not move.
        let err = error("box: { shape: box, size: [0.1, 0.08, 0.1], joint: revolute }\n");
        assert!(err.message.contains("so it has no `joint:`"), "{err}");
    }

    /// A parallelogram four-bar linkage on a plate: a crank and a rocker
    /// standing along y, 0.04 m long, 0.1 m apart, and a coupler between
    /// their tops, linked to the rocker's top.
    const FOUR_BAR: &str = "
plate:   { shape: box, size: [0.2, 0.15, 0.003] }
crank:   { shape: box, size: [0.04, 0.01, 0.005], at: [-0.05, 0.02], turn: 90, joint: { at: [-0.02, 0, 0], start: 30 } }
coupler: { shape: box, size: [0.1, 0.01, 0.005], on: crank, at: [0.02, -0.05], turn: -90, joint: { at: [-0.05, 0, 0] }, link: { to: rocker, at: [0.02, 0, 0] } }
rocker:  { shape: box, size: [0.04, 0.01, 0.005], at: [0.05, 0.02], turn: 90, joint: { at: [-0.02, 0, 0] } }
";

    #[test]
    fn a_four_bar_linkage_stays_closed_as_its_crank_turns() {
        let robot = build(FOUR_BAR).unwrap();
        assert_eq!(robot.notes, Vec::<String>::new());
        // The crank at 30°, as written; the rocker follows it, and the
        // coupler stays along x: a parallelogram.
        let value = |key: &str| {
            robot
                .joints
                .iter()
                .find(|joint| joint.key == key)
                .unwrap()
                .values[0]
        };
        assert!(close(value("crank"), 30.0));
        assert!((value("rocker") - 30.0).abs() < 1e-6, "{}", value("rocker"));
        let coupler = robot.placed("coupler").unwrap().frame;
        assert!(close3(coupler.x, [1.0, 0.0, 0.0]), "{coupler:?}");
        // Its link is closed: the coupler's end is on the rocker's top.
        assert_eq!(robot.links.len(), 1);
        let link = &robot.links[0];
        assert!(link.closed);
        assert_eq!((link.key.as_str(), link.to.as_str()), ("coupler", "rocker"));
        let rocker = robot.placed("rocker").unwrap().frame;
        let top = rocker.point([0.02, 0.0, 0.005]);
        assert!(close3(link.frame.origin, top), "{:?} {top:?}", link.frame);
        // Three joints, five equations of rank 2: it moves one way, and
        // three equations repeat others (its axes must be parallel).
        assert_eq!(
            robot.mobility,
            Mobility {
                motions: 3,
                equations: 5,
                rank: 2
            }
        );
        assert_eq!(robot.mobility.mobility(), 1);
        assert_eq!(robot.mobility.hyperstatism(), 3);
    }

    #[test]
    fn a_ball_joint_makes_a_linkage_less_hyperstatic() {
        let robot = build(&FOUR_BAR.replace(
            "link: { to: rocker, at: [0.02, 0, 0] }",
            "link: { to: rocker, at: [0.02, 0, 0], type: spherical }",
        ))
        .unwrap();
        assert_eq!(robot.mobility.mobility(), 1);
        assert_eq!(robot.mobility.hyperstatism(), 1);
        assert!(robot.links[0].closed);
    }

    #[test]
    fn a_crank_drives_a_slider() {
        // A crank 0.02 m long, a rod 0.08 m long on its end, and a slider
        // along x on the plate, linked to the rod's other end (1 cm
        // behind the slider's middle).
        let robot = build(
            "plate:  { shape: box, size: [0.2, 0.15, 0.003] }\n\
             crank:  { shape: box, size: [0.02, 0.01, 0.005], at: [-0.05, 0], joint: { at: [-0.01, 0, 0], start: 90 } }\n\
             rod:    { shape: box, size: [0.08, 0.01, 0.005], on: crank, at: [0.05, 0], joint: { at: [-0.04, 0, 0] }, link: { to: slider, at: [-0.01, 0, 0] } }\n\
             slider: { shape: box, size: [0.02, 0.02, 0.01], at: [0.05, 0], joint: { type: prismatic, axis: x, range: [-0.1, 0.1] } }\n",
        )
        .unwrap();
        assert_eq!(robot.notes, Vec::<String>::new());
        // The crank's end goes from x = -0.04 to (-0.06, 0.02); the rod,
        // 0.08 m, ends on the x axis at -0.06 + √(0.08² - 0.02²).
        let slider = robot
            .joints
            .iter()
            .find(|joint| joint.key == "slider")
            .unwrap()
            .values[0];
        let end = -0.06 + (0.08_f64.powi(2) - 0.02_f64.powi(2)).sqrt();
        assert!((slider - (end - 0.04)).abs() < 1e-6, "{slider}");
        assert_eq!(robot.mobility.mobility(), 1);
        assert_eq!(robot.mobility.hyperstatism(), 3);
    }

    #[test]
    fn a_loop_that_cannot_close_says_so() {
        // The rocker cannot turn: the crank cannot either, and both say
        // where they are.
        let stuck = FOUR_BAR.replace(
            "rocker:  { shape: box, size: [0.04, 0.01, 0.005], at: [0.05, 0.02], turn: 90, joint: { at: [-0.02, 0, 0] } }",
            "rocker:  { shape: box, size: [0.04, 0.01, 0.005], at: [0.05, 0.02], turn: 90, joint: { at: [-0.02, 0, 0], range: [-5, 5] } }",
        );
        let robot = build(&stuck).unwrap();
        assert_eq!(robot.notes.len(), 1, "{:?}", robot.notes);
        assert!(
            robot.notes[0].starts_with("coupler: its link to `rocker` does not close the loop")
                || robot.notes[0].starts_with("the loops are closed, but only by moving"),
            "{:?}",
            robot.notes
        );
        // Two joints held in a loop that moves one way: the solver moves
        // them both.
        let both = FOUR_BAR.replace(
            "turn: 90, joint: { at: [-0.02, 0, 0] } }",
            "turn: 90, joint: { at: [-0.02, 0, 0], start: 10 } }",
        );
        let robot = build(&both).unwrap();
        assert_eq!(
            robot.notes,
            [
                "the loops are closed, but only by moving joints away from their `start:`: in \
              a loop, write `start:` on the joints that drive it only"
            ]
        );
        assert!(robot.links[0].closed);
    }

    #[test]
    fn mistakes_in_a_link_are_explained() {
        let err = error(&FOUR_BAR.replace("to: rocker", "to: rockr"));
        assert_eq!(err.code, "KD1207");
        assert!(err.to_string().contains("did you mean `rocker`"), "{err}");
        let err = error(&FOUR_BAR.replace("to: rocker", "to: coupler"));
        assert_eq!(err.code, "KD1210");
        assert!(err.message.contains("it links the part to itself"), "{err}");
        let err =
            error(&FOUR_BAR.replace("at: [0.02, 0, 0] }", "at: [0.02, 0, 0], pitch: 0.001 }"));
        assert_eq!(err.code, "KD1210");
        let err = error(&FOUR_BAR.replace("at: [0.02, 0, 0] }", "at: [0.02, 0, 0, 0] }"));
        assert!(err.message.contains("more than three numbers"), "{err}");
        let err = error("plate: { shape: box, size: [0.2, 0.15, 0.003], link: plate }\n");
        assert!(err.message.contains("so it has no `link:`"), "{err}");
    }

    #[test]
    fn each_link_takes_the_equations_its_joint_does_not_let_move() {
        // A link of each kind on a part that moves as that joint does: its
        // equations are 0 wherever the joint is, and they are six less
        // its motions.
        for kind in JointKind::ALL {
            let motions = kind.motions();
            let values: Vec<f64> = motions
                .iter()
                .enumerate()
                .map(|(i, motion)| {
                    if motion.turns() {
                        20.0 + 7.0 * i as f64
                    } else {
                        0.01 * (i as f64 + 1.0)
                    }
                })
                .collect();
            let link = crate::mechanism::tests_link(kind);
            let seen = kind.moved(&values, PITCH);
            let equations = crate::mechanism::tests_equations(&link, &seen);
            assert_eq!(equations.len(), 6 - motions.len(), "{kind}");
            assert!(
                equations.iter().all(|value| value.abs() < 1e-9),
                "{kind}: {equations:?}"
            );
        }
    }

    #[test]
    fn a_lidar_that_leans_says_so() {
        let robot = build(&ROBOT.replace(
            "at: [0.04, 0, 0.05],",
            "at: [0.04, 0, 0.05], turn: [0, 30, 0],",
        ))
        .unwrap();
        assert_eq!(
            robot.notes,
            ["lidar: it leans, but the simulator scans a flat plane all the same"]
        );
    }

    fn error(yaml: &str) -> PartError {
        build(yaml).unwrap_err()
    }

    #[test]
    fn mistakes_are_explained() {
        let err = Assembly::build(&IndexMap::new(), Library::builtin()).unwrap_err();
        assert_eq!(err.code, "KD1206");
        assert!(
            err.to_string().contains("the first one is the reference"),
            "{err}"
        );

        let base = "base: { part: chassis-2wd-acrylic }\n";
        let err = error(&format!("{base}lidar: {{ part: rplidar-a2 }}\n"));
        assert_eq!(err.code, "KD1203");
        assert!(
            err.message.starts_with("in robot.yaml, `parts: lidar`: "),
            "{err}"
        );

        let err = error(&format!(
            "{base}pi: {{ part: raspberry-pi-4b, power: base }}\n"
        ));
        assert_eq!(err.code, "KD1205");
        assert!(
            err.message.contains(
                "`power: base` is a chassis (chassis-2wd-acrylic), not a battery or a regulator"
            ),
            "{err}"
        );
        let err = error(&format!(
            "{base}lidar: {{ part: rplidar-a1 }}\nmotor: {{ part: tt-motor-1-48, power: lidar }}\n"
        ));
        assert!(
            err.message
                .ends_with("not a battery, a regulator or a motor driver"),
            "{err}"
        );

        let err = error(&format!(
            "{base}driver: {{ part: l298n }}\nmotor: {{ part: tt-motor-1-48, on: drvier }}\n"
        ));
        assert_eq!(err.code, "KD1207");
        assert_eq!(err.fix.as_deref(), Some("did you mean `driver`?"));

        let err = error(&format!(
            "{base}caster: {{ part: ball-caster, at: back }}\n"
        ));
        assert_eq!(err.code, "KD1207");
        assert!(
            err.to_string()
                .contains("top, motor_left, motor_right, caster"),
            "{err}"
        );

        let err = error(&format!(
            "{base}lidar: {{ part: rplidar-a1, topics: {{ scn: front }} }}\n"
        ));
        assert_eq!(err.code, "KD1204");
        assert!(err.to_string().contains("it has no topic `scn`"), "{err}");
        let err = error(&format!(
            "{base}motor: {{ part: tt-motor-1-48, topics: {{ cmd_vel: go }} }}\n"
        ));
        assert!(err.message.ends_with("it has no topics"), "{err}");

        let err = error(&format!("{base}front-lidar: {{ part: rplidar-a1 }}\n"));
        assert_eq!(err.code, "KD1204");

        let err = error("base: { part: chassis-2wd-acrylic, at: [0, 0, 0.1] }\n");
        assert_eq!(err.code, "KD1204");
        assert!(err.message.contains("it is the reference"), "{err}");
        assert!(err.fix.unwrap().contains("Remove `at:`"));

        let err = error(&format!("{base}plate: {{ part: l298n, shape: box }}\n"));
        assert!(
            err.message.ends_with("it has both `part:` and `shape:`"),
            "{err}"
        );
        let err = error(&format!("{base}plate: {{ at: [0, 0] }}\n"));
        assert!(err.message.contains("it says neither"), "{err}");
        let err = error(&format!(
            "{base}pi: {{ part: raspberry-pi-4b, material: pla }}\n"
        ));
        assert!(
            err.message
                .ends_with("`material:` is for a basic shape (`shape:`)"),
            "{err}"
        );
        let err = error(&format!("{base}plate: {{ shape: box, radius: 0.01 }}\n"));
        assert_eq!(err.code, "KD1204");
        assert!(
            err.message
                .ends_with("a box needs `size:`, three sizes above 0"),
            "{err}"
        );
        let err = error(&format!(
            "{base}pi: {{ part: raspberry-pi-4b, at: [0, 0, 0, 1] }}\n"
        ));
        assert!(err.message.ends_with("`at:` has 4 numbers"), "{err}");

        let err = error(&format!(
            "{base}a: {{ shape: sphere, radius: 0.01, on: b }}\n\
             b: {{ shape: sphere, radius: 0.01, on: a }}\n"
        ));
        assert_eq!(err.code, "KD1208");
        assert!(
            err.message.ends_with("in a loop: `a` on `b` on `a`"),
            "{err}"
        );
        let err = error(&format!(
            "{base}a: {{ shape: sphere, radius: 0.01, on: a }}\n"
        ));
        assert_eq!(err.code, "KD1208");
        assert!(err.message.ends_with("it is on itself (`on: a`)"), "{err}");
    }

    #[test]
    fn an_adjustable_regulator_gives_the_voltage_it_is_set_to() {
        let robot = build(&format!(
            "{}\
             driver: {{ part: tb6612fng, power: regulator }}\n\
             battery: {{ part: lipo-2s-2200 }}\n\
             regulator: {{ part: lm2596, power: battery, voltage: 6 }}\n",
            PLATE
                .replace("0.07, 0] }", "0.07, 0], power: driver }")
                .replace("turn: 180 }", "turn: 180, power: driver }")
        ))
        .unwrap();
        let drive = robot.drive.unwrap();
        // 6 V less 2 × 0.5 Ω × 0.16 A = 5.84 V on 6 V motors.
        assert!(
            close(drive.voltage, 6.0 - 2.0 * 0.5 * 0.16),
            "{}",
            drive.voltage_why
        );

        // A motor on a battery, without a driver.
        let robot = build(&format!(
            "{}battery: {{ part: lipo-2s-2200 }}\n",
            PLATE
                .replace("0.07, 0] }", "0.07, 0], power: battery }")
                .replace("turn: 180 }", "turn: 180, power: battery }")
        ))
        .unwrap();
        let drive = robot.drive.unwrap();
        assert!(close(drive.voltage, 7.4), "{}", drive.voltage);
        assert_eq!(
            drive.voltage_why,
            "7.4 V from the battery `battery`, without a driver, on 6 V motors"
        );
    }
}

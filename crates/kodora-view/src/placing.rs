//! Where a part dropped on the robot goes, as robot.yaml says it: on the
//! part under the pointer, against the face under it, on a grid of 5 mm.
//!
//! On a top a part stands on its bottom, under a bottom it hangs from it.
//! Against a side, a sensor looks out of it and a motor's shaft comes out
//! of it, as they are fixed on a real robot; any other part puts its
//! bottom against it. A motor takes a free motor mount of a chassis kit, a
//! caster its caster mount, a wheel the shaft of a motor, and a motor's
//! or a driver's only possible power source powers it.

use kodora_parts::{Assembly, At, Entry, Kind, Part, Placed};
use kodora_sim::{Block3, Form3, Frame3};
use serde_json::Value;

use crate::parts_edit;

/// Parts are placed on a grid of this many millimeters, or of 1 mm where
/// 5 would put them off the face.
const SNAP_MM: f64 = 5.0;
/// A part snapped on a face stays this far inside its edges (m).
const MARGIN: f64 = 0.001;
/// The name of the first part, the reference the others are fixed on.
pub(crate) const BASE: &str = "base";

/// The face under the pointer.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Hit {
    /// The part it is a face of.
    pub key: String,
    /// The block it is a face of, in the robot's frame.
    pub block: Block3,
    /// The point under the pointer, in the robot's frame.
    pub point: [f64; 3],
    /// Out of the face, of length 1.
    pub normal: [f64; 3],
}

/// What a part is placed on.
pub(crate) struct Target<'a> {
    /// The robot; `None` while robot.yaml has no parts: the part dropped
    /// becomes its base.
    pub robot: Option<&'a Assembly>,
    /// The face under the pointer, if it is on the robot.
    pub hit: Option<&'a Hit>,
    /// The parts being moved: their mounts are free, a wheel moved frees
    /// its motor.
    pub moved: &'a [String],
    /// How the part was turned, in the robot's frame, when it is copied
    /// or moved: it stays so on a face that faces the same way.
    pub was: Option<Frame3>,
}

/// Where a part dropped on the robot goes, as robot.yaml says it.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Placement {
    /// Its name in `parts:`.
    pub key: String,
    /// Its entry: its part or its shape, and where it is.
    pub entry: Entry,
}

impl Placement {
    /// The fields of its line in robot.yaml, in the order they are
    /// written: `{ part: …, on: …, at: [x, y], turn: 180, power: … }`.
    pub fn fields(&self) -> Vec<(String, Value)> {
        parts_edit::fields(&self.entry)
    }

    /// Where it goes, as shown while it is dragged: `on: motor_left`,
    /// `at: [0.04, 0]  turn: 180`.
    pub fn hint(&self) -> String {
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

/// `meters` on a grid of `step` millimeters. Counted in whole millimeters,
/// so that robot.yaml gets `0.045` and not `0.04500000001`.
pub(crate) fn snap(meters: f64, step: f64) -> f64 {
    let millimeters = (meters * 1000.0 / step).round() * step;
    millimeters / 1000.0
}

/// A length in whole millimeters, rounded up, for robot.yaml.
pub(crate) fn millimeters(meters: f64) -> f64 {
    // Less a hair: 0.011 m is not 11.000000001 mm, so not 12.
    (meters * 1000.0 - 1e-6).ceil() / 1000.0
}

/// The name a part gets in `parts:`, before it is made unique.
pub(crate) fn key_for(part: &Part) -> &'static str {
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

/// Where the part `part` of `entry` (before it is placed), named `key`,
/// goes on `target`, or why it cannot go there.
pub(crate) fn placement(
    entry: Entry,
    part: &Part,
    key: String,
    target: &Target,
) -> Result<Placement, String> {
    let Some(robot) = target.robot else {
        return Ok(Placement { key, entry });
    };
    let mut entry = entry;
    let hit = target
        .hit
        .ok_or("drop it on a part of the robot: it goes against the face under the pointer")?;
    let holder = robot
        .placed(&hit.key)
        .ok_or_else(|| format!("robot.yaml has no part `{}`", hit.key))?;
    match part.kind {
        Kind::Wheel => {
            // On the motor (or the servo) under the pointer, else on the
            // closest motor without a wheel.
            let under = matches!(holder.part.kind, Kind::Motor | Kind::Servo)
                && !has_wheel(robot, &holder.key, target.moved);
            let motor = if under {
                Some(holder.key.as_str())
            } else {
                free_motor(robot, hit.point, target.moved)
            };
            let motor = motor.ok_or(
                "a wheel goes on the shaft of a motor that has none: put a motor on the robot \
                 first",
            )?;
            entry.on = Some(motor.to_owned());
        }
        Kind::Motor | Kind::Caster => {
            let prefix = if part.kind == Kind::Motor {
                "motor_"
            } else {
                "caster"
            };
            match free_mount(robot, holder, prefix, hit.point, target.moved) {
                Some(mount) => {
                    entry.on = holder.on.as_ref().map(|_| holder.key.clone());
                    entry.at = Some(At::Mount(mount));
                }
                None => against(&mut entry, part, robot, holder, hit, target.was),
            }
        }
        _ => against(&mut entry, part, robot, holder, hit, target.was),
    }
    entry.power = power_for(robot, part.kind);
    Ok(Placement { key, entry })
}

/// The first of parts copied or moved, placed again on `target`: what
/// powers it stays, and how it is turned on a face that faces the same
/// way (`target.was`).
pub(crate) fn again(
    first: &Entry,
    part: &Part,
    key: String,
    target: &Target,
) -> Result<Placement, String> {
    let mut entry = first.clone();
    (entry.on, entry.at, entry.turn) = (None, None, None);
    let power = entry.power.take();
    let mut placement = placement(entry, part, key, target)?;
    placement.entry.power = placement.entry.power.take().or(power);
    Ok(placement)
}

/// Writes in `entry` that its part is on `holder`, against the face of
/// `hit`: turned to the face, its nearest point on it, on the grid.
fn against(
    entry: &mut Entry,
    part: &Part,
    robot: &Assembly,
    holder: &Placed,
    hit: &Hit,
    was: Option<Frame3>,
) {
    let normal = hit.normal;
    let mut axes = match was {
        Some(was) if dot(was.z, normal) > 0.999 => Frame3 {
            origin: [0.0; 3],
            ..was
        },
        _ => facing(part.kind, normal),
    };
    // On a top or under a bottom, a motor's shaft goes outward: to the
    // left on the left of the robot, to the right on its right.
    if part.kind == Kind::Motor && normal[2].abs() > 0.7 {
        let middle = robot.reference().anchor();
        let side = middle.seen(&Frame3::standing(hit.point, 0.0)).origin[1];
        if dot(axes.y, middle.y) * side < 0.0 {
            axes.x = scale(axes.x, -1.0);
            axes.y = scale(axes.y, -1.0);
        }
    }
    // Its nearest point on the face, not in it: a motor's body is below
    // its shaft.
    let offset = millimeters(-behind(part, &axes, normal));

    // Where on the face, from the holder's anchor, along its axes: each
    // along the face on the grid, while it stays on the face.
    let anchor = holder.part.anchor();
    let local = holder.frame.seen(&Frame3::standing(hit.point, 0.0)).origin;
    let across = [
        dot(normal, holder.frame.x),
        dot(normal, holder.frame.y),
        dot(normal, holder.frame.z),
    ];
    let mut at: [f64; 3] = std::array::from_fn(|i| local[i] - anchor[i]);
    let point = |at: [f64; 3]| {
        holder
            .frame
            .point(std::array::from_fn(|i| anchor[i] + at[i]))
    };
    for i in 0..3 {
        if across[i].abs() > 0.01 {
            continue;
        }
        for step in [SNAP_MM, 1.0] {
            let mut tried = at;
            tried[i] = snap(at[i], step);
            if on_face(&hit.block, point(tried), normal) {
                at = tried;
                break;
            }
        }
    }
    let origin = add(point(at), scale(normal, offset));
    let world = Frame3 { origin, ..axes };
    entry.on = holder.on.as_ref().map(|_| holder.key.clone());
    entry.at = None;
    parts_edit::place(entry, holder, holder.frame, world);
}

/// How a part of `kind` is turned against a face whose outside is
/// `normal` (the robot's frame): its axes, at the origin.
fn facing(kind: Kind, normal: [f64; 3]) -> Frame3 {
    const UP: [f64; 3] = [0.0, 0.0, 1.0];
    const FORWARD: [f64; 3] = [1.0, 0.0, 0.0];
    // `v` along the face.
    let along = |v: [f64; 3]| normalized(add(v, scale(normal, -dot(v, normal))));
    let side = normal[2].abs() <= 0.7;
    let (x, y, z) = match kind {
        // A sensor looks out of a side, standing up.
        Kind::Distance | Kind::Camera | Kind::Bumper if side => {
            let z = along(UP);
            (normal, cross(z, normal), z)
        }
        // A motor's shaft comes out of it, standing up.
        Kind::Motor if side => {
            let z = along(UP);
            (cross(normal, z), normal, z)
        }
        // Any other part puts its bottom against the face, its x forward
        // as far as the face allows.
        _ => {
            let reference = if dot(FORWARD, normal).abs() > 0.9 {
                UP
            } else {
                FORWARD
            };
            let x = along(reference);
            (x, cross(normal, x), normal)
        }
    };
    Frame3 {
        origin: [0.0; 3],
        x,
        y,
        z,
    }
}

/// How far `part`, turned as `axes`, goes behind its origin toward
/// `normal`'s back (m, 0 or less): a motor's body is below its shaft.
fn behind(part: &Part, axes: &Frame3, normal: [f64; 3]) -> f64 {
    part.shape
        .iter()
        .flat_map(|block| {
            let (form, frame) = block.solid();
            let block = Block3 {
                name: String::new(),
                form,
                frame,
                color: [0; 3],
            };
            block.points()
        })
        .map(|point| dot(axes.direction(point), normal))
        .fold(0.0, f64::min)
}

/// Whether `point` (the robot's frame) is on the face of `block` whose
/// outside is `normal`, at least [`MARGIN`] inside its edges, or in the
/// middle of a face too narrow for that. Only boxes and cylinders are
/// measured.
fn on_face(block: &Block3, point: [f64; 3], normal: [f64; 3]) -> bool {
    let frame = &block.frame;
    let local = frame.seen(&Frame3::standing(point, 0.0)).origin;
    let across = [
        dot(normal, frame.x),
        dot(normal, frame.y),
        dot(normal, frame.z),
    ];
    let within = |value: f64, low: f64, high: f64| {
        if high - low < 2.0 * MARGIN {
            (value - (low + high) / 2.0).abs() < 1e-6
        } else {
            value >= low + MARGIN - 1e-9 && value <= high - MARGIN + 1e-9
        }
    };
    match block.form {
        Form3::Box { size } => (0..3).all(|i| {
            let (low, high) = if i == 2 {
                (0.0, size[2])
            } else {
                (-size[i] / 2.0, size[i] / 2.0)
            };
            across[i].abs() > 0.01 || within(local[i], low, high)
        }),
        Form3::Cylinder { radius, height } => {
            if across[2].abs() > 0.99 {
                local[0].hypot(local[1]) <= radius - MARGIN
            } else {
                within(local[2], 0.0, height)
            }
        }
        _ => true,
    }
}

/// Whether the motor `motor` of `robot` has a wheel, but one moved.
fn has_wheel(robot: &Assembly, motor: &str, moved: &[String]) -> bool {
    robot.parts.iter().any(|other| {
        other.part.kind == Kind::Wheel
            && other.on.as_deref() == Some(motor)
            && !moved.contains(&other.key)
    })
}

/// The motor of `robot` without a wheel closest to `point`.
fn free_motor<'a>(robot: &'a Assembly, point: [f64; 3], moved: &[String]) -> Option<&'a str> {
    robot
        .parts
        .iter()
        .filter(|placed| {
            placed.part.kind == Kind::Motor
                && !moved.contains(&placed.key)
                && !has_wheel(robot, &placed.key, moved)
        })
        .min_by(|a, b| distance(a.frame.origin, point).total_cmp(&distance(b.frame.origin, point)))
        .map(|placed| placed.key.as_str())
}

/// The mount of `holder` whose name starts with `prefix` that no part
/// uses (but those moved), closest to `point`.
fn free_mount(
    robot: &Assembly,
    holder: &Placed,
    prefix: &str,
    point: [f64; 3],
    moved: &[String],
) -> Option<String> {
    let used = |name: &str| {
        robot.parts.iter().any(|placed| {
            placed.on.as_deref() == Some(holder.key.as_str())
                && !moved.contains(&placed.key)
                && robot
                    .entries
                    .get(&placed.key)
                    .is_some_and(|entry| entry.at == Some(At::Mount(name.to_owned())))
        })
    };
    let away = |at: [f64; 3]| distance(holder.frame.point(at), point);
    holder
        .part
        .mounts
        .iter()
        .filter(|(name, _)| name.starts_with(prefix) && !used(name))
        .min_by(|(_, a), (_, b)| away(a.at()).total_cmp(&away(b.at())))
        .map(|(name, _)| name.clone())
}

/// What powers a part of `kind` dropped on `robot`: of the kinds of
/// parts that can, in order (a servo's servo driver, then a regulator,
/// then a battery), the first the robot has, if it has only one of it.
fn power_for(robot: &Assembly, kind: Kind) -> Option<String> {
    let sources = parts_edit::power_sources(kind);
    let have = |source: Kind| {
        robot
            .parts
            .iter()
            .filter(move |placed| placed.part.kind == source)
    };
    let source = sources
        .iter()
        .find(|source| have(**source).next().is_some())?;
    let mut found = have(*source);
    match (found.next(), found.next()) {
        (Some(only), None) => Some(only.key.clone()),
        _ => None,
    }
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn scale(a: [f64; 3], factor: f64) -> [f64; 3] {
    a.map(|value| value * factor)
}

fn normalized(a: [f64; 3]) -> [f64; 3] {
    let length = dot(a, a).sqrt();
    if length < 1e-12 {
        a
    } else {
        scale(a, 1.0 / length)
    }
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    let d = add(a, scale(b, -1.0));
    dot(d, d).sqrt()
}

#[cfg(test)]
mod tests {
    use kodora_parts::{Library, Turn};
    use kodora_project::config::Robot;
    use serde_json::json;

    use super::*;

    /// The robot of this robot.yaml's `parts:`.
    fn robot(parts: &str) -> Assembly {
        let tmp = tempfile::tempdir().unwrap();
        let yaml = format!("name: test\nparts:\n{parts}nodes:\n  brain:\n    use: avoid\n");
        Robot::parse(&yaml, tmp.path()).unwrap().parts.unwrap()
    }

    /// The face of the part `key` of `robot` at `point` (the robot's
    /// frame), whose outside is `normal`.
    fn hit(robot: &Assembly, key: &str, point: [f64; 3], normal: [f64; 3]) -> Hit {
        let placed = robot.placed(key).unwrap();
        // The block whose surface the point is the closest to.
        let block = placed
            .blocks()
            .min_by(|a, b| {
                let gap = |block: &Block3| {
                    let local = block.frame.seen(&Frame3::standing(point, 0.0)).origin;
                    let middle = block
                        .frame
                        .seen(&Frame3::standing(block.center(), 0.0))
                        .origin;
                    distance(local, middle)
                };
                gap(a).total_cmp(&gap(b))
            })
            .unwrap();
        Hit {
            key: key.to_owned(),
            block,
            point,
            normal,
        }
    }

    /// The part `id` of the library placed on `robot` at `hit`.
    fn place(robot: &Assembly, id: &str, hit: Option<&Hit>) -> Result<Placement, String> {
        let part = Library::builtin().get(id).unwrap();
        let entry = Entry {
            part: Some(id.to_owned()),
            ..Entry::default()
        };
        let target = Target {
            robot: Some(robot),
            hit,
            moved: &[],
            was: None,
        };
        placement(entry, part, key_for(part).to_owned(), &target)
    }

    const ROVER: &str = "  base: { part: chassis-2wd-acrylic }
  motor_left: { part: tt-motor-1-48, at: motor_left }
  motor_right: { part: tt-motor-1-48, at: motor_right }
  wheel_left: { part: wheel-65mm, on: motor_left }
  wheel_right: { part: wheel-65mm, on: motor_right }
";

    const PLATE: &str = "  plate: { shape: box, size: [0.2, 0.15, 0.003] }
";

    /// The point `[x, y]` of the top of `robot`'s reference.
    fn top(robot: &Assembly, [x, y]: [f64; 2]) -> [f64; 3] {
        robot.reference().anchor().point([x, y, 0.0])
    }

    #[test]
    fn a_part_stands_on_a_top_on_the_grid() {
        let rover = robot(ROVER);
        let on = hit(
            &rover,
            "base",
            top(&rover, [-0.0412, 0.0274]),
            [0.0, 0.0, 1.0],
        );
        let pi = place(&rover, "raspberry-pi-4b", Some(&on)).unwrap();
        assert_eq!(pi.key, "computer");
        assert_eq!(pi.hint(), "at: [-0.04, 0.025]");
        assert_eq!(
            pi.fields(),
            vec![
                ("part".to_owned(), json!("raspberry-pi-4b")),
                ("at".to_owned(), json!([-0.04, 0.025])),
            ]
        );
        let refused = place(&rover, "raspberry-pi-4b", None).unwrap_err();
        assert_eq!(
            refused,
            "drop it on a part of the robot: it goes against the face under the pointer"
        );
        // A caster goes on the chassis's caster mount, while it is free.
        let caster = place(&rover, "ball-caster", Some(&on)).unwrap();
        assert_eq!(caster.entry.at, Some(At::Mount("caster".to_owned())));
        // The motor mounts are taken: a motor stands on the top, lifted
        // on its body, turned around on the right.
        let right = hit(&rover, "base", top(&rover, [0.0, -0.05]), [0.0, 0.0, 1.0]);
        let motor = place(&rover, "jga25-370-encoder", Some(&right)).unwrap();
        assert_eq!(motor.hint(), "at: [0, -0.05, 0.013]  turn: 180");
        // Each motor has its wheel.
        let refused = place(&rover, "wheel-65mm", Some(&on)).unwrap_err();
        assert!(
            refused.starts_with("a wheel goes on the shaft of a motor"),
            "{refused}"
        );
        // Even a second chassis kit can go on the robot.
        assert!(place(&rover, "chassis-4wd-acrylic", Some(&on)).is_ok());
    }

    #[test]
    fn a_motor_takes_a_free_mount_and_its_only_driver() {
        let chassis = robot(
            "  base: { part: chassis-2wd-acrylic }\n  driver: { part: l298n, at: [-0.06, 0] }\n",
        );
        let right = hit(
            &chassis,
            "base",
            top(&chassis, [0.0, -0.05]),
            [0.0, 0.0, 1.0],
        );
        let motor = place(&chassis, "tt-motor-1-48", Some(&right)).unwrap();
        assert_eq!(motor.hint(), "at: motor_right  power: driver");
        let left = hit(
            &chassis,
            "base",
            top(&chassis, [0.0, 0.05]),
            [0.0, 0.0, 1.0],
        );
        let motor = place(&chassis, "tt-motor-1-48", Some(&left)).unwrap();
        assert_eq!(motor.entry.at, Some(At::Mount("motor_left".to_owned())));
        // Without a robot, any part starts one, where it is.
        let part = Library::builtin().get("chassis-2wd-acrylic").unwrap();
        let entry = Entry {
            part: Some(part.id.clone()),
            ..Entry::default()
        };
        let empty = Target {
            robot: None,
            hit: None,
            moved: &[],
            was: None,
        };
        let first = placement(entry, part, BASE.to_owned(), &empty).unwrap();
        assert_eq!(
            first.fields(),
            vec![("part".to_owned(), json!("chassis-2wd-acrylic"))]
        );
    }

    #[test]
    fn against_a_side_a_sensor_looks_out_and_a_motor_shaft_comes_out() {
        let plate = robot(PLATE);
        let middle = top(&plate, [0.0, 0.0]);
        // The front of the plate, 1.5 mm under its top.
        let front = hit(
            &plate,
            "plate",
            [middle[0] + 0.1, middle[1] + 0.0123, middle[2] - 0.0015],
            [1.0, 0.0, 0.0],
        );
        let sensor = place(&plate, "hc-sr04", Some(&front)).unwrap();
        // Its board against the face, in its middle (too thin for the
        // grid), on the grid across it.
        assert_eq!(sensor.hint(), "at: [0.101, 0.01, -0.002]");
        assert_eq!(sensor.entry.turn, None);
        let built = with(&plate, &sensor);
        let placed = built.placed("distance").unwrap();
        assert!(placed.frame.x[0] > 0.99, "it looks forward");

        // The left side: a motor's shaft comes out of it, to the left.
        let left = hit(
            &plate,
            "plate",
            [middle[0] + 0.03, middle[1] + 0.075, middle[2] - 0.0015],
            [0.0, 1.0, 0.0],
        );
        let motor = place(&plate, "tt-motor-1-48", Some(&left)).unwrap();
        let built = with(&plate, &motor);
        let placed = built.placed("motor").unwrap();
        assert!(placed.frame.y[1] > 0.99, "{:?}", placed.frame);
        assert!(placed.frame.z[2] > 0.99, "{:?}", placed.frame);
        // Its body against the side, outside the plate.
        let body = placed.blocks().next().unwrap();
        assert!(
            body.points()
                .iter()
                .all(|p| p[1] >= middle[1] + 0.075 - 1e-6)
        );

        // Any other part puts its bottom against a side: a box on the
        // right side lies along it.
        let right = hit(
            &plate,
            "plate",
            [middle[0], middle[1] - 0.075, middle[2] - 0.0015],
            [0.0, -1.0, 0.0],
        );
        let tried = Entry {
            shape: Some("box".to_owned()),
            size: Some(vec![0.04, 0.02, 0.01]),
            ..Entry::default()
        };
        let part = kodora_parts::shape_part("box", &tried_sizes(&tried), Default::default(), None)
            .unwrap();
        let target = Target {
            robot: Some(&plate),
            hit: Some(&right),
            moved: &[],
            was: None,
        };
        let bar = placement(tried, &part, "box".to_owned(), &target).unwrap();
        assert_eq!(bar.entry.at, Some(At::Point(vec![0.0, -0.075, -0.002])));
        assert_eq!(bar.entry.turn, Some(Turn::Angles([90.0, 0.0, 0.0])));
    }

    #[test]
    fn under_a_plate_a_part_hangs_and_a_motor_keeps_its_shaft_outward() {
        let plate = robot(PLATE);
        let middle = top(&plate, [0.0, 0.0]);
        let under = |y: f64| {
            hit(
                &plate,
                "plate",
                [middle[0] + 0.05, middle[1] + y, middle[2] - 0.003],
                [0.0, 0.0, -1.0],
            )
        };
        for (y, side) in [(0.06, 1.0), (-0.06, -1.0)] {
            let motor = place(&plate, "tt-motor-1-48", Some(&under(y))).unwrap();
            let built = with(&plate, &motor);
            let frame = built.placed("motor").unwrap().frame;
            assert!(frame.z[2] < -0.99, "upside down: {frame:?}");
            assert!(frame.y[1] * side > 0.99, "shaft outward: {frame:?}");
            // All of it under the plate (the robot stands on the motor now).
            let body = built.placed("motor").unwrap().blocks().next().unwrap();
            let plate = built.reference().blocks().next().unwrap();
            assert!(body.top() <= plate.bottom() + 1e-6, "{}", body.top());
            assert!(body.top() > plate.bottom() - 0.002, "{}", body.top());
        }
    }

    #[test]
    fn a_wheel_goes_on_the_motor_under_the_pointer() {
        let half = robot(
            "  base: { part: chassis-2wd-acrylic }
  motor_left: { part: tt-motor-1-48, at: motor_left }
  motor_right: { part: tt-motor-1-48, at: motor_right }
",
        );
        let motor = half.placed("motor_right").unwrap();
        let on = hit(&half, "motor_right", motor.frame.origin, [0.0, -1.0, 0.0]);
        let wheel = place(&half, "wheel-65mm", Some(&on)).unwrap();
        assert_eq!(wheel.hint(), "on: motor_right");
        // On the base, the closest motor.
        let base = hit(&half, "base", top(&half, [0.0, 0.05]), [0.0, 0.0, 1.0]);
        let wheel = place(&half, "wheel-65mm", Some(&base)).unwrap();
        assert_eq!(wheel.hint(), "on: motor_left");
    }

    #[test]
    fn a_part_moved_keeps_its_turn_on_a_face_the_same_way() {
        let rover = robot(&format!(
            "{ROVER}  lidar: {{ part: rplidar-a1, at: [0.02, 0], turn: 30 }}\n"
        ));
        let lidar = rover.placed("lidar").unwrap();
        let elsewhere = hit(&rover, "base", top(&rover, [-0.04, 0.0]), [0.0, 0.0, 1.0]);
        let moved = ["lidar".to_owned()];
        let target = Target {
            robot: Some(&rover),
            hit: Some(&elsewhere),
            moved: &moved,
            was: Some(lidar.frame),
        };
        let part = &lidar.part;
        let lidar = again(&rover.entries["lidar"], part, "lidar".to_owned(), &target).unwrap();
        assert_eq!(lidar.hint(), "at: [-0.04, 0]  turn: 30");
        // A motor moved keeps its mount free for itself.
        let motor = rover.placed("motor_left").unwrap();
        let moved = ["motor_left".to_owned(), "wheel_left".to_owned()];
        let target = Target {
            robot: Some(&rover),
            hit: Some(&elsewhere),
            moved: &moved,
            was: Some(motor.frame),
        };
        let back = again(
            &rover.entries["motor_left"],
            &motor.part,
            "motor_left".to_owned(),
            &target,
        )
        .unwrap();
        assert_eq!(back.entry.at, Some(At::Mount("motor_left".to_owned())));
    }

    #[test]
    fn lengths_are_written_as_people_write_them() {
        assert_eq!(snap(0.0412, 5.0), 0.04);
        assert_eq!(snap(-0.0274, 5.0), -0.025);
        assert_eq!(snap(0.0451, 5.0), 0.045);
        assert_eq!(snap(-0.0015, 1.0), -0.002);
        assert_eq!(parts_edit::number(snap(0.0451, 5.0)).to_string(), "0.045");
        assert_eq!(millimeters(0.0105), 0.011);
        assert_eq!(millimeters(0.011), 0.011);
    }

    /// The robot with the part placed.
    fn with(robot: &Assembly, placement: &Placement) -> Assembly {
        let mut entries = robot.entries.clone();
        entries.insert(placement.key.clone(), placement.entry.clone());
        Assembly::build(&entries, Library::builtin()).unwrap()
    }

    fn tried_sizes(entry: &Entry) -> kodora_parts::Sizes {
        kodora_parts::Sizes {
            size: entry.size.clone(),
            radius: entry.radius,
            height: entry.height,
            tube: entry.tube,
        }
    }
}

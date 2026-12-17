//! Changes to a robot made of parts, worked out before robot.yaml is
//! changed: an entry's fields as robot.yaml writes them, the parts fixed
//! on a part (removed and copied with it), a part turned on itself, and a
//! copy of a part with what is on it, as it is or mirrored across the
//! reference (the second motor of a car, with its wheel).

use kodora_parts::{Assembly, At, Entry, JointSpec, Kind, LinkSpec, Numbers, Placed, Turn};
use kodora_project::edit::Change;
use kodora_sim::Frame3;
use serde_json::{Map, Value, json};

/// A number for robot.yaml: `0` rather than `0.0`.
pub(crate) fn number(value: f64) -> Value {
    if value.fract() == 0.0 {
        json!(value as i64)
    } else {
        json!(value)
    }
}

/// `meters` to the hundredth of a millimeter: a place worked out (a
/// mirror image) is written as people write it, `0.045` and not
/// `0.04500000000001`.
pub(crate) fn round(meters: f64) -> f64 {
    let rounded = (meters * 1e5).round() / 1e5;
    // -0 is 0.
    if rounded == 0.0 { 0.0 } else { rounded }
}

/// The fields of `entry` as robot.yaml writes them, in their order:
/// `{ part: …, on: …, at: [x, y], turn: 180, power: … }`.
pub(crate) fn fields(entry: &Entry) -> Vec<(String, Value)> {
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
    if let Some(material) = entry.material {
        add("material", json!(material));
    }
    if let Some(color) = entry.color {
        add("color", json!(color));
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
    if let Some(joint) = &entry.joint {
        add("joint", joint_value(joint));
    }
    if let Some(link) = &entry.link {
        add("link", link_value(link));
    }
    if let Some(power) = &entry.power {
        add("power", json!(power));
    }
    if let Some(voltage) = entry.voltage {
        add("voltage", number(voltage));
    }
    if let Some(port) = &entry.port {
        add("port", json!(port));
    }
    if !entry.topics.is_empty() {
        let topics: Map<String, Value> = entry
            .topics
            .iter()
            .map(|(from, to)| (from.clone(), json!(to)))
            .collect();
        add("topics", Value::Object(topics));
    }
    fields
}

/// `joint:` as robot.yaml writes it: `revolute` when it says only which
/// joint, else `{ type: …, axis: …, at: […], range: […], start: …, pitch: … }`.
pub(crate) fn joint_value(joint: &JointSpec) -> Value {
    if joint.is_short() {
        return json!(joint.kind().name());
    }
    let numbers = |values: &[f64]| Value::Array(values.iter().map(|v| number(*v)).collect());
    let mut map = Map::new();
    if let Some(kind) = joint.kind {
        map.insert("type".to_owned(), json!(kind.name()));
    }
    if let Some(axis) = joint.axis {
        map.insert("axis".to_owned(), json!(axis));
    }
    if let Some(at) = &joint.at {
        map.insert("at".to_owned(), numbers(at));
    }
    match &joint.range {
        Some(Numbers::One(range)) => {
            map.insert("range".to_owned(), numbers(range));
        }
        Some(Numbers::Each(ranges)) => {
            let each = ranges.iter().map(|range| numbers(range)).collect();
            map.insert("range".to_owned(), Value::Array(each));
        }
        None => {}
    }
    match &joint.start {
        Some(Numbers::One(start)) => {
            map.insert("start".to_owned(), number(*start));
        }
        Some(Numbers::Each(starts)) => {
            map.insert("start".to_owned(), numbers(starts));
        }
        None => {}
    }
    if let Some(pitch) = joint.pitch {
        map.insert("pitch".to_owned(), number(pitch));
    }
    Value::Object(map)
}

/// `link:` as robot.yaml writes it: `rocker` when it says only the part,
/// else `{ to: …, type: …, axis: …, at: […], pitch: … }`.
pub(crate) fn link_value(link: &LinkSpec) -> Value {
    if link.is_short() {
        return json!(link.to);
    }
    let mut map = Map::new();
    map.insert("to".to_owned(), json!(link.to));
    if let Some(kind) = link.kind {
        map.insert("type".to_owned(), json!(kind.name()));
    }
    if let Some(axis) = link.axis {
        map.insert("axis".to_owned(), json!(axis));
    }
    if let Some(at) = &link.at {
        let at = at.iter().map(|value| number(*value)).collect();
        map.insert("at".to_owned(), Value::Array(at));
    }
    if let Some(pitch) = link.pitch {
        map.insert("pitch".to_owned(), number(pitch));
    }
    Value::Object(map)
}

/// The changes that make the entry `key` of robot.yaml, now `old`, into
/// `new`: a field set for each one that changed, removed for each one
/// that went.
pub(crate) fn changes(key: &str, old: &Entry, new: &Entry) -> Vec<Change> {
    let (before, after) = (fields(old), fields(new));
    let get = |fields: &[(String, Value)], name: &str| {
        fields
            .iter()
            .find(|(field, _)| field == name)
            .map(|(_, value)| value.clone())
    };
    Entry::FIELDS
        .iter()
        .filter_map(|field| {
            let (field, key) = ((*field).to_owned(), key.to_owned());
            match (get(&before, &field), get(&after, &field)) {
                (old, Some(value)) if old.as_ref() != Some(&value) => {
                    Some(Change::SetPartField { key, field, value })
                }
                (Some(_), None) => Some(Change::RemovePartField { key, field }),
                _ => None,
            }
        })
        .collect()
}

/// The kinds of parts that can power a part of `kind`: a motor's driver,
/// a driver's battery or regulator, a servo's servo driver (or a
/// regulator, a battery), a computer's regulator, a regulator's battery.
pub(crate) fn power_sources(kind: Kind) -> &'static [Kind] {
    match kind {
        Kind::Motor => &[Kind::Driver],
        Kind::Driver | Kind::ServoDriver => &[Kind::Battery, Kind::Regulator],
        Kind::Servo => &[Kind::ServoDriver, Kind::Regulator, Kind::Battery],
        Kind::Computer | Kind::Microcontroller => &[Kind::Regulator, Kind::Battery],
        Kind::Regulator => &[Kind::Battery],
        _ => &[],
    }
}

/// The part `key` of `robot` and every part fixed on it, down to the
/// last: those on it first, then those on them. Empty when `robot` has
/// no part `key`; every part for the reference.
pub(crate) fn subtree(robot: &Assembly, key: &str) -> Vec<String> {
    if robot.placed(key).is_none() {
        return Vec::new();
    }
    let mut keys = vec![key.to_owned()];
    let mut next = 0;
    // `Assembly::build` refuses parts on each other in a loop: this ends.
    while let Some(holder) = keys.get(next).cloned() {
        keys.extend(
            robot
                .parts
                .iter()
                .filter(|placed| placed.on.as_deref() == Some(holder.as_str()))
                .map(|placed| placed.key.clone()),
        );
        next += 1;
    }
    keys
}

/// The `turn:` of a part turned as `angles` (degrees around x, then y,
/// then z): none for no turn, one number for a turn around z alone.
pub(crate) fn turn_of(angles: [f64; 3]) -> Option<Turn> {
    match angles {
        [x, y, z] if x == 0.0 && y == 0.0 && z == 0.0 => None,
        [x, y, z] if x == 0.0 && y == 0.0 => Some(Turn::Around(z)),
        angles => Some(Turn::Angles(angles)),
    }
}

/// The `turn:` of the part of `entry` once it is turned by `degrees`
/// around its own z: a part standing on a plate turns on the plate, where
/// it stands.
pub(crate) fn turned_on_itself(entry: &Entry, degrees: f64) -> Option<Turn> {
    let now = Frame3::turned([0.0; 3], entry.turn.map_or([0.0; 3], Turn::angles));
    let turned = now.then(&Frame3::turned([0.0; 3], [0.0, 0.0, degrees]));
    turn_of(turned.angles())
}

/// A name for a copy of the part `key`: `key` itself when it is free,
/// else with the first free number (`motor_2` gives `motor_3`). `taken`:
/// the names robot.yaml already has; `chosen`: those of the other copies.
fn free_name(key: &str, taken: &dyn Fn(&str) -> bool, chosen: &[String]) -> String {
    let free = |name: &str| !taken(name) && !chosen.iter().any(|other| other == name);
    if free(key) {
        return key.to_owned();
    }
    let stem = match key.rsplit_once('_') {
        Some((stem, number)) if number.parse::<u32>().is_ok() => stem,
        _ => key,
    };
    (2..)
        .map(|number| format!("{stem}_{number}"))
        .find(|name| free(name))
        .unwrap_or_else(|| key.to_owned())
}

/// `name` with `left` and `right` swapped: the name of its mirror image.
fn swapped(name: &str) -> String {
    if name.contains("left") {
        name.replace("left", "right")
    } else {
        name.replace("right", "left")
    }
}

/// The entries of the part `key` of `robot` and of the parts on it, under
/// new names (`renamed` gives a free name for a part's key and the names
/// already chosen), the one of `key` first. Inside the copy, each part is
/// on the copy of its part; renamed topics are left out (two lidars
/// cannot both publish `/front/scan`).
fn copied(
    robot: &Assembly,
    key: &str,
    renamed: impl Fn(&str, &[String]) -> String,
) -> Vec<(String, Entry)> {
    let keys = subtree(robot, key);
    let mut names: Vec<String> = Vec::new();
    for old in &keys {
        let name = renamed(old, &names);
        names.push(name);
    }
    let new_name = |old: &str| {
        keys.iter()
            .position(|key| key == old)
            .map(|index| names[index].clone())
    };
    keys.iter()
        .zip(&names)
        .filter_map(|(old, name)| {
            let mut entry = robot.entries.get(old)?.clone();
            if old != key {
                entry.on = entry.on.as_deref().and_then(new_name);
            }
            // A link inside the copy goes to the copy of its part; a link
            // out of it would close another loop: it is left out.
            entry.link = entry.link.and_then(|link| {
                let to = new_name(&link.to)?;
                Some(LinkSpec { to, ..link })
            });
            entry.topics.clear();
            Some((name.clone(), entry))
        })
        .collect()
}

/// A copy of the part `key` of `robot` and of the parts on it, still
/// where they are: their entries under free names (`taken`: the names
/// robot.yaml already has), the copy of `key` first.
pub(crate) fn copy(
    robot: &Assembly,
    key: &str,
    taken: &dyn Fn(&str) -> bool,
) -> Vec<(String, Entry)> {
    copied(robot, key, |old, chosen| free_name(old, taken, chosen))
}

/// The mirror image of the part `key` of `robot` and of the parts on it,
/// across the plane of the reference's x and z: its other side. Their
/// entries under free names (`left` and `right` swapped), the one of
/// `key` first, on the same part as `key` (at its mirrored mount, when it
/// has one: `motor_right` for `motor_left`).
///
/// A mirror image is not a part turned (a left hand is not a right hand
/// turned over): each part is turned so that it looks the same seen in
/// the mirror. A motor or a wheel keeps its shaft outward, turned half
/// around; the others keep facing forward.
pub(crate) fn mirrored(
    robot: &Assembly,
    key: &str,
    taken: &dyn Fn(&str) -> bool,
) -> Result<Vec<(String, Entry)>, String> {
    let reference = robot.reference();
    if key == reference.key {
        return Err(format!(
            "`{key}` is the reference: the other parts are mirrored across it"
        ));
    }
    let root = robot
        .placed(key)
        .ok_or_else(|| format!("robot.yaml has no part `{key}`"))?;
    let half_turn = matches!(root.part.kind, Kind::Motor | Kind::Wheel);
    let mirror = |frame: &Frame3| {
        let seen = reference.frame.seen(frame);
        let flip = |[x, y, z]: [f64; 3]| [x, -y, z];
        let minus = |[x, y, z]: [f64; 3]| [-x, -y, -z];
        let (x, y, z) = (flip(seen.x), flip(seen.y), flip(seen.z));
        // Flipped, its axes would be left-handed: one of them turns back.
        let (x, y) = if half_turn {
            (minus(x), y)
        } else {
            (x, minus(y))
        };
        let mirrored = Frame3 {
            origin: flip(seen.origin),
            x,
            y,
            z,
        };
        reference.frame.then(&mirrored)
    };
    // Where it is placed, before its joint moves it: the copy is placed
    // there, and its joint moves it as the joint says.
    let image = mirror(&root.rest);
    let moved = (0..3).any(|i| (image.origin[i] - root.rest.origin[i]).abs() > 0.001);
    if !moved {
        return Err(format!(
            "`{key}` is in the middle of `{}`: its mirror image is where it is",
            reference.key
        ));
    }

    let mut entries = copied(robot, key, |old, chosen| {
        free_name(&swapped(old), taken, chosen)
    });
    // A link is where the parts are when every joint is at 0: mirrored,
    // it would not be.
    for (_, entry) in &mut entries {
        entry.link = None;
    }
    let olds = subtree(robot, key);
    // Where each copy is, in the robot's frame, by its new name: moved by
    // its joint, as the parts on it are placed on it.
    let mut frames: Vec<(String, Frame3)> = Vec::new();
    for ((name, entry), old) in entries.iter_mut().zip(&olds) {
        let placed = robot
            .placed(old)
            .ok_or_else(|| format!("robot.yaml has no part `{old}`"))?;
        frames.push((name.clone(), mirror(&placed.frame)));
        let world = mirror(&placed.rest);
        // The part it is on: the same as before for the first, else the
        // copy of its part, already placed (those on it come after it).
        let holder_key = placed.on.as_deref().unwrap_or(&reference.key);
        let holder = robot
            .placed(holder_key)
            .ok_or_else(|| format!("robot.yaml has no part `{holder_key}`"))?;
        let holder_frame = match &entry.on {
            Some(on) if old != key => frames
                .iter()
                .find(|(name, _)| name == on)
                .map_or(holder.frame, |(_, frame)| *frame),
            _ => holder.frame,
        };
        place(entry, holder, holder_frame, world);
    }
    Ok(entries)
}

/// Writes in `entry` where its part is, at `world` (in the robot's
/// frame), on the part `holder`, now at `holder_frame`: its mirrored
/// mount when `entry` was at a mount and the part has the mount of the
/// other side right there, else a point from the holder's anchor.
pub(crate) fn place(entry: &mut Entry, holder: &Placed, holder_frame: Frame3, world: Frame3) {
    let near = |frame: &Frame3| frame.origin.iter().all(|value| value.abs() < 1e-6);
    if let Some(At::Mount(name)) = &entry.at {
        let other = swapped(name);
        if let Some(mount) = holder.part.mounts.get(&other) {
            let at = holder_frame.then(&Frame3::turned(mount.at(), mount.turn()));
            let local = at.seen(&world);
            if near(&local) {
                entry.at = Some(At::Mount(other));
                entry.turn = turn_of(local.angles());
                return;
            }
        }
    }
    let local = holder_frame.seen(&world);
    let anchor = holder.part.anchor();
    let at: Vec<f64> = (0..3).map(|i| round(local.origin[i] - anchor[i])).collect();
    entry.at = match at.as_slice() {
        [x, y, z] if *x == 0.0 && *y == 0.0 && *z == 0.0 => None,
        [x, y, z] if *z == 0.0 => Some(At::Point(vec![*x, *y])),
        _ => Some(At::Point(at)),
    };
    entry.turn = turn_of(local.angles());
}

#[cfg(test)]
mod tests {
    use kodora_project::config::Robot;

    use super::*;

    /// The robot of this robot.yaml's `parts:`.
    fn robot(parts: &str) -> Assembly {
        let tmp = tempfile::tempdir().unwrap();
        let yaml = format!("name: test\nparts:\n{parts}nodes:\n  brain:\n    use: avoid\n");
        let robot = Robot::parse(&yaml, tmp.path()).unwrap();
        robot.parts.unwrap()
    }

    /// The robot with these entries added.
    fn with(robot: &Assembly, added: &[(String, Entry)]) -> Assembly {
        let tmp = tempfile::tempdir().unwrap();
        let library = kodora_parts::Library::load(tmp.path()).unwrap();
        let mut entries = robot.entries.clone();
        for (key, entry) in added {
            entries.insert(key.clone(), entry.clone());
        }
        Assembly::build(&entries, &library).unwrap()
    }

    fn nothing_taken(_: &str) -> bool {
        false
    }

    /// Whether two frames are the same, to a micrometer.
    fn same(a: &Frame3, b: &Frame3) -> bool {
        [(a.origin, b.origin), (a.x, b.x), (a.y, b.y), (a.z, b.z)]
            .iter()
            .all(|(u, v)| (0..3).all(|i| (u[i] - v[i]).abs() < 1e-6))
    }

    const CAR: &str = "  base: { part: chassis-2wd-acrylic }
  motor_left: { part: tt-motor-1-48, at: motor_left }
  wheel_left: { part: wheel-65mm, on: motor_left }
  lidar: { part: rplidar-a1, at: [0.02, 0] }
";

    #[test]
    fn a_part_takes_the_parts_on_it_along() {
        let car = robot(CAR);
        assert_eq!(subtree(&car, "motor_left"), ["motor_left", "wheel_left"]);
        assert_eq!(subtree(&car, "lidar"), ["lidar"]);
        assert_eq!(subtree(&car, "base").len(), 4);
        assert!(subtree(&car, "nothing").is_empty());
    }

    #[test]
    fn a_part_turns_on_itself() {
        let mut entry = Entry::default();
        assert_eq!(turned_on_itself(&entry, 90.0), Some(Turn::Around(90.0)));
        entry.turn = Some(Turn::Around(180.0));
        assert_eq!(turned_on_itself(&entry, 180.0), None);
        // A servo lying on its side turns around its own axis, not the
        // robot's vertical.
        entry.turn = Some(Turn::Angles([90.0, 0.0, 0.0]));
        let turned = turned_on_itself(&entry, 90.0).unwrap();
        let frame = Frame3::turned([0.0; 3], turned.angles());
        let expected = Frame3::turned([0.0; 3], [90.0, 0.0, 0.0])
            .then(&Frame3::turned([0.0; 3], [0.0, 0.0, 90.0]));
        assert!(same(&frame, &expected), "{turned:?}");
    }

    #[test]
    fn a_copy_takes_new_names_and_keeps_its_parts_on_it() {
        let car = robot(CAR);
        let taken = |name: &str| car.entries.contains_key(name);
        let copy = copy(&car, "motor_left", &taken);
        let names: Vec<&str> = copy.iter().map(|(name, _)| name.as_str()).collect();
        assert_eq!(names, ["motor_left_2", "wheel_left_2"]);
        assert_eq!(copy[1].1.on.as_deref(), Some("motor_left_2"));
        // Still at the mount: placing it is for the one who copies.
        assert_eq!(copy[0].1.at, Some(At::Mount("motor_left".to_owned())));
        assert_eq!(
            free_name("motor_2", &|name| name == "motor_2", &[]),
            "motor_3"
        );
    }

    #[test]
    fn the_second_motor_is_the_mirror_image_of_the_first() {
        let car = robot(CAR);
        let taken = |name: &str| car.entries.contains_key(name);
        let image = mirrored(&car, "motor_left", &taken).unwrap();
        // The kit's other mount, turned as the kit says: nothing to add.
        assert_eq!(image[0].0, "motor_right");
        assert_eq!(image[0].1.at, Some(At::Mount("motor_right".to_owned())));
        assert_eq!(image[0].1.turn, None);
        assert_eq!(image[1].0, "wheel_right");
        assert_eq!(image[1].1.on.as_deref(), Some("motor_right"));
        assert_eq!((&image[1].1.at, image[1].1.turn), (&None, None));
        // Built, the car now drives: a wheel on a motor on each side.
        let both = with(&car, &image);
        assert!(both.drive.is_some(), "{:?}", both.notes);
        let left = both.placed("wheel_left").unwrap().frame;
        let right = both.placed("wheel_right").unwrap().frame;
        assert!((left.origin[1] + right.origin[1]).abs() < 1e-6);
        assert!((left.origin[0] - right.origin[0]).abs() < 1e-6);
    }

    #[test]
    fn a_part_mirrored_faces_the_same_way() {
        let parts = "  plate: { shape: box, size: [0.2, 0.15, 0.003] }
  mast: { shape: cylinder, radius: 0.005, height: 0.05, at: [0.04, 0.05], turn: 30 }
  lidar: { part: rplidar-a1, on: mast }
";
        let masts = robot(parts);
        let taken = |name: &str| masts.entries.contains_key(name);
        let image = mirrored(&masts, "mast", &taken).unwrap();
        assert_eq!(image[0].0, "mast_2");
        assert_eq!(image[0].1.at, Some(At::Point(vec![0.04, -0.05])));
        // Turned the other way, as a mirror shows it.
        assert_eq!(image[0].1.turn, Some(Turn::Around(-30.0)));
        assert_eq!(image[1].0, "lidar_2");
        assert_eq!(image[1].1.on.as_deref(), Some("mast_2"));
        assert_eq!((&image[1].1.at, image[1].1.turn), (&None, None));
        let built = with(&masts, &image);
        let lidar = built.placed("lidar_2").unwrap().frame;
        assert!(lidar.x[0] > 0.8, "{lidar:?}");

        // In the middle, or the reference: no mirror image.
        let middle = "  plate: { shape: box, size: [0.2, 0.15, 0.003] }
  mast: { shape: cylinder, radius: 0.005, height: 0.05, at: [0.04, 0] }
";
        let middle = robot(middle);
        assert!(mirrored(&middle, "mast", &nothing_taken).is_err());
        assert!(mirrored(&middle, "plate", &nothing_taken).is_err());
    }

    #[test]
    fn a_changed_entry_is_changed_field_by_field() {
        let car = robot(CAR);
        let old = car.entries["lidar"].clone();
        let mut new = old.clone();
        new.at = Some(At::Point(vec![0.03, 0.01]));
        new.turn = Some(Turn::Around(90.0));
        let found = changes("lidar", &old, &new);
        assert_eq!(found.len(), 2, "{found:?}");
        assert!(matches!(&found[0], Change::SetPartField { field, .. } if field == "at"));
        assert!(matches!(&found[1], Change::SetPartField { field, .. } if field == "turn"));
        let back = changes("lidar", &new, &old);
        assert!(matches!(&back[1], Change::RemovePartField { field, .. } if field == "turn"));
        assert!(changes("lidar", &old, &old).is_empty());
    }
}

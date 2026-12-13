//! A joint moved with the pointer in the Build tab: the part selected is
//! dragged, and its joint turns or slides to follow the pointer, within
//! its range. Its frame stays where it is: it is on the part the moving
//! part is on.

use kodora_parts::{Entry, Joint, JointKind, JointSpec, Motion, Numbers};
use kodora_sim::Frame3;

/// What the pointer moves of a joint: a slide when it has one (on its
/// plane when it slides on one), else its turn around its axis, else its
/// first turn. The card's sliders move the others.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum Handle {
    /// The motion of index `motion` turns around the axis `axis` of the
    /// joint's frame (0: x, 1: y, 2: z).
    Turn { motion: usize, axis: usize },
    /// The motion of index `motion` slides along the axis `axis`.
    Slide { motion: usize, axis: usize },
    /// The motions of index `x` and `y` slide on the joint's plane, square
    /// to its z.
    Plane { x: usize, y: usize },
}

impl Handle {
    /// What the pointer moves of a joint of `kind`; nothing for a fixed one.
    pub fn of(kind: JointKind) -> Option<Handle> {
        let motions = kind.motions();
        let find = |wanted: Motion| motions.iter().position(|motion| *motion == wanted);
        if let (Some(x), Some(y)) = (find(Motion::Slide(0)), find(Motion::Slide(1))) {
            return Some(Handle::Plane { x, y });
        }
        if let Some((motion, axis)) =
            motions
                .iter()
                .enumerate()
                .find_map(|(index, motion)| match motion {
                    Motion::Slide(axis) => Some((index, *axis)),
                    Motion::Turn(_) => None,
                })
        {
            return Some(Handle::Slide { motion, axis });
        }
        if let Some(motion) = find(Motion::Turn(2)) {
            return Some(Handle::Turn { motion, axis: 2 });
        }
        motions
            .iter()
            .enumerate()
            .find_map(|(index, motion)| match motion {
                Motion::Turn(axis) => Some(Handle::Turn {
                    motion: index,
                    axis: *axis,
                }),
                Motion::Slide(_) => None,
            })
    }
}

/// A joint being moved with the pointer.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Posing {
    /// The key of the part that moves.
    pub key: String,
    pub kind: JointKind,
    /// The joint's frame, in the robot's frame.
    pub frame: Frame3,
    pub handle: Handle,
    /// Where each motion is now (degrees or meters), and its limits.
    pub values: Vec<f64>,
    pub ranges: Vec<[f64; 2]>,
    /// Where the pointer was on the handle at the last move: an angle
    /// (radians), a length along the axis, or a point of the plane.
    last: Option<[f64; 2]>,
}

impl Posing {
    /// Starts moving `joint`, the pointer's ray from `eye` along `dir` (in
    /// the robot's frame). `None` when it does not move.
    pub fn start(joint: &Joint, eye: [f64; 3], dir: [f64; 3]) -> Option<Posing> {
        let handle = Handle::of(joint.kind)?;
        let mut posing = Posing {
            key: joint.key.clone(),
            kind: joint.kind,
            frame: joint.frame,
            handle,
            values: joint.values.clone(),
            ranges: joint.ranges.clone(),
            last: None,
        };
        posing.last = posing.reading(eye, dir);
        Some(posing)
    }

    /// Follows the pointer, its ray now from `eye` along `dir`: the joint
    /// moves as much as the pointer did on the handle. Returns whether it
    /// moved.
    pub fn follow(&mut self, eye: [f64; 3], dir: [f64; 3]) -> bool {
        let Some(now) = self.reading(eye, dir) else {
            return false;
        };
        let Some(last) = self.last.replace(now) else {
            return false;
        };
        let before = self.values.clone();
        match self.handle {
            Handle::Turn { motion, .. } => {
                // The shorter way round: the pointer turning past half a
                // turn goes on turning.
                let mut delta = now[0] - last[0];
                delta -= (delta / std::f64::consts::TAU).round() * std::f64::consts::TAU;
                self.add(motion, delta.to_degrees());
            }
            Handle::Slide { motion, .. } => self.add(motion, now[0] - last[0]),
            Handle::Plane { x, y } => {
                self.add(x, now[0] - last[0]);
                self.add(y, now[1] - last[1]);
            }
        }
        self.values != before
    }

    /// Adds `delta` to the motion `index`, within its range.
    fn add(&mut self, index: usize, delta: f64) {
        if let (Some(value), Some(range)) = (self.values.get_mut(index), self.ranges.get(index)) {
            *value = (*value + delta).clamp(range[0], range[1]);
        }
    }

    /// Where the pointer's ray is on the handle; `None` where it does not
    /// meet it (a plane seen edge-on, an axis seen end-on).
    fn reading(&self, eye: [f64; 3], dir: [f64; 3]) -> Option<[f64; 2]> {
        let frame = &self.frame;
        let axes = [frame.x, frame.y, frame.z];
        let origin = frame.origin;
        match self.handle {
            Handle::Turn { axis, .. } => {
                // Angles are measured from the next axis toward the one
                // after it: from x toward y around z.
                let (u, v) = (axes[(axis + 1) % 3], axes[(axis + 2) % 3]);
                let point = on_plane(eye, dir, origin, axes[axis])?;
                let away = sub(point, origin);
                Some([dot(away, v).atan2(dot(away, u)), 0.0])
            }
            Handle::Slide { axis, .. } => {
                let along = closest_on_line(eye, dir, origin, axes[axis])?;
                Some([along, 0.0])
            }
            Handle::Plane { .. } => {
                let point = on_plane(eye, dir, origin, frame.z)?;
                let away = sub(point, origin);
                Some([dot(away, frame.x), dot(away, frame.y)])
            }
        }
    }
}

/// `entry` with its joint at `values` (a joint of `kind`): turns to the
/// tenth of a degree, slides to the tenth of a millimeter. A joint at 0
/// that says nothing more is not written.
pub(crate) fn posed(entry: &Entry, kind: JointKind, values: &[f64]) -> Entry {
    let rounded: Vec<f64> = kind
        .motions()
        .iter()
        .zip(values)
        .map(|(motion, value)| {
            let step = if motion.turns() { 10.0 } else { 1e4 };
            let value = (value * step).round() / step;
            // -0 is 0.
            if value == 0.0 { 0.0 } else { value }
        })
        .collect();
    let mut spec = entry.joint.clone().unwrap_or_default();
    let still = rounded.iter().all(|value| *value == 0.0);
    spec.start = (!still).then(|| Numbers::of(rounded));
    let mut entry = entry.clone();
    entry.joint = (spec != JointSpec::default()).then_some(spec);
    entry
}

/// Where the ray from `eye` along `dir` meets the plane through `origin`
/// square to `normal`; `None` when it runs along it or away from it.
fn on_plane(eye: [f64; 3], dir: [f64; 3], origin: [f64; 3], normal: [f64; 3]) -> Option<[f64; 3]> {
    let facing = dot(dir, normal);
    if facing.abs() < 0.05 {
        return None;
    }
    let t = dot(sub(origin, eye), normal) / facing;
    (t > 0.0).then(|| add(eye, scale(dir, t)))
}

/// How far along the line through `origin`, along `axis` (of length 1),
/// is the point of it closest to the ray from `eye` along `dir`; `None`
/// when the line is seen end-on.
fn closest_on_line(eye: [f64; 3], dir: [f64; 3], origin: [f64; 3], axis: [f64; 3]) -> Option<f64> {
    let between = sub(origin, eye);
    let b = dot(axis, dir);
    let square = 1.0 - b * b;
    if square < 0.01 {
        return None;
    }
    Some((b * dot(dir, between) - dot(axis, between)) / square)
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn scale(a: [f64; 3], factor: f64) -> [f64; 3] {
    a.map(|value| value * factor)
}

#[cfg(test)]
mod tests {
    use kodora_parts::{Axis, PITCH, axes_along};

    use super::*;

    fn joint(kind: JointKind, frame: Frame3, values: Vec<f64>, ranges: Vec<[f64; 2]>) -> Joint {
        Joint {
            key: "arm".to_owned(),
            kind,
            output: false,
            ranges,
            values,
            pitch: PITCH,
            frame,
        }
    }

    /// The ray from 1 m above `point`, looking down.
    fn above(point: [f64; 2]) -> ([f64; 3], [f64; 3]) {
        ([point[0], point[1], 1.0], [0.0, 0.0, -1.0])
    }

    #[test]
    fn each_joint_is_moved_by_its_slide_or_its_turn() {
        assert_eq!(Handle::of(JointKind::Fixed), None);
        assert_eq!(
            Handle::of(JointKind::Revolute),
            Some(Handle::Turn { motion: 0, axis: 2 })
        );
        assert_eq!(
            Handle::of(JointKind::Cylindrical),
            Some(Handle::Slide { motion: 1, axis: 2 })
        );
        assert_eq!(
            Handle::of(JointKind::Planar),
            Some(Handle::Plane { x: 0, y: 1 })
        );
        assert_eq!(
            Handle::of(JointKind::Universal),
            Some(Handle::Turn { motion: 0, axis: 0 })
        );
        assert_eq!(
            Handle::of(JointKind::Spherical),
            Some(Handle::Turn { motion: 2, axis: 2 })
        );
    }

    #[test]
    fn a_revolute_joint_follows_the_pointer_around_it() {
        let hinge = joint(
            JointKind::Revolute,
            Frame3::standing([0.1, 0.0, 0.0], 0.0),
            vec![10.0],
            vec![[-90.0, 90.0]],
        );
        let (eye, dir) = above([0.2, 0.0]);
        let mut posing = Posing::start(&hinge, eye, dir).unwrap();
        // A quarter turn of the pointer around the hinge.
        let (eye, dir) = above([0.1, 0.1]);
        assert!(posing.follow(eye, dir));
        // 10° + 90°, but not past its end.
        assert!((posing.values[0] - 90.0).abs() < 1e-9);
        // Back the other way, past the start, step by step.
        for (point, value) in [
            ([0.2, -0.1], -45.0),
            ([0.1, -0.1], -90.0),
            ([0.0, -0.1], -90.0),
        ] {
            let (eye, dir) = above(point);
            posing.follow(eye, dir);
            assert!(
                (posing.values[0] - value).abs() < 1e-9,
                "{:?}",
                posing.values
            );
        }
    }

    #[test]
    fn a_prismatic_joint_follows_the_pointer_along_its_axis() {
        // Along x, seen from above.
        let slide = joint(
            JointKind::Prismatic,
            Frame3::default().then(&axes_along(Axis::X)),
            vec![0.0],
            vec![[0.0, 0.06]],
        );
        let (eye, dir) = above([0.01, 0.02]);
        let mut posing = Posing::start(&slide, eye, dir).unwrap();
        let (eye, dir) = above([0.04, 0.05]);
        assert!(posing.follow(eye, dir));
        assert!(
            (posing.values[0] - 0.03).abs() < 1e-9,
            "{:?}",
            posing.values
        );
        // Not past its end.
        let (eye, dir) = above([0.5, 0.0]);
        posing.follow(eye, dir);
        assert!((posing.values[0] - 0.06).abs() < 1e-9);
        // Seen end-on, it waits.
        let mut stuck = Posing::start(&slide, [1.0, 0.0, 0.0], [-1.0, 0.0, 0.0]).unwrap();
        assert!(!stuck.follow([1.0, 0.1, 0.0], [-1.0, 0.0, 0.0]));
    }

    #[test]
    fn a_planar_joint_follows_the_pointer_on_its_plane() {
        let plane = joint(
            JointKind::Planar,
            Frame3::default(),
            vec![0.0, 0.0, 0.0],
            vec![[-0.05, 0.05], [-0.05, 0.05], [-180.0, 180.0]],
        );
        let (eye, dir) = above([0.0, 0.0]);
        let mut posing = Posing::start(&plane, eye, dir).unwrap();
        let (eye, dir) = above([0.02, -0.01]);
        assert!(posing.follow(eye, dir));
        assert!((posing.values[0] - 0.02).abs() < 1e-9);
        assert!((posing.values[1] + 0.01).abs() < 1e-9);
        assert_eq!(posing.values[2], 0.0);
    }

    #[test]
    fn a_joint_moved_is_written_as_people_write_it() {
        let entry = Entry {
            shape: Some("box".to_owned()),
            size: Some(vec![0.1, 0.02, 0.004]),
            ..Entry::default()
        };
        let turned = posed(&entry, JointKind::Revolute, &[45.04]);
        let spec = turned.joint.clone().unwrap();
        assert_eq!(spec.start, Some(Numbers::One(45.0)));
        assert_eq!(spec.kind, None);
        // Back at 0, it says nothing more: no `joint:`.
        assert_eq!(posed(&turned, JointKind::Revolute, &[-0.01]).joint, None);
        // A prismatic joint keeps its type; slides to the tenth of a mm.
        let mut drawer = entry.clone();
        drawer.joint = Some(JointSpec {
            kind: Some(JointKind::Prismatic),
            ..JointSpec::default()
        });
        let out = posed(&drawer, JointKind::Prismatic, &[0.012_34]);
        assert_eq!(
            out.joint.as_ref().unwrap().start,
            Some(Numbers::One(0.0123))
        );
        let back = posed(&out, JointKind::Prismatic, &[0.0]);
        assert!(back.joint.unwrap().is_short());
    }
}

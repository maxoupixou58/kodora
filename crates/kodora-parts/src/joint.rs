//! How a part moves on the part it is on: its joint, one of the eleven of
//! kinematic diagrams (ISO 3952), written `joint:` in robot.yaml.
//!
//! ```yaml
//! lid:    { shape: box, size: [0.1, 0.08, 0.003], at: [0, 0, 0.04], joint: { axis: y, at: [-0.05, 0, 0], start: -30 } }
//! drawer: { shape: box, size: [0.08, 0.06, 0.02], joint: { type: prismatic, axis: x, range: [0, 0.06], start: 0.02 } }
//! arm:    { shape: box, size: [0.1, 0.02, 0.004], on: shoulder, at: [0.05, 0, 0], joint: { start: 45 } }
//! ```
//!
//! - The joint is where the part is placed (`at:`, `turn:`), or at the
//!   point of the part its own `at:` gives (in meters, in the part's
//!   frame: a lid turns around its edge); its axis is the z of the part
//!   placed (`axis:` takes x or y instead).
//! - Each joint has its motions: a revolute joint turns around its axis,
//!   a prismatic joint slides along it, a spherical joint turns around
//!   x, y and z… `range:` gives the limits of each, in degrees for a turn
//!   and in meters for a slide (`[min, max]`, or one per motion);
//!   `start:` where it is (one number, or one per motion).
//! - A part on a motor or a servo turns with its output: a revolute joint
//!   around the shaft or the horn, without writing it. Its `joint:` gives
//!   only `start:` and `range:` (a servo's range is its travel).

use std::fmt;

use kodora_sim::Frame3;
use serde::de::{self, Deserializer, IntoDeserializer, MapAccess, Visitor};
use serde::{Deserialize, Serialize};

use crate::Axis;

/// A slide's range when `range:` says nothing (m).
pub const SLIDE: [f64; 2] = [-0.05, 0.05];
/// A turn's range when `range:` says nothing (degrees).
pub const TURN: [f64; 2] = [-180.0, 180.0];
/// A helical joint's pitch when `pitch:` says nothing: 1 mm a turn.
pub const PITCH: f64 = 0.001;

/// The joints of kinematic diagrams (ISO 3952), from the one that lets
/// nothing move to the one that lets five motions.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum JointKind {
    Fixed,
    Revolute,
    Prismatic,
    Cylindrical,
    Helical,
    Spherical,
    Universal,
    Planar,
    SphereCylinder,
    CylinderPlane,
    SpherePlane,
}

/// One motion of a joint, along or around an axis of the joint's frame
/// (0: x, 1: y, 2: z; z is the joint's axis).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Motion {
    /// Turns around the axis, in degrees.
    Turn(usize),
    /// Slides along the axis, in meters.
    Slide(usize),
}

impl Motion {
    /// What it is called: `turn z`, `slide x`.
    pub fn name(self) -> String {
        let axis = |index: usize| ["x", "y", "z"][index.min(2)];
        match self {
            Motion::Turn(axis_index) => format!("turn {}", axis(axis_index)),
            Motion::Slide(axis_index) => format!("slide {}", axis(axis_index)),
        }
    }

    /// Its range when `range:` says nothing.
    pub fn range(self) -> [f64; 2] {
        match self {
            Motion::Turn(_) => TURN,
            Motion::Slide(_) => SLIDE,
        }
    }

    /// Whether it turns (degrees), not slides (meters).
    pub fn turns(self) -> bool {
        matches!(self, Motion::Turn(_))
    }
}

impl JointKind {
    /// Every joint, in the order the window lists them.
    pub const ALL: [JointKind; 11] = [
        JointKind::Fixed,
        JointKind::Revolute,
        JointKind::Prismatic,
        JointKind::Cylindrical,
        JointKind::Helical,
        JointKind::Spherical,
        JointKind::Universal,
        JointKind::Planar,
        JointKind::SphereCylinder,
        JointKind::CylinderPlane,
        JointKind::SpherePlane,
    ];

    /// What robot.yaml writes: `sphere_cylinder`.
    pub fn name(self) -> &'static str {
        match self {
            JointKind::Fixed => "fixed",
            JointKind::Revolute => "revolute",
            JointKind::Prismatic => "prismatic",
            JointKind::Cylindrical => "cylindrical",
            JointKind::Helical => "helical",
            JointKind::Spherical => "spherical",
            JointKind::Universal => "universal",
            JointKind::Planar => "planar",
            JointKind::SphereCylinder => "sphere_cylinder",
            JointKind::CylinderPlane => "cylinder_plane",
            JointKind::SpherePlane => "sphere_plane",
        }
    }

    /// What it lets move, in words, for the window.
    pub fn label(self) -> &'static str {
        match self {
            JointKind::Fixed => "fixed: nothing moves",
            JointKind::Revolute => "revolute: turns around its axis",
            JointKind::Prismatic => "prismatic: slides along its axis",
            JointKind::Cylindrical => "cylindrical: turns around and slides along its axis",
            JointKind::Helical => "helical: a screw, turns and moves along its axis",
            JointKind::Spherical => "spherical: a ball joint, turns every way",
            JointKind::Universal => "universal: turns around x and y, not z",
            JointKind::Planar => "planar: slides on a plane, turns around its normal",
            JointKind::SphereCylinder => "sphere-cylinder: a ball in a tube",
            JointKind::CylinderPlane => "cylinder-plane: a roller on a plane",
            JointKind::SpherePlane => "sphere-plane: a ball on a plane",
        }
    }

    /// Its motions, in the order of `range:` and `start:`. A helical
    /// joint's turn also moves it along z, by its pitch.
    pub fn motions(self) -> &'static [Motion] {
        use Motion::{Slide, Turn};
        match self {
            JointKind::Fixed => &[],
            JointKind::Revolute | JointKind::Helical => &[Turn(2)],
            JointKind::Prismatic => &[Slide(2)],
            JointKind::Cylindrical => &[Turn(2), Slide(2)],
            JointKind::Spherical => &[Turn(0), Turn(1), Turn(2)],
            JointKind::Universal => &[Turn(0), Turn(1)],
            JointKind::Planar => &[Slide(0), Slide(1), Turn(2)],
            JointKind::SphereCylinder => &[Slide(2), Turn(0), Turn(1), Turn(2)],
            JointKind::CylinderPlane => &[Slide(0), Slide(1), Turn(2), Turn(0)],
            JointKind::SpherePlane => &[Slide(0), Slide(1), Turn(0), Turn(1), Turn(2)],
        }
    }

    /// How the part is moved from where it is placed by `values` (one per
    /// motion: degrees or meters), in the joint's frame: slid, then turned
    /// around x, y and z. `pitch`: a helical joint's move along z per turn.
    pub fn moved(self, values: &[f64], pitch: f64) -> Frame3 {
        let mut slide = [0.0; 3];
        let mut turn = [0.0; 3];
        for (motion, value) in self.motions().iter().zip(values) {
            match motion {
                Motion::Turn(axis) => turn[*axis] += value,
                Motion::Slide(axis) => slide[*axis] += value,
            }
        }
        if self == JointKind::Helical {
            slide[2] += pitch * turn[2] / 360.0;
        }
        Frame3::turned(slide, turn)
    }
}

impl fmt::Display for JointKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}

/// A part's `joint:` in robot.yaml: `revolute`, or `{ type: prismatic,
/// axis: x, range: [0, 0.06], start: 0.02 }`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct JointSpec {
    /// Which joint: revolute when not said.
    pub kind: Option<JointKind>,
    /// The axis of the part placed it moves along or around: z when not
    /// said.
    pub axis: Option<Axis>,
    /// Where the joint is in the part's frame (m): its origin when not
    /// said.
    pub at: Option<Vec<f64>>,
    /// The limits of each motion.
    pub range: Option<Numbers<[f64; 2]>>,
    /// Where each motion is.
    pub start: Option<Numbers<f64>>,
    /// A helical joint's move along its axis per turn (m).
    pub pitch: Option<f64>,
}

/// One value, or one per motion: `start: 30`, `start: [0.01, 45]`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum Numbers<T> {
    One(T),
    Each(Vec<T>),
}

impl<T: Clone> Numbers<T> {
    /// One value per motion of `count`: the one given for each, or those
    /// given; `None` when their count is not `count`.
    pub fn each(&self, count: usize) -> Option<Vec<T>> {
        match self {
            Numbers::One(value) => Some(vec![value.clone(); count]),
            Numbers::Each(values) if values.len() == count => Some(values.clone()),
            Numbers::Each(_) => None,
        }
    }

    /// The values written, one per motion of `count`: one number when
    /// there is one motion.
    pub fn of(values: Vec<T>) -> Numbers<T> {
        match <[T; 1]>::try_from(values) {
            Ok([value]) => Numbers::One(value),
            Err(values) => Numbers::Each(values),
        }
    }
}

impl JointSpec {
    /// Its joint: revolute when not said.
    pub fn kind(&self) -> JointKind {
        self.kind.unwrap_or(JointKind::Revolute)
    }

    /// Whether it says only which joint: written `joint: revolute`.
    pub fn is_short(&self) -> bool {
        self.kind.is_some()
            && self.axis.is_none()
            && self.at.is_none()
            && self.range.is_none()
            && self.start.is_none()
            && self.pitch.is_none()
    }
}

/// The fields of `joint:` written as a map.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Full {
    #[serde(rename = "type")]
    kind: Option<JointKind>,
    axis: Option<Axis>,
    at: Option<Vec<f64>>,
    range: Option<Numbers<[f64; 2]>>,
    start: Option<Numbers<f64>>,
    pitch: Option<f64>,
}

impl<'de> Deserialize<'de> for JointSpec {
    /// `joint: revolute` or `joint: { type: revolute, … }`, each with the
    /// messages serde gives for it (an untagged enum would only say that
    /// nothing matched).
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        struct Either;
        impl<'de> Visitor<'de> for Either {
            type Value = JointSpec;

            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str(
                    "a joint, `revolute`, or `{ type: revolute, axis: z, range: [-90, 90], \
                     start: 0 }`",
                )
            }

            fn visit_str<E: de::Error>(self, text: &str) -> Result<JointSpec, E> {
                let kind = JointKind::deserialize(text.into_deserializer())?;
                Ok(JointSpec {
                    kind: Some(kind),
                    ..JointSpec::default()
                })
            }

            fn visit_map<A: MapAccess<'de>>(self, map: A) -> Result<JointSpec, A::Error> {
                let full = Full::deserialize(de::value::MapAccessDeserializer::new(map))?;
                Ok(JointSpec {
                    kind: full.kind,
                    axis: full.axis,
                    at: full.at,
                    range: full.range,
                    start: full.start,
                    pitch: full.pitch,
                })
            }
        }
        deserializer.deserialize_any(Either)
    }
}

/// A part's `link:` in robot.yaml: a joint between it and another part
/// than the one it is on, which closes a loop of parts (a four-bar
/// linkage, a crank and its slider). `link: rocker`, or `{ to: rocker,
/// at: [0.02, 0, 0], type: revolute, axis: z }`.
///
/// The joint is on the part `to`, at `at` from its anchor (as `at:` of a
/// part on it), its axis the x, y or z of that part. The point of the part
/// linked that goes with it is the one there when every joint is at 0:
/// the parts are placed assembled, and the loop stays closed as they move.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct LinkSpec {
    /// The key of the other part.
    pub to: String,
    /// Which joint: revolute when not said.
    pub kind: Option<JointKind>,
    /// Its axis, one of the other part's: z when not said.
    pub axis: Option<Axis>,
    /// Where it is on the other part, from its anchor (m).
    pub at: Option<Vec<f64>>,
    /// A helical joint's move along its axis per turn (m).
    pub pitch: Option<f64>,
}

impl LinkSpec {
    /// Its joint: revolute when not said.
    pub fn kind(&self) -> JointKind {
        self.kind.unwrap_or(JointKind::Revolute)
    }

    /// Whether it says only the other part: written `link: rocker`.
    pub fn is_short(&self) -> bool {
        self.kind.is_none() && self.axis.is_none() && self.at.is_none() && self.pitch.is_none()
    }
}

/// The fields of `link:` written as a map.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct FullLink {
    to: String,
    #[serde(rename = "type")]
    kind: Option<JointKind>,
    axis: Option<Axis>,
    at: Option<Vec<f64>>,
    pitch: Option<f64>,
}

impl<'de> Deserialize<'de> for LinkSpec {
    /// `link: rocker` or `link: { to: rocker, … }`.
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        struct Either;
        impl<'de> Visitor<'de> for Either {
            type Value = LinkSpec;

            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str(
                    "the part it is linked to, `rocker`, or `{ to: rocker, at: [0.02, 0, 0], \
                     type: revolute, axis: z }`",
                )
            }

            fn visit_str<E: de::Error>(self, text: &str) -> Result<LinkSpec, E> {
                Ok(LinkSpec {
                    to: text.to_owned(),
                    ..LinkSpec::default()
                })
            }

            fn visit_map<A: MapAccess<'de>>(self, map: A) -> Result<LinkSpec, A::Error> {
                let full = FullLink::deserialize(de::value::MapAccessDeserializer::new(map))?;
                Ok(LinkSpec {
                    to: full.to,
                    kind: full.kind,
                    axis: full.axis,
                    at: full.at,
                    pitch: full.pitch,
                })
            }
        }
        deserializer.deserialize_any(Either)
    }
}

/// The frame of a joint on the frame `placed` (a part where it is placed):
/// at its origin, its z along `axis` of `placed`. The axes are taken in
/// turn (x, y, z → y, z, x) so that they stay right-handed.
pub fn axes_along(axis: Axis) -> Frame3 {
    let (x, y, z) = match axis {
        Axis::Z => ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
        Axis::X => ([0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
        Axis::Y => ([0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
    };
    Frame3 {
        origin: [0.0; 3],
        x,
        y,
        z,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close3(a: [f64; 3], b: [f64; 3]) -> bool {
        (0..3).all(|i| (a[i] - b[i]).abs() < 1e-9)
    }

    #[test]
    fn each_joint_has_its_motions() {
        let count = |kind: JointKind| kind.motions().len();
        let counts: Vec<usize> = JointKind::ALL.iter().map(|kind| count(*kind)).collect();
        // Fixed, revolute, prismatic, cylindrical, helical, spherical,
        // universal, planar, sphere-cylinder, cylinder-plane, sphere-plane.
        assert_eq!(counts, [0, 1, 1, 2, 1, 3, 2, 3, 4, 4, 5]);
        for kind in JointKind::ALL {
            let yaml = format!("{kind}");
            let read: JointKind = serde_saphyr::from_str(&yaml).unwrap();
            assert_eq!(read, kind);
        }
    }

    #[test]
    fn a_joint_moves_the_part_as_it_says() {
        // A quarter turn around z: x goes to y.
        let turned = JointKind::Revolute.moved(&[90.0], PITCH);
        assert!(close3(turned.x, [0.0, 1.0, 0.0]), "{turned:?}");
        assert!(close3(turned.origin, [0.0; 3]));
        // A slide along z.
        let slid = JointKind::Prismatic.moved(&[0.02], PITCH);
        assert!(close3(slid.origin, [0.0, 0.0, 0.02]));
        assert!(close3(slid.x, [1.0, 0.0, 0.0]));
        // A screw of 2 mm a turn: two turns, 4 mm.
        let screwed = JointKind::Helical.moved(&[720.0], 0.002);
        assert!(close3(screwed.origin, [0.0, 0.0, 0.004]), "{screwed:?}");
        // On a plane: x and y, then a turn around z.
        let planar = JointKind::Planar.moved(&[0.01, -0.02, 180.0], PITCH);
        assert!(close3(planar.origin, [0.01, -0.02, 0.0]));
        assert!(close3(planar.x, [-1.0, 0.0, 0.0]));
    }

    #[test]
    fn a_joint_is_written_short_or_in_full() {
        let read = |yaml: &str| serde_saphyr::from_str::<JointSpec>(yaml);
        let short = read("prismatic").unwrap();
        assert_eq!(short.kind(), JointKind::Prismatic);
        assert!(short.is_short());
        let full = read(
            "{ type: cylindrical, axis: x, at: [0.01, 0], range: [[-90, 90], [0, 0.05]], \
             start: [10, 0.01] }",
        )
        .unwrap();
        assert_eq!(full.kind(), JointKind::Cylindrical);
        assert_eq!(full.axis, Some(Axis::X));
        assert_eq!(full.at, Some(vec![0.01, 0.0]));
        assert!(!full.is_short());
        assert_eq!(
            full.range.unwrap().each(2),
            Some(vec![[-90.0, 90.0], [0.0, 0.05]])
        );
        assert_eq!(full.start.unwrap().each(2), Some(vec![10.0, 0.01]));
        // Revolute when not said.
        assert_eq!(read("{ start: 45 }").unwrap().kind(), JointKind::Revolute);
        // Mistakes say what is expected.
        let wrong = read("pivot").unwrap_err().to_string();
        assert!(wrong.contains("revolute"), "{wrong}");
        let wrong = read("{ type: revolute, angle: 3 }")
            .unwrap_err()
            .to_string();
        assert!(wrong.contains("angle"), "{wrong}");
    }

    #[test]
    fn a_link_is_written_short_or_in_full() {
        let read = |yaml: &str| serde_saphyr::from_str::<LinkSpec>(yaml);
        let short = read("rocker").unwrap();
        assert_eq!(
            (short.to.as_str(), short.kind()),
            ("rocker", JointKind::Revolute)
        );
        assert!(short.is_short());
        let full = read("{ to: slider, type: spherical, at: [0.02, 0] }").unwrap();
        assert_eq!(full.kind(), JointKind::Spherical);
        assert_eq!(full.at, Some(vec![0.02, 0.0]));
        assert!(!full.is_short());
        let wrong = read("{ type: revolute }").unwrap_err().to_string();
        assert!(wrong.contains("to"), "{wrong}");
    }

    #[test]
    fn the_axis_of_a_joint_is_an_axis_of_the_part() {
        for axis in [Axis::X, Axis::Y, Axis::Z] {
            let frame = axes_along(axis);
            assert!(close3(frame.z, axis.direction()));
            // Right-handed: x × y = z.
            let [a, b] = [frame.x, frame.y];
            let cross = [
                a[1] * b[2] - a[2] * b[1],
                a[2] * b[0] - a[0] * b[2],
                a[0] * b[1] - a[1] * b[0],
            ];
            assert!(close3(cross, frame.z));
        }
    }
}

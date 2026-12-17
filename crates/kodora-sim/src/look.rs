//! What the window needs to draw a robot made of parts: its coloured
//! blocks in 3D, and the topics its sensors and wheels use. The simulation
//! itself stays 2D; the blocks are only shown.

use serde::{Deserialize, Serialize};

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use crate::geometry::{Point, convex_hull};
use crate::servo::Servos;

/// The look of a robot made of parts, in the robot's frame: x forward, y to
/// the left, z up, the origin on the floor under the point it turns around.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct RobotLook {
    /// Its outline seen from above (the polygon it collides with).
    pub footprint: Vec<Point>,
    /// Its blocks as it was built, every servo at its start.
    pub blocks: Vec<Block3>,
    /// Its servos, and the turns they give its parts.
    #[serde(default)]
    pub servos: Servos,
    /// For each block, the turnings of [`Servos`] that move it, the outer
    /// one first; empty for a block that no servo moves.
    #[serde(default)]
    pub moved_by: Vec<Vec<usize>>,
}

impl RobotLook {
    /// Its blocks with the servos at `angles` (radians, in the order of
    /// `servos`).
    pub fn posed(&self, angles: &[f64]) -> Vec<Block3> {
        self.blocks
            .iter()
            .enumerate()
            .map(|(index, block)| match self.moved_by.get(index) {
                Some(chain) if !chain.is_empty() => Block3 {
                    frame: self.servos.pose(&block.frame, chain, angles),
                    ..block.clone()
                },
                _ => block.clone(),
            })
            .collect()
    }
}

/// One coloured block of a part.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Block3 {
    /// What it is, shown when the pointer is on it: "lidar (Slamtec
    /// RPLIDAR A1)".
    pub name: String,
    pub form: Form3,
    pub frame: Frame3,
    /// Red, green and blue, 0 to 255.
    pub color: [u8; 3],
}

impl Block3 {
    /// Points of its surface, in the robot's frame: its corners, and
    /// points around its round edges; enough to know how far it goes.
    pub fn points(&self) -> Vec<[f64; 3]> {
        self.form
            .points()
            .into_iter()
            .map(|local| self.frame.point(local))
            .collect()
    }

    /// Its lowest point (m above the floor).
    pub fn bottom(&self) -> f64 {
        self.points()
            .iter()
            .map(|p| p[2])
            .fold(f64::INFINITY, f64::min)
    }

    /// Its highest point (m above the floor).
    pub fn top(&self) -> f64 {
        self.points()
            .iter()
            .map(|p| p[2])
            .fold(f64::NEG_INFINITY, f64::max)
    }

    /// Its middle: halfway up from the middle of its base.
    pub fn center(&self) -> [f64; 3] {
        self.frame.point([0.0, 0.0, self.form.height() / 2.0])
    }

    /// Its outline seen from above, in the robot's frame (a convex
    /// polygon).
    pub fn outline(&self) -> Vec<Point> {
        let points: Vec<Point> = self
            .points()
            .iter()
            .map(|p| Point::new(p[0], p[1]))
            .collect();
        convex_hull(&points)
    }
}

/// The form of a block along its own axes, in meters: it stands on its
/// base, the middle of its base at the origin, its height along z.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Form3 {
    /// A box of `size` along x, y and z.
    Box {
        size: [f64; 3],
    },
    Cylinder {
        radius: f64,
        height: f64,
    },
    /// A ball: its middle is `radius` above its base.
    Sphere {
        radius: f64,
    },
    /// A ring lying flat: `radius` from its middle to the middle of its
    /// tube, whose radius is `tube`.
    Torus {
        radius: f64,
        tube: f64,
    },
    /// A pyramid on a rectangle of `size[0]` × `size[1]`, `size[2]` high.
    Pyramid {
        size: [f64; 3],
    },
    Cone {
        radius: f64,
        height: f64,
    },
}

/// Points around a circle, for the outlines.
const AROUND: usize = 16;

impl Form3 {
    /// How high it is, along its own z.
    pub fn height(&self) -> f64 {
        match *self {
            Form3::Box { size } | Form3::Pyramid { size } => size[2],
            Form3::Cylinder { height, .. } | Form3::Cone { height, .. } => height,
            Form3::Sphere { radius } => 2.0 * radius,
            Form3::Torus { tube, .. } => 2.0 * tube,
        }
    }

    /// Its sizes, which must all be above 0.
    pub fn sizes(&self) -> Vec<f64> {
        match *self {
            Form3::Box { size } | Form3::Pyramid { size } => size.to_vec(),
            Form3::Cylinder { radius, height } | Form3::Cone { radius, height } => {
                vec![radius, height]
            }
            Form3::Sphere { radius } => vec![radius],
            Form3::Torus { radius, tube } => vec![radius, tube],
        }
    }

    /// Points of its surface along its own axes: its corners, and points
    /// around its round edges.
    pub fn points(&self) -> Vec<[f64; 3]> {
        // `count` points on the circle of `radius` at the height `z`.
        let circle = |radius: f64, z: f64, count: usize| {
            (0..count).map(move |k| {
                let angle = k as f64 * TAU / count as f64;
                [radius * angle.cos(), radius * angle.sin(), z]
            })
        };
        match *self {
            Form3::Box { size: [x, y, z] } => {
                let mut points = Vec::new();
                for height in [0.0, z] {
                    for (dx, dy) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                        points.push([dx * x / 2.0, dy * y / 2.0, height]);
                    }
                }
                points
            }
            Form3::Cylinder { radius, height } => circle(radius, 0.0, AROUND)
                .chain(circle(radius, height, AROUND))
                .collect(),
            Form3::Sphere { radius } => {
                // Parallels from the bottom to the top.
                let mut points = Vec::new();
                for ring in 0..=8 {
                    let latitude = -FRAC_PI_2 + ring as f64 * PI / 8.0;
                    let z = radius + radius * latitude.sin();
                    points.extend(circle(radius * latitude.cos(), z, AROUND));
                }
                points
            }
            Form3::Torus { radius, tube } => {
                // Circles around the ring, at points around the tube.
                let mut points = Vec::new();
                for step in 0..8 {
                    let angle = step as f64 * TAU / 8.0;
                    let z = tube + tube * angle.sin();
                    points.extend(circle(radius + tube * angle.cos(), z, AROUND));
                }
                points
            }
            Form3::Pyramid { size: [x, y, z] } => vec![
                [-x / 2.0, -y / 2.0, 0.0],
                [x / 2.0, -y / 2.0, 0.0],
                [x / 2.0, y / 2.0, 0.0],
                [-x / 2.0, y / 2.0, 0.0],
                [0.0, 0.0, z],
            ],
            Form3::Cone { radius, height } => circle(radius, 0.0, AROUND)
                .chain([[0.0, 0.0, height]])
                .collect(),
        }
    }
}

/// Where a block is, in the robot's frame: the middle of its base, and
/// its own axes x, y and z (each of length 1, square to each other, z
/// from x and y as on the floor).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Frame3 {
    pub origin: [f64; 3],
    pub x: [f64; 3],
    pub y: [f64; 3],
    pub z: [f64; 3],
}

impl Frame3 {
    /// Standing at `origin`, turned by `yaw` radians around the vertical.
    pub fn standing(origin: [f64; 3], yaw: f64) -> Self {
        let (sin, cos) = yaw.sin_cos();
        Self {
            origin,
            x: [cos, sin, 0.0],
            y: [-sin, cos, 0.0],
            z: [0.0, 0.0, 1.0],
        }
    }

    /// At `origin`, its own z along `axis` (of length 1): a cylinder lying
    /// along an axle, for one.
    pub fn along(origin: [f64; 3], axis: [f64; 3]) -> Self {
        // Any direction across `axis`, then the one across both.
        let other = if axis[2].abs() < 0.9 {
            [0.0, 0.0, 1.0]
        } else {
            [1.0, 0.0, 0.0]
        };
        let x = normalized(cross(other, axis));
        Self {
            origin,
            x,
            y: cross(axis, x),
            z: axis,
        }
    }

    /// At `origin`, turned by `turn` degrees around x, then around y, then
    /// around z (the axes of the frame it is given in, which do not turn).
    pub fn turned(origin: [f64; 3], turn: [f64; 3]) -> Self {
        let [x, y, z] = turn.map(f64::to_radians);
        // Each axis turned around x, then y, then z.
        let axis = |v: [f64; 3]| {
            let (sin, cos) = x.sin_cos();
            let v = [v[0], v[1] * cos - v[2] * sin, v[1] * sin + v[2] * cos];
            let (sin, cos) = y.sin_cos();
            let v = [v[0] * cos + v[2] * sin, v[1], -v[0] * sin + v[2] * cos];
            let (sin, cos) = z.sin_cos();
            [v[0] * cos - v[1] * sin, v[0] * sin + v[1] * cos, v[2]]
        };
        Self {
            origin,
            x: axis([1.0, 0.0, 0.0]),
            y: axis([0.0, 1.0, 0.0]),
            z: axis([0.0, 0.0, 1.0]),
        }
    }

    /// The point `local`, given along the block's own axes.
    pub fn point(&self, [a, b, c]: [f64; 3]) -> [f64; 3] {
        std::array::from_fn(|i| self.origin[i] + self.x[i] * a + self.y[i] * b + self.z[i] * c)
    }

    /// The direction `local`, given along the frame's own axes.
    pub fn direction(&self, [a, b, c]: [f64; 3]) -> [f64; 3] {
        std::array::from_fn(|i| self.x[i] * a + self.y[i] * b + self.z[i] * c)
    }

    /// The frame `local`, given in this frame, in the frame this one is
    /// given in: a part on a part.
    pub fn then(&self, local: &Frame3) -> Frame3 {
        Frame3 {
            origin: self.point(local.origin),
            x: self.direction(local.x),
            y: self.direction(local.y),
            z: self.direction(local.z),
        }
    }

    /// Where its x axis points seen from above (radians from x).
    pub fn yaw(&self) -> f64 {
        self.x[1].atan2(self.x[0])
    }

    /// Moved by `offset`, without turning.
    pub fn moved(&self, offset: [f64; 3]) -> Frame3 {
        Frame3 {
            origin: std::array::from_fn(|i| self.origin[i] + offset[i]),
            ..*self
        }
    }

    /// The frame `other`, given in the frame this one is given in, seen
    /// from this one: the opposite of [`Frame3::then`].
    pub fn seen(&self, other: &Frame3) -> Frame3 {
        // The axes are square to each other and of length 1: turning back
        // is taking the components along each of them.
        let along = |v: [f64; 3]| [dot(v, self.x), dot(v, self.y), dot(v, self.z)];
        let offset = std::array::from_fn(|i| other.origin[i] - self.origin[i]);
        Frame3 {
            origin: along(offset),
            x: along(other.x),
            y: along(other.y),
            z: along(other.z),
        }
    }

    /// The degrees around x, then y, then z that turn the axes of the
    /// frame it is given in into its own: the opposite of
    /// [`Frame3::turned`]. Rounded to a thousandth of a degree, each from
    /// -180 to 180.
    pub fn angles(&self) -> [f64; 3] {
        // The turn's matrix has the axes as columns: m[row][column].
        let m = |row: usize, column: usize| [self.x, self.y, self.z][column][row];
        let (x, y, z) = if m(2, 0).abs() < 1.0 - 1e-9 {
            (
                m(2, 1).atan2(m(2, 2)),
                (-m(2, 0)).asin(),
                m(1, 0).atan2(m(0, 0)),
            )
        } else {
            // Straight up or down along x: only the sum of the turns
            // around x and z counts, all of it put on z.
            let y = if m(2, 0) < 0.0 {
                std::f64::consts::FRAC_PI_2
            } else {
                -std::f64::consts::FRAC_PI_2
            };
            (0.0, y, (-m(0, 1)).atan2(m(1, 1)))
        };
        [x, y, z].map(|radians| {
            let degrees = (radians.to_degrees() * 1000.0).round() / 1000.0;
            // -180 is 180, and -0 is 0.
            if degrees <= -180.0 {
                degrees + 360.0
            } else {
                degrees + 0.0
            }
        })
    }
}

impl Default for Frame3 {
    /// At the origin, along the axes of the frame it is given in.
    fn default() -> Self {
        Self::standing([0.0; 3], 0.0)
    }
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn normalized(v: [f64; 3]) -> [f64; 3] {
    let length = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    v.map(|c| c / length)
}

/// The topics the window follows: the lidars, with where they are on the
/// robot, and the odometry.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RobotTopics {
    pub scans: Vec<ScanTopic>,
    /// The topics of its distance sensors, and where they are.
    #[serde(default)]
    pub ranges: Vec<ScanTopic>,
    /// `None`: the robot has no encoders, so no odometry.
    pub odom: Option<String>,
    /// Where the servos' angles are published (`/joint_states`); `None`:
    /// the robot has no servos.
    #[serde(default)]
    pub joints: Option<String>,
    /// The robot does not drive (no wheels on motors, an arm on a table):
    /// the window shows it up close, without the keys that drive.
    #[serde(default)]
    pub still: bool,
}

/// The topic of a lidar, and where it is on the robot (in its frame).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ScanTopic {
    pub topic: String,
    pub at: Point,
    /// Where its angle 0 points, from the robot's front (radians).
    pub yaw: f64,
    /// The height of the plane it scans, above the floor (m), for the 3D
    /// view; 0 for the robot of a project without parts (the window knows
    /// where its lidar is).
    #[serde(default)]
    pub height: f64,
    /// On a servo (a turret): the turnings of the robot's servos that move
    /// it, the outer one first, and its frame as built.
    #[serde(default)]
    pub moved_by: Vec<usize>,
    #[serde(default)]
    pub frame: Frame3,
}

impl Default for RobotTopics {
    /// The topics of the robot of a project without parts: one lidar in its
    /// middle on `/scan`, and `/odom`.
    fn default() -> Self {
        Self {
            scans: vec![ScanTopic {
                topic: "/scan".to_owned(),
                at: Point::default(),
                yaw: 0.0,
                height: 0.0,
                moved_by: Vec::new(),
                frame: Frame3::default(),
            }],
            ranges: Vec::new(),
            odom: Some("/odom".to_owned()),
            joints: None,
            still: false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    /// The smallest and largest x and y of an outline.
    fn bounds(outline: &[Point]) -> [f64; 4] {
        let xs = outline.iter().map(|p| p.x);
        let ys = outline.iter().map(|p| p.y);
        [
            xs.clone().fold(f64::INFINITY, f64::min),
            xs.fold(f64::NEG_INFINITY, f64::max),
            ys.clone().fold(f64::INFINITY, f64::min),
            ys.fold(f64::NEG_INFINITY, f64::max),
        ]
    }

    fn block(form: Form3, frame: Frame3) -> Block3 {
        Block3 {
            name: "block".to_owned(),
            form,
            frame,
            color: [0, 0, 0],
        }
    }

    #[test]
    fn a_block_knows_how_far_it_goes() {
        // A wheel lying along y, its inner side 0.05 to the left.
        let wheel = block(
            Form3::Cylinder {
                radius: 0.03,
                height: 0.02,
            },
            Frame3::along([0.1, 0.05, 0.03], [0.0, 1.0, 0.0]),
        );
        assert!(close(wheel.bottom(), 0.0) && close(wheel.top(), 0.06));
        let [x, y, z] = wheel.center();
        assert!(close(x, 0.1) && close(y, 0.06) && close(z, 0.03));
        let [x0, x1, y0, y1] = bounds(&wheel.outline());
        assert!(close(x0, 0.07) && close(x1, 0.13) && close(y0, 0.05) && close(y1, 0.07));

        // A ball on the floor.
        let ball = block(
            Form3::Sphere { radius: 0.01 },
            Frame3::standing([0.0, 0.0, 0.0], 0.0),
        );
        assert!(close(ball.bottom(), 0.0) && close(ball.top(), 0.02));
        assert!(close(ball.center()[2], 0.01));

        // A pyramid turned by 45°: a diamond seen from above.
        let pyramid = block(
            Form3::Pyramid {
                size: [0.2, 0.2, 0.1],
            },
            Frame3::standing([0.0, 0.0, 0.0], std::f64::consts::FRAC_PI_4),
        );
        let [x0, x1, ..] = bounds(&pyramid.outline());
        assert!(close(x0, -0.1 * 2f64.sqrt()) && close(x1, 0.1 * 2f64.sqrt()));
        assert!(close(pyramid.top(), 0.1));

        // A ring standing on its edge, along x: as high as it is wide.
        let ring = block(
            Form3::Torus {
                radius: 0.04,
                tube: 0.01,
            },
            Frame3::along([0.0, 0.0, 0.05], [1.0, 0.0, 0.0]),
        );
        assert!(close(ring.bottom(), 0.0) && close(ring.top(), 0.1));
        let [x0, x1, y0, y1] = bounds(&ring.outline());
        assert!(close(x0, 0.0) && close(x1, 0.02));
        assert!(close(y0, -0.05) && close(y1, 0.05));
    }

    #[test]
    fn a_turned_frame_turns_around_x_then_y_then_z() {
        let near = |a: [f64; 3], b: [f64; 3]| (0..3).all(|i| close(a[i], b[i]));
        // A quarter turn around z: x to y.
        let frame = Frame3::turned([1.0, 2.0, 3.0], [0.0, 0.0, 90.0]);
        assert!(near(frame.x, [0.0, 1.0, 0.0]) && near(frame.z, [0.0, 0.0, 1.0]));
        assert!(close(frame.yaw(), std::f64::consts::FRAC_PI_2));
        // Around x first, then z: its z lies along -y, then along x.
        let frame = Frame3::turned([0.0; 3], [90.0, 0.0, 90.0]);
        assert!(near(frame.z, [1.0, 0.0, 0.0]), "{frame:?}");
        // A frame on a frame: a point 1 m along the x of a frame turned
        // by a quarter turn and moved to (1, 0, 0) is at (1, 1, 0).
        let parent = Frame3::turned([1.0, 0.0, 0.0], [0.0, 0.0, 90.0]);
        let child = parent.then(&Frame3::standing([1.0, 0.0, 0.0], 0.0));
        assert!(near(child.origin, [1.0, 1.0, 0.0]) && near(child.x, [0.0, 1.0, 0.0]));
        assert!(near(child.moved([0.0, 0.0, 2.0]).origin, [1.0, 1.0, 2.0]));
    }

    #[test]
    fn a_frame_gives_back_its_turn_and_what_it_holds() {
        let near = |a: [f64; 3], b: [f64; 3]| (0..3).all(|i| (a[i] - b[i]).abs() < 1e-6);
        for turn in [
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 90.0],
            [0.0, 0.0, 180.0],
            [90.0, 0.0, 0.0],
            [30.0, -45.0, 120.0],
            [-90.0, 20.0, 180.0],
        ] {
            let frame = Frame3::turned([0.1, 0.2, 0.3], turn);
            assert!(near(frame.angles(), turn), "{turn:?}: {:?}", frame.angles());
        }
        // Straight down along x: the same axes, whatever the angles.
        let frame = Frame3::turned([0.0; 3], [30.0, 90.0, 10.0]);
        let again = Frame3::turned([0.0; 3], frame.angles());
        assert!(
            near(again.x, frame.x) && near(again.y, frame.y),
            "{:?}",
            frame.angles()
        );
        assert_eq!(frame.angles()[0], 0.0);

        // What a frame holds, seen from it, then put back.
        let parent = Frame3::turned([1.0, 2.0, 0.5], [10.0, 20.0, 30.0]);
        let child = Frame3::turned([0.3, -0.2, 0.1], [0.0, 90.0, 45.0]);
        let placed = parent.then(&child);
        let seen = parent.seen(&placed);
        assert!(near(seen.origin, child.origin) && near(seen.x, child.x));
        assert!(near(seen.y, child.y) && near(seen.z, child.z));
    }

    #[test]
    fn a_frame_keeps_its_axes_square() {
        for axis in [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.6, 0.0, 0.8]] {
            let frame = Frame3::along([0.0; 3], axis);
            let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
            assert!(close(dot(frame.x, frame.y), 0.0) && close(dot(frame.x, frame.z), 0.0));
            assert!(close(dot(frame.x, frame.x), 1.0) && close(dot(frame.y, frame.y), 1.0));
            // Right-handed: z is x × y.
            let z = cross(frame.x, frame.y);
            assert!((0..3).all(|i| close(z[i], axis[i])), "{frame:?}");
        }
    }
}

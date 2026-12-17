//! Servos: each turns to the angle it is asked for, at its own speed, and
//! the parts on its output turn with it, around its axis.
//!
//! The robot is described as it was built (every servo at its `start`).
//! A part carried by several servos (the hand of an arm) is moved by the
//! turn of each, the innermost first, each around its axis as built: the
//! "product of exponentials" of robotics books, without the matrices.

use serde::{Deserialize, Serialize};

use crate::look::Frame3;

/// A servo of the robot.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Servo {
    /// Its name in robot.yaml: its node, and its name in `/joint_states`.
    pub name: String,
    /// Its angle as the robot was built (radians; 0 is the middle of its
    /// travel).
    pub start: f64,
    /// How far it turns each way (radians).
    pub min: f64,
    pub max: f64,
    /// How fast it turns (rad/s).
    pub speed: f64,
}

/// A part turned by a servo: it turns around the line of the servo's
/// output, given in the robot's frame as the robot was built.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Turning {
    /// The servo, by its index in [`Servos::servos`].
    pub servo: usize,
    /// A point of the line it turns around.
    pub point: [f64; 3],
    /// The line's direction, of length 1.
    pub axis: [f64; 3],
    /// The servo's angle when the robot was built (radians).
    pub start: f64,
}

impl Turning {
    /// `frame` turned by `angle` radians around this line.
    pub fn turn(&self, frame: &Frame3, angle: f64) -> Frame3 {
        if angle == 0.0 {
            return *frame;
        }
        let rotate = |v: [f64; 3]| rotate(v, self.axis, angle);
        let offset: [f64; 3] = std::array::from_fn(|i| frame.origin[i] - self.point[i]);
        let turned = rotate(offset);
        Frame3 {
            origin: std::array::from_fn(|i| self.point[i] + turned[i]),
            x: rotate(frame.x),
            y: rotate(frame.y),
            z: rotate(frame.z),
        }
    }
}

/// The servos of a robot, and the turns they give its parts.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Servos {
    pub servos: Vec<Servo>,
    pub turnings: Vec<Turning>,
}

impl Servos {
    pub fn is_empty(&self) -> bool {
        self.servos.is_empty()
    }

    /// The angles the servos were built at.
    pub fn starts(&self) -> Vec<f64> {
        self.servos.iter().map(|servo| servo.start).collect()
    }

    /// The index of the servo `name`.
    pub fn index(&self, name: &str) -> Option<usize> {
        self.servos.iter().position(|servo| servo.name == name)
    }

    /// `frame`, given as the robot was built, with the servos at `angles`
    /// (radians, by index): turned by each of the turnings `chain`, the
    /// outer one (nearest the robot's base) first.
    pub fn pose(&self, frame: &Frame3, chain: &[usize], angles: &[f64]) -> Frame3 {
        let mut posed = *frame;
        // Innermost first, each around its line as built: the turn of an
        // outer servo then carries the inner ones.
        for &index in chain.iter().rev() {
            let Some(turning) = self.turnings.get(index) else {
                continue;
            };
            let angle = angles.get(turning.servo).copied().unwrap_or(turning.start);
            posed = turning.turn(&posed, angle - turning.start);
        }
        posed
    }
}

/// `v` turned by `angle` radians around the direction `axis` (of length 1):
/// Rodrigues' formula.
fn rotate(v: [f64; 3], axis: [f64; 3], angle: f64) -> [f64; 3] {
    let (sin, cos) = angle.sin_cos();
    let along = axis[0] * v[0] + axis[1] * v[1] + axis[2] * v[2];
    let cross = [
        axis[1] * v[2] - axis[2] * v[1],
        axis[2] * v[0] - axis[0] * v[2],
        axis[0] * v[1] - axis[1] * v[0],
    ];
    std::array::from_fn(|i| v[i] * cos + cross[i] * sin + axis[i] * along * (1.0 - cos))
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use super::*;

    fn close(a: [f64; 3], b: [f64; 3]) -> bool {
        (0..3).all(|i| (a[i] - b[i]).abs() < 1e-9)
    }

    /// A two-servo arm: a shoulder at the origin turning around z, an
    /// elbow 0.1 m along x turning around y; a hand 0.2 m along x.
    fn arm() -> Servos {
        let servo = |name: &str| Servo {
            name: name.to_owned(),
            start: 0.0,
            min: -FRAC_PI_2,
            max: FRAC_PI_2,
            speed: 6.0,
        };
        Servos {
            servos: vec![servo("shoulder"), servo("elbow")],
            turnings: vec![
                Turning {
                    servo: 0,
                    point: [0.0; 3],
                    axis: [0.0, 0.0, 1.0],
                    start: 0.0,
                },
                Turning {
                    servo: 1,
                    point: [0.1, 0.0, 0.0],
                    axis: [0.0, 1.0, 0.0],
                    start: 0.0,
                },
            ],
        }
    }

    #[test]
    fn a_part_turns_with_every_servo_that_carries_it() {
        let servos = arm();
        let hand = Frame3::standing([0.2, 0.0, 0.0], 0.0);
        // As built.
        let posed = servos.pose(&hand, &[0, 1], &[0.0, 0.0]);
        assert!(close(posed.origin, [0.2, 0.0, 0.0]));
        // The shoulder a quarter turn left: the arm points along y.
        let posed = servos.pose(&hand, &[0, 1], &[FRAC_PI_2, 0.0]);
        assert!(close(posed.origin, [0.0, 0.2, 0.0]), "{posed:?}");
        assert!(close(posed.x, [0.0, 1.0, 0.0]));
        // The elbow a quarter turn around y: the forearm points down.
        let posed = servos.pose(&hand, &[0, 1], &[0.0, FRAC_PI_2]);
        assert!(close(posed.origin, [0.1, 0.0, -0.1]), "{posed:?}");
        // Both: the elbow turns around its axis as the shoulder carried it.
        let posed = servos.pose(&hand, &[0, 1], &[FRAC_PI_2, FRAC_PI_2]);
        assert!(close(posed.origin, [0.0, 0.1, -0.1]), "{posed:?}");
        // The upper arm moves with the shoulder only.
        let upper = Frame3::standing([0.05, 0.0, 0.0], 0.0);
        let posed = servos.pose(&upper, &[0], &[FRAC_PI_2, FRAC_PI_2]);
        assert!(close(posed.origin, [0.0, 0.05, 0.0]), "{posed:?}");
    }

    #[test]
    fn a_servo_built_turned_moves_from_there() {
        let mut servos = arm();
        servos.servos[0].start = FRAC_PI_2;
        servos.turnings[0].start = FRAC_PI_2;
        // Built pointing along y: at its start, nothing moves.
        let hand = Frame3::standing([0.0, 0.2, 0.0], FRAC_PI_2);
        let posed = servos.pose(&hand, &[0], &[FRAC_PI_2, 0.0]);
        assert!(close(posed.origin, [0.0, 0.2, 0.0]));
        // Back to 0: along x.
        let posed = servos.pose(&hand, &[0], &[0.0, 0.0]);
        assert!(close(posed.origin, [0.2, 0.0, 0.0]), "{posed:?}");
    }
}

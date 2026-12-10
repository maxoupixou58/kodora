//! Driving the robot with the keyboard: arrows or W A S D (Z Q S D on a
//! French keyboard works too, as egui reports the key's position).

use kodora_core::msgs::Twist;

/// Forward speed while a key is held, in m/s.
pub const SPEED: f64 = 0.4;
/// Turn speed while a key is held, in rad/s.
pub const TURN: f64 = 1.5;

/// Which driving keys are held down.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Keys {
    pub forward: bool,
    pub backward: bool,
    pub left: bool,
    pub right: bool,
}

impl Keys {
    /// The speed command for these keys, or `None` when no key is held.
    pub fn command(self) -> Option<Twist> {
        let axis =
            |positive: bool, negative: bool| f64::from(i8::from(positive) - i8::from(negative));
        let speed = axis(self.forward, self.backward);
        let turn = axis(self.left, self.right);
        if self == Keys::default() {
            None
        } else {
            Some(Twist::drive(speed * SPEED, turn * TURN))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keys_to_commands() {
        assert_eq!(Keys::default().command(), None);
        let forward_left = Keys {
            forward: true,
            left: true,
            ..Keys::default()
        };
        assert_eq!(forward_left.command(), Some(Twist::drive(SPEED, TURN)));
        let right = Keys {
            right: true,
            ..Keys::default()
        };
        assert_eq!(right.command(), Some(Twist::drive(0.0, -TURN)));
        // Opposite keys cancel out, but still hold the robot (stop).
        let both = Keys {
            forward: true,
            backward: true,
            ..Keys::default()
        };
        assert_eq!(both.command(), Some(Twist::drive(0.0, 0.0)));
    }
}

//! The robot as a mechanism: every part on the part it is on, moved by its
//! joint, from the reference down.

use kodora_sim::Frame3;

use crate::JointKind;

/// The joint of a part, as robot.yaml gives it, checked.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Moving {
    pub kind: JointKind,
    /// The joint's frame in the frame of the part it is on: where it is,
    /// its z along its axis.
    pub pivot: Frame3,
    pub pitch: f64,
    /// The limits of each motion, and where each starts.
    pub ranges: Vec<[f64; 2]>,
    pub start: Vec<f64>,
    /// On the output of a motor or a servo: the turn of its shaft or horn.
    pub output: bool,
}

/// A part's joint, where it is.
#[derive(Debug, Clone, PartialEq)]
pub struct Joint {
    /// The key of the part that moves.
    pub key: String,
    pub kind: JointKind,
    /// On the output of a motor or a servo: its turn, not written.
    pub output: bool,
    /// The limits of each motion (degrees or meters), and where each is.
    pub ranges: Vec<[f64; 2]>,
    pub values: Vec<f64>,
    pub pitch: f64,
    /// The joint's frame in the robot's frame, on the part the moving
    /// part is on (it does not move with it): its z is the joint's axis.
    pub frame: Frame3,
}

/// The parts, each after the part it is on.
#[derive(Debug, Clone, Default)]
pub(crate) struct Tree {
    pub keys: Vec<String>,
    /// The index of the part each is on; `None` for the reference.
    pub holders: Vec<Option<usize>>,
    /// Where each is placed on it (`at:`, `turn:`), in its frame.
    pub locals: Vec<Frame3>,
    pub joints: Vec<Option<Moving>>,
}

impl Tree {
    /// Adds the part `key` on the part of index `holder`, placed at
    /// `local`, moving by `joint`. Its holder must be there already.
    pub fn push(&mut self, key: &str, holder: Option<usize>, local: Frame3, joint: Option<Moving>) {
        self.keys.push(key.to_owned());
        self.holders.push(holder);
        self.locals.push(local);
        self.joints.push(joint);
    }

    /// The index of the part `key`.
    pub fn index(&self, key: &str) -> Option<usize> {
        self.keys.iter().position(|each| each == key)
    }

    /// Where each joint starts, by part (empty for a part without one).
    pub fn starts(&self) -> Vec<Vec<f64>> {
        self.joints
            .iter()
            .map(|joint| {
                joint
                    .as_ref()
                    .map(|joint| joint.start.clone())
                    .unwrap_or_default()
            })
            .collect()
    }

    /// Where each part is when its joint is at `values`, in the
    /// reference's frame: on the part it is on, moved by its joint.
    pub fn frames(&self, values: &[Vec<f64>]) -> Vec<Frame3> {
        let mut frames: Vec<Frame3> = Vec::with_capacity(self.keys.len());
        for index in 0..self.keys.len() {
            let holder = self.holders[index].map_or(Frame3::default(), |holder| frames[holder]);
            let local = &self.locals[index];
            let frame = match (&self.joints[index], values.get(index)) {
                (Some(joint), Some(values)) if !values.is_empty() => {
                    // Placed, then moved in the joint's frame.
                    let moved = joint.kind.moved(values, joint.pitch);
                    let pivot = &joint.pivot;
                    holder.then(pivot).then(&moved).then(&pivot.seen(local))
                }
                _ => holder.then(local),
            };
            frames.push(frame);
        }
        frames
    }

    /// Where each part is placed on the part it is on, that part at
    /// `frames`, before its own joint moves it.
    pub fn rests(&self, frames: &[Frame3]) -> Vec<Frame3> {
        self.locals
            .iter()
            .zip(&self.holders)
            .map(|(local, holder)| {
                holder
                    .map_or(Frame3::default(), |holder| frames[holder])
                    .then(local)
            })
            .collect()
    }

    /// The joints, at `values`, the robot's parts at `frames`.
    pub fn joints(&self, values: &[Vec<f64>], frames: &[Frame3]) -> Vec<Joint> {
        self.joints
            .iter()
            .enumerate()
            .filter_map(|(index, joint)| {
                let joint = joint.as_ref()?;
                let holder = self.holders[index].map_or(Frame3::default(), |holder| frames[holder]);
                Some(Joint {
                    key: self.keys[index].clone(),
                    kind: joint.kind,
                    output: joint.output,
                    ranges: joint.ranges.clone(),
                    values: values.get(index).cloned().unwrap_or_default(),
                    pitch: joint.pitch,
                    frame: holder.then(&joint.pivot),
                })
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Axis, PITCH, axes_along};

    #[test]
    fn a_part_moves_with_the_part_it_is_on() {
        // An arm on a base, turning around z where it is placed; a hand at
        // its end, fixed on it.
        let mut tree = Tree::default();
        tree.push("base", None, Frame3::default(), None);
        let placed = Frame3::standing([0.0, 0.0, 0.1], 0.0);
        let joint = Moving {
            kind: JointKind::Revolute,
            pivot: placed.then(&axes_along(Axis::Z)),
            pitch: PITCH,
            ranges: vec![[-180.0, 180.0]],
            start: vec![90.0],
            output: false,
        };
        tree.push("arm", Some(0), placed, Some(joint));
        tree.push(
            "hand",
            Some(1),
            Frame3::standing([0.2, 0.0, 0.0], 0.0),
            None,
        );
        let frames = tree.frames(&tree.starts());
        // The arm turned a quarter around its joint; the hand went along.
        assert!((frames[1].origin[2] - 0.1).abs() < 1e-9);
        assert!((frames[1].x[1] - 1.0).abs() < 1e-9, "{:?}", frames[1]);
        let hand = frames[2].origin;
        assert!(
            hand[0].abs() < 1e-9 && (hand[1] - 0.2).abs() < 1e-9,
            "{hand:?}"
        );
        // At 0, as placed.
        let still = tree.frames(&[vec![], vec![0.0], vec![]]);
        assert!((still[2].origin[0] - 0.2).abs() < 1e-9);
        let joints = tree.joints(&tree.starts(), &frames);
        assert_eq!(joints.len(), 1);
        assert_eq!(joints[0].values, vec![90.0]);
        // The joint's frame stays on the base.
        assert!((joints[0].frame.x[0] - 1.0).abs() < 1e-9);
    }
}

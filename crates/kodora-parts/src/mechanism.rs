//! The robot as a mechanism: every part on the part it is on, moved by its
//! joint, from the reference down; and the loops its links close, kept
//! closed by a solver (damped least squares, as robot arms are moved).
//!
//! A link says that a frame of one part stays on a frame of another, as a
//! joint of its kind lets it: a revolute link leaves them only a turn
//! around their common z. Each link gives the equations its joint does
//! not let move (six less its motions): they are 0 when the loop is
//! closed. The motions of the joints are the unknowns. The rank `r` of
//! these equations (of their derivatives, where the robot is) gives the
//! mobility, `m = motions − r`, and the degree of hyperstatism, `h =
//! equations − r`: a four-bar linkage of revolute joints has 3 motions
//! and 5 equations of rank 2, so `m = 1` and `h = 3` (its axes must be
//! parallel).

use kodora_sim::Frame3;

use crate::JointKind;

/// Lengths are counted in tenths of a meter inside the solver, so that a
/// millimeter weighs about as much as a degree.
const LENGTH: f64 = 0.1;
/// A loop is closed when its equations are this close to 0 (in tenths of
/// a meter and radians).
const CLOSED: f64 = 1e-9;
/// The largest step of a motion the solver takes at once (radians, or
/// tenths of a meter).
const STEP: f64 = 0.25;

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
    /// Whether robot.yaml says where it is (`start:`): in a loop, it
    /// drives the others.
    pub held: bool,
}

/// A link that closes a loop of parts, checked.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Closing {
    /// The key of the part with `link:`, and of the part it is linked to.
    pub key: String,
    pub to_key: String,
    /// Their indexes in the tree.
    pub part: usize,
    pub to: usize,
    /// The link's frame on the part it is linked to, in that part's frame:
    /// its z along the link's axis.
    pub on_to: Frame3,
    /// The same frame on the part with `link:`, in its frame: where it is
    /// when every joint is at 0.
    pub on_part: Frame3,
    pub kind: JointKind,
    pub pitch: f64,
}

/// A link that closes a loop, where it is.
#[derive(Debug, Clone, PartialEq)]
pub struct Link {
    /// The key of the part with `link:`.
    pub key: String,
    /// The key of the part it is linked to.
    pub to: String,
    pub kind: JointKind,
    /// Its frame, on the part it is linked to, in the robot's frame.
    pub frame: Frame3,
    /// Whether the loop is closed there.
    pub closed: bool,
}

/// How free the robot is to move, from its joints and the loops its links
/// close.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Mobility {
    /// The motions of the joints.
    pub motions: usize,
    /// The equations of the links.
    pub equations: usize,
    /// How many of these equations are independent, where the robot is.
    pub rank: usize,
}

impl Mobility {
    /// How many motions are left free: `motions − rank`.
    pub fn mobility(&self) -> usize {
        self.motions.saturating_sub(self.rank)
    }

    /// How many equations repeat others (the axes of a planar four-bar
    /// linkage must be parallel: 3): `equations − rank`. A mechanism
    /// that is hyperstatic needs precise parts, or play, to be built.
    pub fn hyperstatism(&self) -> usize {
        self.equations.saturating_sub(self.rank)
    }
}

/// How the loops were closed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Closed {
    /// With the joints whose `start:` is written where it says.
    Yes,
    /// Only by moving some of these joints too.
    Moved,
    /// Not at all: the joints are where they start.
    No,
}

/// One motion of a joint the solver moves: the index of its part, its
/// index in the joint's motions, and whether it turns.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Variable {
    part: usize,
    motion: usize,
    turns: bool,
}

impl Variable {
    /// `value` (degrees or meters) in the solver's units (radians or
    /// tenths of a meter).
    fn inner(self, value: f64) -> f64 {
        if self.turns {
            value.to_radians()
        } else {
            value / LENGTH
        }
    }

    /// `inner` (radians or tenths of a meter) in degrees or meters.
    fn outer(self, inner: f64) -> f64 {
        if self.turns {
            inner.to_degrees()
        } else {
            inner * LENGTH
        }
    }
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
    /// The links that close loops.
    pub links: Vec<Closing>,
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

    /// Adds `link`, its frame on the part it is linked to given. Every
    /// part must be there already: its frame on the part with `link:` is
    /// where the other is when every joint is at 0.
    pub fn link(&mut self, mut link: Closing) {
        let frames = self.frames(&self.zeros());
        link.on_part = frames[link.part].seen(&frames[link.to].then(&link.on_to));
        self.links.push(link);
    }

    /// Every joint at 0.
    fn zeros(&self) -> Vec<Vec<f64>> {
        self.joints
            .iter()
            .map(|joint| {
                joint
                    .as_ref()
                    .map(|joint| vec![0.0; joint.start.len()])
                    .unwrap_or_default()
            })
            .collect()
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

    /// Where each joint is once the loops are closed, and how they were:
    /// the joints whose `start:` is written stay there and drive the
    /// others, which come from 0 (where the parts were placed assembled)
    /// step by step, so that a mechanism keeps its branch (a four-bar
    /// linkage does not cross). When they cannot, every joint moves from
    /// where it starts; when the loops still do not close, the joints are
    /// where they start.
    pub fn close(&self) -> (Vec<Vec<f64>>, Closed) {
        let starts = self.starts();
        if self.links.is_empty() {
            return (starts, Closed::Yes);
        }
        let variables = self.variables();
        let held = |variable: &Variable| {
            self.joints[variable.part]
                .as_ref()
                .is_some_and(|joint| joint.held)
        };
        let (driving, free): (Vec<Variable>, Vec<Variable>) =
            variables.iter().copied().partition(held);
        let target = |variable: &Variable| variable.inner(starts[variable.part][variable.motion]);
        let farthest = driving
            .iter()
            .map(|variable| target(variable).abs())
            .fold(0.0, f64::max);
        let steps = ((farthest / STEP).ceil() as usize).max(1);
        let mut values = self.zeros();
        let mut closed = true;
        for step in 1..=steps {
            let share = step as f64 / steps as f64;
            for variable in &driving {
                values[variable.part][variable.motion] = variable.outer(target(variable) * share);
            }
            if !self.solve(&mut values, &free) {
                closed = false;
                break;
            }
        }
        if closed {
            return (values, Closed::Yes);
        }
        let mut values = starts.clone();
        if self.solve(&mut values, &variables) {
            (values, Closed::Moved)
        } else {
            (starts, Closed::No)
        }
    }

    /// The mobility and the hyperstatism of the robot with its joints at
    /// `values`.
    pub fn mobility(&self, values: &[Vec<f64>]) -> Mobility {
        let variables = self.variables();
        let jacobian = self.jacobian(values, &variables);
        Mobility {
            motions: variables.len(),
            equations: jacobian.len(),
            rank: rank(&jacobian),
        }
    }

    /// The links, the parts at `frames`.
    pub fn link_frames(&self, frames: &[Frame3]) -> Vec<Link> {
        self.links
            .iter()
            .map(|link| {
                let on_to = frames[link.to].then(&link.on_to);
                let on_part = frames[link.part].then(&link.on_part);
                let mut equations = Vec::new();
                link_equations(link, &on_to.seen(&on_part), &mut equations);
                Link {
                    key: link.key.clone(),
                    to: link.to_key.clone(),
                    kind: link.kind,
                    frame: on_to,
                    closed: norm(&equations) < 1e-6,
                }
            })
            .collect()
    }

    /// Every motion of every joint.
    fn variables(&self) -> Vec<Variable> {
        let mut variables = Vec::new();
        for (part, joint) in self.joints.iter().enumerate() {
            if let Some(joint) = joint {
                for (motion, kind) in joint.kind.motions().iter().enumerate() {
                    variables.push(Variable {
                        part,
                        motion,
                        turns: kind.turns(),
                    });
                }
            }
        }
        variables
    }

    /// The equations of every link, the joints at `values`: 0 when the
    /// loops are closed.
    fn equations(&self, values: &[Vec<f64>]) -> Vec<f64> {
        let frames = self.frames(values);
        let mut equations = Vec::new();
        for link in &self.links {
            let on_to = frames[link.to].then(&link.on_to);
            let on_part = frames[link.part].then(&link.on_part);
            link_equations(link, &on_to.seen(&on_part), &mut equations);
        }
        equations
    }

    /// How each equation changes with each motion of `variables` (in the
    /// solver's units), the joints at `values`: a row per equation.
    fn jacobian(&self, values: &[Vec<f64>], variables: &[Variable]) -> Vec<Vec<f64>> {
        const H: f64 = 1e-6;
        let rows = self.equations(values).len();
        let mut jacobian = vec![vec![0.0; variables.len()]; rows];
        let mut moved = values.to_vec();
        for (column, variable) in variables.iter().enumerate() {
            let value = values[variable.part][variable.motion];
            let at = |inner: f64| variable.outer(variable.inner(value) + inner);
            moved[variable.part][variable.motion] = at(H);
            let after = self.equations(&moved);
            moved[variable.part][variable.motion] = at(-H);
            let before = self.equations(&moved);
            moved[variable.part][variable.motion] = value;
            for row in 0..rows {
                jacobian[row][column] = (after[row] - before[row]) / (2.0 * H);
            }
        }
        jacobian
    }

    /// Moves the motions `free` until the loops are closed (damped least
    /// squares, the damping grown when a step does not help), within their
    /// ranges. Returns whether they are closed.
    fn solve(&self, values: &mut [Vec<f64>], free: &[Variable]) -> bool {
        let mut error = norm(&self.equations(values));
        let mut damping = 1e-3;
        for _ in 0..200 {
            if error < CLOSED {
                return true;
            }
            if free.is_empty() {
                return false;
            }
            let jacobian = self.jacobian(values, free);
            let equations = self.equations(values);
            loop {
                let Some(mut step) = damped_step(&jacobian, &equations, damping) else {
                    damping *= 10.0;
                    if damping > 1e6 {
                        return false;
                    }
                    continue;
                };
                let largest = step.iter().map(|value| value.abs()).fold(0.0, f64::max);
                if largest > STEP {
                    step.iter_mut().for_each(|value| *value *= STEP / largest);
                }
                let mut tried = values.to_vec();
                for (variable, delta) in free.iter().zip(&step) {
                    let value = &mut tried[variable.part][variable.motion];
                    let moved = variable.outer(variable.inner(*value) + delta);
                    let range = self.joints[variable.part]
                        .as_ref()
                        .and_then(|joint| joint.ranges.get(variable.motion))
                        .copied()
                        .unwrap_or([f64::NEG_INFINITY, f64::INFINITY]);
                    *value = moved.clamp(range[0], range[1]);
                }
                let now = norm(&self.equations(&tried));
                if now < error {
                    values.clone_from_slice(&tried);
                    error = now;
                    damping = (damping / 10.0).max(1e-9);
                    break;
                }
                damping *= 10.0;
                if damping > 1e6 {
                    return error < CLOSED;
                }
            }
        }
        error < CLOSED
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

/// The equations of `link` whose two frames are `seen` from each other
/// (the frame on the part with `link:` seen from the one on the other
/// part): what its joint does not let move.
fn link_equations(link: &Closing, seen: &Frame3, out: &mut Vec<f64>) {
    let d = seen.origin.map(|value| value / LENGTH);
    let (x, y, z) = (seen.x, seen.y, seen.z);
    // The small turn between them, around x, y and z.
    let turn = [
        (y[2] - z[1]) / 2.0,
        (z[0] - x[2]) / 2.0,
        (x[1] - y[0]) / 2.0,
    ];
    match link.kind {
        JointKind::Fixed => out.extend(d.into_iter().chain(turn)),
        JointKind::Revolute => out.extend([d[0], d[1], d[2], z[0], z[1]]),
        JointKind::Prismatic => out.extend([d[0], d[1], turn[0], turn[1], turn[2]]),
        JointKind::Cylindrical => out.extend([d[0], d[1], z[0], z[1]]),
        JointKind::Helical => {
            // Along its axis, as far as its turn says (of a turn or more).
            let pitch = link.pitch;
            let angle = x[1].atan2(x[0]);
            let mut off = seen.origin[2] - pitch * angle / std::f64::consts::TAU;
            if pitch.abs() > 1e-12 {
                off -= pitch * (off / pitch).round();
            }
            out.extend([d[0], d[1], z[0], z[1], off / LENGTH]);
        }
        JointKind::Spherical => out.extend(d),
        JointKind::Universal => out.extend([d[0], d[1], d[2], x[1]]),
        JointKind::Planar => out.extend([d[2], z[0], z[1]]),
        JointKind::SphereCylinder => out.extend([d[0], d[1]]),
        JointKind::CylinderPlane => out.extend([d[2], x[2]]),
        JointKind::SpherePlane => out.push(d[2]),
    }
}

fn norm(values: &[f64]) -> f64 {
    values.iter().map(|value| value * value).sum::<f64>().sqrt()
}

/// The step `Jᵀ (J Jᵀ + λ² I)⁻¹ (−e)` that brings the equations `e`
/// toward 0, `J` their `jacobian`, `λ` the `damping`; `None` when the
/// system cannot be solved.
fn damped_step(jacobian: &[Vec<f64>], equations: &[f64], damping: f64) -> Option<Vec<f64>> {
    let rows = jacobian.len();
    let columns = jacobian.first().map_or(0, Vec::len);
    let mut system = vec![vec![0.0; rows + 1]; rows];
    for i in 0..rows {
        for j in 0..rows {
            system[i][j] = (0..columns).map(|k| jacobian[i][k] * jacobian[j][k]).sum();
        }
        system[i][i] += damping * damping;
        system[i][rows] = -equations[i];
    }
    let solved = solve_linear(system)?;
    Some(
        (0..columns)
            .map(|k| (0..rows).map(|i| jacobian[i][k] * solved[i]).sum())
            .collect(),
    )
}

/// The solution of the square system `rows` (each row: its coefficients,
/// then its right-hand side), by Gaussian elimination.
fn solve_linear(mut rows: Vec<Vec<f64>>) -> Option<Vec<f64>> {
    let size = rows.len();
    for column in 0..size {
        let pivot = (column..size)
            .max_by(|a, b| rows[*a][column].abs().total_cmp(&rows[*b][column].abs()))?;
        if rows[pivot][column].abs() < 1e-14 {
            return None;
        }
        rows.swap(column, pivot);
        let top = rows[column].clone();
        for row in &mut rows[column + 1..] {
            let factor = row[column] / top[column];
            for (value, above) in row.iter_mut().zip(&top).skip(column) {
                *value -= factor * above;
            }
        }
    }
    let mut solution = vec![0.0; size];
    for row in (0..size).rev() {
        let known: f64 = (row + 1..size).map(|k| rows[row][k] * solution[k]).sum();
        solution[row] = (rows[row][size] - known) / rows[row][row];
    }
    Some(solution)
}

/// How many rows of `matrix` are independent (Gaussian elimination with
/// full pivoting; a value under a millionth of the largest is 0).
fn rank(matrix: &[Vec<f64>]) -> usize {
    let mut rows: Vec<Vec<f64>> = matrix.to_vec();
    let columns = rows.first().map_or(0, Vec::len);
    let largest = rows
        .iter()
        .flatten()
        .map(|value| value.abs())
        .fold(0.0, f64::max);
    let tolerance = 1e-6 * largest.max(1e-3);
    let mut rank = 0;
    let mut used = vec![false; columns];
    while rank < rows.len() {
        // The largest value left, in a row not used yet.
        let mut best: Option<(usize, usize, f64)> = None;
        for (row, values) in rows.iter().enumerate().skip(rank) {
            for (column, value) in values.iter().enumerate() {
                if !used[column] && best.is_none_or(|(_, _, size)| value.abs() > size) {
                    best = Some((row, column, value.abs()));
                }
            }
        }
        let Some((row, column, size)) = best else {
            break;
        };
        if size < tolerance {
            break;
        }
        rows.swap(rank, row);
        used[column] = true;
        let top = rows[rank].clone();
        for other in &mut rows[rank + 1..] {
            let factor = other[column] / top[column];
            for (value, above) in other.iter_mut().zip(&top) {
                *value -= factor * above;
            }
        }
        rank += 1;
    }
    rank
}

/// A link of `kind` between two parts, for the tests of the assembly.
#[cfg(test)]
pub(crate) fn tests_link(kind: JointKind) -> Closing {
    Closing {
        key: "a".to_owned(),
        to_key: "b".to_owned(),
        part: 0,
        to: 1,
        on_to: Frame3::default(),
        on_part: Frame3::default(),
        kind,
        pitch: crate::PITCH,
    }
}

/// The equations of `link`, its frames `seen` from each other.
#[cfg(test)]
pub(crate) fn tests_equations(link: &Closing, seen: &Frame3) -> Vec<f64> {
    let mut equations = Vec::new();
    link_equations(link, seen, &mut equations);
    equations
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
            held: true,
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

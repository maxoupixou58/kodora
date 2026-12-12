//! Where the wires of the graph go, drawn as in the block diagrams of
//! control engineering: straight lines that turn at right angles and go
//! around the nodes, never through them.
//!
//! A wire leaves an output (on the right side of a node) and reaches an
//! input (on the left side of another). When the input is further right,
//! the wire goes across the space between them. Otherwise (a feedback
//! loop, such as `/cmd_vel` from a node back to the simulator), or when a
//! node stands in the way, it goes around: down (or up) past the nodes,
//! along a lane of its own, then up (or down) to the input. Shorter loops
//! get the lanes closer to the nodes, so loops sit inside each other
//! instead of crossing.
//!
//! The wires of one topic form a net. The wires of one output to several
//! inputs share their first lines, and a dot shows where they part; the
//! wires of several outputs to one input meet at a dot.
//!
//! Everything is in units of the graph: the camera puts it on the screen.

use std::collections::BTreeMap;

use eframe::egui::{Pos2, Rect, pos2};

/// How far a wire goes straight out of a socket before it turns.
const STUB: f32 = 18.0;
/// The space between two wires side by side.
pub const LANE: f32 = 14.0;
/// The space between the nodes and the lanes that go around them.
const CLEAR: f32 = 24.0;
/// The space kept around a node that a wire passes by.
const MARGIN: f32 = 6.0;
/// Going above the nodes counts as this much longer: feedback loops go
/// below, as in block diagrams, unless above is much shorter.
const ABOVE: f32 = 120.0;

/// A wire to route, from the output `from` of the node `from_card` to the
/// input `to` of the node `to_card` (indexes of the nodes given to
/// [`route`]). Wires of the same topic share a `net`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Wire {
    pub net: usize,
    pub from: Pos2,
    pub from_card: usize,
    pub to: Pos2,
    pub to_card: usize,
}

/// Where the name of a topic can be written: the longest level line of an
/// output's wires, from `left` to `right`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Label {
    pub left: Pos2,
    pub right: Pos2,
}

impl Label {
    /// The length of the line.
    pub fn room(&self) -> f32 {
        self.right.x - self.left.x
    }
}

/// The routed wires.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Routes {
    /// The corners of each wire, from its output to its input, in the
    /// order of the wires given.
    pub paths: Vec<Vec<Pos2>>,
    /// Where the wires of a net part or meet: (net, point).
    pub junctions: Vec<(usize, Pos2)>,
    /// Where the name of each output's wires goes: (the first of its wires,
    /// where).
    pub labels: Vec<(usize, Label)>,
}

/// Routes `wires` around `cards` (the nodes, in the graph).
pub fn route(cards: &[Rect], wires: &[Wire]) -> Routes {
    // The wires of each output, routed together: (net, node) -> wires.
    let mut outputs: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
    for (index, wire) in wires.iter().enumerate() {
        outputs
            .entry((wire.net, wire.from_card))
            .or_default()
            .push(index);
    }
    // The outputs whose wires span less first: their loops get the inner
    // lanes.
    let mut order: Vec<(f32, (usize, usize))> = outputs
        .iter()
        .map(|(output, members)| {
            let xs = members
                .iter()
                .flat_map(|&index| [wires[index].from.x, wires[index].to.x]);
            let (low, high) = xs.fold((f32::INFINITY, f32::NEG_INFINITY), |(low, high), x| {
                (low.min(x), high.max(x))
            });
            (high - low, *output)
        })
        .collect();
    order.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));

    let mut router = Router {
        cards,
        placed: Vec::new(),
    };
    let mut paths = vec![Vec::new(); wires.len()];
    for (_, output) in order {
        let members = &outputs[&output];
        for (index, path) in router.route_net(output.0, members, wires) {
            paths[index] = path;
        }
    }
    let junctions = junctions(wires, &paths);
    let labels = labels(wires, &paths, outputs.values());
    Routes {
        paths,
        junctions,
        labels,
    }
}

/// A straight line of a wire already routed.
#[derive(Debug, Clone, Copy)]
struct Line {
    net: usize,
    a: Pos2,
    b: Pos2,
}

struct Router<'a> {
    cards: &'a [Rect],
    placed: Vec<Line>,
}

impl Router<'_> {
    /// The wires `members` of one output of `net` (indexes in `wires`),
    /// each with its corners.
    fn route_net(
        &mut self,
        net: usize,
        members: &[usize],
        wires: &[Wire],
    ) -> Vec<(usize, Vec<Pos2>)> {
        let mut routed = Vec::new();
        let mut around: Vec<usize> = Vec::new();
        let from = wires[members[0]].from;
        // The vertical line of the wires across, that the others share.
        let mut trunk = None;

        // Across: one vertical line between the node and the inputs on
        // its right, shared by the wires of the net.
        let ahead: Vec<usize> = members
            .iter()
            .copied()
            .filter(|&index| wires[index].to.x - from.x >= 2.0 * STUB)
            .collect();
        around.extend(members.iter().filter(|index| !ahead.contains(index)));
        if !ahead.is_empty() {
            let low = from.x + STUB;
            let high = ahead
                .iter()
                .map(|&index| wires[index].to.x - STUB)
                .fold(f32::INFINITY, f32::min);
            let mut best: Option<(f32, Vec<usize>)> = None;
            for x in lanes((low + high) / 2.0, low, high) {
                let fit: Vec<usize> = ahead
                    .iter()
                    .copied()
                    .filter(|&index| {
                        let wire = wires[index];
                        let path = across(wire, x);
                        let own = [wire.from_card, wire.to_card];
                        !self.blocked_path(&path, &own) && !self.crowded(net, path[1], path[2])
                    })
                    .collect();
                let better = best.as_ref().is_none_or(|(_, most)| fit.len() > most.len());
                if better {
                    let all = fit.len() == ahead.len();
                    best = Some((x, fit));
                    if all {
                        break;
                    }
                }
            }
            let (x, fit) = best.unwrap_or_default();
            if !fit.is_empty() {
                trunk = Some(x);
            }
            for &index in &ahead {
                if fit.contains(&index) {
                    routed.push((index, simplify(across(wires[index], x).to_vec())));
                } else {
                    around.push(index);
                }
            }
        }

        // Around the nodes: below, or above when that is much shorter.
        if !around.is_empty() {
            let below = self.around(net, &around, wires, (true, trunk));
            let above = self.around(net, &around, wires, (false, trunk));
            let cost = |paths: &[(usize, Vec<Pos2>)]| -> f32 {
                paths.iter().map(|(_, path)| length(path)).sum()
            };
            let chosen = if cost(&above) + ABOVE < cost(&below) {
                above
            } else {
                below
            };
            routed.extend(chosen);
        }
        for (_, path) in &routed {
            for line in path.windows(2) {
                self.placed.push(Line {
                    net,
                    a: line[0],
                    b: line[1],
                });
            }
        }
        routed
    }

    /// The wires `members` of `net`, going around the nodes: right of the
    /// output (at `trunk`, if the other wires of the output turn there),
    /// down (`below`) or up to a lane past the nodes, along it, then to
    /// each input.
    fn around(
        &self,
        net: usize,
        members: &[usize],
        wires: &[Wire],
        (below, trunk): (bool, Option<f32>),
    ) -> Vec<(usize, Vec<Pos2>)> {
        let first = wires[members[0]];
        let (from, from_card) = (first.from, first.from_card);
        let away = if below { 1.0 } else { -1.0 };
        let mut out = trunk.unwrap_or(from.x + STUB);
        let mut ins: Vec<f32> = members
            .iter()
            .map(|&index| wires[index].to.x - STUB)
            .collect();
        let mut shift = 0.0;
        let mut lane = from.y;
        // Each try moves one line that is in the way; a few dozen are
        // more than any graph needs.
        for _ in 0..60 {
            let low = ins.iter().copied().fold(out, f32::min);
            let high = ins.iter().copied().fold(out, f32::max);
            // Past every node over the whole width of the lane.
            let ends = self
                .cards
                .iter()
                .enumerate()
                .filter(|(index, card)| {
                    *index == from_card
                        || members.iter().any(|&wire| wires[wire].to_card == *index)
                        || (card.max.x + MARGIN > low && card.min.x - MARGIN < high)
                })
                .map(|(_, card)| if below { card.max.y } else { card.min.y });
            let edge = if below {
                ends.fold(f32::NEG_INFINITY, f32::max)
            } else {
                ends.fold(f32::INFINITY, f32::min)
            };
            lane = edge + away * (CLEAR + shift);

            let (top, bottom) = (pos2(out, from.y), pos2(out, lane));
            if let Some(card) = self.blocking(top, bottom, &[from_card]) {
                out = card.max.x + LANE;
                continue;
            }
            if self.crowded(net, top, bottom) {
                out += LANE;
                continue;
            }
            if self.crowded(net, pos2(low, lane), pos2(high, lane))
                || self
                    .blocking(pos2(low, lane), pos2(high, lane), &[])
                    .is_some()
            {
                shift += LANE;
                continue;
            }
            let mut moved = false;
            for (k, &index) in members.iter().enumerate() {
                let wire = wires[index];
                let (start, end) = (pos2(ins[k], lane), pos2(ins[k], wire.to.y));
                if let Some(card) = self.blocking(start, end, &[wire.to_card]) {
                    ins[k] = card.min.x - LANE;
                    moved = true;
                    break;
                }
                if self.crowded(net, start, end) {
                    ins[k] -= LANE;
                    moved = true;
                    break;
                }
            }
            if !moved {
                break;
            }
        }
        members
            .iter()
            .zip(&ins)
            .map(|(&index, &x)| {
                let wire = wires[index];
                let path = vec![
                    from,
                    pos2(out, from.y),
                    pos2(out, lane),
                    pos2(x, lane),
                    pos2(x, wire.to.y),
                    wire.to,
                ];
                (index, simplify(path))
            })
            .collect()
    }

    /// Whether a node stands on one of the lines of `path`. The nodes
    /// `own` (where the wire starts and ends) may be touched.
    fn blocked_path(&self, path: &[Pos2], own: &[usize]) -> bool {
        path.windows(2)
            .any(|line| self.blocking(line[0], line[1], own).is_some())
    }

    /// The first node (with its margin) that the line from `a` to `b`
    /// goes through. The nodes `own` may be touched.
    fn blocking(&self, a: Pos2, b: Pos2, own: &[usize]) -> Option<Rect> {
        self.cards.iter().enumerate().find_map(|(index, card)| {
            let card = if own.contains(&index) {
                card.shrink(1.0)
            } else {
                card.expand(MARGIN)
            };
            crosses(card, a, b).then_some(card)
        })
    }

    /// Whether a wire of another net runs along the line from `a` to `b`,
    /// too close to tell them apart.
    fn crowded(&self, net: usize, a: Pos2, b: Pos2) -> bool {
        let vertical = (a.x - b.x).abs() < 0.01;
        self.placed
            .iter()
            .filter(|line| line.net != net)
            .any(|line| {
                let line_vertical = (line.a.x - line.b.x).abs() < 0.01;
                let line_level = (line.a.y - line.b.y).abs() < 0.01;
                if vertical && line_vertical {
                    (line.a.x - a.x).abs() < LANE * 0.9 && overlap(a.y, b.y, line.a.y, line.b.y)
                } else if !vertical && line_level {
                    (line.a.y - a.y).abs() < LANE * 0.9 && overlap(a.x, b.x, line.a.x, line.b.x)
                } else {
                    false
                }
            })
    }
}

/// A wire across the space between two nodes, turning at `x`.
fn across(wire: Wire, x: f32) -> [Pos2; 4] {
    [wire.from, pos2(x, wire.from.y), pos2(x, wire.to.y), wire.to]
}

/// Where a vertical line may go between `low` and `high`: `middle` first,
/// then further and further from it on both sides.
fn lanes(middle: f32, low: f32, high: f32) -> impl Iterator<Item = f32> {
    let middle = middle.clamp(low, high.max(low));
    (0..24)
        .map(move |step| {
            let distance = ((step + 1) / 2) as f32 * LANE;
            if step % 2 == 0 {
                middle + distance
            } else {
                middle - distance
            }
        })
        .filter(move |x| *x >= low && *x <= high.max(low))
}

/// Whether the line from `a` to `b` goes into `rect` (touching its side
/// is not going in).
fn crosses(rect: Rect, a: Pos2, b: Pos2) -> bool {
    let (low, high) = (a.min(b), a.max(b));
    low.x < rect.max.x && high.x > rect.min.x && low.y < rect.max.y && high.y > rect.min.y
}

/// Whether the spans `a0..a1` and `b0..b1` share more than a point.
fn overlap(a0: f32, a1: f32, b0: f32, b1: f32) -> bool {
    a0.min(a1) < b0.max(b1) - 0.5 && b0.min(b1) < a0.max(a1) - 0.5
}

/// `path` without repeated points, nor points in the middle of a line.
fn simplify(path: Vec<Pos2>) -> Vec<Pos2> {
    let mut points: Vec<Pos2> = Vec::with_capacity(path.len());
    for point in path {
        if points
            .last()
            .is_some_and(|last| last.distance(point) < 0.01)
        {
            continue;
        }
        if let [.., before, last] = points.as_slice() {
            let same_x = (before.x - last.x).abs() < 0.01 && (last.x - point.x).abs() < 0.01;
            let same_y = (before.y - last.y).abs() < 0.01 && (last.y - point.y).abs() < 0.01;
            if same_x || same_y {
                points.pop();
            }
        }
        points.push(point);
    }
    points
}

/// The length of a path.
pub fn length(path: &[Pos2]) -> f32 {
    path.windows(2).map(|line| line[0].distance(line[1])).sum()
}

/// Where the wires of each net part: a corner of one wire that lies on
/// another wire of the net, which goes on in another direction there.
fn junctions(wires: &[Wire], paths: &[Vec<Pos2>]) -> Vec<(usize, Pos2)> {
    let mut found: Vec<(usize, Pos2)> = Vec::new();
    for (index, path) in paths.iter().enumerate() {
        let net = wires[index].net;
        for corner in 1..path.len().saturating_sub(1) {
            let point = path[corner];
            let way = (
                Some(direction(path[corner - 1], point)),
                Some(direction(point, path[corner + 1])),
            );
            // Another wire of the net passes here but comes from elsewhere
            // (wires that meet) or goes elsewhere (wires that part).
            let meets = paths.iter().enumerate().any(|(other, other_path)| {
                other != index
                    && wires[other].net == net
                    && way_at(other_path, point).is_some_and(|other| other != way)
            });
            let known = found
                .iter()
                .any(|(seen, at)| *seen == net && at.distance(point) < 0.5);
            if meets && !known {
                found.push((net, point));
            }
        }
    }
    found
}

/// Where `path` comes from and where it goes when it passes `point`, if it
/// does: `None` for the side where the path starts or ends.
type Way = (Option<(i8, i8)>, Option<(i8, i8)>);

fn way_at(path: &[Pos2], point: Pos2) -> Option<Way> {
    let at = |index: usize| path[index].distance(point) < 0.5;
    if let Some(corner) = (0..path.len()).find(|&index| at(index)) {
        let into = corner
            .checked_sub(1)
            .map(|before| direction(path[before], path[corner]));
        let out = path
            .get(corner + 1)
            .map(|&after| direction(path[corner], after));
        return Some((into, out));
    }
    path.windows(2).find_map(|line| {
        let (a, b) = (line[0], line[1]);
        let on_line =
            (a.x - b.x).abs() < 0.01 && (a.x - point.x).abs() < 0.5 && between(point.y, a.y, b.y)
                || (a.y - b.y).abs() < 0.01
                    && (a.y - point.y).abs() < 0.5
                    && between(point.x, a.x, b.x);
        on_line.then(|| (Some(direction(a, b)), Some(direction(a, b))))
    })
}

fn between(value: f32, a: f32, b: f32) -> bool {
    value >= a.min(b) - 0.5 && value <= a.max(b) + 0.5
}

/// The direction of the line from `a` to `b`: (-1, 0, 1) on each axis.
fn direction(a: Pos2, b: Pos2) -> (i8, i8) {
    let sign = |value: f32| {
        if value > 0.01 {
            1
        } else if value < -0.01 {
            -1
        } else {
            0
        }
    };
    (sign(b.x - a.x), sign(b.y - a.y))
}

/// Where each net's name goes: on its longest level line.
fn labels<'a>(
    wires: &[Wire],
    paths: &[Vec<Pos2>],
    outputs: impl Iterator<Item = &'a Vec<usize>>,
) -> Vec<(usize, Label)> {
    let mut labels: Vec<(usize, Label)> = Vec::new();
    for members in outputs {
        let mut best: Option<Label> = None;
        for &index in members {
            for line in paths[index].windows(2) {
                let (a, b) = (line[0], line[1]);
                if (a.y - b.y).abs() > 0.01 {
                    continue;
                }
                let label = Label {
                    left: if a.x < b.x { a } else { b },
                    right: if a.x < b.x { b } else { a },
                };
                if best.is_none_or(|best| label.room() > best.room()) {
                    best = Some(label);
                }
            }
        }
        let net = wires[members[0]].net;
        // Outputs whose wires share their longest line share its name.
        let shared = |(seen, line): &(usize, Label), label: Label| {
            wires[*seen].net == net
                && line.left.distance(label.left) < 1.0
                && line.right.distance(label.right) < 1.0
        };
        if let Some(label) = best
            && !labels.iter().any(|seen| shared(seen, label))
        {
            labels.push((members[0], label));
        }
    }
    labels
}

#[cfg(test)]
mod tests {
    use super::*;
    use eframe::egui::vec2;

    fn card(x: f32, y: f32, height: f32) -> Rect {
        Rect::from_min_size(pos2(x, y), vec2(200.0, height))
    }

    /// The point of `rect`'s right (output) or left (input) side at `dy`
    /// from its top.
    fn side(rect: Rect, output: bool, dy: f32) -> Pos2 {
        let x = if output { rect.max.x } else { rect.min.x };
        pos2(x, rect.min.y + dy)
    }

    /// Every line is level or vertical, and no line goes into a node but
    /// where the wire starts and ends.
    fn check(cards: &[Rect], wires: &[Wire], routes: &Routes) {
        for (wire, path) in wires.iter().zip(&routes.paths) {
            assert_eq!(path.first(), Some(&wire.from));
            assert_eq!(path.last(), Some(&wire.to));
            for line in path.windows(2) {
                let (a, b) = (line[0], line[1]);
                assert!(
                    (a.x - b.x).abs() < 0.01 || (a.y - b.y).abs() < 0.01,
                    "a slanted line in {path:?}"
                );
                for (index, card) in cards.iter().enumerate() {
                    let card = if index == wire.from_card || index == wire.to_card {
                        card.shrink(1.0)
                    } else {
                        *card
                    };
                    assert!(!crosses(card, a, b), "{path:?} goes through {card:?}");
                }
            }
        }
    }

    #[test]
    fn a_wire_crosses_the_space_between_two_nodes() {
        let cards = [card(0.0, 0.0, 100.0), card(300.0, 40.0, 100.0)];
        let wires = [Wire {
            net: 0,
            from: side(cards[0], true, 30.0),
            from_card: 0,
            to: side(cards[1], false, 60.0),
            to_card: 1,
        }];
        let routes = route(&cards, &wires);
        check(&cards, &wires, &routes);
        // Out, down at the middle of the space, in.
        assert_eq!(
            routes.paths[0],
            [
                pos2(200.0, 30.0),
                pos2(250.0, 30.0),
                pos2(250.0, 100.0),
                pos2(300.0, 100.0)
            ]
        );
    }

    #[test]
    fn a_feedback_loop_goes_below_the_nodes() {
        // sim → avoid on /scan, and avoid → sim on /cmd_vel.
        let cards = [card(0.0, 0.0, 200.0), card(300.0, 20.0, 120.0)];
        let wires = [
            Wire {
                net: 0,
                from: side(cards[0], true, 40.0),
                from_card: 0,
                to: side(cards[1], false, 100.0),
                to_card: 1,
            },
            Wire {
                net: 1,
                from: side(cards[1], true, 30.0),
                from_card: 1,
                to: side(cards[0], false, 150.0),
                to_card: 0,
            },
        ];
        let routes = route(&cards, &wires);
        check(&cards, &wires, &routes);
        let back = &routes.paths[1];
        assert_eq!(back.len(), 6, "{back:?}");
        // Right of avoid, below both nodes, left of sim.
        assert_eq!(back[1].x, 500.0 + STUB);
        assert_eq!(back[2].y, 200.0 + CLEAR);
        assert_eq!(back[3].x, -STUB);
        // Its name goes on the lane below the nodes.
        let (wire, label) = routes.labels[1];
        assert_eq!(wire, 1);
        assert_eq!(label.left.y, 200.0 + CLEAR);
        assert!(label.room() > 500.0);
    }

    #[test]
    fn loops_get_lanes_of_their_own() {
        // Two nodes publish back to the first one: the shorter loop runs
        // inside the longer one.
        let cards = [
            card(0.0, 0.0, 100.0),
            card(300.0, 0.0, 100.0),
            card(600.0, 0.0, 100.0),
        ];
        let wires = [
            Wire {
                net: 0,
                from: side(cards[1], true, 50.0),
                from_card: 1,
                to: side(cards[0], false, 40.0),
                to_card: 0,
            },
            Wire {
                net: 1,
                from: side(cards[2], true, 50.0),
                from_card: 2,
                to: side(cards[0], false, 60.0),
                to_card: 0,
            },
        ];
        let routes = route(&cards, &wires);
        check(&cards, &wires, &routes);
        let lane = |path: &Vec<Pos2>| path[2].y;
        let (short, long) = (&routes.paths[0], &routes.paths[1]);
        assert_eq!(lane(short), 100.0 + CLEAR);
        assert_eq!(lane(long), 100.0 + CLEAR + LANE);
        // Their ways up to the first node are side by side too.
        assert_eq!(short[3].x, -STUB);
        assert_eq!(long[3].x, -STUB - LANE);
    }

    #[test]
    fn a_node_in_the_way_is_gone_around() {
        let cards = [
            card(0.0, 0.0, 100.0),
            card(300.0, -20.0, 140.0),
            card(600.0, 0.0, 100.0),
        ];
        let wires = [Wire {
            net: 0,
            from: side(cards[0], true, 50.0),
            from_card: 0,
            to: side(cards[2], false, 50.0),
            to_card: 2,
        }];
        let routes = route(&cards, &wires);
        check(&cards, &wires, &routes);
        assert_eq!(routes.paths[0][2].y, 120.0 + CLEAR, "{:?}", routes.paths[0]);
    }

    #[test]
    fn wires_that_meet_on_their_way_to_one_input_get_a_dot() {
        // Two nodes publish the same topic to a third one on their left: a
        // feedback loop above and one below meet on the way to the input.
        let cards = [
            card(0.0, 0.0, 100.0),
            card(300.0, -150.0, 100.0),
            card(300.0, 150.0, 100.0),
        ];
        let to = side(cards[0], false, 50.0);
        let wires = [
            Wire {
                net: 0,
                from: side(cards[1], true, 50.0),
                from_card: 1,
                to,
                to_card: 0,
            },
            Wire {
                net: 0,
                from: side(cards[2], true, 50.0),
                from_card: 2,
                to,
                to_card: 0,
            },
        ];
        let routes = route(&cards, &wires);
        check(&cards, &wires, &routes);
        let ends = |path: &Vec<Pos2>| path[path.len() - 2];
        assert_eq!(ends(&routes.paths[0]), ends(&routes.paths[1]));
        assert_eq!(routes.junctions, [(0, ends(&routes.paths[0]))]);
    }

    #[test]
    fn the_wires_of_a_net_share_their_way_and_part_at_a_dot() {
        let cards = [
            card(0.0, 0.0, 100.0),
            card(300.0, -100.0, 100.0),
            card(300.0, 100.0, 100.0),
        ];
        let from = side(cards[0], true, 50.0);
        let wires = [
            Wire {
                net: 0,
                from,
                from_card: 0,
                to: side(cards[1], false, 50.0),
                to_card: 1,
            },
            Wire {
                net: 0,
                from,
                from_card: 0,
                to: side(cards[2], false, 50.0),
                to_card: 2,
            },
        ];
        let routes = route(&cards, &wires);
        check(&cards, &wires, &routes);
        assert_eq!(routes.paths[0][1], routes.paths[1][1]);
        // They part where the line out of the node turns.
        assert_eq!(routes.junctions, [(0, pos2(250.0, 50.0))]);
    }

    #[test]
    fn paths_keep_only_their_corners() {
        let path = vec![
            pos2(0.0, 0.0),
            pos2(5.0, 0.0),
            pos2(10.0, 0.0),
            pos2(10.0, 0.0),
            pos2(10.0, 8.0),
        ];
        assert_eq!(
            simplify(path),
            [pos2(0.0, 0.0), pos2(10.0, 0.0), pos2(10.0, 8.0)]
        );
    }
}

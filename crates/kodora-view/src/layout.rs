//! Where the nodes of the graph go until the user moves them: in
//! columns, so that data flows from left to right.
//!
//! - Each node is ranked by the longest chain of nodes that feed it (it
//!   listens to what they publish), and placed in the column of its rank.
//! - Loops (`sim` → `/scan` → `avoid` → `/cmd_vel` → `sim`) are broken by
//!   choosing where they start: the wire that goes back is drawn from
//!   right to left.
//! - Within a column, nodes are sorted to stay close to what they are
//!   connected to, which avoids most crossings, and stacked by height.

use std::collections::{BTreeMap, BTreeSet};

use eframe::egui::{Pos2, Vec2, pos2, vec2};
use kodora_core::graph::NodeInfo;

/// Space between two columns, and between two nodes of a column, in
/// units of the graph.
pub const GAP: Vec2 = vec2(90.0, 30.0);

/// The topics a node publishes and listens to: all the layout depends on.
pub type Shape = BTreeMap<String, (BTreeSet<String>, BTreeSet<String>)>;

/// The shape of the graph of `nodes` (see [`Shape`]).
pub fn shape(nodes: &[NodeInfo]) -> Shape {
    let mut shape = Shape::new();
    for node in nodes {
        let (publishes, listens) = shape.entry(node.name.clone()).or_default();
        publishes.extend(node.publishers.iter().map(|info| info.topic.clone()));
        listens.extend(node.subscribers.iter().map(|info| info.topic.clone()));
    }
    shape
}

/// The top left corner of each node of `shape`, in units of the graph.
/// `sizes` are the sizes of the nodes as drawn.
pub fn place(shape: &Shape, sizes: &BTreeMap<String, Vec2>) -> BTreeMap<String, Pos2> {
    // Who publishes and who listens to each topic.
    let mut publishers: BTreeMap<&str, BTreeSet<&str>> = BTreeMap::new();
    let mut subscribers: BTreeMap<&str, BTreeSet<&str>> = BTreeMap::new();
    for (node, (publishes, listens)) in shape {
        for topic in publishes {
            publishers.entry(topic).or_default().insert(node);
        }
        for topic in listens {
            subscribers.entry(topic).or_default().insert(node);
        }
    }
    // Node A feeds node B when B listens to a topic that A publishes.
    let mut feeds: BTreeMap<&str, BTreeSet<&str>> = shape
        .keys()
        .map(|node| (node.as_str(), BTreeSet::new()))
        .collect();
    for (topic, from) in &publishers {
        for to in subscribers.get(topic).into_iter().flatten() {
            for from in from {
                if from != to {
                    feeds.entry(from).or_default().insert(to);
                }
            }
        }
    }
    let ranks = rank_nodes(shape, &feeds);
    let mut columns: BTreeMap<usize, Vec<&str>> = BTreeMap::new();
    for node in shape.keys() {
        let rank = ranks.get(node.as_str()).copied().unwrap_or(0);
        columns.entry(rank).or_default().push(node);
    }
    let connected = |a: &str, b: &str| {
        feeds.get(a).is_some_and(|to| to.contains(b))
            || feeds.get(b).is_some_and(|to| to.contains(a))
    };
    let size = |node: &str| sizes.get(node).copied().unwrap_or(vec2(200.0, 100.0));

    let mut places: BTreeMap<String, Pos2> = BTreeMap::new();
    // The middle of each node placed, to sort the next columns.
    let mut middles: BTreeMap<&str, f32> = BTreeMap::new();
    let mut x = 0.0;
    for nodes in columns.values() {
        let mut sorted: Vec<(f32, &str)> = nodes
            .iter()
            .map(|node| {
                let near: Vec<f32> = middles
                    .iter()
                    .filter(|(other, _)| connected(node, other))
                    .map(|(_, middle)| *middle)
                    .collect();
                // Nodes connected to nothing on their left go last.
                let key = if near.is_empty() {
                    f32::INFINITY
                } else {
                    near.iter().sum::<f32>() / near.len() as f32
                };
                (key, *node)
            })
            .collect();
        sorted.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(b.1)));
        let height: f32 = sorted.iter().map(|(_, node)| size(node).y).sum::<f32>()
            + GAP.y * (sorted.len().saturating_sub(1)) as f32;
        let width = sorted
            .iter()
            .map(|(_, node)| size(node).x)
            .fold(0.0, f32::max);
        let mut y = -height / 2.0;
        for (_, node) in sorted {
            places.insert(node.to_owned(), pos2(x, y));
            middles.insert(node, y + size(node).y / 2.0);
            y += size(node).y + GAP.y;
        }
        x += width + GAP.x;
    }
    places
}

/// The rank of each node: the length of the longest chain of nodes that
/// feed it, once the loops are broken.
fn rank_nodes<'a>(
    shape: &'a Shape,
    feeds: &BTreeMap<&'a str, BTreeSet<&'a str>>,
) -> BTreeMap<&'a str, usize> {
    let fed: BTreeSet<&str> = feeds.values().flatten().copied().collect();
    // Where to start: first the nodes that nothing feeds (they start the
    // flow of data), then the ones that publish the most compared to what
    // they listen to (a simulator rather than the node that drives it).
    let mut starts: Vec<&str> = shape.keys().map(String::as_str).collect();
    starts.sort_by_key(|node| {
        let (publishes, listens) = &shape[*node];
        let balance = publishes.len() as i64 - listens.len() as i64;
        (fed.contains(node), -balance, *node)
    });

    // Explore from each start; an arrow to a node still being explored
    // closes a loop and is ignored.
    let mut state: BTreeMap<&str, Visit> = BTreeMap::new();
    let mut forward: BTreeMap<&str, Vec<&str>> = BTreeMap::new();
    for start in starts {
        explore(start, feeds, &mut state, &mut forward);
    }

    // Longest chains, following the remaining arrows in order (Kahn).
    let mut waiting: BTreeMap<&str, usize> = shape.keys().map(|node| (node.as_str(), 0)).collect();
    for to in forward.values().flatten() {
        *waiting.entry(to).or_default() += 1;
    }
    let mut ready: Vec<&str> = waiting
        .iter()
        .filter(|(_, count)| **count == 0)
        .map(|(node, _)| *node)
        .collect();
    let mut ranks: BTreeMap<&str, usize> = BTreeMap::new();
    while let Some(node) = ready.pop() {
        let rank = ranks.get(node).copied().unwrap_or(0);
        ranks.insert(node, rank);
        for to in forward.get(node).into_iter().flatten() {
            let best = ranks.entry(to).or_insert(0);
            *best = (*best).max(rank + 1);
            if let Some(count) = waiting.get_mut(to) {
                *count -= 1;
                if *count == 0 {
                    ready.push(to);
                }
            }
        }
    }
    ranks
}

#[derive(Clone, Copy, PartialEq)]
enum Visit {
    Exploring,
    Done,
}

/// Depth-first exploration from `node`, keeping only the arrows that do not
/// close a loop in `forward`.
fn explore<'a>(
    node: &'a str,
    feeds: &BTreeMap<&'a str, BTreeSet<&'a str>>,
    state: &mut BTreeMap<&'a str, Visit>,
    forward: &mut BTreeMap<&'a str, Vec<&'a str>>,
) {
    if state.contains_key(node) {
        return;
    }
    state.insert(node, Visit::Exploring);
    for to in feeds.get(node).into_iter().flatten() {
        if state.get(to) != Some(&Visit::Exploring) {
            forward.entry(node).or_default().push(to);
            explore(to, feeds, state, forward);
        }
    }
    state.insert(node, Visit::Done);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn node(
        name: &str,
        publishes: &[&str],
        listens: &[&str],
    ) -> (String, (BTreeSet<String>, BTreeSet<String>)) {
        let set = |topics: &[&str]| topics.iter().map(|t| (*t).to_owned()).collect();
        (name.to_owned(), (set(publishes), set(listens)))
    }

    /// Every node is 200 × 100.
    fn places(shape: &Shape) -> BTreeMap<String, Pos2> {
        let sizes = shape
            .keys()
            .map(|name| (name.clone(), vec2(200.0, 100.0)))
            .collect();
        place(shape, &sizes)
    }

    #[test]
    fn data_flows_from_left_to_right() {
        let shape = Shape::from([
            node("talker", &["/chatter"], &[]),
            node("listener", &[], &["/chatter"]),
        ]);
        let places = places(&shape);
        assert_eq!(places["talker"], pos2(0.0, -50.0));
        assert_eq!(places["listener"], pos2(200.0 + GAP.x, -50.0));
    }

    #[test]
    fn loops_start_at_the_node_that_publishes_the_most() {
        // The mobile robot: the window's `/cmd_vel/teleop` publisher is
        // hidden, so nobody shown publishes it.
        let shape = Shape::from([
            node(
                "sim",
                &["/scan", "/odom", "/sim/pose"],
                &["/cmd_vel", "/cmd_vel/teleop"],
            ),
            node("avoid", &["/cmd_vel/in"], &["/scan"]),
            node("safety", &["/cmd_vel"], &["/cmd_vel/in", "/scan"]),
        ]);
        let places = places(&shape);
        assert!(places["sim"].x < places["avoid"].x);
        assert!(places["avoid"].x < places["safety"].x);
    }

    #[test]
    fn nodes_go_after_everything_that_feeds_them() {
        // `fuse` listens to `camera` directly and through `detect`.
        let shape = Shape::from([
            node("camera", &["/image"], &[]),
            node("detect", &["/objects"], &["/image"]),
            node("fuse", &[], &["/image", "/objects"]),
        ]);
        let places = places(&shape);
        assert!(places["camera"].x < places["detect"].x);
        assert!(places["detect"].x < places["fuse"].x);
    }

    #[test]
    fn rows_follow_the_connections_and_do_not_overlap() {
        // Two separate chains, b → d above a → c once sorted by name...
        let shape = Shape::from([
            node("a", &["/z"], &[]),
            node("b", &["/y"], &[]),
            node("c", &[], &["/z"]),
            node("d", &[], &["/y"]),
        ]);
        let places = places(&shape);
        assert_eq!(places["a"].y, -100.0 - GAP.y / 2.0);
        assert_eq!(places["b"].y, GAP.y / 2.0);
        // ... each listener stays on the row of what it listens to.
        assert_eq!(places["c"].y, places["a"].y);
        assert_eq!(places["d"].y, places["b"].y);
    }

    #[test]
    fn lonely_nodes_and_self_loops_are_placed() {
        let shape = Shape::from([
            node("alone", &[], &[]),
            node("echo", &["/loop"], &["/loop"]),
        ]);
        let places = places(&shape);
        assert_eq!(places.len(), 2);
        assert_eq!(places["alone"].x, places["echo"].x);
        assert!(place(&Shape::new(), &BTreeMap::new()).is_empty());
    }

    #[test]
    fn the_shape_merges_nodes_of_the_same_name() {
        let topic = |name: &str| kodora_core::graph::TopicInfo {
            topic: name.to_owned(),
            type_name: "String".to_owned(),
            signature: "String(data: string)".to_owned(),
        };
        let first = NodeInfo {
            name: "twin".to_owned(),
            publishers: vec![topic("/a")],
            ..NodeInfo::default()
        };
        let second = NodeInfo {
            name: "twin".to_owned(),
            subscribers: vec![topic("/b")],
            ..NodeInfo::default()
        };
        let shape = shape(&[first, second]);
        assert_eq!(shape.len(), 1);
        assert_eq!(
            shape["twin"],
            (
                BTreeSet::from(["/a".to_owned()]),
                BTreeSet::from(["/b".to_owned()])
            )
        );
    }
}

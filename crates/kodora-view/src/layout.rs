//! Where the boxes of the graph go: nodes and topics in columns, so that
//! data flows from left to right.
//!
//! - Each node is ranked by the longest chain of nodes that feed it, and
//!   placed in the column of its rank.
//! - A topic goes just right of its rightmost publisher; a topic that nobody
//!   publishes goes just left of its leftmost subscriber.
//! - Loops (`sim` → `/scan` → `avoid` → `/cmd_vel` → `sim`) are broken by
//!   choosing where they start: the arrow that goes back is drawn as a curve.
//! - Within a column, boxes are sorted to stay close to what they are
//!   connected to, which avoids most crossings.

use std::collections::{BTreeMap, BTreeSet};

use kodora_core::graph::NodeInfo;

/// A box of the graph.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Item {
    Node(String),
    Topic(String),
}

/// Where a box goes: its column, counted from the left, and its row,
/// counted from the middle of the column (half rows center the columns
/// with an even number of boxes).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Place {
    pub column: usize,
    pub row: f32,
}

/// An arrow: a node publishes a topic, or a topic goes to a node.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub struct Edge {
    pub from: Item,
    pub to: Item,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Layout {
    pub places: BTreeMap<Item, Place>,
    pub edges: Vec<Edge>,
    /// Number of columns used.
    pub columns: usize,
}

impl Layout {
    /// Arrows that go to the left (or stay in their column): the ones that
    /// close a loop. They are drawn as curves.
    pub fn goes_back(&self, edge: &Edge) -> bool {
        match (self.places.get(&edge.from), self.places.get(&edge.to)) {
            (Some(from), Some(to)) => to.column <= from.column,
            _ => false,
        }
    }
}

/// The topics a node publishes and listens to: all the layout depends on.
/// When it does not change, the boxes stay where the user moved them.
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

/// Places the nodes and topics of `shape`.
pub fn layout(shape: &Shape) -> Layout {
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
    let node_column = |node: &str| 2 * ranks.get(node).copied().unwrap_or(0) + 1;

    // Columns: nodes in odd columns, topics in between.
    let mut columns: BTreeMap<Item, usize> = shape
        .keys()
        .map(|node| (Item::Node(node.clone()), node_column(node)))
        .collect();
    let topics: BTreeSet<&str> = publishers
        .keys()
        .chain(subscribers.keys())
        .copied()
        .collect();
    for topic in &topics {
        let column = match publishers.get(topic) {
            Some(nodes) => {
                nodes
                    .iter()
                    .map(|node| node_column(node))
                    .max()
                    .unwrap_or(1)
                    + 1
            }
            None => {
                let nodes = subscribers.get(topic).into_iter().flatten();
                nodes.map(|node| node_column(node)).min().unwrap_or(1) - 1
            }
        };
        columns.insert(Item::Topic((*topic).to_owned()), column);
    }
    // Remove the empty columns.
    let used: BTreeSet<usize> = columns.values().copied().collect();
    let compact: BTreeMap<usize, usize> = used
        .iter()
        .enumerate()
        .map(|(index, column)| (*column, index))
        .collect();
    for column in columns.values_mut() {
        *column = compact[column];
    }

    let mut edges = BTreeSet::new();
    for (topic, nodes) in &publishers {
        for node in nodes {
            edges.insert(Edge {
                from: Item::Node((*node).to_owned()),
                to: Item::Topic((*topic).to_owned()),
            });
        }
    }
    for (topic, nodes) in &subscribers {
        for node in nodes {
            edges.insert(Edge {
                from: Item::Topic((*topic).to_owned()),
                to: Item::Node((*node).to_owned()),
            });
        }
    }
    let edges: Vec<Edge> = edges.into_iter().collect();
    let places = place_rows(&columns, &edges, used.len());
    Layout {
        places,
        edges,
        columns: used.len(),
    }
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

/// Sorts the boxes of each column, from left to right: a box goes near the
/// boxes it is connected to in the columns already placed.
fn place_rows(
    columns: &BTreeMap<Item, usize>,
    edges: &[Edge],
    count: usize,
) -> BTreeMap<Item, Place> {
    let mut places: BTreeMap<Item, Place> = BTreeMap::new();
    for column in 0..count {
        let mut items: Vec<(f32, &Item)> = columns
            .iter()
            .filter(|(_, c)| **c == column)
            .map(|(item, _)| {
                let rows: Vec<f32> = edges
                    .iter()
                    .filter_map(|edge| {
                        let other = if &edge.from == item {
                            &edge.to
                        } else if &edge.to == item {
                            &edge.from
                        } else {
                            return None;
                        };
                        places.get(other).map(|place| place.row)
                    })
                    .collect();
                // Boxes connected to nothing on their left go last.
                let key = if rows.is_empty() {
                    f32::INFINITY
                } else {
                    rows.iter().sum::<f32>() / rows.len() as f32
                };
                (key, item)
            })
            .collect();
        items.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(b.1)));
        let middle = (items.len() as f32 - 1.0) / 2.0;
        for (index, (_, item)) in items.into_iter().enumerate() {
            let row = index as f32 - middle;
            places.insert(item.clone(), Place { column, row });
        }
    }
    places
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

    fn column(layout: &Layout, item: Item) -> usize {
        layout.places[&item].column
    }

    fn n(name: &str) -> Item {
        Item::Node(name.to_owned())
    }

    fn t(name: &str) -> Item {
        Item::Topic(name.to_owned())
    }

    #[test]
    fn data_flows_from_left_to_right() {
        let shape = Shape::from([
            node("talker", &["/chatter"], &[]),
            node("listener", &[], &["/chatter"]),
        ]);
        let layout = layout(&shape);
        assert_eq!(layout.columns, 3);
        assert_eq!(column(&layout, n("talker")), 0);
        assert_eq!(column(&layout, t("/chatter")), 1);
        assert_eq!(column(&layout, n("listener")), 2);
        assert!(layout.places.values().all(|place| place.row == 0.0));
        assert_eq!(layout.edges.len(), 2);
        assert!(layout.edges.iter().all(|edge| !layout.goes_back(edge)));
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
            node("avoid", &["/cmd_vel"], &["/scan"]),
        ]);
        let layout = layout(&shape);
        assert_eq!(column(&layout, t("/cmd_vel/teleop")), 0);
        assert_eq!(column(&layout, n("sim")), 1);
        assert_eq!(column(&layout, t("/scan")), 2);
        assert_eq!(column(&layout, t("/odom")), 2);
        assert_eq!(column(&layout, n("avoid")), 3);
        assert_eq!(column(&layout, t("/cmd_vel")), 4);
        let back: Vec<&Edge> = layout
            .edges
            .iter()
            .filter(|e| layout.goes_back(e))
            .collect();
        assert_eq!(
            back,
            [&Edge {
                from: t("/cmd_vel"),
                to: n("sim")
            }]
        );
        // `/scan`, which goes on to `avoid`, is not pushed to the end.
        let scan = layout.places[&t("/scan")].row;
        assert!((-1.0..=1.0).contains(&scan), "row of /scan: {scan}");
    }

    #[test]
    fn nodes_go_after_everything_that_feeds_them() {
        // `fuse` listens to `camera` directly and through `detect`.
        let shape = Shape::from([
            node("camera", &["/image"], &[]),
            node("detect", &["/objects"], &["/image"]),
            node("fuse", &[], &["/image", "/objects"]),
        ]);
        let layout = layout(&shape);
        assert_eq!(column(&layout, n("camera")), 0);
        assert_eq!(column(&layout, n("detect")), 2);
        assert_eq!(column(&layout, t("/objects")), 3);
        assert_eq!(column(&layout, n("fuse")), 4);
    }

    #[test]
    fn rows_follow_the_connections() {
        // Two separate chains: each topic stays on the row of its node.
        let shape = Shape::from([
            node("a", &["/z"], &[]),
            node("b", &["/y"], &[]),
            node("c", &[], &["/z"]),
            node("d", &[], &["/y"]),
        ]);
        let layout = layout(&shape);
        let row = |item: Item| layout.places[&item].row;
        assert_eq!(row(n("a")), -0.5);
        assert_eq!(row(n("b")), 0.5);
        assert_eq!(row(t("/z")), row(n("a")));
        assert_eq!(row(n("c")), row(n("a")));
        assert_eq!(row(n("d")), row(n("b")));
    }

    #[test]
    fn lonely_nodes_and_self_loops_are_placed() {
        let shape = Shape::from([
            node("alone", &[], &[]),
            node("echo", &["/loop"], &["/loop"]),
        ]);
        let layout = layout(&shape);
        assert_eq!(layout.places.len(), 3);
        assert_eq!(column(&layout, n("alone")), 0);
        assert_eq!(column(&layout, t("/loop")), 1);
        assert!(layout.goes_back(&Edge {
            from: t("/loop"),
            to: n("echo")
        }));
        assert_eq!(super::layout(&Shape::new()), Layout::default());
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

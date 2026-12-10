//! Tools see the nodes of a robot: who is there and what they do.

// Panicking on unexpected errors is the right behavior in tests.
#![allow(clippy::unwrap_used, clippy::expect_used)]

use std::time::{Duration, Instant};

use kodora_core::graph::{Graph, NodeInfo};
use kodora_core::msgs::{LaserScan, Message, Twist};
use kodora_core::{Inbox, Node, Router};

/// Waits until `graph` shows what `check` expects.
fn wait_until(graph: &Graph, what: &str, check: impl Fn(&[NodeInfo]) -> bool) -> Vec<NodeInfo> {
    let deadline = Instant::now() + Duration::from_secs(10);
    loop {
        let nodes = graph.nodes();
        if check(&nodes) {
            return nodes;
        }
        assert!(Instant::now() < deadline, "{what}: still {nodes:#?}");
        std::thread::sleep(Duration::from_millis(20));
    }
}

fn names(nodes: &[NodeInfo]) -> Vec<&str> {
    nodes.iter().map(|node| node.name.as_str()).collect()
}

#[test]
fn a_tool_sees_nodes_come_change_and_go() {
    let router = Router::start_on_free_port().unwrap();
    let sim = Node::connect("sim", router.endpoint()).unwrap();
    sim.set_program("simulator");
    let _scan = sim.publisher("scan", LaserScan::schema()).unwrap();

    let tool = Node::connect("_tool", router.endpoint()).unwrap();
    let graph = Graph::watch(&tool).unwrap();

    // Nodes already running are known as soon as `watch` returns.
    let nodes = graph.nodes();
    assert_eq!(names(&nodes), ["_tool", "sim"]);
    let sim_info = &nodes[1];
    assert!(nodes[0].is_hidden());
    assert_eq!(sim_info.program, "simulator");
    assert_eq!(sim_info.pid, std::process::id());
    assert_eq!(sim_info.id, sim.id());
    assert_eq!(sim_info.publishers.len(), 1);
    assert_eq!(sim_info.publishers[0].topic, "/scan");
    assert_eq!(sim_info.publishers[0].type_name, "LaserScan");
    assert_eq!(
        sim_info.publishers[0].fingerprint(),
        LaserScan::schema().fingerprint()
    );

    // A node that arrives later, then subscribes.
    let changes = graph.changes();
    let avoid = Node::connect("avoid", router.endpoint()).unwrap();
    let inbox = Inbox::new();
    let subscriber = avoid
        .subscriber("scan", LaserScan::schema(), &inbox)
        .unwrap();
    wait_until(&graph, "avoid subscribes to /scan", |nodes| {
        nodes
            .iter()
            .any(|node| node.name == "avoid" && node.subscribers.len() == 1)
    });
    assert!(graph.changes() > changes);

    // A dropped subscriber disappears from the description.
    drop(subscriber);
    wait_until(&graph, "avoid unsubscribes", |nodes| {
        nodes
            .iter()
            .any(|node| node.name == "avoid" && node.subscribers.is_empty())
    });

    // A node that stops disappears.
    drop(avoid);
    wait_until(&graph, "avoid leaves", |nodes| {
        names(nodes) == ["_tool", "sim"]
    });
}

#[test]
fn two_nodes_with_the_same_name_are_both_seen() {
    let router = Router::start_on_free_port().unwrap();
    let first = Node::connect("avoid", router.endpoint()).unwrap();
    let second = Node::connect("avoid", router.endpoint()).unwrap();
    let _publisher = second.publisher("cmd_vel", Twist::schema()).unwrap();
    assert_ne!(first.id(), second.id());

    let tool = Node::connect("_tool", router.endpoint()).unwrap();
    let graph = Graph::watch(&tool).unwrap();
    let nodes = wait_until(&graph, "both nodes", |nodes| nodes.len() == 3);
    assert_eq!(names(&nodes), ["_tool", "avoid", "avoid"]);

    // One leaves: the other one is still there.
    drop(second);
    let nodes = wait_until(&graph, "one avoid left", |nodes| nodes.len() == 2);
    assert_eq!(nodes[1].id, first.id());
}

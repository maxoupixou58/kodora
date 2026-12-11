//! Stopping a robot: nodes hear `kd run`'s shutdown request.

// Panicking on unexpected errors is the right behavior in tests.
#![allow(clippy::unwrap_used, clippy::expect_used)]

use std::thread;
use std::time::{Duration, Instant};

use kodora_core::graph::Graph;
use kodora_core::{Node, Router};

/// Waits until `condition` holds, or fails after a few seconds.
fn wait_for(what: &str, condition: impl Fn() -> bool) {
    let deadline = Instant::now() + Duration::from_secs(5);
    while !condition() {
        assert!(Instant::now() < deadline, "timed out waiting for {what}");
        thread::sleep(Duration::from_millis(10));
    }
}

#[test]
fn every_node_hears_the_shutdown_request() {
    let router = Router::start_on_free_port().unwrap();
    let run = Node::connect("_run", router.endpoint()).unwrap();
    let talker = Node::connect("talker", router.endpoint()).unwrap();
    let listener = Node::connect("listener", router.endpoint()).unwrap();
    assert!(!talker.shutdown_requested());

    // A node declares its shutdown listener before it announces itself, and
    // the router receives a session's declarations in order: once `_run`
    // sees both nodes, the router knows where to send the request (as when
    // `kd run` stops nodes that have been running for a while).
    let graph = Graph::watch(&run).unwrap();
    wait_for("both nodes", || {
        let nodes = graph.nodes();
        ["talker", "listener"]
            .iter()
            .all(|name| nodes.iter().any(|node| node.name == *name))
    });

    run.request_shutdown().unwrap();
    wait_for("the shutdown request", || {
        talker.shutdown_requested() && listener.shutdown_requested()
    });

    // A node started afterwards (when the robot restarts) runs normally.
    let restarted = Node::connect("talker", router.endpoint()).unwrap();
    thread::sleep(Duration::from_millis(200));
    assert!(!restarted.shutdown_requested());
}

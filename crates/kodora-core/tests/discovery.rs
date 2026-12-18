//! Robots on the local network: found by discovery, reached by address,
//! and kept apart.

// Panicking on unexpected errors is the right behavior in tests.
#![allow(clippy::unwrap_used, clippy::expect_used)]

use std::sync::Arc;
use std::time::{Duration, Instant};

use kodora_core::discovery::{FoundRobot, ROBOT_DATA, RobotInfo, find_robots, robot_at};
use kodora_core::graph::Graph;
use kodora_core::{Field, FieldType, Node, Offer, Publisher, Router, Schema};

/// A robot as `kd run --network` starts it: a network router, `kd run`'s
/// own node offering the robot's description, and one node.
struct Robot {
    router: Router,
    _run: Node,
    _offer: Offer,
    _node: Node,
    _publisher: Publisher,
}

fn start_robot(name: &str, node: &str) -> Robot {
    let router = Router::start_network().unwrap();
    let run = Node::connect("_run", router.endpoint()).unwrap();
    let info = RobotInfo {
        name: name.to_owned(),
        version: kodora_core::VERSION.to_owned(),
        host: "here".to_owned(),
        nodes: 1,
        simulator: false,
    };
    let offer = run.offer(ROBOT_DATA, move || info.to_json()).unwrap();
    let user_node = Node::connect(node, router.endpoint()).unwrap();
    let schema = Arc::new(Schema::new("Tick", vec![Field::new("n", FieldType::I64)]).unwrap());
    let publisher = user_node.publisher("tick", schema).unwrap();
    Robot {
        router,
        _run: run,
        _offer: offer,
        _node: user_node,
        _publisher: publisher,
    }
}

/// The robots found whose name is one of `names` (other robots may run on
/// the same network).
fn find(names: &[&str]) -> Vec<FoundRobot> {
    // Discovery can miss a robot that just started: look again until both
    // answer.
    let deadline = Instant::now() + Duration::from_secs(10);
    loop {
        let found: Vec<FoundRobot> = find_robots(Duration::from_secs(2))
            .unwrap()
            .into_iter()
            .filter(|robot| names.contains(&robot.info.name.as_str()))
            .collect();
        if found.len() == names.len() || Instant::now() > deadline {
            return found;
        }
    }
}

#[test]
fn robots_on_the_network_are_found_reached_and_kept_apart() {
    // Names unique to this run of the test.
    let alpha = format!("alpha_{}", std::process::id());
    let beta = format!("beta_{}", std::process::id());
    let a = start_robot(&alpha, "talker_a");
    // The first robot took the network port if it was free: the second one
    // gets another port.
    let b = start_robot(&beta, "talker_b");
    assert_ne!(a.router.port(), b.router.port());

    let found = find(&[&alpha, &beta]);
    let names: Vec<&str> = found.iter().map(|robot| robot.info.name.as_str()).collect();
    assert_eq!(names, [alpha.as_str(), beta.as_str()], "{found:?}");
    assert!(found[0].address.ends_with(&format!(":{}", a.router.port())));
    assert_eq!(found[0].info.nodes, 1);

    // A tool connected to one robot sees its nodes only: routers do not
    // connect to each other.
    let tool = Node::connect("_kd_test", &found[1].address).unwrap();
    let graph = Graph::watch(&tool).unwrap();
    let nodes: Vec<String> = graph
        .nodes()
        .into_iter()
        .filter(|node| !node.is_hidden())
        .map(|node| node.name)
        .collect();
    assert_eq!(nodes, ["talker_b"]);

    // By address, without discovery.
    let info = robot_at(&found[0].address, Duration::from_secs(2)).unwrap();
    assert_eq!(info.map(|info| info.name), Some(alpha.clone()));
}

#[test]
fn a_router_that_is_not_a_robot_has_no_description() {
    let router = Router::start_on_free_port().unwrap();
    assert_eq!(
        robot_at(router.endpoint(), Duration::from_millis(500)).unwrap(),
        None
    );
}

#[test]
fn a_network_router_leaves_a_taken_port_free() {
    // ROS 2's router listens on the same port as Kodora's network router.
    let router = Router::start_network_except(Some(kodora_core::discovery::NETWORK_PORT)).unwrap();
    assert_ne!(router.port(), kodora_core::discovery::NETWORK_PORT);
    assert_ne!(router.port(), 0);
}

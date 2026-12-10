//! Parameters: a tool reads and changes the values of a running node.

// Panicking on unexpected errors is the right behavior in tests.
#![allow(clippy::unwrap_used, clippy::expect_used)]

use std::time::{Duration, Instant};

use kodora_core::graph::{Graph, NodeInfo};
use kodora_core::{Node, Router};
use serde_json::{Map, Value as Json, json};

fn values(values: Json) -> Map<String, Json> {
    let Json::Object(values) = values else {
        panic!("not an object");
    };
    values
}

/// Waits until the graph shows `avoid` with `check` true.
fn wait_for_avoid(graph: &Graph, check: impl Fn(&NodeInfo) -> bool) -> NodeInfo {
    let deadline = Instant::now() + Duration::from_secs(10);
    loop {
        if let Some(info) = graph
            .nodes()
            .into_iter()
            .find(|node| node.name == "avoid" && check(node))
        {
            return info;
        }
        assert!(Instant::now() < deadline, "{:#?}", graph.nodes());
        std::thread::sleep(Duration::from_millis(20));
    }
}

#[test]
fn a_tool_changes_a_parameter_of_a_running_node() {
    let router = Router::start_on_free_port().unwrap();
    let avoid = Node::connect("avoid", router.endpoint()).unwrap();
    // As from robot.yaml, then from the code (robot.yaml wins).
    avoid.declare_param("speed", json!(0.5)).unwrap();
    assert_eq!(
        avoid.declare_param("speed", json!(0.3)).unwrap(),
        json!(0.5)
    );
    avoid.declare_param("label", json!("fast")).unwrap();

    let tool = Node::connect("_tool", router.endpoint()).unwrap();
    let graph = Graph::watch(&tool).unwrap();
    let info = wait_for_avoid(&graph, |node| node.params.len() == 2);
    assert_eq!(info.params["speed"], json!(0.5));

    // An integer is accepted for a number.
    let now = tool
        .set_params_of(&info, values(json!({"speed": 1})))
        .unwrap();
    assert_eq!(now["speed"], json!(1.0));
    assert_eq!(avoid.param("speed").unwrap(), json!(1.0));
    // The node is told, once.
    assert_eq!(avoid.param_changes(), [("speed".to_owned(), json!(1.0))]);
    assert!(avoid.param_changes().is_empty());
    // The description follows.
    wait_for_avoid(&graph, |node| node.params["speed"] == json!(1.0));

    // A change made by the node itself is not a change "from a tool".
    avoid.set_param("speed", json!(0.7)).unwrap();
    assert!(avoid.param_changes().is_empty());
}

#[test]
fn mistakes_are_explained_and_change_nothing() {
    let router = Router::start_on_free_port().unwrap();
    let avoid = Node::connect("avoid", router.endpoint()).unwrap();
    avoid.declare_param("speed", json!(0.3)).unwrap();
    avoid.declare_param("safe_distance", json!(0.5)).unwrap();
    let tool = Node::connect("_tool", router.endpoint()).unwrap();
    let graph = Graph::watch(&tool).unwrap();
    let info = wait_for_avoid(&graph, |node| node.params.len() == 2);

    let err = tool
        .set_params_of(&info, values(json!({"sped": 1.0})))
        .unwrap_err();
    assert_eq!(err.code(), "KD0906", "{err}");
    assert!(err.to_string().contains("did you mean `speed`?"), "{err}");

    let err = tool
        .set_params_of(
            &info,
            values(json!({"safe_distance": 0.2, "speed": "fast"})),
        )
        .unwrap_err();
    assert_eq!(err.code(), "KD0907", "{err}");
    assert_eq!(
        err.to_string().lines().next().unwrap(),
        "the parameter `speed` of node `avoid` is a number (it is 0.3): \
         it cannot be set to text \"fast\"."
    );
    assert_eq!(avoid.param("safe_distance").unwrap(), json!(0.5));
    assert!(avoid.param_changes().is_empty());

    // The node itself gets the same errors.
    assert_eq!(avoid.param("sped").unwrap_err().code(), "KD0906");
    assert_eq!(
        avoid.set_param("speed", json!(true)).unwrap_err().code(),
        "KD0907"
    );
    let err = avoid.declare_param("max-speed", json!(1.0)).unwrap_err();
    assert_eq!(err.code(), "KD0306", "{err}");
}

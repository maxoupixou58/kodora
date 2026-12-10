//! Services: one node answers the requests of another.

// Panicking on unexpected errors is the right behavior in tests.
#![allow(clippy::unwrap_used, clippy::expect_used)]

use std::thread;
use std::time::{Duration, Instant};

use kodora_core::graph::Graph;
use kodora_core::msgs::{Empty, Message, Twist, Vector3};
use kodora_core::{Error, Inbox, Node, Router, Service};

const TIMEOUT: Duration = Duration::from_secs(2);

/// A node offering `/double`, which doubles a vector. Requests are answered
/// on its own thread, as `node.spin()` would; it stops when `node` drops.
fn start_doubler(endpoint: &str) -> (Node, Service, thread::JoinHandle<()>) {
    let node = Node::connect("doubler", endpoint).unwrap();
    let inbox = Inbox::new();
    let service = node
        .service("double", Vector3::schema(), Vector3::schema(), &inbox)
        .unwrap();
    let handle = thread::spawn(move || {
        let deadline = Instant::now() + Duration::from_secs(10);
        while Instant::now() < deadline {
            let Some(received) = inbox.recv_timeout(Duration::from_millis(50)) else {
                continue;
            };
            let responder = received.reply.expect("a request");
            let request = Vector3::from_value(&received.result.unwrap()).unwrap();
            if request.x < 0.0 {
                responder.fail("negative numbers are not allowed");
                continue;
            }
            let answer = Vector3 {
                x: request.x * 2.0,
                y: request.y * 2.0,
                z: request.z * 2.0,
            };
            responder.reply(&answer.to_value()).unwrap();
        }
    });
    (node, service, handle)
}

fn vector(x: f64) -> Vector3 {
    Vector3 { x, y: 1.0, z: 0.0 }
}

#[test]
fn a_node_calls_a_service_of_another_node() {
    let router = Router::start_on_free_port().unwrap();
    let (_doubler, service, _thread) = start_doubler(router.endpoint());
    assert_eq!(service.name(), "/double");
    let caller = Node::connect("caller", router.endpoint()).unwrap();

    let answer = caller
        .call(
            "/double",
            &Vector3::schema(),
            &vector(21.0).to_value(),
            TIMEOUT,
        )
        .unwrap();
    assert_eq!(answer.node, "doubler");
    let value = answer.decode_as(&Vector3::schema()).unwrap();
    assert_eq!(Vector3::from_value(&value).unwrap().x, 42.0);
    // Tools decode the answer from its signature alone.
    let (schema, decoded) = answer.decode().unwrap();
    assert_eq!(schema.name(), "Vector3");
    assert_eq!(decoded, value);

    // The service failing is reported with its message.
    let err = caller
        .call(
            "double",
            &Vector3::schema(),
            &vector(-1.0).to_value(),
            TIMEOUT,
        )
        .unwrap_err();
    assert_eq!(err.code(), "KD0904", "{err}");
    assert!(err.to_string().contains("negative numbers"), "{err}");
}

#[test]
fn services_are_listed_in_the_node_description() {
    let router = Router::start_on_free_port().unwrap();
    let (_doubler, _service, _thread) = start_doubler(router.endpoint());
    let tool = Node::connect("_tool", router.endpoint()).unwrap();
    let graph = Graph::watch(&tool).unwrap();
    let nodes = graph.nodes();
    let doubler = nodes.iter().find(|node| node.name == "doubler").unwrap();
    assert_eq!(doubler.services.len(), 1);
    assert_eq!(doubler.services[0].name, "/double");
    assert_eq!(doubler.services[0].request.type_name, "Vector3");
    assert_eq!(
        doubler.services[0].response.signature,
        Vector3::schema().full_signature()
    );
}

#[test]
fn calling_an_unknown_service_suggests_a_close_name() {
    let router = Router::start_on_free_port().unwrap();
    let (_doubler, _service, _thread) = start_doubler(router.endpoint());
    let caller = Node::connect("caller", router.endpoint()).unwrap();

    let wait = Duration::from_millis(300);
    let err = caller
        .call("doubel", &Vector3::schema(), &vector(1.0).to_value(), wait)
        .unwrap_err();
    assert_eq!(err.code(), "KD0901", "{err}");
    assert!(err.to_string().contains("did you mean `/double`?"), "{err}");

    let err = caller
        .call("other", &Vector3::schema(), &vector(1.0).to_value(), wait)
        .unwrap_err();
    assert!(err.to_string().contains("`/double`"), "{err}");
}

#[test]
fn a_call_waits_for_a_service_that_is_starting() {
    let router = Router::start_on_free_port().unwrap();
    let caller = Node::connect("caller", router.endpoint()).unwrap();
    let endpoint = router.endpoint().to_owned();
    let starter = thread::spawn(move || {
        thread::sleep(Duration::from_millis(400));
        start_doubler(&endpoint)
    });
    let answer = caller
        .call(
            "double",
            &Vector3::schema(),
            &vector(2.0).to_value(),
            TIMEOUT,
        )
        .unwrap();
    let value = answer.decode_as(&Vector3::schema()).unwrap();
    assert_eq!(Vector3::from_value(&value).unwrap().x, 4.0);
    drop(starter.join().unwrap());
}

#[test]
fn types_are_checked_on_both_sides() {
    let router = Router::start_on_free_port().unwrap();
    let (_doubler, _service, _thread) = start_doubler(router.endpoint());
    let caller = Node::connect("caller", router.endpoint()).unwrap();

    // Wrong request type: the service refuses it without running.
    let err = caller
        .call(
            "double",
            &Twist::schema(),
            &Twist::default().to_value(),
            TIMEOUT,
        )
        .unwrap_err();
    assert_eq!(err.code(), "KD0903", "{err}");
    let message = err.to_string();
    assert!(message.contains("its request is Vector3("), "{message}");
    assert!(message.contains("this call uses Twist("), "{message}");

    // Wrong response type expected by the caller.
    let answer = caller
        .call(
            "double",
            &Vector3::schema(),
            &vector(1.0).to_value(),
            TIMEOUT,
        )
        .unwrap();
    let err = answer.decode_as(&Empty::schema()).unwrap_err();
    assert_eq!(err.code(), "KD0903", "{err}");
    assert!(
        err.to_string().contains("its response is Vector3("),
        "{err}"
    );
}

#[test]
fn a_service_that_never_answers_times_out() {
    let router = Router::start_on_free_port().unwrap();
    let slow = Node::connect("slow", router.endpoint()).unwrap();
    let inbox = Inbox::new();
    let _service = slow
        .service("slow", Empty::schema(), Empty::schema(), &inbox)
        .unwrap();
    let caller = Node::connect("caller", router.endpoint()).unwrap();

    let started = Instant::now();
    let err = caller
        .call(
            "slow",
            &Empty::schema(),
            &Empty.to_value(),
            Duration::from_millis(300),
        )
        .unwrap_err();
    assert_eq!(err.code(), "KD0902", "{err}");
    assert!(started.elapsed() >= Duration::from_millis(300));
    assert!(started.elapsed() < Duration::from_secs(2));

    // A request dropped without an answer is reported as a failure.
    let received = inbox.recv_timeout(TIMEOUT).unwrap();
    drop(received);
    let call = thread::spawn({
        let endpoint = router.endpoint().to_owned();
        move || {
            let caller = Node::connect("caller2", &endpoint).unwrap();
            caller.call("slow", &Empty::schema(), &Empty.to_value(), TIMEOUT)
        }
    });
    let received = inbox.recv_timeout(Duration::from_secs(5)).unwrap();
    drop(received);
    let err = call.join().unwrap().unwrap_err();
    assert_eq!(err.code(), "KD0904", "{err}");
    assert!(
        err.to_string().contains("stopped without answering"),
        "{err}"
    );
}

#[test]
fn a_node_cannot_call_its_own_service() {
    let router = Router::start_on_free_port().unwrap();
    let (doubler, _service, _thread) = start_doubler(router.endpoint());
    let err = doubler
        .call(
            "double",
            &Vector3::schema(),
            &vector(1.0).to_value(),
            TIMEOUT,
        )
        .unwrap_err();
    assert!(matches!(err, Error::SelfCall { .. }), "{err}");
    assert_eq!(err.code(), "KD0905");
}

#[test]
fn service_names_are_checked() {
    let router = Router::start_on_free_port().unwrap();
    let node = Node::connect("node", router.endpoint()).unwrap();
    let inbox = Inbox::new();
    let err = node
        .service("sim reset", Empty::schema(), Empty::schema(), &inbox)
        .err()
        .unwrap();
    assert_eq!(err.code(), "KD0305", "{err}");
    assert!(
        err.to_string().contains("not a valid service name"),
        "{err}"
    );
}

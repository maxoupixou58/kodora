//! Publish/subscribe through a local router, as `kd run` does.

// Panicking on unexpected errors is the right behavior in tests.
#![allow(clippy::unwrap_used, clippy::expect_used)]

use std::sync::Arc;
use std::time::{Duration, Instant};

use kodora_core::{Field, FieldType, Node, Router, Schema, Value};

fn chatter() -> Arc<Schema> {
    Arc::new(
        Schema::new(
            "Chatter",
            vec![
                Field::new("text", FieldType::String),
                Field::new("count", FieldType::I64),
            ],
        )
        .unwrap(),
    )
}

fn chatter_value(count: i64) -> Value {
    Value::Message(vec![Value::String("hello".into()), Value::I64(count)])
}

#[test]
fn two_nodes_exchange_messages() {
    let router = Router::start_on_free_port().unwrap();
    let talker = Node::connect("talker", router.endpoint()).unwrap();
    let listener = Node::connect("listener", router.endpoint()).unwrap();

    let publisher = talker.publisher("chatter", chatter()).unwrap();
    let subscriber = listener.subscriber("/chatter", chatter()).unwrap();
    assert_eq!(publisher.topic(), "/chatter");
    assert_eq!(subscriber.topic(), "/chatter");

    // The router needs a moment to learn about the new subscriber: publish
    // until the first message arrives, then check that messages keep coming.
    let deadline = Instant::now() + Duration::from_secs(10);
    let mut count = 0;
    let first = loop {
        assert!(Instant::now() < deadline, "no message received in 10 s");
        count += 1;
        publisher.publish(&chatter_value(count)).unwrap();
        if let Some(value) = subscriber.recv_timeout(Duration::from_millis(100)).unwrap() {
            break value;
        }
    };
    let Value::Message(fields) = first else {
        panic!("expected a message, got {first:?}");
    };
    assert_eq!(fields[0], Value::String("hello".into()));

    publisher.publish(&chatter_value(1000)).unwrap();
    let mut last = None;
    while let Some(value) = subscriber.recv_timeout(Duration::from_secs(2)).unwrap() {
        last = Some(value);
        if last == Some(chatter_value(1000)) {
            break;
        }
    }
    assert_eq!(last, Some(chatter_value(1000)));
}

#[test]
fn node_without_router_gives_a_clear_error() {
    // Find a port where nothing listens.
    let port = std::net::TcpListener::bind("127.0.0.1:0")
        .unwrap()
        .local_addr()
        .unwrap()
        .port();
    let start = Instant::now();
    let Err(err) = Node::connect("lonely", &format!("127.0.0.1:{port}")) else {
        panic!("connecting without a router should fail");
    };
    assert_eq!(err.code(), "KD0303");
    assert!(err.to_string().contains("kd run"), "{err}");
    assert!(
        start.elapsed() < Duration::from_secs(15),
        "took {:?}",
        start.elapsed()
    );
}

#[test]
fn invalid_names_are_rejected_before_connecting() {
    assert_eq!(
        Node::connect("bad name", "127.0.0.1:1")
            .err()
            .unwrap()
            .code(),
        "KD0302"
    );
}

#[test]
fn type_mismatch_is_reported_once_with_both_types() {
    let router = Router::start_on_free_port().unwrap();
    let talker = Node::connect("talker", router.endpoint()).unwrap();
    let listener = Node::connect("listener", router.endpoint()).unwrap();

    let publisher = talker.publisher("chatter", chatter()).unwrap();
    let other =
        Arc::new(Schema::new("Chatter", vec![Field::new("text", FieldType::String)]).unwrap());
    let subscriber = listener.subscriber("chatter", other).unwrap();

    let deadline = Instant::now() + Duration::from_secs(10);
    let err = loop {
        assert!(Instant::now() < deadline, "no mismatch reported in 10 s");
        publisher.publish(&chatter_value(1)).unwrap();
        match subscriber.recv_timeout(Duration::from_millis(100)) {
            Ok(None) => continue,
            Ok(Some(value)) => panic!("a message of the wrong type was returned: {value:?}"),
            Err(err) => break err,
        }
    };
    assert_eq!(err.code(), "KD0401");
    let text = err.to_string();
    assert!(
        text.contains("node `talker` publishes Chatter(text: str, count: int)"),
        "{text}"
    );
    assert!(text.contains("expects Chatter(text: str)"), "{text}");

    // The same problem is not reported again: later messages are dropped.
    for count in 0..5 {
        publisher.publish(&chatter_value(count)).unwrap();
    }
    assert!(
        subscriber
            .recv_timeout(Duration::from_millis(500))
            .unwrap()
            .is_none()
    );
}

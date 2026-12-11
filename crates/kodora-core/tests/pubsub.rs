//! Publish/subscribe through a local router, as `kd run` does.

// Panicking on unexpected errors is the right behavior in tests.
#![allow(clippy::unwrap_used, clippy::expect_used)]

use std::sync::Arc;
use std::time::{Duration, Instant};

use kodora_core::{Field, FieldType, Inbox, Node, Received, Router, Schema, Value};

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
    let inbox = Inbox::new();
    let subscriber = listener.subscriber("/chatter", chatter(), &inbox).unwrap();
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
        if let Some(received) = inbox.recv_timeout(Duration::from_millis(100)) {
            assert_eq!(received.subscriber, subscriber.id());
            break received.result.unwrap();
        }
    };
    let Value::Message(fields) = first else {
        panic!("expected a message, got {first:?}");
    };
    assert_eq!(fields[0], Value::String("hello".into()));

    // The first message can get through just before the publisher itself
    // learns that the subscriber exists. For a fraction of a millisecond
    // after that, Zenoh drops what it publishes (it skips topics nobody
    // listens to), so wait until it knows, as `kd topic pub` does.
    assert!(publisher.wait_for_subscribers(Duration::from_secs(10)));
    publisher.publish(&chatter_value(1000)).unwrap();
    let mut last = None;
    while let Some(Received { result, .. }) = inbox.recv_timeout(Duration::from_secs(2)) {
        last = Some(result.unwrap());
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
    let inbox = Inbox::new();
    let _subscriber = listener.subscriber("chatter", other, &inbox).unwrap();

    let deadline = Instant::now() + Duration::from_secs(10);
    let err = loop {
        assert!(Instant::now() < deadline, "no mismatch reported in 10 s");
        publisher.publish(&chatter_value(1)).unwrap();
        match inbox.recv_timeout(Duration::from_millis(100)) {
            None => continue,
            Some(Received {
                result: Ok(value), ..
            }) => {
                panic!("a message of the wrong type was returned: {value:?}")
            }
            Some(Received {
                result: Err(err), ..
            }) => break err,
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
    assert!(inbox.recv_timeout(Duration::from_millis(500)).is_none());
}

#[test]
fn one_inbox_collects_several_topics() {
    let router = Router::start_on_free_port().unwrap();
    let node = Node::connect("multi", router.endpoint()).unwrap();
    let inbox = Inbox::new();
    let sub_a = node.subscriber("a", chatter(), &inbox).unwrap();
    let sub_b = node.subscriber("b", chatter(), &inbox).unwrap();
    let pub_a = node.publisher("a", chatter()).unwrap();
    let pub_b = node.publisher("b", chatter()).unwrap();

    let deadline = Instant::now() + Duration::from_secs(10);
    let (mut seen_a, mut seen_b) = (false, false);
    while !(seen_a && seen_b) {
        assert!(Instant::now() < deadline, "a: {seen_a}, b: {seen_b}");
        pub_a.publish(&chatter_value(1)).unwrap();
        pub_b.publish(&chatter_value(2)).unwrap();
        while let Some(received) = inbox.recv_timeout(Duration::from_millis(50)) {
            let value = received.result.unwrap();
            if received.subscriber == sub_a.id() {
                assert_eq!(value, chatter_value(1));
                seen_a = true;
            } else {
                assert_eq!(received.subscriber, sub_b.id());
                assert_eq!(value, chatter_value(2));
                seen_b = true;
            }
        }
    }
}

/// `topics:` in robot.yaml: a node uses another topic than the one written
/// in its code, for its publishers, subscribers and services.
#[test]
fn renamed_topics_connect_nodes_without_changing_their_code() {
    let router = Router::start_on_free_port().unwrap();
    let talker = Node::connect("talker", router.endpoint()).unwrap();
    talker.rename_topic("chatter", "/robot1/chatter").unwrap();
    let listener = Node::connect("listener", router.endpoint()).unwrap();
    listener.rename_topic("/chatter", "robot1/chatter").unwrap();

    let publisher = talker.publisher("chatter", chatter()).unwrap();
    let inbox = Inbox::new();
    let subscriber = listener.subscriber("chatter", chatter(), &inbox).unwrap();
    assert_eq!(publisher.topic(), "/robot1/chatter");
    assert_eq!(subscriber.topic(), "/robot1/chatter");
    // Other topics keep their names.
    assert_eq!(
        talker.publisher("other", chatter()).unwrap().topic(),
        "/other"
    );

    assert!(publisher.wait_for_subscribers(Duration::from_secs(10)));
    publisher.publish(&chatter_value(1)).unwrap();
    let received = inbox.recv_timeout(Duration::from_secs(5)).unwrap();
    assert_eq!(received.result.unwrap(), chatter_value(1));

    // A wrong name is refused when it is given, not later.
    assert_eq!(
        talker
            .rename_topic("chatter", "bad name")
            .unwrap_err()
            .code(),
        "KD0301"
    );
}

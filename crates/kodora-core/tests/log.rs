//! Tools follow the output of the nodes, and fetch data offered by nodes.

// Panicking on unexpected errors is the right behavior in tests.
#![allow(clippy::unwrap_used, clippy::expect_used)]

use std::time::{Duration, Instant};

use kodora_core::log::{BOOK_LINES, Level, LogBook, LogFeed};
use kodora_core::{Node, Router};

#[test]
fn a_feed_gets_past_and_new_lines_in_order() {
    let router = Router::start_on_free_port().unwrap();
    let run = Node::connect("_run", router.endpoint()).unwrap();
    let book = LogBook::start(&run).unwrap();
    for i in 0..BOOK_LINES + 10 {
        book.add("talker", &format!("line {i}"), Level::Info);
    }

    let window = Node::connect("_view", router.endpoint()).unwrap();
    let feed = LogFeed::follow(&window, || {}).unwrap();
    // The book keeps the latest lines only.
    let lines = feed.lines();
    assert_eq!(lines.len(), BOOK_LINES);
    assert_eq!(lines[0].text, "line 10");
    assert_eq!(lines[0].seq, 10);

    book.add("kd run", "warning[KD1101]: …", Level::Warning);
    let deadline = Instant::now() + Duration::from_secs(10);
    while feed.lines().len() == BOOK_LINES {
        assert!(Instant::now() < deadline, "the new line never arrived");
        std::thread::sleep(Duration::from_millis(10));
    }
    let last = feed.lines().pop().unwrap();
    assert_eq!(last.node, "kd run");
    assert_eq!(last.level, Level::Warning);
}

#[test]
fn tools_fetch_the_data_a_node_offers() {
    let router = Router::start_on_free_port().unwrap();
    let sim = Node::connect("sim", router.endpoint()).unwrap();
    let tool = Node::connect("_tool", router.endpoint()).unwrap();
    let wait = Duration::from_secs(2);
    assert_eq!(tool.fetch("sim/world", wait).unwrap(), None);

    let _offer = sim
        .offer("sim/world", || b"{\"width\": 3}".to_vec())
        .unwrap();
    // The offer takes a moment to reach the router: ask until it answers.
    let deadline = Instant::now() + Duration::from_secs(5);
    let data = loop {
        if let Some(data) = tool.fetch("sim/world", wait).unwrap() {
            break data;
        }
        assert!(Instant::now() < deadline, "the offer was never found");
        std::thread::sleep(Duration::from_millis(50));
    };
    assert_eq!(data, b"{\"width\": 3}");
}

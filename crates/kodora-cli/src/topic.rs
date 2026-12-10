//! `kd topic`: see, measure and send the messages of the running robot.

use std::collections::{BTreeSet, HashSet, VecDeque};
use std::sync::{Arc, Mutex, mpsc};
use std::thread;
use std::time::{Duration, Instant};

use anstyle::Style;
use kodora_core::graph::{Graph, NodeInfo, TopicSummary, topics};
use kodora_core::names::normalize_topic;
use kodora_core::signature::parse_signature;
use kodora_core::{Node, RawMessage, Schema, Value, msgs, text};

use crate::diagnose::did_you_mean;
use crate::error::CliError;
use crate::interrupt::Interrupts;
use crate::live::{self, Target};
use crate::nodes::format_table;

/// How long `kd topic list` listens to measure the rates.
const RATE_WINDOW: Duration = Duration::from_millis(1500);
/// `kd topic hz` averages over this much time.
const HZ_WINDOW: Duration = Duration::from_secs(5);
/// `kd topic echo` shows this many items of a list, unless `--full`.
const LIST_ITEMS: usize = 10;
/// How long `kd topic pub` waits for a subscriber before sending.
const MATCH_TIMEOUT: Duration = Duration::from_secs(2);

/// The nodes that tools look at: hidden ones only with `all`.
fn visible(graph: &Graph, all: bool) -> Vec<NodeInfo> {
    graph
        .nodes()
        .into_iter()
        .filter(|node| all || !node.is_hidden())
        .collect()
}

// ---------------------------------------------------------------------------
// kd topic list
// ---------------------------------------------------------------------------

pub fn list(target: &Target, all: bool) -> Result<i32, CliError> {
    let node = live::connect("topic", target)?;
    let graph = Graph::watch(&node)?;
    let summaries = topics(&visible(&graph, all));
    if summaries.is_empty() {
        println!("No topic is used.");
        return Ok(0);
    }
    anstream::print!("{}", table(&node, &summaries)?);
    Ok(0)
}

/// The topics as a table, with rates measured by listening to every
/// topic for a moment.
pub fn table(node: &Node, summaries: &[TopicSummary]) -> Result<String, CliError> {
    let mut arrivals = Vec::new();
    let mut taps = Vec::new();
    for summary in summaries {
        let times = Arc::new(Mutex::new(Vec::new()));
        let record = Arc::clone(&times);
        taps.push(node.tap(&summary.topic, move |_| {
            lock(&record).push(Instant::now());
        })?);
        arrivals.push(times);
    }
    thread::sleep(RATE_WINDOW);
    drop(taps);

    let names = |nodes: &[(String, kodora_core::graph::TopicInfo)]| {
        let names: BTreeSet<&str> = nodes.iter().map(|(name, _)| name.as_str()).collect();
        if names.is_empty() {
            String::from("-")
        } else {
            names.into_iter().collect::<Vec<_>>().join(" ")
        }
    };
    let rows: Vec<Vec<String>> = summaries
        .iter()
        .zip(&arrivals)
        .map(|(summary, times)| {
            let types: Vec<&str> = summary.type_names().into_iter().collect();
            vec![
                summary.topic.clone(),
                types.join(" ≠ "),
                rate_text(&lock(times)),
                names(&summary.publishers),
                names(&summary.subscribers),
            ]
        })
        .collect();
    Ok(format_table(
        &["TOPIC", "TYPE", "RATE", "PUBLISHED BY", "LISTENED TO BY"],
        &rows,
    ))
}

/// Messages per second, from their arrival times.
fn rate(times: &[Instant]) -> Option<f64> {
    let (first, last) = (times.first()?, times.last()?);
    let span = last.duration_since(*first).as_secs_f64();
    (times.len() >= 2 && span > 0.0).then(|| (times.len() - 1) as f64 / span)
}

fn rate_text(times: &[Instant]) -> String {
    match (times.len(), rate(times)) {
        (0, _) => String::from("-"),
        (_, Some(rate)) => hz(rate),
        (_, None) => String::from("< 1 Hz"),
    }
}

fn hz(rate: f64) -> String {
    if rate >= 100.0 {
        format!("{rate:.0} Hz")
    } else {
        format!("{rate:.1} Hz")
    }
}

// ---------------------------------------------------------------------------
// kd topic echo
// ---------------------------------------------------------------------------

/// Options of `kd topic echo`.
#[derive(Debug, Default)]
pub struct EchoOptions {
    /// Print one message, then stop.
    pub once: bool,
    /// Print every item of long lists.
    pub full: bool,
    /// Stop after this time (tests).
    pub exit_after: Option<Duration>,
}

pub fn echo(target: &Target, topic: &str, options: &EchoOptions) -> Result<i32, CliError> {
    let topic = normalize_topic(topic)?;
    let interrupts = Interrupts::watch()?.with_limit(options.exit_after);
    let node = live::connect("echo", target)?;
    let graph = Graph::watch(&node)?;
    let summaries = topics(&graph.nodes());
    let published: Vec<&str> = summaries
        .iter()
        .filter(|summary| !summary.publishers.is_empty())
        .map(|summary| summary.topic.as_str())
        .collect();
    if !published.contains(&topic.as_str()) {
        anstream::eprintln!(
            "Nobody publishes {topic} yet: waiting for its messages (Ctrl+C to stop)…"
        );
        if let Some(close) = did_you_mean(&topic, published.iter().copied()) {
            anstream::eprintln!("  did you mean {close}?");
        }
    }

    let (sender, messages) = mpsc::channel();
    let _tap = node.tap(&topic, move |message| {
        let _ = sender.send(message);
    })?;
    let max_list = (!options.full).then_some(LIST_ITEMS);
    let mut reported = HashSet::new();
    let mut printed = false;
    while !interrupts.stop_requested() {
        let Ok(message) = messages.recv_timeout(Duration::from_millis(100)) else {
            continue;
        };
        match message.decode() {
            Ok((schema, value)) => {
                anstream::print!("{}", echo_text(&message, &schema, &value, max_list));
                printed = true;
                if options.once {
                    break;
                }
            }
            // Report each broken publisher once, not for every message.
            Err(err) => {
                if reported.insert((message.publisher.clone(), message.fingerprint)) {
                    anstream::eprintln!(
                        "error[{}]: cannot read a message from `{}`: {err}",
                        err.code(),
                        message.publisher
                    );
                }
            }
        }
    }
    Ok(if options.once && !printed { 1 } else { 0 })
}

/// One message as printed by `kd topic echo`: a header line, then YAML.
fn echo_text(
    message: &RawMessage,
    schema: &Schema,
    value: &Value,
    max_list: Option<usize>,
) -> String {
    let dim = Style::new().dimmed();
    format!(
        "{dim}--- {} ({} from {}){dim:#}\n{}",
        message.topic,
        schema.name(),
        message.publisher,
        text::to_text(schema, value, max_list)
    )
}

// ---------------------------------------------------------------------------
// kd topic hz
// ---------------------------------------------------------------------------

pub fn hz_command(
    target: &Target,
    topic: &str,
    exit_after: Option<Duration>,
) -> Result<i32, CliError> {
    let topic = normalize_topic(topic)?;
    let interrupts = Interrupts::watch()?.with_limit(exit_after);
    let node = live::connect("hz", target)?;
    let (sender, arrivals) = mpsc::channel();
    let _tap = node.tap(&topic, move |message: RawMessage| {
        let _ = sender.send((Instant::now(), message.publisher));
    })?;
    anstream::println!("Measuring the rate of {topic} (Ctrl+C to stop)…");
    let mut window: VecDeque<(Instant, String)> = VecDeque::new();
    let mut next_report = Instant::now() + Duration::from_secs(1);
    let mut said_silent = false;
    while !interrupts.stop_requested() {
        if let Ok(arrival) = arrivals.recv_timeout(Duration::from_millis(50)) {
            window.push_back(arrival);
        }
        if Instant::now() < next_report {
            continue;
        }
        next_report += Duration::from_secs(1);
        while window
            .front()
            .is_some_and(|(time, _)| time.elapsed() > HZ_WINDOW)
        {
            window.pop_front();
        }
        if window.is_empty() {
            if !said_silent {
                anstream::println!("no messages on {topic}");
                said_silent = true;
            }
            continue;
        }
        said_silent = false;
        anstream::println!("{}", hz_line(&window));
    }
    Ok(0)
}

/// `25.0 Hz   gaps 38–42 ms   from sim`.
fn hz_line(window: &VecDeque<(Instant, String)>) -> String {
    let times: Vec<Instant> = window.iter().map(|(time, _)| *time).collect();
    let publishers: BTreeSet<&str> = window.iter().map(|(_, name)| name.as_str()).collect();
    let from = publishers.into_iter().collect::<Vec<_>>().join(", ");
    let gaps: Vec<f64> = times
        .windows(2)
        .map(|pair| pair[1].duration_since(pair[0]).as_secs_f64() * 1000.0)
        .collect();
    let rate = rate_text(&times);
    match (
        gaps.iter().copied().reduce(f64::min),
        gaps.iter().copied().reduce(f64::max),
    ) {
        (Some(min), Some(max)) => format!("{rate:>9}   gaps {min:.0}–{max:.0} ms   from {from}"),
        _ => format!("{rate:>9}   from {from}"),
    }
}

// ---------------------------------------------------------------------------
// kd topic pub
// ---------------------------------------------------------------------------

/// Options of `kd topic pub`.
#[derive(Debug)]
pub struct PubOptions {
    /// The message, in YAML (`{linear: {x: 0.2}}`); empty means all zeros.
    pub message: Option<String>,
    /// Message type, when it cannot be found from the nodes.
    pub type_name: Option<String>,
    /// Send one message, then stop.
    pub once: bool,
    /// Messages per second.
    pub rate: f64,
    /// Stop after this time (tests).
    pub exit_after: Option<Duration>,
}

pub fn publish(target: &Target, topic: &str, options: &PubOptions) -> Result<i32, CliError> {
    let topic = normalize_topic(topic)?;
    if !(options.rate > 0.0 && options.rate <= 1000.0) {
        return Err(CliError::new(
            "KD0713",
            format!("cannot publish {} times per second", options.rate),
        )
        .with_fix("give a --rate between 0.01 and 1000, for example `--rate 10`"));
    }
    let interrupts = Interrupts::watch()?.with_limit(options.exit_after);
    let node = live::connect("pub", target)?;
    let graph = Graph::watch(&node)?;
    let schema = choose_type(&topic, &graph.nodes(), options.type_name.as_deref())?;
    let value = parse_message(&schema, options.message.as_deref())?;
    let publisher = node.publisher(&topic, Arc::clone(&schema))?;
    if !publisher.wait_for_subscribers(MATCH_TIMEOUT) {
        anstream::eprintln!("Nobody listens to {topic}: the message is sent anyway.");
    }
    let shown = format!("{} {}", schema.name(), text::to_inline(&schema, &value));
    if options.once {
        publisher.publish(&value)?;
        // Let the message leave before the connection closes.
        thread::sleep(Duration::from_millis(200));
        anstream::println!("Sent {shown} on {topic}");
        return Ok(0);
    }
    anstream::println!(
        "Publishing {shown} on {topic}, {} times per second (Ctrl+C to stop)…",
        options.rate
    );
    let period = Duration::from_secs_f64(1.0 / options.rate);
    let mut next = Instant::now();
    while !interrupts.stop_requested() {
        if Instant::now() >= next {
            publisher.publish(&value)?;
            next += period;
        }
        thread::sleep(
            next.saturating_duration_since(Instant::now())
                .min(Duration::from_millis(50)),
        );
    }
    Ok(0)
}

/// The type of the messages to send on `topic`: `type_name` if given,
/// else the type its subscribers expect (or its publishers send).
fn choose_type(
    topic: &str,
    nodes: &[NodeInfo],
    type_name: Option<&str>,
) -> Result<Arc<Schema>, CliError> {
    let summary = topics(nodes)
        .into_iter()
        .find(|summary| summary.topic == topic);
    let (subscribers, publishers) = summary
        .map(|summary| (summary.subscribers, summary.publishers))
        .unwrap_or_default();
    let standard = msgs::all_schemas();
    let standard_names = || {
        standard
            .iter()
            .map(|schema| schema.name())
            .collect::<Vec<_>>()
            .join(", ")
    };

    if let Some(type_name) = type_name {
        // A type used by the nodes on this topic, else a standard message.
        let used = subscribers
            .iter()
            .chain(&publishers)
            .find(|(_, info)| info.type_name == type_name);
        if let Some((_, info)) = used {
            return Ok(parse_signature(&info.signature)?);
        }
        return standard
            .iter()
            .find(|schema| schema.name() == type_name)
            .cloned()
            .ok_or_else(|| {
                CliError::new(
                    "KD0710",
                    format!("unknown message type `{type_name}` for {topic}"),
                )
                .with_fix(format!(
                    "use a standard type ({}), or start the node that uses {topic} so its \
                     type is known",
                    standard_names()
                ))
            });
    }

    // What the subscribers expect matters most; else what is published.
    let users = if subscribers.is_empty() {
        &publishers
    } else {
        &subscribers
    };
    let signatures: BTreeSet<&str> = users
        .iter()
        .map(|(_, info)| info.signature.as_str())
        .collect();
    match signatures.len() {
        0 => Err(CliError::new(
            "KD0710",
            format!("cannot tell the message type of {topic}: no node publishes or listens to it"),
        )
        .with_fix(format!(
            "check the topic name (`kd topic list`), or give the type, for example \
             `kd topic pub {} \"{{...}}\" --type Twist` (standard types: {})",
            topic.trim_start_matches('/'),
            standard_names()
        ))),
        1 => Ok(parse_signature(
            signatures.into_iter().next().unwrap_or_default(),
        )?),
        _ => {
            let names: BTreeSet<&str> = users
                .iter()
                .map(|(_, info)| info.type_name.as_str())
                .collect();
            Err(CliError::new(
                "KD0711",
                format!(
                    "the nodes on {topic} do not agree on its type ({})",
                    names.into_iter().collect::<Vec<_>>().join(", ")
                ),
            )
            .with_fix("choose the type with --type"))
        }
    }
}

/// Reads the message the user typed (YAML); nothing means all zeros.
pub(crate) fn parse_message(schema: &Schema, message: Option<&str>) -> Result<Value, CliError> {
    let example = || {
        let zero = text::zero(&kodora_core::FieldType::Message(Arc::new(schema.clone())));
        format!(
            "write {} {} like this (missing fields are 0): \"{}\"",
            article(schema.name()),
            schema.name(),
            text::to_inline(schema, &zero)
        )
    };
    let json: serde_json::Value = match message {
        Some(text) if !text.trim().is_empty() => serde_saphyr::from_str(text).map_err(|err| {
            CliError::new("KD0712", format!("cannot read the message `{text}`: {err}"))
                .with_fix(example())
        })?,
        _ => serde_json::Value::Null,
    };
    text::from_json(schema, &json)
        .map_err(|err| CliError::new(err.code(), err.to_string()).with_fix(example()))
}

/// "a" or "an", to go before `word`.
fn article(word: &str) -> &'static str {
    let vowel = word
        .chars()
        .next()
        .is_some_and(|c| "AEIOUaeiou".contains(c));
    if vowel { "an" } else { "a" }
}

fn lock<T>(mutex: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    mutex
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

#[cfg(test)]
mod tests {
    use super::*;
    use kodora_core::graph::TopicInfo;
    use kodora_core::msgs::{Message, Pose, Twist};

    fn node(
        name: &str,
        publishes: &[(&str, Arc<Schema>)],
        listens: &[(&str, Arc<Schema>)],
    ) -> NodeInfo {
        let infos = |list: &[(&str, Arc<Schema>)]| {
            list.iter()
                .map(|(topic, schema)| TopicInfo {
                    topic: (*topic).to_owned(),
                    type_name: schema.name().to_owned(),
                    signature: schema.full_signature(),
                })
                .collect()
        };
        NodeInfo {
            name: name.to_owned(),
            id: name.to_owned(),
            program: String::new(),
            pid: 1,
            host: String::new(),
            version: String::new(),
            publishers: infos(publishes),
            subscribers: infos(listens),
            ..NodeInfo::default()
        }
    }

    #[test]
    fn the_type_comes_from_the_subscribers() {
        let nodes = [
            node("sim", &[], &[("/cmd_vel", Twist::schema())]),
            node("odd", &[("/cmd_vel", Pose::schema())], &[]),
        ];
        let schema = choose_type("/cmd_vel", &nodes, None).unwrap();
        assert_eq!(schema.name(), "Twist");
        // Only publishers: their type.
        let schema = choose_type("/cmd_vel", &nodes[1..], None).unwrap();
        assert_eq!(schema.name(), "Pose");
    }

    #[test]
    fn the_type_can_be_given() {
        let schema = choose_type("/new", &[], Some("Twist")).unwrap();
        assert_eq!(schema.as_ref(), Twist::schema().as_ref());
        let err = choose_type("/new", &[], Some("Twisty")).unwrap_err();
        assert_eq!(err.code, "KD0710");
        assert!(err.fix.unwrap().contains("Twist, Pose"));
    }

    #[test]
    fn unknown_and_disputed_types_are_explained() {
        let err = choose_type("/nothing", &[], None).unwrap_err();
        assert_eq!(err.code, "KD0710");
        assert!(err.fix.unwrap().contains("--type Twist"));
        let nodes = [
            node("a", &[], &[("/x", Twist::schema())]),
            node("b", &[], &[("/x", Pose::schema())]),
        ];
        let err = choose_type("/x", &nodes, None).unwrap_err();
        assert_eq!(err.code, "KD0711");
        assert!(err.message.contains("(Pose, Twist)"), "{}", err.message);
    }

    #[test]
    fn messages_are_read_from_yaml() {
        let value = parse_message(
            &Twist::schema(),
            Some("{linear: {x: 0.2}, angular: {z: -1}}"),
        )
        .unwrap();
        assert_eq!(Twist::from_value(&value), Some(Twist::drive(0.2, -1.0)));
        let value = parse_message(&Twist::schema(), None).unwrap();
        assert_eq!(Twist::from_value(&value), Some(Twist::default()));
        let err = parse_message(&Twist::schema(), Some("{linear: {x: 0.2}")).unwrap_err();
        assert_eq!(err.code, "KD0712");
        let err = parse_message(&Twist::schema(), Some("{speed: 1}")).unwrap_err();
        assert_eq!(err.code, "KD0207");
        assert_eq!(
            err.fix.unwrap(),
            "write a Twist like this (missing fields are 0): \
             \"{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}\""
        );
        let err = parse_message(&msgs::Empty::schema(), Some("{x: 1}")).unwrap_err();
        assert!(err.fix.unwrap().starts_with("write an Empty like this"));
    }

    #[test]
    fn rates_are_measured_from_arrival_times() {
        let start = Instant::now();
        let times: Vec<Instant> = (0..11)
            .map(|i| start + Duration::from_millis(100 * i))
            .collect();
        assert_eq!(rate_text(&times), "10.0 Hz");
        assert_eq!(rate_text(&times[..1]), "< 1 Hz");
        assert_eq!(rate_text(&[]), "-");
        assert_eq!(hz(250.4), "250 Hz");
        let window: VecDeque<(Instant, String)> =
            times.iter().map(|time| (*time, "sim".to_owned())).collect();
        assert_eq!(hz_line(&window), "  10.0 Hz   gaps 100–100 ms   from sim");
    }
}

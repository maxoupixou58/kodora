//! Finding why nodes do not talk to each other.
//!
//! [`check`] looks at the nodes of a running robot and reports the usual
//! mistakes, before any message is lost:
//!
//! | code   | situation                                                         |
//! |--------|-------------------------------------------------------------------|
//! | KD1101 | a topic nobody publishes, and a published topic with a close name |
//! | KD1102 | a node listens to a topic nobody publishes                        |
//! | KD1103 | a publisher and a subscriber of a topic use different types       |
//! | KD1104 | two nodes have the same name                                      |
//!
//! Publishing a topic nobody listens to is normal (`/odom` for example):
//! it is only reported when it looks like a typo (KD1101).

use std::collections::{BTreeMap, BTreeSet};

use kodora_core::graph::{NodeInfo, TopicSummary, topics};

use anstyle::{AnsiColor, Style};

/// Program name of the simulator node.
const SIMULATOR: &str = "simulator";

/// How long the system must stay unchanged before it is checked: nodes
/// that are starting have not declared everything yet.
pub const QUIET_TIME: std::time::Duration = std::time::Duration::from_secs(3);

/// A problem found in a running robot.
#[derive(Debug, Clone, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Warning {
    pub code: &'static str,
    pub message: String,
    pub hint: String,
}

impl Warning {
    /// Prints the warning, its code in yellow.
    pub fn print(&self) {
        let yellow = Style::new().fg_color(Some(AnsiColor::Yellow.into())).bold();
        anstream::println!(
            "{yellow}warning[{}]{yellow:#}: {}\n  {}",
            self.code,
            self.message,
            self.hint
        );
    }
}

impl std::fmt::Display for Warning {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "warning[{}]: {}\n  {}",
            self.code, self.message, self.hint
        )
    }
}

/// The problems of a robot made of `nodes`. Tools' hidden nodes count as
/// publishers (a window drives the robot) but are never blamed.
pub fn check(nodes: &[NodeInfo]) -> Vec<Warning> {
    let mut warnings = duplicate_names(nodes);
    let summaries = topics(nodes);
    let visible: BTreeSet<&str> = nodes
        .iter()
        .filter(|node| !node.is_hidden())
        .map(|node| node.name.as_str())
        .collect();
    let simulator: BTreeSet<&str> = nodes
        .iter()
        .filter(|node| node.program == SIMULATOR)
        .map(|node| node.name.as_str())
        .collect();

    let published: Vec<&TopicSummary> = summaries
        .iter()
        .filter(|topic| !topic.publishers.is_empty())
        .collect();

    for topic in &summaries {
        if topic.publishers.is_empty() {
            for (listener, _) in &topic.subscribers {
                if !visible.contains(listener.as_str()) {
                    continue;
                }
                let is_simulator = simulator.contains(listener.as_str());
                warnings.extend(unpublished(topic, listener, is_simulator, &published));
            }
        } else if let Some(warning) = type_mismatch(topic, &visible) {
            warnings.push(warning);
        }
    }
    warnings.sort();
    warnings.dedup();
    warnings
}

/// KD1101 or KD1102 for `listener`, which listens to `topic` that nobody
/// publishes. `published` are the topics that have publishers.
fn unpublished(
    topic: &TopicSummary,
    listener: &str,
    is_simulator: bool,
    published: &[&TopicSummary],
) -> Option<Warning> {
    let name = &topic.topic;
    let names = published.iter().map(|other| other.topic.as_str());
    if let Some(close) = did_you_mean(name, names)
        .and_then(|close| published.iter().find(|other| other.topic == close))
    {
        let publishers = node_names(&close.publishers);
        // The simulator's topic names are right: if a node publishes a
        // close name that nobody listens to, the typo is there.
        if is_simulator && close.subscribers.is_empty() {
            return Some(Warning {
                code: "KD1101",
                message: format!(
                    "{} {}, but nobody listens to it",
                    publishes(&publishers),
                    close.topic
                ),
                hint: format!("did you mean {name}? (`{listener}` listens to it)"),
            });
        }
        return Some(Warning {
            code: "KD1101",
            message: format!("node `{listener}` listens to {name}, but nobody publishes it"),
            hint: format!(
                "did you mean {}? (published by {})",
                close.topic,
                quoted(&publishers)
            ),
        });
    }
    // Without nodes publishing them, the simulator's inputs are simply
    // unused (the robot is driven from the keyboard, or not at all).
    if is_simulator {
        return None;
    }
    Some(Warning {
        code: "KD1102",
        message: format!("node `{listener}` listens to {name}, but nobody publishes it"),
        hint: String::from(
            "check the topic name in both nodes (`kd topic list`), or start the node that \
             publishes it",
        ),
    })
}

fn publishes(publishers: &[&str]) -> String {
    match publishers {
        [one] => format!("node `{one}` publishes"),
        many => format!("nodes {} publish", quoted(many)),
    }
}

/// `` `a`, `b` ``
fn quoted(names: &[&str]) -> String {
    names
        .iter()
        .map(|name| format!("`{name}`"))
        .collect::<Vec<_>>()
        .join(", ")
}

fn node_names(nodes: &[(String, kodora_core::graph::TopicInfo)]) -> Vec<&str> {
    let names: BTreeSet<&str> = nodes.iter().map(|(name, _)| name.as_str()).collect();
    names.into_iter().collect()
}

/// KD1103: a publisher and a subscriber of `topic` disagree on its type.
fn type_mismatch(topic: &TopicSummary, visible: &BTreeSet<&str>) -> Option<Warning> {
    for (publisher, sent) in &topic.publishers {
        for (subscriber, expected) in &topic.subscribers {
            let blamed =
                visible.contains(publisher.as_str()) || visible.contains(subscriber.as_str());
            if sent.fingerprint() == expected.fingerprint() || !blamed {
                continue;
            }
            // Same name, different fields: show the fields.
            let (sent, expected) = if sent.type_name == expected.type_name {
                (sent.signature.as_str(), expected.signature.as_str())
            } else {
                (sent.type_name.as_str(), expected.type_name.as_str())
            };
            return Some(Warning {
                code: "KD1103",
                message: format!(
                    "type mismatch on {}: `{publisher}` publishes {sent}, but `{subscriber}` \
                     expects {expected}",
                    topic.topic
                ),
                hint: String::from(
                    "use the same message type on both sides (same name, same fields in the \
                     same order)",
                ),
            });
        }
    }
    None
}

/// KD1104: several nodes with the same name.
fn duplicate_names(nodes: &[NodeInfo]) -> Vec<Warning> {
    let mut by_name: BTreeMap<&str, Vec<&NodeInfo>> = BTreeMap::new();
    for node in nodes.iter().filter(|node| !node.is_hidden()) {
        by_name.entry(&node.name).or_default().push(node);
    }
    by_name
        .into_iter()
        .filter(|(_, nodes)| nodes.len() > 1)
        .map(|(name, nodes)| {
            let programs: BTreeSet<&str> = nodes.iter().map(|node| node.program.as_str()).collect();
            Warning {
                code: "KD1104",
                message: format!(
                    "{} nodes are named `{name}` ({})",
                    nodes.len(),
                    programs.into_iter().collect::<Vec<_>>().join(", ")
                ),
                hint: String::from(
                    "give each node its own name: write `Node()` without a name in the script, \
                     and the name from robot.yaml is used",
                ),
            }
        })
        .collect()
}

/// The candidate closest to `word`, if it is close enough to be a typo:
/// one or two letters wrong, swapped, missing or extra (but not in a very
/// short word), or the same last segment of a topic (`/robot/scan` and
/// `/scan`).
pub fn did_you_mean<'a>(
    word: &str,
    candidates: impl IntoIterator<Item = &'a str>,
) -> Option<&'a str> {
    let last_segment = |name: &str| name.rsplit('/').next().unwrap_or(name).to_owned();
    candidates
        .into_iter()
        .filter(|candidate| *candidate != word)
        .filter_map(|candidate| {
            let distance = edit_distance(word, candidate);
            let typo = distance <= 2 && distance * 3 <= word.chars().count();
            let moved = last_segment(word) == last_segment(candidate);
            (typo || moved).then_some((distance, candidate))
        })
        .min()
        .map(|(_, candidate)| candidate)
}

/// How many single-letter changes (replace, insert, delete, or swap two
/// neighbours) turn `a` into `b` ("optimal string alignment" distance).
pub fn edit_distance(a: &str, b: &str) -> usize {
    let a: Vec<char> = a.chars().collect();
    let b: Vec<char> = b.chars().collect();
    // rows[i][j]: distance between the first i letters of `a` and the
    // first j letters of `b`.
    let mut rows = vec![vec![0; b.len() + 1]; a.len() + 1];
    for (i, row) in rows.iter_mut().enumerate() {
        row[0] = i;
    }
    for (j, cell) in rows[0].iter_mut().enumerate() {
        *cell = j;
    }
    for i in 1..=a.len() {
        for j in 1..=b.len() {
            let cost = usize::from(a[i - 1] != b[j - 1]);
            let mut best = (rows[i - 1][j] + 1)
                .min(rows[i][j - 1] + 1)
                .min(rows[i - 1][j - 1] + cost);
            if i > 1 && j > 1 && a[i - 1] == b[j - 2] && a[i - 2] == b[j - 1] {
                best = best.min(rows[i - 2][j - 2] + 1);
            }
            rows[i][j] = best;
        }
    }
    rows[a.len()][b.len()]
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use kodora_core::Schema;
    use kodora_core::graph::TopicInfo;
    use kodora_core::msgs::{LaserScan, Message, Pose, Twist};

    use super::*;

    fn node(
        name: &str,
        program: &str,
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
            id: format!("{name}-{program}"),
            program: program.to_owned(),
            pid: 1,
            host: String::new(),
            version: String::new(),
            publishers: infos(publishes),
            subscribers: infos(listens),
        }
    }

    fn sim() -> NodeInfo {
        node(
            "sim",
            SIMULATOR,
            &[("/scan", LaserScan::schema()), ("/odom", Pose::schema())],
            &[
                ("/cmd_vel", Twist::schema()),
                ("/cmd_vel/teleop", Twist::schema()),
            ],
        )
    }

    fn texts(warnings: &[Warning]) -> Vec<String> {
        warnings.iter().map(ToString::to_string).collect()
    }

    #[test]
    fn a_healthy_robot_has_no_warning() {
        let avoid = node(
            "avoid",
            "nodes/avoid.py",
            &[("/cmd_vel", Twist::schema())],
            &[("/scan", LaserScan::schema())],
        );
        assert_eq!(check(&[sim(), avoid]), []);
        // Only the simulator: its inputs are unused, that is fine.
        assert_eq!(check(&[sim()]), []);
    }

    #[test]
    fn a_typo_in_a_subscription_suggests_the_right_name() {
        let avoid = node(
            "avoid",
            "nodes/avoid.py",
            &[("/cmd_vel", Twist::schema())],
            &[("/scna", LaserScan::schema())],
        );
        assert_eq!(
            texts(&check(&[sim(), avoid])),
            [
                "warning[KD1101]: node `avoid` listens to /scna, but nobody publishes it\n  \
                 did you mean /scan? (published by `sim`)"
            ]
        );
    }

    #[test]
    fn a_typo_in_a_publication_to_the_simulator_blames_the_publisher() {
        let avoid = node(
            "avoid",
            "nodes/avoid.py",
            &[("/cmd_vell", Twist::schema())],
            &[("/scan", LaserScan::schema())],
        );
        assert_eq!(
            texts(&check(&[sim(), avoid])),
            [
                "warning[KD1101]: node `avoid` publishes /cmd_vell, but nobody listens to it\n  \
              did you mean /cmd_vel? (`sim` listens to it)"
            ]
        );
    }

    #[test]
    fn listening_to_a_topic_nobody_publishes() {
        let lonely = node(
            "lonely",
            "nodes/lonely.py",
            &[],
            &[("/temperature", Pose::schema())],
        );
        let warnings = check(&[sim(), lonely]);
        assert_eq!(warnings.len(), 1);
        assert_eq!(warnings[0].code, "KD1102");
        assert_eq!(
            warnings[0].message,
            "node `lonely` listens to /temperature, but nobody publishes it"
        );
    }

    #[test]
    fn a_type_mismatch_is_found_before_any_message() {
        let wrong = node(
            "driver",
            "nodes/driver.py",
            &[("/cmd_vel", Pose::schema())],
            &[],
        );
        assert_eq!(
            texts(&check(&[sim(), wrong])),
            [
                "warning[KD1103]: type mismatch on /cmd_vel: `driver` publishes Pose, but `sim` \
              expects Twist\n  use the same message type on both sides (same name, same fields \
              in the same order)"
            ]
        );
    }

    #[test]
    fn same_name_different_fields_shows_the_fields() {
        let one = Arc::new(
            Schema::new(
                "Chatter",
                vec![kodora_core::Field::new(
                    "text",
                    kodora_core::FieldType::String,
                )],
            )
            .unwrap(),
        );
        let talker = node("talker", "t.py", &[("/chatter", one)], &[]);
        let listener = node(
            "listener",
            "l.py",
            &[],
            &[(
                "/chatter",
                Arc::new(Schema::new("Chatter", vec![]).unwrap()),
            )],
        );
        let warnings = check(&[talker, listener]);
        assert_eq!(
            warnings[0].message,
            "type mismatch on /chatter: `talker` publishes Chatter(text: str), but `listener` \
             expects Chatter()"
        );
    }

    #[test]
    fn duplicate_names_are_reported_once() {
        let first = node("talker", "nodes/talker.py", &[], &[]);
        let mut second = node("talker", "nodes/talker2.py", &[], &[]);
        second.id = String::from("other");
        let tool = node("_kd_echo_1", "kd echo", &[], &[]);
        let warnings = check(&[first, second, tool.clone(), tool]);
        assert_eq!(warnings.len(), 1);
        assert_eq!(
            warnings[0].message,
            "2 nodes are named `talker` (nodes/talker.py, nodes/talker2.py)"
        );
    }

    #[test]
    fn hidden_nodes_are_never_blamed() {
        let echo = node(
            "_kd_echo_1",
            "kd echo",
            &[],
            &[("/nothing", Pose::schema())],
        );
        let window = node(
            "_view",
            "window",
            &[("/cmd_vel/teleop", Twist::schema())],
            &[],
        );
        assert_eq!(check(&[sim(), echo, window]), []);
    }

    #[test]
    fn close_names() {
        let topics = ["/scan", "/odom", "/cmd_vel", "/robot/camera"];
        assert_eq!(did_you_mean("/scna", topics), Some("/scan"));
        assert_eq!(did_you_mean("/cmd_vell", topics), Some("/cmd_vel"));
        assert_eq!(did_you_mean("/camera", topics), Some("/robot/camera"));
        assert_eq!(did_you_mean("/temperature", topics), None);
        // Too short to guess.
        assert_eq!(did_you_mean("/a", ["/b"]), None);
        assert_eq!(edit_distance("kitten", "sitting"), 3);
        assert_eq!(edit_distance("scan", "scna"), 1);
        assert_eq!(edit_distance("", "abc"), 3);
    }
}

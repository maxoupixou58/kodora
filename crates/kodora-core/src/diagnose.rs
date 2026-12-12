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
//!
//! `kd run` prints the warnings, `kd doctor` lists them, and the window
//! marks the topics and nodes they are about.

use std::collections::{BTreeMap, BTreeSet};

use crate::graph::{NodeInfo, TopicInfo, TopicSummary, topics};
use crate::names::did_you_mean;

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
    /// The topic it is about, if any.
    pub topic: Option<String>,
    /// The nodes it is about.
    pub nodes: Vec<String>,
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
                topic: Some(close.topic.clone()),
                nodes: publishers.iter().map(|node| (*node).to_owned()).collect(),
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
            topic: Some(name.clone()),
            nodes: vec![listener.to_owned()],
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
        topic: Some(name.clone()),
        nodes: vec![listener.to_owned()],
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

fn node_names(nodes: &[(String, TopicInfo)]) -> Vec<&str> {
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
                topic: Some(topic.topic.clone()),
                nodes: vec![publisher.clone(), subscriber.clone()],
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
                    "is a script started by hand while `kd run` runs it too? Stop one of \
                     them, or give it another name in `Node(\"...\")`",
                ),
                topic: None,
                nodes: vec![name.to_owned()],
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use crate::Schema;
    use crate::msgs::{LaserScan, Message, Pose, Twist};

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
            ..NodeInfo::default()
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
                vec![crate::Field::new("text", crate::FieldType::String)],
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
    fn warnings_tell_which_topic_and_nodes_they_are_about() {
        let about = |warning: &Warning| (warning.topic.clone(), warning.nodes.clone());
        let listens = node(
            "avoid",
            "nodes/avoid.py",
            &[("/cmd_vel", Twist::schema())],
            &[("/scna", LaserScan::schema())],
        );
        let warnings = check(&[sim(), listens]);
        assert_eq!(
            about(&warnings[0]),
            (Some("/scna".to_owned()), vec!["avoid".to_owned()])
        );
        // A typo on the publisher's side: the topic published for nothing.
        let publishes = node(
            "avoid",
            "nodes/avoid.py",
            &[("/cmd_vell", Twist::schema())],
            &[("/scan", LaserScan::schema())],
        );
        let warnings = check(&[sim(), publishes]);
        assert_eq!(
            about(&warnings[0]),
            (Some("/cmd_vell".to_owned()), vec!["avoid".to_owned()])
        );
        let wrong = node("driver", "d.py", &[("/cmd_vel", Pose::schema())], &[]);
        let warnings = check(&[sim(), wrong]);
        assert_eq!(
            about(&warnings[0]),
            (
                Some("/cmd_vel".to_owned()),
                vec!["driver".to_owned(), "sim".to_owned()]
            )
        );
        let twin = node("twin", "a.py", &[], &[]);
        let mut other = twin.clone();
        other.id = String::from("other");
        assert_eq!(
            about(&check(&[twin, other])[0]),
            (None, vec!["twin".to_owned()])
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
}

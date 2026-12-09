//! Validation of node and topic names.

use crate::error::{Error, Result};

/// Prefix of every Kodora key in Zenoh, so Kodora traffic never collides
/// with other Zenoh applications.
const KEY_PREFIX: &str = "kd";

/// Checks a topic name and returns its normalized form, which always starts
/// with `/` (for example `chatter` becomes `/chatter`).
///
/// A topic is made of segments separated by `/`. Each segment uses letters,
/// digits and `_`.
pub fn normalize_topic(topic: &str) -> Result<String> {
    let invalid = |reason| Error::InvalidTopic {
        topic: topic.to_owned(),
        reason,
    };
    let body = topic.strip_prefix('/').unwrap_or(topic);
    if body.is_empty() {
        return Err(invalid("it is empty"));
    }
    if body.ends_with('/') {
        return Err(invalid("it must not end with `/`"));
    }
    for segment in body.split('/') {
        if segment.is_empty() {
            return Err(invalid("it contains `//`"));
        }
        if !segment
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || c == '_')
        {
            return Err(invalid(
                "only letters, digits, `_` and `/` are allowed (no spaces, `-` or `.`)",
            ));
        }
    }
    Ok(format!("/{body}"))
}

/// Zenoh key used for a normalized topic: `/robot/cmd_vel` becomes
/// `kd/robot/cmd_vel`.
pub(crate) fn topic_key(normalized_topic: &str) -> String {
    format!("{KEY_PREFIX}{normalized_topic}")
}

/// Checks a node name (letters, digits and `_`, not starting with a digit).
pub fn check_node_name(name: &str) -> Result<()> {
    let mut chars = name.chars();
    let valid = matches!(chars.next(), Some(c) if c.is_ascii_alphabetic() || c == '_')
        && chars.all(|c| c.is_ascii_alphanumeric() || c == '_');
    if valid {
        Ok(())
    } else {
        Err(Error::InvalidNodeName {
            name: name.to_owned(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn topics_are_normalized_with_a_leading_slash() {
        assert_eq!(normalize_topic("chatter").unwrap(), "/chatter");
        assert_eq!(normalize_topic("/chatter").unwrap(), "/chatter");
        assert_eq!(
            normalize_topic("robot1/cmd_vel").unwrap(),
            "/robot1/cmd_vel"
        );
    }

    #[test]
    fn invalid_topics_are_rejected_with_a_reason() {
        for topic in [
            "", "/", "a/", "a//b", "cmd vel", "cmd-vel", "a.b", "*", "a/**",
        ] {
            let err = normalize_topic(topic).unwrap_err();
            assert_eq!(err.code(), "KD0301", "topic {topic:?}");
        }
    }

    #[test]
    fn topic_key_has_the_kodora_prefix() {
        assert_eq!(topic_key("/robot/cmd_vel"), "kd/robot/cmd_vel");
    }

    #[test]
    fn node_names() {
        assert!(check_node_name("talker").is_ok());
        assert!(check_node_name("_lidar2").is_ok());
        for name in ["", "2d", "my-node", "a/b", "é"] {
            assert_eq!(check_node_name(name).unwrap_err().code(), "KD0302");
        }
    }
}

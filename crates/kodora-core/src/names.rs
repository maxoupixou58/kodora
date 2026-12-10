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

/// Normalizes a service name: services are named like topics
/// (`reset` becomes `/reset`).
pub fn normalize_service(service: &str) -> Result<String> {
    normalize_topic(service).map_err(|err| match err {
        Error::InvalidTopic { reason, .. } => Error::InvalidService {
            service: service.to_owned(),
            reason,
        },
        other => other,
    })
}

/// Zenoh key used for a normalized topic: `/robot/cmd_vel` becomes
/// `kd/robot/cmd_vel`.
pub(crate) fn topic_key(normalized_topic: &str) -> String {
    format!("{KEY_PREFIX}{normalized_topic}")
}

/// Zenoh key of a normalized service name: `/sim/reset` becomes
/// `kd/@srv/sim/reset`.
pub(crate) fn service_key(normalized_service: &str) -> String {
    format!("{KEY_PREFIX}/@srv{normalized_service}")
}

/// Checks a parameter name (letters, digits and `_`, not starting with a
/// digit).
pub fn check_param_name(name: &str) -> Result<()> {
    if is_identifier(name) {
        Ok(())
    } else {
        Err(Error::InvalidParamName {
            name: name.to_owned(),
        })
    }
}

/// Letters, digits and `_`, not starting with a digit.
fn is_identifier(name: &str) -> bool {
    let mut chars = name.chars();
    matches!(chars.next(), Some(c) if c.is_ascii_alphabetic() || c == '_')
        && chars.all(|c| c.is_ascii_alphanumeric() || c == '_')
}

/// Checks a node name (letters, digits and `_`, not starting with a digit).
pub fn check_node_name(name: &str) -> Result<()> {
    if is_identifier(name) {
        Ok(())
    } else {
        Err(Error::InvalidNodeName {
            name: name.to_owned(),
        })
    }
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

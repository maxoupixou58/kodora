//! Rates and latest messages of every topic, measured by listening to them.

use std::collections::{BTreeMap, VecDeque};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

use kodora_core::graph::TopicSummary;
use kodora_core::{Node, RawMessage, Tap};

/// Rates are measured over this much time: long enough for a topic
/// published every second to show a rate.
const RATE_WINDOW: Duration = Duration::from_secs(5);

/// How often a topic is published, as shown in the window.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Rate {
    /// No message was ever seen.
    Never,
    /// Messages were seen, but none lately.
    Stopped,
    /// Only one message lately: less than one per [`RATE_WINDOW`].
    Slow,
    /// Messages per second.
    Hz(f64),
}

impl Rate {
    /// Measures the rate from the arrival times of the messages, oldest
    /// first. `seen` tells whether a message was ever received.
    pub fn measure(arrivals: &VecDeque<Instant>, seen: bool, now: Instant) -> Self {
        let recent: Vec<Instant> = arrivals
            .iter()
            .copied()
            .filter(|time| now.saturating_duration_since(*time) <= RATE_WINDOW)
            .collect();
        match recent.as_slice() {
            [] if seen => Self::Stopped,
            [] => Self::Never,
            [_] => Self::Slow,
            [first, .., last] => {
                let span = last.duration_since(*first).as_secs_f64();
                if span > 0.0 {
                    Self::Hz((recent.len() - 1) as f64 / span)
                } else {
                    Self::Slow
                }
            }
        }
    }

    pub fn text(self) -> String {
        match self {
            Self::Never => String::from("-"),
            Self::Stopped => String::from("stopped"),
            Self::Slow => String::from("< 1 Hz"),
            Self::Hz(rate) if rate >= 100.0 => format!("{rate:.0} Hz"),
            Self::Hz(rate) => format!("{rate:.1} Hz"),
        }
    }
}

/// What was seen on one topic.
#[derive(Default)]
struct Seen {
    /// Arrival times within the last [`RATE_WINDOW`], oldest first.
    arrivals: VecDeque<Instant>,
    count: u64,
    latest: Option<RawMessage>,
}

struct Watched {
    seen: Arc<Mutex<Seen>>,
    // Dropping it stops listening.
    _tap: Tap,
}

/// Listens to every topic of the system, to measure their rates and keep
/// their latest message.
#[derive(Default)]
pub struct TopicWatch {
    topics: BTreeMap<String, Watched>,
}

impl TopicWatch {
    /// Starts listening to the new topics of `summaries`, and stops for the
    /// topics that are gone.
    pub fn follow(&mut self, node: &Node, summaries: &[TopicSummary]) {
        self.topics
            .retain(|topic, _| summaries.iter().any(|summary| &summary.topic == topic));
        for summary in summaries {
            if self.topics.contains_key(&summary.topic) {
                continue;
            }
            let seen = Arc::new(Mutex::new(Seen::default()));
            let record = Arc::clone(&seen);
            let tap = node.tap(&summary.topic, move |message| {
                let now = Instant::now();
                let mut seen = lock(&record);
                seen.arrivals.push_back(now);
                while seen
                    .arrivals
                    .front()
                    .is_some_and(|time| now.duration_since(*time) > RATE_WINDOW)
                {
                    seen.arrivals.pop_front();
                }
                seen.count += 1;
                seen.latest = Some(message);
            });
            // Topic names come from the nodes' descriptions and are valid:
            // this fails only when the connection is gone, and is tried
            // again at the next frame.
            if let Ok(tap) = tap {
                self.topics
                    .insert(summary.topic.clone(), Watched { seen, _tap: tap });
            }
        }
    }

    pub fn rate(&self, topic: &str) -> Rate {
        self.topics.get(topic).map_or(Rate::Never, |watched| {
            let seen = lock(&watched.seen);
            Rate::measure(&seen.arrivals, seen.count > 0, Instant::now())
        })
    }

    /// How many messages were received on `topic`.
    pub fn count(&self, topic: &str) -> u64 {
        self.topics
            .get(topic)
            .map_or(0, |watched| lock(&watched.seen).count)
    }

    /// The latest message received on `topic`.
    pub fn latest(&self, topic: &str) -> Option<RawMessage> {
        self.topics
            .get(topic)
            .and_then(|watched| lock(&watched.seen).latest.clone())
    }
}

/// Locks a mutex, even if another thread panicked while holding it.
fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn times(start: Instant, millis: &[u64]) -> VecDeque<Instant> {
        millis
            .iter()
            .map(|ms| start + Duration::from_millis(*ms))
            .collect()
    }

    #[test]
    fn rates_are_measured_from_arrival_times() {
        let start = Instant::now();
        let ten_hz = times(start, &(0..=20).map(|i| i * 100).collect::<Vec<_>>());
        let now = start + Duration::from_millis(2000);
        assert_eq!(Rate::measure(&ten_hz, true, now), Rate::Hz(10.0));
        assert_eq!(Rate::measure(&ten_hz, true, now).text(), "10.0 Hz");
        let fast = times(start, &[0, 4, 8, 12, 16, 20]);
        assert_eq!(Rate::measure(&fast, true, start).text(), "250 Hz");
    }

    #[test]
    fn slow_and_stopped_topics_are_told_apart() {
        let start = Instant::now();
        let arrivals = times(start, &[0]);
        assert_eq!(Rate::measure(&arrivals, true, start), Rate::Slow);
        let later = start + RATE_WINDOW + Duration::from_secs(1);
        assert_eq!(Rate::measure(&arrivals, true, later), Rate::Stopped);
        assert_eq!(
            Rate::measure(&VecDeque::new(), false, start).text(),
            "-",
            "a topic never published"
        );
        // Only the recent messages count.
        let old_and_new = times(start, &[0, 100, 6000, 6500]);
        let now = start + Duration::from_millis(7000);
        assert_eq!(Rate::measure(&old_and_new, true, now), Rate::Hz(2.0));
    }
}

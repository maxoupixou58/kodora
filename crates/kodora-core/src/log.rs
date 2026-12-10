//! The output of the nodes, shared with the tools.
//!
//! `kd run` keeps a [`LogBook`]: it publishes each line its nodes print on
//! `kd/@log`, and answers `kd/@logs` with the latest lines. The window
//! follows them with a [`LogFeed`].

use std::collections::{BTreeMap, VecDeque};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::Duration;

use serde::{Deserialize, Serialize};
use zenoh::Wait;
use zenoh::sample::Sample;

use crate::error::Result;
use crate::node::Node;

const LINE_KEY: &str = "kd/@log";
const HISTORY_KEY: &str = "kd/@logs";

/// How many lines a [`LogBook`] keeps for the tools that arrive later.
pub const BOOK_LINES: usize = 500;
/// How many lines a [`LogFeed`] keeps.
pub const FEED_LINES: usize = 5000;

/// How long a feed waits for the past lines.
const HISTORY_TIMEOUT: Duration = Duration::from_secs(2);

/// What kind of line it is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Level {
    /// Normal output (`print`).
    Info,
    /// Error output (Python tracebacks, Kodora errors).
    Error,
    /// A warning of `kd run` about the system (see `kd run`'s diagnosis).
    Warning,
}

/// One line of output.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LogLine {
    /// Number of the line, counted from 0 by the log book.
    pub seq: u64,
    /// Who printed it: a node name, or `kd run`.
    pub node: String,
    pub text: String,
    pub level: Level,
}

/// Publishes lines of output and keeps the latest ones.
pub struct LogBook {
    session: zenoh::Session,
    state: Arc<Mutex<BookState>>,
    _history: zenoh::query::Queryable<()>,
}

#[derive(Default)]
struct BookState {
    lines: VecDeque<LogLine>,
    next_seq: u64,
}

impl LogBook {
    /// Starts publishing through `node`'s connection.
    pub fn start(node: &Node) -> Result<Self> {
        let session = node.session().clone();
        let state = Arc::new(Mutex::new(BookState::default()));
        let answer = Arc::clone(&state);
        let history = session
            .declare_queryable(HISTORY_KEY)
            .callback(move |query| {
                let lines: Vec<LogLine> = lock(&answer).lines.iter().cloned().collect();
                // Serializing strings cannot fail; a tool that stopped
                // waiting is not a problem.
                let json = serde_json::to_vec(&lines).unwrap_or_default();
                let _ = query.reply(HISTORY_KEY, json).wait();
            })
            .wait()?;
        Ok(Self {
            session,
            state,
            _history: history,
        })
    }

    /// Records a line printed by `node`, and sends it to the tools.
    pub fn add(&self, node: &str, text: &str, level: Level) {
        let line = {
            let mut state = lock(&self.state);
            let line = LogLine {
                seq: state.next_seq,
                node: node.to_owned(),
                text: text.to_owned(),
                level,
            };
            state.next_seq += 1;
            state.lines.push_back(line.clone());
            if state.lines.len() > BOOK_LINES {
                state.lines.pop_front();
            }
            line
        };
        // Losing a line for the tools is better than stopping `kd run`.
        let json = serde_json::to_vec(&line).unwrap_or_default();
        let _ = self.session.put(LINE_KEY, json).wait();
    }
}

/// Follows the lines of a [`LogBook`]: the past ones, then the new ones.
pub struct LogFeed {
    state: Arc<Mutex<FeedState>>,
    _lines: zenoh::pubsub::Subscriber<()>,
}

#[derive(Default)]
struct FeedState {
    /// By line number, so lines received twice are kept once, in order.
    lines: BTreeMap<u64, LogLine>,
    changes: u64,
}

impl LogFeed {
    /// Starts following through `node`'s connection; `notify` is called
    /// (on a Zenoh thread) when lines arrive.
    pub fn follow(node: &Node, notify: impl Fn() + Send + Sync + 'static) -> Result<Self> {
        let session = node.session();
        let state = Arc::new(Mutex::new(FeedState::default()));
        let notify = Arc::new(notify);
        let receive = Arc::clone(&state);
        let notify_line = Arc::clone(&notify);
        let lines = session
            .declare_subscriber(LINE_KEY)
            .callback(move |sample| {
                if let Some(line) = read::<LogLine>(&sample) {
                    store(&receive, [line]);
                    notify_line();
                }
            })
            .wait()?;
        // Subscribed first, so no line falls between the past and the new.
        let replies = session.get(HISTORY_KEY).timeout(HISTORY_TIMEOUT).wait()?;
        while let Ok(reply) = replies.recv() {
            if let Some(past) = reply.result().ok().and_then(read::<Vec<LogLine>>) {
                store(&state, past);
                notify();
            }
        }
        Ok(Self {
            state,
            _lines: lines,
        })
    }

    /// The lines received, oldest first (at most [`FEED_LINES`]).
    pub fn lines(&self) -> Vec<LogLine> {
        lock(&self.state).lines.values().cloned().collect()
    }

    /// A number that grows whenever lines arrive.
    pub fn changes(&self) -> u64 {
        lock(&self.state).changes
    }
}

fn read<T: for<'de> Deserialize<'de>>(sample: &Sample) -> Option<T> {
    serde_json::from_slice(&sample.payload().to_bytes()).ok()
}

fn store(state: &Mutex<FeedState>, lines: impl IntoIterator<Item = LogLine>) {
    let mut state = lock(state);
    for line in lines {
        state.lines.insert(line.seq, line);
    }
    while state.lines.len() > FEED_LINES {
        state.lines.pop_first();
    }
    state.changes += 1;
}

/// Locks a mutex, even if another thread panicked while holding it.
fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

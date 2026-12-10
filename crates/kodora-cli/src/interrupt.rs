//! Ctrl+C, for the commands that run until the user stops them (`kd run`,
//! `kd topic echo`…).
//!
//! The handler can only be installed once per process, and the CLI may run
//! several commands in one process (in tests, or from Python): it only
//! counts presses, and each command compares with the count it started
//! with.

use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use crate::error::CliError;

static PRESSES: AtomicUsize = AtomicUsize::new(0);
static HANDLER_INSTALLED: AtomicBool = AtomicBool::new(false);

/// Ctrl+C presses since a command started.
pub struct Interrupts {
    at_start: usize,
    /// Stop by itself at this time (the hidden `--exit-after` option used
    /// by tests).
    deadline: Option<Instant>,
}

impl Interrupts {
    /// Starts counting Ctrl+C presses.
    pub fn watch() -> Result<Self, CliError> {
        if !HANDLER_INSTALLED.swap(true, Ordering::SeqCst) {
            ctrlc::set_handler(|| {
                PRESSES.fetch_add(1, Ordering::SeqCst);
            })
            .map_err(|err| CliError::new("KD0705", format!("cannot handle Ctrl+C: {err}")))?;
        }
        Ok(Self {
            at_start: PRESSES.load(Ordering::SeqCst),
            deadline: None,
        })
    }

    /// Also reports a stop after `limit` (if given).
    pub fn with_limit(mut self, limit: Option<Duration>) -> Self {
        self.deadline = limit.map(|limit| Instant::now() + limit);
        self
    }

    /// How many times Ctrl+C was pressed.
    pub fn count(&self) -> usize {
        PRESSES.load(Ordering::SeqCst) - self.at_start
    }

    /// Ctrl+C was pressed, or the time limit is reached.
    pub fn stop_requested(&self) -> bool {
        self.count() > 0 || self.time_is_up()
    }

    pub fn time_is_up(&self) -> bool {
        self.deadline
            .is_some_and(|deadline| Instant::now() >= deadline)
    }
}

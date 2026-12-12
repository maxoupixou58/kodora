//! Errors of the parts library, shown to the user.

use std::fmt;

/// An error about a part: a stable code (KD12xx), what happened, and
/// optionally how to fix it.
#[derive(Debug, Clone, PartialEq)]
pub struct PartError {
    pub code: &'static str,
    pub message: String,
    pub fix: Option<String>,
}

impl PartError {
    pub fn new(code: &'static str, message: impl Into<String>) -> Self {
        Self {
            code,
            message: message.into(),
            fix: None,
        }
    }

    pub fn with_fix(mut self, fix: impl Into<String>) -> Self {
        self.fix = Some(fix.into());
        self
    }
}

impl fmt::Display for PartError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "error[{}]: {}", self.code, self.message)?;
        if let Some(fix) = &self.fix {
            write!(f, "\n  fix: {fix}")?;
        }
        Ok(())
    }
}

impl std::error::Error for PartError {}

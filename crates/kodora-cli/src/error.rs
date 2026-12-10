//! Errors of the `kodora` command.

use std::fmt;

/// An error shown to the user by the CLI: a stable code, what happened, and
/// optionally how to fix it.
#[derive(Debug, Clone, PartialEq)]
pub struct CliError {
    pub code: &'static str,
    pub message: String,
    pub fix: Option<String>,
}

impl CliError {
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

impl fmt::Display for CliError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "error[{}]: {}", self.code, self.message)?;
        if let Some(fix) = &self.fix {
            write!(f, "\n  fix: {fix}")?;
        }
        Ok(())
    }
}

impl std::error::Error for CliError {}

impl From<kodora_core::Error> for CliError {
    fn from(err: kodora_core::Error) -> Self {
        CliError::new(err.code(), err.to_string())
    }
}

impl From<kodora_sim::SimError> for CliError {
    fn from(err: kodora_sim::SimError) -> Self {
        CliError::new(err.code(), err.to_string()).with_fix(err.fix())
    }
}

impl From<kodora_core::SchemaError> for CliError {
    fn from(err: kodora_core::SchemaError) -> Self {
        CliError::new(err.code(), err.to_string())
    }
}

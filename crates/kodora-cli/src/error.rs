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
        // Core messages end with "\nFix: …"; show it as the CLI does.
        let text = err.to_string();
        match text.split_once("\nFix: ") {
            Some((message, fix)) => CliError::new(err.code(), message).with_fix(fix),
            None => CliError::new(err.code(), text),
        }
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_fix_of_a_core_error_is_shown_as_a_fix() {
        let err = CliError::from(kodora_core::Error::UnknownService {
            service: "/reset".to_owned(),
            hint: "Fix: did you mean `/sim/reset`? (offered by `sim`)".to_owned(),
        });
        assert_eq!(
            err.to_string(),
            "error[KD0901]: no node offers the service `/reset`.\n  \
             fix: did you mean `/sim/reset`? (offered by `sim`)"
        );
    }
}

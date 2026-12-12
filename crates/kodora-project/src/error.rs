//! Errors shown to the user: by the `kodora` command and by the window.

use std::fmt;

/// An error shown to the user: a stable code, what happened, and optionally
/// how to fix it.
#[derive(Debug, Clone, PartialEq)]
pub struct Error {
    pub code: &'static str,
    pub message: String,
    pub fix: Option<String>,
}

impl Error {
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

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "error[{}]: {}", self.code, self.message)?;
        if let Some(fix) = &self.fix {
            write!(f, "\n  fix: {fix}")?;
        }
        Ok(())
    }
}

impl std::error::Error for Error {}

impl From<kodora_core::Error> for Error {
    fn from(err: kodora_core::Error) -> Self {
        // Core messages end with "\nFix: …"; show it as the other errors do.
        let text = err.to_string();
        match text.split_once("\nFix: ") {
            Some((message, fix)) => Error::new(err.code(), message).with_fix(fix),
            None => Error::new(err.code(), text),
        }
    }
}

impl From<kodora_parts::PartError> for Error {
    fn from(err: kodora_parts::PartError) -> Self {
        Error {
            code: err.code,
            message: err.message,
            fix: err.fix,
        }
    }
}

impl From<kodora_sim::SimError> for Error {
    fn from(err: kodora_sim::SimError) -> Self {
        Error::new(err.code(), err.to_string()).with_fix(err.fix())
    }
}

impl From<kodora_core::SchemaError> for Error {
    fn from(err: kodora_core::SchemaError) -> Self {
        Error::new(err.code(), err.to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_fix_of_a_core_error_is_shown_as_a_fix() {
        let err = Error::from(kodora_core::Error::UnknownService {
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

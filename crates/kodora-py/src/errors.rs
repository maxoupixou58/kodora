//! Conversion of Kodora errors into Python exceptions.
//!
//! The exception classes are defined in Python (`kodora/_errors.py`) so they
//! are easy to read and to catch; this module only creates them.

use pyo3::prelude::*;

/// Builds the Python exception for error `code` with `message`.
pub fn kodora_error(py: Python<'_>, code: &str, message: String) -> PyErr {
    let made = py
        .import("kodora._errors")
        .and_then(|module| module.getattr("make_error"))
        .and_then(|make_error| make_error.call1((code, message)));
    match made {
        Ok(exception) => PyErr::from_value(exception),
        // Should never happen; if it does, report why the error could not be built.
        Err(err) => err,
    }
}

/// Builds the Python exception for an error of the Kodora core.
pub fn core_error(py: Python<'_>, err: &kodora_core::Error) -> PyErr {
    kodora_error(py, err.code(), err.to_string())
}

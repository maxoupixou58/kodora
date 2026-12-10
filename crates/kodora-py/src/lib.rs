//! Python bindings of Kodora, exposed as the `kodora._core` module.
//!
//! Only the low-level pieces live here; the user-facing Python API is in
//! `python/kodora/`.

mod errors;
mod node;
mod schema;

use pyo3::prelude::*;

/// Runs the `kodora` CLI with `argv` (as in `sys.argv`) and returns the
/// exit code.
#[pyfunction]
fn cli_main(py: Python<'_>, argv: Vec<String>) -> i32 {
    // The CLI may run for a long time (`kd run`): release the GIL.
    py.detach(|| kodora_cli::run(argv))
}

/// Router endpoint from `KODORA_ENDPOINT`, or the default one.
#[pyfunction]
fn default_endpoint() -> String {
    kodora_core::endpoint_from_env()
}

/// Fingerprints of the standard messages defined in Rust, by name. Tests use
/// it to check that `kodora.msgs` defines the very same messages.
#[pyfunction]
fn standard_fingerprints() -> std::collections::HashMap<String, u64> {
    kodora_core::msgs::all_schemas()
        .iter()
        .map(|schema| (schema.name().to_owned(), schema.fingerprint()))
        .collect()
}

#[pymodule]
fn _core(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add("__version__", kodora_core::VERSION)?;
    m.add_function(wrap_pyfunction!(cli_main, m)?)?;
    m.add_function(wrap_pyfunction!(default_endpoint, m)?)?;
    m.add_function(wrap_pyfunction!(standard_fingerprints, m)?)?;
    m.add_class::<schema::PySchema>()?;
    m.add_class::<node::PyNode>()?;
    m.add_class::<node::PyPublisher>()?;
    m.add_class::<node::PyRouter>()?;
    m.add_class::<node::PyResponder>()?;
    Ok(())
}

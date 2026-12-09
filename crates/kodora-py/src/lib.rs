//! Python bindings of Kodora, exposed as the `kodora._core` module.
//!
//! Only the low-level pieces live here; the user-facing Python API is in
//! `python/kodora/`.

use pyo3::prelude::*;

/// Runs the `kodora` CLI with `argv` (as in `sys.argv`) and returns the
/// exit code.
#[pyfunction]
fn cli_main(argv: Vec<String>) -> i32 {
    kodora_cli::run(argv)
}

#[pymodule]
fn _core(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add("__version__", kodora_core::VERSION)?;
    m.add_function(wrap_pyfunction!(cli_main, m)?)?;
    Ok(())
}

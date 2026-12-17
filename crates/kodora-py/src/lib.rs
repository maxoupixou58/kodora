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

/// The parts of the robot of `folder` (its robot.yaml's `parts:`), as the
/// code sees them: a JSON list of `kodora_parts::Handle`.
#[pyfunction]
fn robot_parts(py: Python<'_>, folder: &str) -> PyResult<String> {
    let failed = |err: kodora_project::Error| {
        let message = match &err.fix {
            Some(fix) => format!("{}\nFix: {fix}", err.message),
            None => err.message.clone(),
        };
        errors::kodora_error(py, err.code, message)
    };
    let robot = kodora_project::config::Robot::load_from_dir(std::path::Path::new(folder))
        .map_err(failed)?;
    let Some(parts) = &robot.parts else {
        return Err(failed(
            kodora_project::Error::new(
                "KD1211",
                format!(
                    "`Robot()` needs a robot made of parts, and robot.yaml in {folder} has no `parts:`"
                ),
            )
            .with_fix(
                "build your robot in the Build tab of the window (or write `parts:` in \
                 robot.yaml), or use `Node` and topics for a robot without parts",
            ),
        ));
    };
    // Serializing names, numbers and text cannot fail.
    Ok(serde_json::to_string(&parts.handles()).unwrap_or_default())
}

#[pymodule]
fn _core(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add("__version__", kodora_core::VERSION)?;
    m.add_function(wrap_pyfunction!(cli_main, m)?)?;
    m.add_function(wrap_pyfunction!(default_endpoint, m)?)?;
    m.add_function(wrap_pyfunction!(standard_fingerprints, m)?)?;
    m.add_function(wrap_pyfunction!(robot_parts, m)?)?;
    m.add_class::<schema::PySchema>()?;
    m.add_class::<node::PyNode>()?;
    m.add_class::<node::PyPublisher>()?;
    m.add_class::<node::PyRouter>()?;
    m.add_class::<node::PyResponder>()?;
    Ok(())
}

//! The `kodora` command line tool (alias `kd`).
//!
//! The CLI lives in a library so it can be called both from the standalone
//! `kodora` binary and from the Python package (`kodora` / `kd` scripts).

pub mod config;
pub mod error;

use clap::Parser;

/// Kodora: robotics made simple.
#[derive(Debug, Parser)]
#[command(name = "kodora", version = kodora_core::VERSION, arg_required_else_help = true)]
struct Cli {}

/// Runs the CLI with the given arguments (the first one is the program
/// name) and returns the process exit code.
///
/// This function never calls `std::process::exit`, so it is safe to call
/// from inside the Python interpreter.
pub fn run<I, T>(args: I) -> i32
where
    I: IntoIterator<Item = T>,
    T: Into<std::ffi::OsString> + Clone,
{
    match Cli::try_parse_from(args) {
        Ok(_cli) => 0,
        Err(err) => {
            // `--help` and `--version` are reported by clap as "errors"
            // with exit code 0; real errors use exit code 2.
            let _ = err.print();
            err.exit_code()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn version_flag_succeeds() {
        assert_eq!(run(["kodora", "--version"]), 0);
    }

    #[test]
    fn unknown_flag_fails() {
        assert_eq!(run(["kodora", "--does-not-exist"]), 2);
    }
}

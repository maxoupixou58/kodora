//! The `kodora` command line tool (alias `kd`).
//!
//! The CLI lives in a library so it can be called both from the standalone
//! `kodora` binary and from the Python package (`kodora` / `kd` scripts).

mod children;
pub mod config;
pub mod doctor;
pub mod error;
pub mod new;
pub mod run;
pub mod sim_node;
pub mod view;

use std::path::PathBuf;

use clap::{Parser, Subcommand};

use crate::error::CliError;

/// Kodora: robotics made simple
#[derive(Debug, Parser)]
#[command(name = "kodora", version = kodora_core::VERSION, arg_required_else_help = true)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Debug, Subcommand)]
enum Command {
    /// Create a new robot project
    New {
        /// Name (or path) of the project folder to create, e.g. `my_robot`
        path: PathBuf,
        /// What the project starts with
        #[arg(long, value_enum, default_value_t)]
        template: new::Template,
        /// Use this local copy of the kodora package (wheel or source
        /// folder) instead of PyPI. For developing Kodora itself.
        #[arg(long, value_name = "PATH", hide = true)]
        kodora_source: Option<PathBuf>,
    },
    /// Check that everything is ready, and explain how to fix problems
    Doctor {
        /// Project folder (default: current folder)
        path: Option<PathBuf>,
    },
    /// Start every node of robot.yaml (Ctrl+C to stop)
    Run {
        /// Project folder or robot.yaml file (default: current folder)
        path: Option<PathBuf>,
        /// Use this Python interpreter instead of the project's environment.
        #[arg(long, value_name = "PATH", hide = true)]
        python: Option<PathBuf>,
        /// Stop after this many seconds (for tests).
        #[arg(long, value_name = "SECONDS", hide = true)]
        exit_after: Option<f64>,
        /// Do not open the simulator window (for a Raspberry Pi or a server)
        #[arg(long)]
        headless: bool,
    },
    /// Open the simulator window of a running robot (`kd run` does it)
    #[command(hide = true)]
    View {
        /// Project folder or robot.yaml file (default: current folder)
        path: Option<PathBuf>,
        /// Close the window after this many seconds (for tests).
        #[arg(long, value_name = "SECONDS", hide = true)]
        exit_after: Option<f64>,
        /// Save a screenshot of the window to this PNG file, then close it.
        #[arg(long, value_name = "PATH", hide = true)]
        screenshot: Option<PathBuf>,
    },
}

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
    let cli = match Cli::try_parse_from(args) {
        Ok(cli) => cli,
        Err(err) => {
            // `--help` and `--version` are reported by clap as "errors"
            // with exit code 0; real errors use exit code 2.
            let _ = err.print();
            return err.exit_code();
        }
    };
    match execute(cli.command) {
        Ok(code) => code,
        Err(err) => {
            anstream::eprintln!("{err}");
            1
        }
    }
}

fn execute(command: Command) -> Result<i32, CliError> {
    match command {
        Command::New {
            path,
            template,
            kodora_source,
        } => {
            let name = new::create(&path, template, kodora_source.as_deref())?;
            println!("Created robot project `{name}` in {}", path.display());
            println!();
            println!("Next steps:");
            println!("    cd {}", path.display());
            println!("    kd run");
            Ok(0)
        }
        Command::Doctor { path } => Ok(doctor::run(
            path.as_deref().unwrap_or(std::path::Path::new(".")),
        )),
        Command::Run {
            path,
            python,
            exit_after,
            headless,
        } => run::run(run::RunOptions {
            path,
            python,
            exit_after: exit_after.and_then(seconds),
            headless,
        }),
        Command::View {
            path,
            exit_after,
            screenshot,
        } => view::run(path.as_deref(), exit_after.and_then(seconds), screenshot),
    }
}

/// A number of seconds from the command line as a `Duration` (`None` if
/// negative or not finite).
fn seconds(value: f64) -> Option<std::time::Duration> {
    std::time::Duration::try_from_secs_f64(value).ok()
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

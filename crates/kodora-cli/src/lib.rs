//! The `kodora` command line tool (alias `kd`).
//!
//! The CLI lives in a library so it can be called both from the standalone
//! `kodora` binary and from the Python package (`kodora` / `kd` scripts).

pub mod app;
pub mod catalog;
pub mod control;
pub mod diagnose;
pub mod doctor;
pub mod error;
mod interrupt;
pub mod live;
pub mod nodes;
pub mod param;
pub mod parts;
pub mod robots;
pub mod ros_bridge;
pub mod run;
pub mod service;
pub mod sim_node;
pub mod topic;
pub mod view;

use std::path::{Path, PathBuf};

use clap::{Parser, Subcommand};
use kodora_project::new;

use crate::error::CliError;

/// Kodora: robotics made simple
#[derive(Debug, Parser)]
#[command(name = "kodora", version = kodora_core::VERSION, arg_required_else_help = true)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

/// The templates of `kd new` (see [`new::Template`]).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, clap::ValueEnum)]
enum TemplateArg {
    /// Two nodes that exchange messages
    #[default]
    Hello,
    /// A simulated mobile robot with a lidar, and a node that avoids obstacles
    MobileRobot,
    /// A world and no robot yet: build it in the Build tab of the app
    Empty,
    /// An arm of three servos made of real parts, and code that moves it
    RobotArm,
}

impl From<TemplateArg> for new::Template {
    fn from(template: TemplateArg) -> Self {
        match template {
            TemplateArg::Hello => new::Template::Hello,
            TemplateArg::MobileRobot => new::Template::MobileRobot,
            TemplateArg::Empty => new::Template::Empty,
            TemplateArg::RobotArm => new::Template::RobotArm,
        }
    }
}

#[derive(Debug, Subcommand)]
enum Command {
    /// Open the Kodora app: create, open and run robot projects without commands
    App {
        /// Open this project (its folder) instead of the home screen
        path: Option<PathBuf>,
        /// Start the robot at once (for tests).
        #[arg(long, hide = true)]
        start: bool,
        /// Run the nodes with this Python interpreter (for tests).
        #[arg(long, value_name = "PATH", hide = true)]
        python: Option<PathBuf>,
        /// The tab to show first (for tests and screenshots).
        #[arg(long, hide = true, value_parser = view::TABS)]
        tab: Option<String>,
        /// Open the panel of this node (for tests and screenshots).
        #[arg(long, hide = true)]
        node: Option<String>,
        /// Show the robot in 3D (for tests and screenshots).
        #[arg(long = "3d", hide = true)]
        three_d: bool,
        /// Open this file of the project in the Code tab, at a line if
        /// given as `PATH:LINE` (for tests and screenshots).
        #[arg(long, value_name = "PATH[:LINE]", hide = true)]
        file: Option<String>,
        /// Close the app after this many seconds (for tests).
        #[arg(long, value_name = "SECONDS", hide = true)]
        exit_after: Option<f64>,
        /// Save a screenshot of the window to this PNG file, then close it.
        #[arg(long, value_name = "PATH", hide = true)]
        screenshot: Option<PathBuf>,
        /// Show errors in a dialog box too (`kodora-app`, started without
        /// a terminal).
        #[arg(long, hide = true)]
        error_dialog: bool,
    },
    /// Create a new robot project
    New {
        /// Name (or path) of the project folder to create, e.g. `my_robot`
        path: PathBuf,
        /// What the project starts with
        #[arg(long, value_enum, default_value_t)]
        template: TemplateArg,
        /// Use this local copy of the kodora package (wheel or source
        /// folder) instead of PyPI. For developing Kodora itself.
        #[arg(long, value_name = "PATH", hide = true)]
        kodora_source: Option<PathBuf>,
    },
    /// Check that everything is ready, and explain how to fix problems
    Doctor {
        /// Project folder (default: current folder)
        path: Option<PathBuf>,
        /// Also check this robot of the network (its name or address)
        #[arg(long, value_name = "ROBOT")]
        robot: Option<String>,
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
        /// Do not open the window (for a Raspberry Pi or a server)
        #[arg(long)]
        headless: bool,
        /// Make the robot visible from the other computers of the local
        /// network (`kd robots`, `--robot`): anyone on it can control it
        #[arg(long)]
        network: bool,
    },
    /// Stop the running robot (as Ctrl+C in the terminal of `kd run`)
    Stop {
        #[command(flatten)]
        robot: RobotArg,
    },
    /// Read robot.yaml again and restart the running robot (the window stays open)
    Restart {
        #[command(flatten)]
        robot: RobotArg,
    },
    /// List the robots of the local network (started with `kd run --network`)
    Robots,
    /// List the ready-made nodes of Kodora (`use: NODE` in robot.yaml)
    Catalog {
        /// Show this node: what it does, its topics and parameters
        name: Option<String>,
        /// Copy the node's code into the project of the current folder, to
        /// change it; its nodes in robot.yaml then run the copy
        #[arg(long, requires = "name")]
        copy: bool,
        /// Print the cards in JSON (for tests).
        #[arg(long, hide = true)]
        json: bool,
    },
    /// List the parts of the library: the real parts a robot is built from
    Parts {
        /// Show this part: its specifications, how it connects, its sources
        part: Option<String>,
        /// Only the parts whose name, category or maker contain this text
        #[arg(long, conflicts_with = "part")]
        search: Option<String>,
        /// Check the robot of robot.yaml: voltages, currents, ports, I²C
        /// addresses, servos' torque, battery life
        #[arg(long, conflicts_with_all = ["part", "search", "shopping_list"])]
        check: bool,
        /// The parts to buy for the robot of robot.yaml, and their prices
        #[arg(long, conflicts_with_all = ["part", "search"])]
        shopping_list: bool,
        /// With --shopping-list: print it as CSV (for a spreadsheet)
        #[arg(long, requires = "shopping_list")]
        csv: bool,
        /// Print the parts in JSON.
        #[arg(long, hide = true)]
        json: bool,
    },
    /// See the nodes of the running robot
    Node {
        #[command(subcommand)]
        command: NodeCommand,
        #[command(flatten)]
        robot: RobotArg,
    },
    /// See, measure and send the messages of the running robot
    Topic {
        #[command(subcommand)]
        command: TopicCommand,
        #[command(flatten)]
        robot: RobotArg,
    },
    /// See and call the services of the running robot
    Service {
        #[command(subcommand)]
        command: ServiceCommand,
        #[command(flatten)]
        robot: RobotArg,
    },
    /// See and change the parameters of the running robot
    Param {
        #[command(subcommand)]
        command: ParamCommand,
        #[command(flatten)]
        robot: RobotArg,
    },
    /// Open the window of a running robot (`kd run` opens it for its robot)
    View {
        /// Project folder or robot.yaml file (default: current folder)
        path: Option<PathBuf>,
        /// A robot of the network: its name (see `kd robots`) or its address
        #[arg(long, value_name = "ROBOT")]
        robot: Option<String>,
        /// The tab to show first (for tests and screenshots).
        #[arg(long, hide = true, value_parser = view::TABS)]
        tab: Option<String>,
        /// Open the panel of this node (for tests and screenshots).
        #[arg(long, hide = true)]
        node: Option<String>,
        /// Show the robot in 3D (for tests and screenshots).
        #[arg(long = "3d", hide = true)]
        three_d: bool,
        /// Close the window after this many seconds (for tests).
        #[arg(long, value_name = "SECONDS", hide = true)]
        exit_after: Option<f64>,
        /// Save a screenshot of the window to this PNG file, then close it.
        #[arg(long, value_name = "PATH", hide = true)]
        screenshot: Option<PathBuf>,
    },
}

/// `--robot`, for the commands that look at a running robot.
#[derive(Debug, clap::Args)]
struct RobotArg {
    /// Look at this robot of the network: its name (see `kd robots`) or
    /// its address, for example 192.168.1.20 (default: the robot `kd run`
    /// runs in this project)
    #[arg(long, value_name = "ROBOT", global = true)]
    robot: Option<String>,
}

impl RobotArg {
    fn target(self) -> live::Target {
        live::Target::new(".", self.robot)
    }
}

#[derive(Debug, Subcommand)]
enum ParamCommand {
    /// List the parameters of the running nodes, with their values
    List {
        /// Also show the parameters of the tools' hidden nodes
        #[arg(long)]
        all: bool,
    },
    /// Print the value of a parameter, for example: kd param get avoid.speed
    Get {
        /// The node, a dot and the parameter, for example `avoid.speed`
        param: String,
    },
    /// Change a parameter while the robot runs, for example: kd param set avoid.speed 0.5
    Set {
        /// The node, a dot and the parameter, for example `avoid.speed`
        param: String,
        /// The new value, for example `0.5` (robot.yaml is not modified)
        value: String,
    },
}

#[derive(Debug, Subcommand)]
enum ServiceCommand {
    /// List the services, with their request and answer types and their node
    List {
        /// Also show the services of the tools' hidden nodes
        #[arg(long)]
        all: bool,
    },
    /// Call a service and print its answer, for example: kd service call sim/reset
    Call {
        /// Service name, for example `sim/reset`
        service: String,
        /// The request in YAML, for example "{value: 21}" (missing fields are 0)
        request: Option<String>,
        /// Seconds to wait for the answer
        #[arg(long, default_value_t = 5.0)]
        timeout: f64,
    },
}

#[derive(Debug, Subcommand)]
enum NodeCommand {
    /// List the running nodes, with what they publish and listen to
    List {
        /// Also show the tools' hidden nodes (names starting with `_`)
        #[arg(long)]
        all: bool,
        /// Print the nodes' descriptions in JSON (for tests).
        #[arg(long, hide = true)]
        json: bool,
    },
}

#[derive(Debug, Subcommand)]
enum TopicCommand {
    /// List the topics, with their type, rate, publishers and subscribers
    List {
        /// Also count the tools' hidden nodes (names starting with `_`)
        #[arg(long)]
        all: bool,
    },
    /// Print the messages of a topic as they arrive
    Echo {
        /// Topic name, for example `scan`
        topic: String,
        /// Print one message, then stop
        #[arg(long)]
        once: bool,
        /// Print every item of long lists (by default, only the first 10)
        #[arg(long)]
        full: bool,
        /// Stop after this many seconds (for tests).
        #[arg(long, value_name = "SECONDS", hide = true)]
        exit_after: Option<f64>,
    },
    /// Measure how many messages per second a topic receives
    Hz {
        /// Topic name, for example `odom`
        topic: String,
        /// Stop after this many seconds (for tests).
        #[arg(long, value_name = "SECONDS", hide = true)]
        exit_after: Option<f64>,
    },
    /// Send messages on a topic, for example: kd topic pub cmd_vel "{linear: {x: 0.2}}"
    Pub {
        /// Topic name, for example `cmd_vel`
        topic: String,
        /// The message in YAML, for example "{linear: {x: 0.2}}" (missing fields are 0)
        message: Option<String>,
        /// Message type, when no node uses the topic yet (for example `Twist`)
        #[arg(long = "type", value_name = "TYPE")]
        type_name: Option<String>,
        /// Send one message, then stop
        #[arg(long)]
        once: bool,
        /// Messages per second
        #[arg(long, default_value_t = 10.0)]
        rate: f64,
        /// Stop after this many seconds (for tests).
        #[arg(long, value_name = "SECONDS", hide = true)]
        exit_after: Option<f64>,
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
        Command::App {
            path,
            start,
            python,
            tab,
            node,
            three_d,
            file,
            exit_after,
            screenshot,
            error_dialog,
        } => app::run(app::AppArgs {
            path,
            start,
            python,
            tab,
            node,
            three_d,
            file,
            exit_after: exit_after.and_then(seconds),
            screenshot,
            error_dialog,
        }),
        Command::New {
            path,
            template,
            kodora_source,
        } => {
            let source = kodora_source.or_else(new::kodora_source_from_env);
            let name = new::create(&path, template.into(), source.as_deref())?;
            println!("Created robot project `{name}` in {}", path.display());
            println!();
            println!("Next steps:");
            println!("    cd {}", path.display());
            println!("    kd run");
            Ok(0)
        }
        Command::Doctor { path, robot } => Ok(doctor::run(
            path.as_deref().unwrap_or(Path::new(".")),
            robot.as_deref(),
        )),
        Command::Run {
            path,
            python,
            exit_after,
            headless,
            network,
        } => run::run(run::RunOptions {
            path,
            python,
            exit_after: exit_after.and_then(seconds),
            headless,
            network,
        }),
        Command::Stop { robot } => control::stop(&robot.target()),
        Command::Restart { robot } => control::restart(&robot.target()),
        Command::Robots => robots::list(),
        Command::Catalog { name, copy, json } => catalog::run(
            Path::new("."),
            &catalog::CatalogOptions {
                name: name.as_deref(),
                copy,
                json,
            },
        ),
        Command::Parts {
            part,
            search,
            check,
            shopping_list,
            csv,
            json,
        } => {
            if check {
                parts::check(Path::new("."))
            } else if shopping_list {
                parts::shopping_list(Path::new("."), csv)
            } else {
                parts::run(
                    Path::new("."),
                    &parts::PartsOptions {
                        id: part.as_deref(),
                        search: search.as_deref(),
                        json,
                    },
                )
            }
        }
        Command::Node { command, robot } => match command {
            NodeCommand::List { all, json } => nodes::list(&robot.target(), all, json),
        },
        Command::Topic { command, robot } => topic_command(command, &robot.target()),
        Command::Param { command, robot } => {
            let target = robot.target();
            match command {
                ParamCommand::List { all } => param::list(&target, all),
                ParamCommand::Get { param } => param::get(&target, &param),
                ParamCommand::Set { param, value } => param::set(&target, &param, &value),
            }
        }
        Command::Service { command, robot } => match command {
            ServiceCommand::List { all } => service::list(&robot.target(), all),
            ServiceCommand::Call {
                service,
                request,
                timeout,
            } => service::call(
                &robot.target(),
                &service,
                &service::CallOptions {
                    request,
                    timeout: seconds(timeout).unwrap_or(std::time::Duration::ZERO),
                },
            ),
        },
        Command::View {
            path,
            robot,
            tab,
            node,
            three_d,
            exit_after,
            screenshot,
        } => view::run(
            path.as_deref(),
            robot.as_deref(),
            view::Automation {
                tab,
                node,
                three_d,
                exit_after: exit_after.and_then(seconds),
                screenshot,
            },
        ),
    }
}

fn topic_command(command: TopicCommand, target: &live::Target) -> Result<i32, CliError> {
    match command {
        TopicCommand::List { all } => topic::list(target, all),
        TopicCommand::Echo {
            topic,
            once,
            full,
            exit_after,
        } => topic::echo(
            target,
            &topic,
            &topic::EchoOptions {
                once,
                full,
                exit_after: exit_after.and_then(seconds),
            },
        ),
        TopicCommand::Hz { topic, exit_after } => {
            topic::hz_command(target, &topic, exit_after.and_then(seconds))
        }
        TopicCommand::Pub {
            topic,
            message,
            type_name,
            once,
            rate,
            exit_after,
        } => topic::publish(
            target,
            &topic,
            &topic::PubOptions {
                message,
                type_name,
                once,
                rate,
                exit_after: exit_after.and_then(seconds),
            },
        ),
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

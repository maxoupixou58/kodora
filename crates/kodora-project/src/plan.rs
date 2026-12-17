//! The graph of a robot that does not run: what `robot.yaml` and the code
//! of its nodes say, so that the window shows the graph before ▶ Start.
//!
//! - A ready-made node (`use:`) is described by its card ([`crate::catalog`]).
//! - A script of the project (`run:`) is read by Python without being run
//!   (`scan.py`, standard library only): `node.publisher("cmd_vel", Twist)`,
//!   `@node.subscribe("scan")`, `node.param("speed", 0.3)`,
//!   `@node.service("reset")`. Names the code computes are left out, and a
//!   note says so.
//! - The simulator is described as it describes itself when it runs: one
//!   node `sim`, or, for a robot made of parts, one node per part that
//!   publishes or listens (its lidars, its drive), named as in `parts:`.
//!
//! The renamed topics of `robot.yaml` (`topics:`) are applied, as `kd run`
//! does. Once the robot runs, the window shows what the nodes say instead.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

use kodora_core::graph::{NodeInfo, ServiceInfo, TopicInfo, TypeInfo};
use kodora_core::names::{normalize_service, normalize_topic};
use serde::Deserialize;
use serde_json::Value;

use crate::catalog;
use crate::children;
use crate::config::{NodeConfig, Program, Robot};

/// The name of the simulator's node.
pub const SIMULATOR: &str = "sim";

/// The name of the simulator's own node beside the nodes of the parts of a
/// robot made of parts: hidden (`_`), so that the graph shows the parts.
pub const HIDDEN_SIMULATOR: &str = "_sim";

/// The start of the `id` of planned nodes. Running nodes have the id of
/// their connection instead.
pub const PLANNED: &str = "planned";

/// Reads Kodora nodes without running them; see the file's comment.
const SCAN_SCRIPT: &str = include_str!("scan.py");

/// A name or a type the code computes.
const UNKNOWN: &str = "?";

/// The graph of a robot, as `robot.yaml` and its code describe it.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Plan {
    /// The nodes of `robot.yaml` in its order, then the simulator (or the
    /// nodes of its parts).
    pub nodes: Vec<NodeInfo>,
    /// What the graph may miss, one sentence each: a script that could not
    /// be read, names the code computes.
    pub notes: Vec<String>,
}

/// What the code of a node says about it (one file of [`scan`]).
#[derive(Debug, Clone, Default, PartialEq, Deserialize)]
pub struct Scanned {
    /// Topic and message type of each publisher.
    #[serde(default)]
    pub publishers: Vec<(String, String)>,
    /// Topic and message type of each subscriber.
    #[serde(default)]
    pub subscribers: Vec<(String, String)>,
    /// Name and default value of each parameter (`null` if computed).
    #[serde(default)]
    pub params: Vec<(String, Value)>,
    /// Name, request type and answer type of each service.
    #[serde(default)]
    pub services: Vec<(String, String, String)>,
    /// Why the file could not be read: "line 3: invalid syntax".
    #[serde(default)]
    pub error: Option<String>,
    /// With `robot = Robot()`: the parts it uses and what it does with
    /// them (`robot.lidar.closest()`: `("lidar", "closest")`).
    #[serde(default)]
    pub robot: Option<Vec<(String, String)>>,
}

/// The graph of `robot`. `python` reads the scripts of the project; without
/// it, they show without topics.
pub fn plan(robot: &Robot, python: Option<&Path>) -> Plan {
    let mut notes = Vec::new();
    let scripts: Vec<PathBuf> = robot
        .nodes
        .iter()
        .filter_map(|node| match &node.program {
            Program::Script { path, .. } => Some(path.clone()),
            Program::ReadyMade(_) => None,
        })
        .collect();
    let scanned = match python {
        Some(python) if !scripts.is_empty() => scan(python, &scripts).unwrap_or_else(|err| {
            notes.push(format!("the code of the nodes could not be read: {err}"));
            Vec::new()
        }),
        _ => Vec::new(),
    };
    let mut scanned = scanned.into_iter();
    let mut nodes = Vec::with_capacity(robot.nodes.len() + 1);
    for config in &robot.nodes {
        let mut code = match &config.program {
            Program::Script { .. } => scanned.next().unwrap_or_default(),
            Program::ReadyMade(name) => from_card(name),
        };
        if let Some(uses) = code.robot.take() {
            robot_topics(&config.name, &uses, robot, &mut code, &mut notes);
        }
        if let Some(error) = &code.error {
            notes.push(format!(
                "{}: its topics are unknown ({}: {error})",
                config.name,
                config.program.label()
            ));
        }
        nodes.push(describe(config, &code, &mut notes));
    }
    if robot.simulator.is_some() {
        match &robot.parts {
            Some(parts) => nodes.extend(parts.nodes.iter().map(part_node)),
            None => nodes.push(simulator()),
        }
    }
    Plan { nodes, notes }
}

/// What a member of a part of `Robot()` talks on (`robot.lidar.closest`):
/// the standard name of its topic, its message type, and whether the code
/// publishes it (else it listens to it).
fn member_topic(member: &str) -> Option<(&'static str, &'static str, bool)> {
    match member {
        "drive" | "stop" => Some(("cmd_vel", "Twist", true)),
        "odom" | "pose" => Some(("odom", "Odometry", false)),
        "scan" | "closest" | "distance" => Some(("scan", "LaserScan", false)),
        "angle" => Some(("angle", "Float64", true)),
        "range" => Some(("range", "Range", false)),
        "heading" | "turn" | "measure" => Some(("imu", "Imu", false)),
        _ => None,
    }
}

/// Adds to `code` the topics of the parts that the node `name` uses
/// through `Robot()`, as `uses` says; what cannot work goes to `notes`.
fn robot_topics(
    name: &str,
    uses: &[(String, String)],
    robot: &Robot,
    code: &mut Scanned,
    notes: &mut Vec<String>,
) {
    let Some(parts) = &robot.parts else {
        notes.push(format!(
            "{name}: `Robot()` needs a robot made of parts, and robot.yaml has no `parts:`"
        ));
        return;
    };
    let handles = parts.handles();
    for (part, member) in uses {
        let Some(handle) = handles.iter().find(|handle| &handle.name == part) else {
            notes.push(format!(
                "{name}: the robot has no part `{part}` (`robot.{part}`)"
            ));
            continue;
        };
        let Some((standard, type_name, publishes)) = member_topic(member) else {
            continue;
        };
        let Some(topic) = handle.topics.get(standard) else {
            notes.push(format!(
                "{name}: `robot.{part}.{member}`: `{part}` ({}) cannot do this",
                handle.part
            ));
            continue;
        };
        let list = if publishes {
            &mut code.publishers
        } else {
            &mut code.subscribers
        };
        let entry = (topic.clone(), type_name.to_owned());
        if !list.contains(&entry) {
            list.push(entry);
        }
    }
}

/// Reads the Python files `files` without running them, with `python`.
/// Returns one [`Scanned`] per file, in the same order.
pub fn scan(python: &Path, files: &[PathBuf]) -> Result<Vec<Scanned>, String> {
    if files.is_empty() {
        return Ok(Vec::new());
    }
    // `-I`: nothing of the user's environment or of the current folder is
    // imported.
    let mut command = Command::new(python);
    command
        .args(["-I", "-c", SCAN_SCRIPT])
        .args(files)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    children::hide_console(&mut command);
    let output = command
        .output()
        .map_err(|err| format!("cannot run {}: {err}", python.display()))?;
    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        let last = stderr.lines().last().unwrap_or("no message");
        return Err(format!("Python could not read the code: {last}"));
    }
    let stdout = String::from_utf8_lossy(&output.stdout);
    let answer = stdout.trim();
    serde_json::from_str(answer)
        .map_err(|err| format!("unexpected answer from Python ({err}): {answer}"))
}

/// What the card of the ready-made node `name` says.
fn from_card(name: &str) -> Scanned {
    let Some(card) = catalog::card(name) else {
        return Scanned::default();
    };
    let ports = |ports: &indexmap::IndexMap<String, catalog::Port>| {
        ports
            .iter()
            .map(|(topic, port)| (topic.clone(), port.type_name.clone()))
            .collect()
    };
    Scanned {
        publishers: ports(&card.outputs),
        subscribers: ports(&card.inputs),
        params: card
            .params
            .iter()
            .map(|(param, info)| (param.clone(), info.default.clone()))
            .collect(),
        services: Vec::new(),
        error: None,
        robot: None,
    }
}

/// The description of the node `config`, from what its code says.
fn describe(config: &NodeConfig, code: &Scanned, notes: &mut Vec<String>) -> NodeInfo {
    // `topics:` of robot.yaml, normalized as the nodes do.
    let renames: BTreeMap<String, String> = config
        .topics
        .iter()
        .filter_map(|(topic, to)| Some((normalize_topic(topic).ok()?, normalize_topic(to).ok()?)))
        .collect();
    let rename = |name: String| renames.get(&name).cloned().unwrap_or(name);
    let mut computed = false;
    let mut topics = |list: &[(String, String)]| {
        let mut infos = Vec::new();
        for (topic, type_name) in list {
            match normalize_topic(topic) {
                Ok(topic) => infos.push(TopicInfo {
                    topic: rename(topic),
                    type_name: type_name.clone(),
                    signature: signature(type_name),
                }),
                Err(_) => computed = true,
            }
        }
        infos
    };
    let publishers = topics(&code.publishers);
    let subscribers = topics(&code.subscribers);
    let mut services = Vec::new();
    for (name, request, response) in &code.services {
        match normalize_service(name) {
            Ok(name) => services.push(ServiceInfo {
                name: rename(name),
                request: type_info(request),
                response: type_info(response),
            }),
            Err(_) => computed = true,
        }
    }
    let mut params: BTreeMap<String, Value> = BTreeMap::new();
    for (name, default) in &code.params {
        if name == UNKNOWN {
            computed = true;
        } else {
            params.insert(name.clone(), default.clone());
        }
    }
    // robot.yaml gives the values the node will have, of the kind of the
    // code's default as the node takes them (`1` for a default of 0.3 is
    // 1.0), so that the graph checks a typed value as the node will.
    for (name, value) in &config.params {
        let value = match params.get(name) {
            Some(default) => {
                kodora_core::check_param_value(&config.name, name, default, value.clone())
                    .unwrap_or_else(|_| value.clone())
            }
            None => value.clone(),
        };
        params.insert(name.clone(), value);
    }
    if computed {
        notes.push(format!(
            "{}: some names are computed by the code: they show once the robot runs",
            config.name
        ));
    }
    NodeInfo {
        name: config.name.clone(),
        id: format!("{PLANNED}/{}", config.name),
        program: config.program.label(),
        publishers,
        subscribers,
        services,
        params,
        ..NodeInfo::default()
    }
}

/// The simulator, as it describes itself when it runs (`kd run`).
pub fn simulator() -> NodeInfo {
    let topic = |topic: &str, type_name: &str| TopicInfo {
        topic: format!("/{topic}"),
        type_name: type_name.to_owned(),
        signature: signature(type_name),
    };
    NodeInfo {
        name: SIMULATOR.to_owned(),
        id: format!("{PLANNED}/{SIMULATOR}"),
        program: "simulator".to_owned(),
        publishers: vec![
            topic("scan", "LaserScan"),
            topic("odom", "Odometry"),
            topic("sim/pose", "Pose"),
        ],
        subscribers: vec![topic("cmd_vel", "Twist"), topic("cmd_vel/teleop", "Twist")],
        services: vec![ServiceInfo {
            name: "/sim/reset".to_owned(),
            request: type_info("Empty"),
            response: type_info("Empty"),
        }],
        ..NodeInfo::default()
    }
}

/// A part of the robot that is a node, as it describes itself when the
/// simulator runs it.
pub fn part_node(part: &kodora_parts::PartNode) -> NodeInfo {
    let topics = |list: &[(String, String)]| {
        list.iter()
            .map(|(topic, type_name)| TopicInfo {
                topic: topic.clone(),
                type_name: type_name.clone(),
                signature: signature(type_name),
            })
            .collect()
    };
    NodeInfo {
        name: part.name.clone(),
        id: format!("{PLANNED}/{}", part.name),
        program: part.program.clone(),
        publishers: topics(&part.publishers),
        subscribers: topics(&part.subscribers),
        ..NodeInfo::default()
    }
}

/// The signature of a standard message, or nothing (a message of the
/// project, or a type the code computes).
fn signature(type_name: &str) -> String {
    kodora_core::msgs::all_schemas()
        .into_iter()
        .find(|schema| schema.name() == type_name)
        .map(|schema| schema.full_signature())
        .unwrap_or_default()
}

fn type_info(type_name: &str) -> TypeInfo {
    TypeInfo {
        type_name: type_name.to_owned(),
        signature: signature(type_name),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A Python to read code with, if this computer has one.
    fn some_python() -> Option<PathBuf> {
        ["python3", "python"]
            .into_iter()
            .map(PathBuf::from)
            .find(|python| {
                Command::new(python)
                    .arg("--version")
                    .output()
                    .is_ok_and(|output| output.status.success())
            })
    }

    fn topics(infos: &[TopicInfo]) -> Vec<(&str, &str)> {
        infos
            .iter()
            .map(|info| (info.topic.as_str(), info.type_name.as_str()))
            .collect()
    }

    /// A project with these files, and its robot.yaml.
    fn project(files: &[(&str, &str)]) -> tempfile::TempDir {
        let tmp = tempfile::tempdir().unwrap();
        for (file, text) in files {
            let path = tmp.path().join(file);
            std::fs::create_dir_all(path.parent().unwrap()).unwrap();
            std::fs::write(path, text).unwrap();
        }
        tmp
    }

    #[test]
    fn values_of_robot_yaml_take_the_kind_of_the_default() {
        let tmp = project(&[(
            "robot.yaml",
            "name: rover\nnodes:\n  safety:\n    use: safety_stop\n    \
             params: { stop_distance: 1 }\n",
        )]);
        let robot = Robot::load_from_dir(tmp.path()).unwrap();
        let plan = plan(&robot, None);
        // The default 0.35 is a number: the node takes 1 as 1.0.
        assert_eq!(
            plan.nodes[0].params["stop_distance"],
            serde_json::json!(1.0)
        );
    }

    #[test]
    fn ready_made_nodes_come_from_their_card() {
        let tmp = project(&[
            (
                "robot.yaml",
                "name: rover\nsimulator: { world: worlds/room.yaml }\nnodes:\n  \
             safety:\n    use: safety_stop\n    params: { stop_distance: 0.5 }\n  \
             brain:\n    use: avoid\n    topics: { cmd_vel: cmd_vel/in }\n",
            ),
            ("worlds/room.yaml", "size: [8, 6]\n"),
        ]);
        let robot = Robot::load_from_dir(tmp.path()).unwrap();
        let plan = plan(&robot, None);
        assert_eq!(plan.notes, Vec::<String>::new());
        let names: Vec<&str> = plan.nodes.iter().map(|node| node.name.as_str()).collect();
        assert_eq!(names, ["safety", "brain", "sim"]);

        let safety = &plan.nodes[0];
        assert_eq!(safety.program, "use: safety_stop");
        assert_eq!(safety.id, "planned/safety");
        assert_eq!(topics(&safety.publishers), [("/cmd_vel", "Twist")]);
        assert_eq!(
            topics(&safety.subscribers),
            [("/cmd_vel/in", "Twist"), ("/scan", "LaserScan")]
        );
        assert_eq!(safety.params["stop_distance"], 0.5, "robot.yaml wins");
        assert!(!safety.publishers[0].signature.is_empty());

        // Renamed: avoid now feeds safety_stop.
        let brain = &plan.nodes[1];
        assert_eq!(topics(&brain.publishers), [("/cmd_vel/in", "Twist")]);
        assert_eq!(brain.params["speed"], 0.3, "the default of the card");
        assert_eq!(plan.nodes[2], simulator());
    }

    #[test]
    fn scripts_are_read_without_running_them() {
        let Some(python) = some_python() else {
            eprintln!("no Python on this computer: not checked");
            return;
        };
        let code = r#"
import os
from kodora import Node
from kodora.msgs import LaserScan, Twist
from messages import Chatter

os.remove("never-removed")  # read, not run
robot = Node("brain")
cmd = robot.publisher("cmd_vel", Twist)
robot.publisher(f"out/{os.getpid()}", Twist)
limit = robot.param("limit", 0.5)
robot.param("points", [[1, 2], [3, 4]])

@robot.subscribe("scan")
def on_scan(scan: LaserScan) -> None:
    pass

@robot.subscribe("chatter", Chatter)
def on_chatter(message):
    pass

@robot.service("double")
def double(request: Chatter) -> Chatter:
    return request
"#;
        let tmp = project(&[
            (
                "robot.yaml",
                "name: rover\nnodes:\n  brain:\n    run: nodes/brain.py\n    \
                 params: { limit: 1.0 }\n    topics: { scan: front/scan }\n  \
                 broken:\n    run: nodes/broken.py\n",
            ),
            ("nodes/brain.py", code),
            ("nodes/broken.py", "def f(:\n"),
        ]);
        let robot = Robot::load_from_dir(tmp.path()).unwrap();
        let plan = plan(&robot, Some(&python));
        let brain = &plan.nodes[0];
        assert_eq!(brain.program, "nodes/brain.py");
        assert_eq!(topics(&brain.publishers), [("/cmd_vel", "Twist")]);
        assert_eq!(
            topics(&brain.subscribers),
            [("/front/scan", "LaserScan"), ("/chatter", "Chatter")]
        );
        assert_eq!(brain.subscribers[1].signature, "", "not a standard message");
        assert_eq!(brain.services[0].name, "/double");
        assert_eq!(brain.services[0].response.type_name, "Chatter");
        assert_eq!(brain.params["limit"], 1.0);
        assert_eq!(brain.params["points"], serde_json::json!([[1, 2], [3, 4]]));

        let broken = &plan.nodes[1];
        assert!(broken.publishers.is_empty() && broken.subscribers.is_empty());
        assert_eq!(
            plan.notes,
            [
                "brain: some names are computed by the code: they show once the robot runs",
                "broken: its topics are unknown (nodes/broken.py: line 1: invalid syntax)",
            ]
        );
        assert!(tmp.path().join("robot.yaml").exists());
    }

    #[test]
    fn a_robot_made_of_parts_shows_its_parts_instead_of_the_simulator() {
        let tmp = project(&[
            (
                "robot.yaml",
                "name: rover\nsimulator: { world: worlds/room.yaml }\nparts:\n  \
                 base: { part: chassis-2wd-acrylic }\n  \
                 motor_left: { part: jga25-370-encoder, at: motor_left }\n  \
                 motor_right: { part: jga25-370-encoder, at: motor_right }\n  \
                 wheel_left: { part: wheel-65mm, on: motor_left }\n  \
                 wheel_right: { part: wheel-65mm, on: motor_right }\n  \
                 lidar: { part: rplidar-a1, topics: { scan: front/scan } }\nnodes:\n  \
                 brain:\n    use: avoid\n    topics: { scan: front/scan }\n",
            ),
            ("worlds/room.yaml", "size: [8, 6]\n"),
        ]);
        let robot = Robot::load_from_dir(tmp.path()).unwrap();
        let plan = plan(&robot, None);
        let names: Vec<&str> = plan.nodes.iter().map(|node| node.name.as_str()).collect();
        assert_eq!(names, ["brain", "base", "lidar"]);
        let base = &plan.nodes[1];
        assert_eq!(base.program, "drive: jga25-370-encoder + wheel-65mm");
        assert_eq!(topics(&base.subscribers), [("/cmd_vel", "Twist")]);
        assert_eq!(topics(&base.publishers), [("/odom", "Odometry")]);
        let lidar = &plan.nodes[2];
        assert_eq!(topics(&lidar.publishers), [("/front/scan", "LaserScan")]);
        assert!(!lidar.publishers[0].signature.is_empty());
        assert_eq!(lidar.id, "planned/lidar");
    }

    #[test]
    fn the_parts_a_robot_uses_are_its_topics() {
        let Some(python) = some_python() else {
            return;
        };
        let code = r#"
from kodora import Robot

robot = Robot()
robot.param("speed", 0.3)

@robot.every(seconds=0.1)
def step() -> None:
    if robot.lidar.closest(60) < 0.5 and robot.base.pose is not None:
        robot.base.drive(0.0, 1.0)
    else:
        robot.base.stop()
    robot.pi.drive(1.0)
    robot.lidr.scan
"#;
        let tmp = project(&[
            (
                "robot.yaml",
                "name: rover\nsimulator: { world: worlds/room.yaml }\nparts:\n  \
                 base: { part: chassis-2wd-acrylic }\n  \
                 motor_left: { part: jga25-370-encoder, at: motor_left }\n  \
                 motor_right: { part: jga25-370-encoder, at: motor_right }\n  \
                 wheel_left: { part: wheel-65mm, on: motor_left }\n  \
                 wheel_right: { part: wheel-65mm, on: motor_right }\n  \
                 pi: { part: raspberry-pi-4b }\n  \
                 lidar: { part: rplidar-a1, topics: { scan: front/scan } }\nnodes:\n  \
                 main:\n    run: main.py\n",
            ),
            ("main.py", code),
            ("worlds/room.yaml", "size: [8, 6]\n"),
        ]);
        let robot = Robot::load_from_dir(tmp.path()).unwrap();
        let plan = plan(&robot, Some(&python));
        let main = &plan.nodes[0];
        assert_eq!(topics(&main.publishers), [("/cmd_vel", "Twist")]);
        assert_eq!(
            topics(&main.subscribers),
            [("/front/scan", "LaserScan"), ("/odom", "Odometry")]
        );
        assert_eq!(main.params["speed"], 0.3);
        assert_eq!(
            plan.notes,
            [
                "main: `robot.pi.drive`: `pi` (raspberry-pi-4b) cannot do this",
                "main: the robot has no part `lidr` (`robot.lidr`)",
            ]
        );
    }

    #[test]
    fn a_missing_python_is_a_note() {
        let tmp = project(&[
            (
                "robot.yaml",
                "name: rover\nnodes:\n  a:\n    run: nodes/a.py\n",
            ),
            ("nodes/a.py", ""),
        ]);
        let robot = Robot::load_from_dir(tmp.path()).unwrap();
        let plan = plan(&robot, Some(Path::new("no-such-python")));
        assert_eq!(plan.nodes.len(), 1);
        assert!(
            plan.notes[0].starts_with("the code of the nodes could not be read: cannot run"),
            "{:?}",
            plan.notes
        );
    }
}

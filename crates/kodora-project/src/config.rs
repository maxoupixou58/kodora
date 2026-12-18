//! `robot.yaml`: the description of a robot project.
//!
//! ```yaml
//! name: hello
//! simulator:              # optional: a simulated robot
//!   world: worlds/room.yaml
//! parts:                  # optional: the robot made of real parts
//!   base: { part: chassis-2wd-acrylic }   # the first: the others go on it
//!   lidar: { part: rplidar-a1, at: [0.04, 0, 0.05] }
//! network: true           # optional: visible from the local network
//! ros: true               # optional: talk to ROS 2 (see RosConfig)
//! nodes:
//!   talker:
//!     run: nodes/talker.py  # a script of the project
//!     params: { rate_hz: 2 }
//!   listener:
//!     run: nodes/listener.py
//!     topics:             # optional: use other topics than the code says
//!       chatter: robot1/chatter
//!   avoid:
//!     use: avoid          # a ready-made node of Kodora (`kd catalog`)
//! ```

use std::ffi::OsString;
use std::path::{Path, PathBuf};

use indexmap::IndexMap;
use serde::Deserialize;

use crate::Error;

/// Name of the project file.
pub const FILE_NAME: &str = "robot.yaml";

/// A robot project, as described by `robot.yaml`.
#[derive(Debug, Clone, PartialEq)]
pub struct Robot {
    /// Project name.
    pub name: String,
    /// Folder containing `robot.yaml`; node paths are relative to it.
    pub root: PathBuf,
    /// Nodes, in the order of the file.
    pub nodes: Vec<NodeConfig>,
    /// The simulated robot, if `robot.yaml` has a `simulator:` section.
    pub simulator: Option<SimulatorConfig>,
    /// The robot made of parts (`parts:`); without it, the simulator's
    /// robot is a disc.
    pub parts: Option<kodora_parts::Assembly>,
    /// `network: true`: visible from the other computers of the local
    /// network, as with `kd run --network`.
    pub network: bool,
    /// `ros:`: the robot talks to ROS 2 nodes.
    pub ros: Option<RosConfig>,
}

/// Where ROS 2's router (`rmw_zenohd`) listens by default: on this
/// computer (WSL2 and Docker's `-p 7447:7447` make it reachable there too).
pub const ROS_ROUTER: &str = "127.0.0.1:7447";

/// The `ros:` section of `robot.yaml`: the robot's topics are also ROS 2
/// topics, through the router of rmw_zenoh, ROS 2's Zenoh middleware.
///
/// ```yaml
/// ros: true                     # ROS 2 on this computer, domain 0
/// ros:
///   router: 192.168.1.20:7447   # where `ros2 run rmw_zenoh_cpp rmw_zenohd` runs
///   domain: 3                   # ROS_DOMAIN_ID
/// ```
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RosConfig {
    /// Where ROS 2's router listens: `host:port`.
    pub router: String,
    /// ROS 2's `ROS_DOMAIN_ID`: nodes of another domain are not heard.
    pub domain: u32,
}

impl Default for RosConfig {
    fn default() -> Self {
        RosConfig {
            router: ROS_ROUTER.to_owned(),
            domain: 0,
        }
    }
}

/// Reads `ros:`: `true`, `false`, or its settings.
fn ros_section<'de, D: serde::Deserializer<'de>>(
    deserializer: D,
) -> Result<Option<RosConfig>, D::Error> {
    use serde::de::{MapAccess, Visitor, value::MapAccessDeserializer};

    #[derive(Deserialize)]
    #[serde(deny_unknown_fields)]
    struct Settings {
        router: Option<String>,
        #[serde(default)]
        domain: u32,
    }

    struct Section;

    impl<'de> Visitor<'de> for Section {
        type Value = Option<RosConfig>;

        fn expecting(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
            f.write_str("`true`, or `router:` and `domain:` (`ros: { router: 127.0.0.1:7447 }`)")
        }

        fn visit_bool<E>(self, on: bool) -> Result<Self::Value, E> {
            Ok(on.then(RosConfig::default))
        }

        fn visit_map<A: MapAccess<'de>>(self, map: A) -> Result<Self::Value, A::Error> {
            let settings = Settings::deserialize(MapAccessDeserializer::new(map))?;
            let router = match settings.router {
                None => ROS_ROUTER.to_owned(),
                Some(router) => {
                    // `tcp/host:port`, as ROS 2's documents write it, or
                    // `host` alone: the router's port is 7447.
                    let router = router.trim().trim_start_matches("tcp/").to_owned();
                    if router.contains(':') {
                        router
                    } else {
                        format!("{router}:7447")
                    }
                }
            };
            Ok(Some(RosConfig {
                router,
                domain: settings.domain,
            }))
        }
    }

    deserializer.deserialize_any(Section)
}

/// The `simulator:` section of `robot.yaml`.
#[derive(Debug, Clone, PartialEq)]
pub struct SimulatorConfig {
    /// World file path as written in `robot.yaml` (relative to the project).
    pub world_file: String,
    /// The loaded world.
    pub world: kodora_sim::World,
    /// Add noise to the simulated sensors.
    pub noise: bool,
}

/// One node of `robot.yaml`.
#[derive(Debug, Clone, PartialEq)]
pub struct NodeConfig {
    pub name: String,
    /// What the node runs: `run:` or `use:`.
    pub program: Program,
    /// Parameters, as a JSON object.
    pub params: serde_json::Map<String, serde_json::Value>,
    /// Renamed topics (`topics:`): name in the code → name used, as
    /// written in `robot.yaml`.
    pub topics: IndexMap<String, String>,
}

/// What a node runs.
#[derive(Debug, Clone, PartialEq)]
pub enum Program {
    /// `run: nodes/avoid.py`: a Python script of the project.
    Script {
        /// The path as written in `robot.yaml` (relative to the project).
        run: String,
        /// The absolute path of the script.
        path: PathBuf,
    },
    /// `use: avoid`: a ready-made node of Kodora (see [`crate::catalog`]).
    ReadyMade(String),
}

impl Program {
    /// The program as `robot.yaml` names it: `nodes/avoid.py` or
    /// `use: avoid`. Shown in messages and in the node's description.
    pub fn label(&self) -> String {
        match self {
            Program::Script { run, .. } => run.clone(),
            Program::ReadyMade(name) => format!("use: {name}"),
        }
    }

    /// What follows `python -u` to run it: the script, or
    /// `-m kodora.nodes.<name>`.
    pub fn python_args(&self) -> Vec<OsString> {
        match self {
            Program::Script { path, .. } => vec![path.clone().into_os_string()],
            Program::ReadyMade(name) => {
                vec!["-m".into(), crate::catalog::module(name).into()]
            }
        }
    }
}

impl NodeConfig {
    /// Parameters encoded as JSON, as passed to the node in `KODORA_PARAMS`.
    pub fn params_json(&self) -> String {
        serde_json::Value::Object(self.params.clone()).to_string()
    }

    /// Renamed topics encoded as JSON, as passed to the node in
    /// `KODORA_TOPICS`.
    pub fn topics_json(&self) -> String {
        serde_json::to_string(&self.topics).unwrap_or_else(|_| "{}".to_owned())
    }
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawRobot {
    name: String,
    simulator: Option<RawSimulator>,
    #[serde(default)]
    parts: IndexMap<String, kodora_parts::Entry>,
    #[serde(default)]
    network: bool,
    #[serde(default, deserialize_with = "ros_section")]
    ros: Option<RosConfig>,
    #[serde(default)]
    nodes: IndexMap<String, RawNode>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawSimulator {
    world: String,
    #[serde(default = "enabled")]
    noise: bool,
}

fn enabled() -> bool {
    true
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawNode {
    run: Option<String>,
    #[serde(rename = "use")]
    uses: Option<String>,
    #[serde(default)]
    params: serde_json::Map<String, serde_json::Value>,
    #[serde(default)]
    topics: IndexMap<String, String>,
}

const EXAMPLE: &str = "name: my_robot
nodes:
  talker:
    run: nodes/talker.py
    params: { rate_hz: 2 }";

impl Robot {
    /// Finds `robot.yaml` in `dir` and loads it.
    pub fn load_from_dir(dir: &Path) -> Result<Self, Error> {
        // An absolute folder gives readable paths in messages (no `./`).
        let dir = &std::path::absolute(dir).unwrap_or_else(|_| dir.to_path_buf());
        let path = dir.join(FILE_NAME);
        if !path.is_file() {
            return Err(
                Error::new("KD0501", format!("no `{FILE_NAME}` in {}", dir.display())).with_fix(
                    "run this command from your project folder, \
                 or create a project with `kd new <name>`",
                ),
            );
        }
        Self::load(&path)
    }

    /// Loads and checks a `robot.yaml` file.
    pub fn load(path: &Path) -> Result<Self, Error> {
        let path = &std::path::absolute(path).unwrap_or_else(|_| path.to_path_buf());
        let text = std::fs::read_to_string(path).map_err(|err| {
            Error::new("KD0501", format!("cannot read {}: {err}", path.display()))
        })?;
        let root = path
            .parent()
            .map(Path::to_path_buf)
            .unwrap_or_else(|| PathBuf::from("."));
        Self::parse(&text, &root)
    }

    /// Parses the content of a `robot.yaml` whose folder is `root`, and
    /// checks it (node names, scripts exist).
    pub fn parse(text: &str, root: &Path) -> Result<Self, Error> {
        let raw: RawRobot = serde_saphyr::from_str(text).map_err(|err| {
            // Make the parser's message refer to the file by its name.
            let details = err.to_string();
            let details = details.strip_prefix("error: ").unwrap_or(&details);
            let details = details.replace("<input>", FILE_NAME);
            // The parser's advice to programmers means nothing to the user.
            let details = details.replace(", set DuplicateKeyPolicy in Options if acceptable", "");
            Error::new("KD0502", format!("{FILE_NAME} is not valid: {details}")).with_fix(format!(
                "compare with this example:\n\n{}\n",
                indent(EXAMPLE)
            ))
        })?;
        // A simulator alone is fine: the robot can be driven with the keyboard.
        if raw.nodes.is_empty() && raw.simulator.is_none() {
            return Err(
                Error::new("KD0505", format!("{FILE_NAME} has no nodes")).with_fix(format!(
                    "add a `nodes:` section, for example:\n\n{}\n",
                    indent(EXAMPLE)
                )),
            );
        }
        let mut nodes = Vec::with_capacity(raw.nodes.len());
        for (name, node) in raw.nodes {
            kodora_core::names::check_node_name(&name)
                .map_err(|err| Error::new("KD0503", format!("in {FILE_NAME}: {err}")))?;
            for param in node.params.keys() {
                kodora_core::names::check_param_name(param).map_err(|err| {
                    Error::new("KD0507", format!("in {FILE_NAME}, node `{name}`: {err}"))
                })?;
            }
            for (topic, to) in &node.topics {
                for topic_name in [topic, to] {
                    kodora_core::names::normalize_topic(topic_name).map_err(|err| {
                        Error::new("KD0511", format!("in {FILE_NAME}, node `{name}`: {err}"))
                            .with_fix(
                                "under `topics:`, write `name_in_the_code: name_to_use`, \
                                 for example `cmd_vel: robot1/cmd_vel`",
                            )
                    })?;
                }
            }
            let program = program(&name, node.run, node.uses, root)?;
            nodes.push(NodeConfig {
                name,
                program,
                params: node.params,
                topics: node.topics,
            });
        }
        let parts = if raw.parts.is_empty() {
            None
        } else {
            for key in raw.parts.keys() {
                let clash = if nodes.iter().any(|node| &node.name == key) {
                    Some("a node of `nodes:` has the same name")
                } else if key == crate::plan::SIMULATOR {
                    Some("`sim` is the name of the simulator")
                } else {
                    None
                };
                if let Some(why) = clash {
                    return Err(Error::new(
                        "KD0513",
                        format!("in {FILE_NAME}, the part `{key}` cannot have this name: {why}"),
                    )
                    .with_fix("give the part another name: it is also the name of its node"));
                }
            }
            let library = kodora_parts::Library::load(root)?;
            Some(kodora_parts::Assembly::build(&raw.parts, &library)?)
        };
        let simulator = match raw.simulator {
            None => None,
            Some(simulator) => Some(SimulatorConfig {
                world: kodora_sim::World::load(&root.join(&simulator.world))?,
                world_file: simulator.world,
                noise: simulator.noise,
            }),
        };
        Ok(Self {
            name: raw.name,
            root: root.to_path_buf(),
            nodes,
            simulator,
            parts,
            network: raw.network,
            ros: raw.ros,
        })
    }
}

/// What the node `name` runs, from its `run:` and `use:` (exactly one of
/// them), checked.
fn program(
    name: &str,
    run: Option<String>,
    uses: Option<String>,
    root: &Path,
) -> Result<Program, Error> {
    match (run, uses) {
        (Some(_), Some(_)) => Err(Error::new(
            "KD0509",
            format!("node `{name}` has both `run:` and `use:`"),
        )
        .with_fix(
            "keep one of them: `run:` runs a script of your project, \
             `use:` a ready-made node of Kodora",
        )),
        (None, None) => Err(Error::new(
            "KD0509",
            format!("node `{name}` says neither what to run (`run:`) nor what to use (`use:`)"),
        )
        .with_fix(format!(
            "add `run: nodes/{name}.py` to run a script of your project, \
             or `use:` and the name of a ready-made node (`kd catalog` lists them)"
        ))),
        (None, Some(uses)) => match crate::catalog::card(&uses) {
            Some(_) => Ok(Program::ReadyMade(uses)),
            None => Err(crate::catalog::unknown(name, &uses)),
        },
        (Some(run), None) => {
            if !run.ends_with(".py") {
                return Err(Error::new(
                    "KD0506",
                    format!("node `{name}`: `run: {run}` is not a Python file"),
                )
                .with_fix("for now, nodes are Python scripts (`.py`)"));
            }
            let path = root.join(&run);
            if !path.is_file() {
                return Err(
                    Error::new("KD0504", format!("node `{name}`: file `{run}` not found"))
                        .with_fix(format!(
                            "check the `run:` path in {FILE_NAME}; it is relative to the folder \
                     that contains {FILE_NAME}"
                        )),
                );
            }
            Ok(Program::Script { run, path })
        }
    }
}

fn indent(text: &str) -> String {
    text.lines()
        .map(|line| format!("    {line}"))
        .collect::<Vec<_>>()
        .join("\n")
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A project folder with the given files (all empty).
    fn project(files: &[&str]) -> tempfile::TempDir {
        let dir = tempfile::tempdir().unwrap();
        for file in files {
            let path = dir.path().join(file);
            std::fs::create_dir_all(path.parent().unwrap()).unwrap();
            std::fs::write(path, "").unwrap();
        }
        dir
    }

    fn parse_error(yaml: &str, files: &[&str]) -> String {
        let dir = project(files);
        Robot::parse(yaml, dir.path()).unwrap_err().to_string()
    }

    #[test]
    fn parses_nodes_in_file_order_with_params() {
        let dir = project(&["nodes/talker.py", "nodes/listener.py"]);
        let robot = Robot::parse(
            "name: hello
nodes:
  talker:
    run: nodes/talker.py
    params: { rate_hz: 2, label: fast, gains: [1.0, 0.5] }
  listener:
    run: nodes/listener.py
",
            dir.path(),
        )
        .unwrap();
        assert_eq!(robot.name, "hello");
        let names: Vec<&str> = robot.nodes.iter().map(|n| n.name.as_str()).collect();
        assert_eq!(names, ["talker", "listener"]);
        assert_eq!(
            robot.nodes[0].params_json(),
            r#"{"gains":[1.0,0.5],"label":"fast","rate_hz":2}"#
        );
        assert_eq!(robot.nodes[1].params_json(), "{}");
        assert_eq!(
            robot.nodes[0].program,
            Program::Script {
                run: "nodes/talker.py".to_owned(),
                path: dir.path().join("nodes/talker.py")
            }
        );
        assert_eq!(robot.nodes[0].program.label(), "nodes/talker.py");
        assert!(!robot.network, "only visible from this computer by default");
    }

    #[test]
    fn topics_can_be_renamed() {
        let dir = project(&["nodes/avoid.py"]);
        let robot = Robot::parse(
            "name: rover\nnodes:\n  avoid:\n    run: nodes/avoid.py\n    \
             topics: { cmd_vel: cmd_vel/raw, /scan: front/scan }\n",
            dir.path(),
        )
        .unwrap();
        assert_eq!(
            robot.nodes[0].topics_json(),
            r#"{"cmd_vel":"cmd_vel/raw","/scan":"front/scan"}"#
        );
        let err = Robot::parse(
            "name: rover\nnodes:\n  avoid:\n    run: nodes/avoid.py\n    \
             topics: { cmd_vel: cmd vel }\n",
            dir.path(),
        )
        .unwrap_err();
        assert_eq!(err.code, "KD0511");
        assert!(err.to_string().contains("`cmd vel`"), "{err}");
    }

    #[test]
    fn ready_made_nodes_are_used_by_name() {
        let robot = Robot::parse(
            "name: rover\nnodes:\n  brain:\n    use: avoid\n    params: { speed: 0.2 }\n",
            project(&[]).path(),
        )
        .unwrap();
        let program = &robot.nodes[0].program;
        assert_eq!(*program, Program::ReadyMade("avoid".to_owned()));
        assert_eq!(program.label(), "use: avoid");
        assert_eq!(program.python_args(), ["-m", "kodora.nodes.avoid"]);
        assert_eq!(robot.nodes[0].params_json(), r#"{"speed":0.2}"#);
    }

    #[test]
    fn unknown_ready_made_node() {
        insta::assert_snapshot!(parse_error(
            "name: rover\nnodes:\n  brain:\n    use: avoyd\n",
            &[]
        ));
    }

    #[test]
    fn run_and_use_together() {
        insta::assert_snapshot!(parse_error(
            "name: rover\nnodes:\n  brain:\n    run: nodes/brain.py\n    use: avoid\n",
            &["nodes/brain.py"]
        ));
    }

    #[test]
    fn network_makes_the_robot_visible() {
        let dir = project(&["nodes/talker.py"]);
        let robot = Robot::parse(
            "name: rover\nnetwork: true\nnodes:\n  talker:\n    run: nodes/talker.py\n",
            dir.path(),
        )
        .unwrap();
        assert!(robot.network);
    }

    #[test]
    fn ros_is_on_with_true_or_its_settings() {
        let dir = project(&["nodes/talker.py"]);
        let parse = |ros: &str| {
            Robot::parse(
                &format!("name: rover\n{ros}nodes:\n  talker:\n    run: nodes/talker.py\n"),
                dir.path(),
            )
        };
        assert_eq!(parse("").unwrap().ros, None);
        assert_eq!(parse("ros: false\n").unwrap().ros, None);
        assert_eq!(
            parse("ros: true\n").unwrap().ros,
            Some(RosConfig::default())
        );
        assert_eq!(
            parse("ros:\n  router: tcp/192.168.1.20:7447\n  domain: 3\n")
                .unwrap()
                .ros,
            Some(RosConfig {
                router: "192.168.1.20:7447".into(),
                domain: 3
            })
        );
        assert_eq!(
            parse("ros: { router: wsl }\n").unwrap().ros.unwrap().router,
            "wsl:7447"
        );
        let err = parse("ros: { domian: 3 }\n").unwrap_err().to_string();
        assert!(err.contains("domian"), "{err}");
        let err = parse("ros: yes please\n").unwrap_err().to_string();
        assert!(err.contains("router:"), "{err}");
    }

    #[test]
    fn missing_file() {
        let dir = project(&[]);
        let err = Robot::load_from_dir(dir.path()).unwrap_err();
        assert_eq!(err.code, "KD0501");
        assert!(err.to_string().contains("kd new"));
    }

    #[test]
    fn unknown_key() {
        insta::assert_snapshot!(parse_error(
            "name: hello\nnodes:\n  talker:\n    run: nodes/talker.py\n    param: {}\n",
            &["nodes/talker.py"]
        ));
    }

    #[test]
    fn missing_run() {
        insta::assert_snapshot!(parse_error(
            "name: hello\nnodes:\n  talker:\n    params: {}\n",
            &[]
        ));
    }

    #[test]
    fn duplicate_key() {
        let err = parse_error(
            "name: hello\nnodes:\n  a:\n    run: nodes/a.py\n    params: {}\n    params: {}\n",
            &["nodes/a.py"],
        );
        assert!(err.contains("duplicate mapping key: params"), "{err}");
        assert!(!err.contains("DuplicateKeyPolicy"), "{err}");
    }

    #[test]
    fn bad_indentation() {
        insta::assert_snapshot!(parse_error(
            "name: hello\nnodes:\n  talker:\n  run: nodes/talker.py\n",
            &["nodes/talker.py"]
        ));
    }

    #[test]
    fn no_nodes() {
        insta::assert_snapshot!(parse_error("name: hello\n", &[]));
    }

    #[test]
    fn invalid_node_name() {
        insta::assert_snapshot!(parse_error(
            "name: hello\nnodes:\n  my-node:\n    run: nodes/a.py\n",
            &["nodes/a.py"]
        ));
    }

    #[test]
    fn invalid_param_name() {
        insta::assert_snapshot!(parse_error(
            "name: hello\nnodes:\n  a:\n    run: nodes/a.py\n    params: { max-speed: 1 }\n",
            &["nodes/a.py"]
        ));
    }

    #[test]
    fn script_not_found() {
        insta::assert_snapshot!(parse_error(
            "name: hello\nnodes:\n  talker:\n    run: nodes/talkr.py\n",
            &["nodes/talker.py"]
        ));
    }

    #[test]
    fn not_python() {
        insta::assert_snapshot!(parse_error(
            "name: hello\nnodes:\n  talker:\n    run: nodes/talker.sh\n",
            &["nodes/talker.sh"]
        ));
    }
    #[test]
    fn simulator_section() {
        let dir = project(&["nodes/avoid.py"]);
        std::fs::create_dir_all(dir.path().join("worlds")).unwrap();
        std::fs::write(dir.path().join("worlds/room.yaml"), "size: [8, 6]\n").unwrap();
        let robot = Robot::parse(
            "name: rover\nsimulator:\n  world: worlds/room.yaml\n  noise: false\n\
             nodes:\n  avoid:\n    run: nodes/avoid.py\n",
            dir.path(),
        )
        .unwrap();
        let simulator = robot.simulator.unwrap();
        assert_eq!(simulator.world_file, "worlds/room.yaml");
        assert_eq!(simulator.world.width, 8.0);
        assert!(!simulator.noise);

        // A simulator alone is a valid project (drive with the keyboard).
        let robot = Robot::parse(
            "name: rover\nsimulator: { world: worlds/room.yaml }\n",
            dir.path(),
        )
        .unwrap();
        assert!(robot.nodes.is_empty());
        assert!(robot.simulator.unwrap().noise);
    }

    #[test]
    fn a_robot_made_of_parts() {
        let dir = project(&["nodes/main.py"]);
        let yaml = "name: rover\nparts:\n  base: { part: chassis-2wd-acrylic }\n  \
                    motor_left: { part: tt-motor-1-48, at: motor_left }\n  \
                    motor_right: { part: tt-motor-1-48, at: motor_right }\n  \
                    wheel_left: { part: wheel-65mm, on: motor_left }\n  \
                    wheel_right: { part: wheel-65mm, on: motor_right }\n  \
                    lidar: { part: ld19, at: [0.03, 0, 0.002] }\nnodes:\n  main:\n    run: nodes/main.py\n";
        let robot = Robot::parse(yaml, dir.path()).unwrap();
        let parts = robot.parts.unwrap();
        let names: Vec<&str> = parts.nodes.iter().map(|node| node.name.as_str()).collect();
        assert_eq!(names, ["base", "lidar"]);

        // A part and a node cannot have the same name: both are nodes.
        let err = Robot::parse(&yaml.replace("  main:\n", "  lidar:\n"), dir.path()).unwrap_err();
        assert_eq!(err.code, "KD0513");
        assert!(err.to_string().contains("the part `lidar`"), "{err}");
        let err = Robot::parse(&yaml.replace("  lidar:", "  sim:"), dir.path()).unwrap_err();
        assert_eq!(err.code, "KD0513");

        // A mistake in a part: the code of the parts library.
        let err = Robot::parse(&yaml.replace("ld19", "ld91"), dir.path()).unwrap_err();
        assert_eq!(err.code, "KD1203");
        assert!(err.to_string().contains("`parts: lidar`"), "{err}");
    }

    #[test]
    fn world_not_found() {
        let err = Robot::parse(
            "name: rover\nsimulator: { world: worlds/nope.yaml }\n",
            project(&[]).path(),
        )
        .unwrap_err();
        assert_eq!(err.code, "KD0801");
        assert!(err.to_string().contains("nope.yaml"), "{err}");
        assert!(err.to_string().contains("simulator:"), "{err}");
    }
}

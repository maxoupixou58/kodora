//! `kd new`: create a project from a built-in template.

use std::path::{Path, PathBuf};

use crate::Error;

/// A project template, chosen with `kd new <name> --template <template>`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Template {
    /// Two nodes that exchange messages.
    #[default]
    Hello,
    /// A car made of real parts with a lidar, and `main.py` that avoids
    /// obstacles.
    MobileRobot,
    /// A world and no robot yet: the robot is built in the Build tab.
    Empty,
    /// An arm of three servos, and `main.py` that moves it.
    RobotArm,
}

impl Template {
    /// Every template, in the order the app shows them.
    pub const ALL: [Self; 4] = [Self::MobileRobot, Self::RobotArm, Self::Hello, Self::Empty];

    /// Its name, as shown in the app.
    pub fn title(self) -> &'static str {
        match self {
            Self::Hello => "Hello",
            Self::MobileRobot => "Mobile robot",
            Self::Empty => "Empty",
            Self::RobotArm => "Robot arm",
        }
    }

    /// What it contains, in a sentence.
    pub fn description(self) -> &'static str {
        match self {
            Self::Hello => "Two nodes that exchange messages: the basics of Kodora.",
            Self::MobileRobot => {
                "A car made of real parts, with a lidar, and code that avoids obstacles."
            }
            Self::Empty => "A world and no robot yet: build yours, part by part, in the Build tab.",
            Self::RobotArm => "An arm of three servos made of real parts, and code that moves it.",
        }
    }
}

/// The content of a template file, embedded in the binary.
enum Content {
    /// Text, where `{{name}}` and `{{kodora_version}}` are replaced.
    Text(&'static str),
    /// Bytes copied as they are (images).
    Binary(&'static [u8]),
}

use Content::{Binary, Text};

/// Files of every template: (path, content).
const COMMON: &[(&str, Content)] = &[
    (
        "pyproject.toml",
        Text(include_str!("../templates/common/pyproject.toml")),
    ),
    (
        ".gitignore",
        Text(include_str!("../templates/common/gitignore")),
    ),
];

const HELLO: &[(&str, Content)] = &[
    (
        "robot.yaml",
        Text(include_str!("../templates/hello/robot.yaml")),
    ),
    (
        "README.md",
        Text(include_str!("../templates/hello/README.md")),
    ),
    (
        "nodes/messages.py",
        Text(include_str!("../templates/hello/nodes/messages.py")),
    ),
    (
        "nodes/talker.py",
        Text(include_str!("../templates/hello/nodes/talker.py")),
    ),
    (
        "nodes/listener.py",
        Text(include_str!("../templates/hello/nodes/listener.py")),
    ),
];

const MOBILE_ROBOT: &[(&str, Content)] = &[
    (
        "robot.yaml",
        Text(include_str!("../templates/mobile-robot/robot.yaml")),
    ),
    (
        "README.md",
        Text(include_str!("../templates/mobile-robot/README.md")),
    ),
    (
        "main.py",
        Text(include_str!("../templates/mobile-robot/main.py")),
    ),
    (
        "worlds/room.yaml",
        Text(include_str!("../templates/mobile-robot/worlds/room.yaml")),
    ),
    (
        "worlds/maze.yaml",
        Text(include_str!("../templates/mobile-robot/worlds/maze.yaml")),
    ),
    (
        "worlds/maze.png",
        Binary(include_bytes!("../templates/mobile-robot/worlds/maze.png")),
    ),
];

const EMPTY: &[(&str, Content)] = &[
    (
        "robot.yaml",
        Text(include_str!("../templates/empty/robot.yaml")),
    ),
    (
        "README.md",
        Text(include_str!("../templates/empty/README.md")),
    ),
    (
        "worlds/room.yaml",
        Text(include_str!("../templates/mobile-robot/worlds/room.yaml")),
    ),
];

const ROBOT_ARM: &[(&str, Content)] = &[
    (
        "robot.yaml",
        Text(include_str!("../templates/robot-arm/robot.yaml")),
    ),
    (
        "README.md",
        Text(include_str!("../templates/robot-arm/README.md")),
    ),
    (
        "main.py",
        Text(include_str!("../templates/robot-arm/main.py")),
    ),
    (
        "worlds/table.yaml",
        Text(include_str!("../templates/robot-arm/worlds/table.yaml")),
    ),
];

impl Template {
    fn files(self) -> impl Iterator<Item = &'static (&'static str, Content)> {
        let own = match self {
            Template::Hello => HELLO,
            Template::MobileRobot => MOBILE_ROBOT,
            Template::Empty => EMPTY,
            Template::RobotArm => ROBOT_ARM,
        };
        COMMON.iter().chain(own)
    }
}

/// Environment variable naming a local copy of the `kodora` package (a
/// wheel or a source folder) for new projects to use instead of PyPI. The
/// Python package sets it to what it was installed from, when that is not
/// PyPI, so that new projects use the same Kodora as the app.
pub const SOURCE_ENV: &str = "KODORA_SOURCE";

/// The local copy of `kodora` named by [`SOURCE_ENV`], if any.
pub fn kodora_source_from_env() -> Option<PathBuf> {
    std::env::var_os(SOURCE_ENV)
        .filter(|value| !value.is_empty())
        .map(PathBuf::from)
}

/// Creates a project in `dir`; its name is the last component of `dir`.
///
/// `kodora_source`, when set, makes the project use that local copy of the
/// `kodora` package (a wheel or a source folder) instead of the one from
/// PyPI (see [`SOURCE_ENV`]).
pub fn create(
    dir: &Path,
    template: Template,
    kodora_source: Option<&Path>,
) -> Result<String, Error> {
    let name = project_name(dir)?;
    if dir.exists() && !is_empty_dir(dir) {
        return Err(Error::new(
            "KD0602",
            format!("folder `{}` already exists and is not empty", dir.display()),
        )
        .with_fix("choose another name, or delete or empty that folder"));
    }
    for (path, content) in template.files() {
        let bytes = match content {
            Binary(bytes) => bytes.to_vec(),
            Text(text) => {
                let mut text = text
                    .replace("{{name}}", &name)
                    .replace("{{kodora_version}}", kodora_core::VERSION);
                if *path == "pyproject.toml"
                    && let Some(source) = kodora_source
                {
                    text.push_str(&local_source(source)?);
                }
                text.into_bytes()
            }
        };
        write(&dir.join(path), &bytes)?;
    }
    Ok(name)
}

fn project_name(dir: &Path) -> Result<String, Error> {
    let name = dir
        .file_name()
        .and_then(|name| name.to_str())
        .unwrap_or_default()
        .to_owned();
    let mut chars = name.chars();
    let valid = matches!(chars.next(), Some(c) if c.is_ascii_alphabetic())
        && chars.all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-');
    if valid {
        Ok(name)
    } else {
        Err(Error::new(
            "KD0601",
            format!("`{}` is not a valid project name", dir.display()),
        )
        .with_fix(
            "use letters, digits, `_` and `-`, starting with a letter \
             (for example `kd new my_robot`)",
        ))
    }
}

fn is_empty_dir(dir: &Path) -> bool {
    std::fs::read_dir(dir)
        .map(|mut entries| entries.next().is_none())
        .unwrap_or(false)
}

/// `[tool.uv.sources]` section pointing to a local copy of `kodora`.
fn local_source(source: &Path) -> Result<String, Error> {
    let source: PathBuf = std::path::absolute(source).map_err(|err| {
        Error::new(
            "KD0603",
            format!("invalid path `{}`: {err}", source.display()),
        )
    })?;
    if !source.exists() {
        return Err(Error::new(
            "KD0603",
            format!("`{}` does not exist", source.display()),
        ));
    }
    // A TOML literal string ('...') keeps Windows backslashes as they are.
    Ok(format!(
        "\n[tool.uv.sources]\n# Development: use a local copy of Kodora instead of PyPI.\n\
         kodora = {{ path = '{}' }}\n",
        source.display()
    ))
}

fn write(path: &Path, content: &[u8]) -> Result<(), Error> {
    let fail = |err: std::io::Error| {
        Error::new(
            "KD0604",
            format!("cannot write `{}`: {err}", path.display()),
        )
    };
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).map_err(fail)?;
    }
    std::fs::write(path, content).map_err(fail)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::Robot;
    use kodora_core::msgs::{LaserScan, Twist};
    use kodora_sim::{SimConfig, Simulation, World};

    #[test]
    fn creates_a_valid_project() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path().join("my_robot");
        assert_eq!(create(&dir, Template::Hello, None).unwrap(), "my_robot");

        let robot = Robot::load_from_dir(&dir).unwrap();
        assert_eq!(robot.name, "my_robot");
        let names: Vec<&str> = robot.nodes.iter().map(|n| n.name.as_str()).collect();
        assert_eq!(names, ["talker", "listener"]);

        let pyproject = std::fs::read_to_string(dir.join("pyproject.toml")).unwrap();
        assert!(pyproject.contains(&format!("kodora=={}", kodora_core::VERSION)));
        assert!(!pyproject.contains("tool.uv.sources"));
        assert!(dir.join(".gitignore").is_file());
    }

    #[test]
    fn creates_a_mobile_robot_project() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path().join("rover");
        create(&dir, Template::MobileRobot, None).unwrap();

        let robot = Robot::load_from_dir(&dir).unwrap();
        let names: Vec<&str> = robot.nodes.iter().map(|n| n.name.as_str()).collect();
        assert_eq!(names, ["main"]);
        // A car made of parts: it drives, sees with its lidar, and knows
        // where it is from its encoders.
        let parts = robot.parts.unwrap();
        let drive = parts.drive.as_ref().unwrap();
        assert_eq!(drive.key, "base");
        assert!(drive.encoder_step.is_some());
        assert_eq!(parts.lidars[0].key, "lidar");
        assert!(parts.notes.is_empty(), "{:?}", parts.notes);
        // Wired as a real one would be: no warning.
        let warnings = parts.checks();
        assert!(warnings.is_empty(), "{warnings:#?}");
        let simulator = robot.simulator.unwrap();
        assert_eq!(simulator.world_file, "worlds/room.yaml");
        assert!(simulator.noise);
        // The other world, drawn as an image, loads too.
        let maze = World::load(&dir.join("worlds/maze.yaml")).unwrap();
        assert!(maze.grid.is_some());
        assert_eq!((maze.width, maze.height), (8.0, 6.0));
    }

    #[test]
    fn creates_an_empty_project() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path().join("blank");
        create(&dir, Template::Empty, None).unwrap();

        let robot = Robot::load_from_dir(&dir).unwrap();
        assert!(robot.nodes.is_empty());
        assert_eq!(robot.simulator.unwrap().world_file, "worlds/room.yaml");
    }

    #[test]
    fn creates_a_robot_arm_project() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path().join("arm");
        create(&dir, Template::RobotArm, None).unwrap();

        let robot = Robot::load_from_dir(&dir).unwrap();
        let names: Vec<&str> = robot.nodes.iter().map(|n| n.name.as_str()).collect();
        assert_eq!(names, ["main"]);
        // Three servos, one on the other: the arm stays where it is and
        // its joints turn.
        let parts = robot.parts.unwrap();
        assert!(parts.drive.is_none());
        let servos: Vec<&str> = parts
            .servos
            .servos
            .iter()
            .map(|servo| servo.name.as_str())
            .collect();
        assert_eq!(servos, ["shoulder", "elbow", "wrist"]);
        assert!(parts.notes.is_empty(), "{:?}", parts.notes);
        // Strong enough servos, powered as real ones would be.
        let warnings = parts.checks();
        assert!(warnings.is_empty(), "{warnings:#?}");
        assert_eq!(robot.simulator.unwrap().world_file, "worlds/table.yaml");
        // The hand turns with the three of them.
        let look = parts.look();
        assert!(look.moved_by.iter().any(|chain| chain.len() == 3));
    }

    #[test]
    fn robot_yaml_and_readme_are_plain_ascii() {
        // Students' scripts open robot.yaml without saying its encoding:
        // on Windows, Python then uses the local one (often cp1252), which
        // fails on characters such as ▶.
        for template in Template::ALL {
            for (path, content) in template.files() {
                if let Text(text) = content
                    && (path.ends_with(".yaml") && !path.contains('/') || *path == "README.md")
                {
                    assert!(text.is_ascii(), "{path} of {template:?} is not ASCII");
                }
            }
        }
    }

    #[test]
    fn every_template_is_described() {
        for template in Template::ALL {
            assert!(!template.title().is_empty());
            assert!(template.description().ends_with('.'));
        }
    }

    /// What `main.py` of the mobile-robot template does.
    fn avoid(scan: &LaserScan) -> Twist {
        let half = 30f64.to_radians();
        let front = (0..scan.ranges.len())
            .filter(|&i| (-half..=half).contains(&scan.angle(i)))
            .map(|i| scan.ranges[i])
            .fold(f64::INFINITY, f64::min);
        if front < 0.5 {
            Twist::drive(0.0, 1.0)
        } else {
            Twist::drive(0.3, 0.0)
        }
    }

    /// The example node drives around the example worlds without ever
    /// hitting anything, whatever the noise: a first robot that crashes into
    /// a wall would be a bad start.
    #[test]
    fn example_node_never_bumps_in_example_worlds() {
        const DT: f64 = 0.02;
        const SECONDS: f64 = 120.0;
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path().join("rover");
        create(&dir, Template::MobileRobot, None).unwrap();
        let parts = Robot::load_from_dir(&dir).unwrap().parts.unwrap();
        for world_file in ["worlds/room.yaml", "worlds/maze.yaml"] {
            for seed in 0..4 {
                let world = World::load(&dir.join(world_file)).unwrap();
                let config = SimConfig {
                    seed: Some(seed),
                    ..parts.sim_config(true)
                };
                let mut sim = Simulation::new(world, config).unwrap();
                let start = sim.pose();
                let mut farthest: f64 = 0.0;
                // The node looks at the latest scan 10 times per second;
                // the command comes back 40 ms later (slower than the real
                // node).
                let mut pending: Option<(usize, Twist)> = None;
                for step in 0..(SECONDS / DT) as usize {
                    if step % 5 == 0 {
                        pending = Some((step + 2, avoid(&sim.scan(0).unwrap())));
                    }
                    if let Some((at, command)) = &pending
                        && *at == step
                    {
                        sim.set_command(*command);
                    }
                    sim.step(DT);
                    let pose = sim.pose();
                    let moved = (pose.position.x - start.position.x)
                        .hypot(pose.position.y - start.position.y);
                    farthest = farthest.max(moved);
                }
                assert_eq!(sim.collisions(), 0, "{world_file}, seed {seed}");
                assert!(farthest > 3.0, "{world_file}, seed {seed}: {farthest:.1} m");
            }
        }
    }

    #[test]
    fn local_source_is_written_as_a_literal_string() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path().join("dev_robot");
        create(&dir, Template::Hello, Some(tmp.path())).unwrap();
        let pyproject = std::fs::read_to_string(dir.join("pyproject.toml")).unwrap();
        assert!(pyproject.contains(&format!("kodora = {{ path = '{}' }}", tmp.path().display())));
    }

    #[test]
    fn refuses_a_non_empty_folder() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path().join("robot");
        std::fs::create_dir(&dir).unwrap();
        std::fs::write(dir.join("keep.txt"), "important").unwrap();
        let err = create(&dir, Template::Hello, None).unwrap_err();
        assert_eq!(err.code, "KD0602");
        assert_eq!(
            std::fs::read_to_string(dir.join("keep.txt")).unwrap(),
            "important"
        );
    }

    #[test]
    fn accepts_an_existing_empty_folder() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path().join("empty");
        std::fs::create_dir(&dir).unwrap();
        create(&dir, Template::Hello, None).unwrap();
        assert!(dir.join("robot.yaml").is_file());
    }

    #[test]
    fn rejects_invalid_names() {
        let tmp = tempfile::tempdir().unwrap();
        for name in ["2robot", "my robot", "robot!", "_x"] {
            let err = create(&tmp.path().join(name), Template::Hello, None).unwrap_err();
            assert_eq!(err.code, "KD0601", "{name}");
        }
    }
}

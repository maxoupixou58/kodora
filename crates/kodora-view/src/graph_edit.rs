//! Changing the graph of a project from the Graph tab.
//!
//! [`ProjectGraph`] reads `robot.yaml` again whenever the project's files
//! change, and computes its graph in the background
//! ([`kodora_project::plan`]): the Graph tab shows it while the robot does
//! not run, or when `robot.yaml` changed since the robot started. Every
//! change the user makes (a node added or removed, a wire, a parameter) is
//! written to `robot.yaml` ([`kodora_project::edit`]): it applies when the
//! robot starts or restarts.
//!
//! A wire renames a topic of a node (`topics:` in robot.yaml): dragged from
//! a node to a topic, the node publishes on that topic; from a topic to a
//! node, the node listens to it. [`wire`] finds the topic of the node that
//! fits (same message type).

use std::path::{Path, PathBuf};
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::thread;
use std::time::{Duration, Instant};

use eframe::egui;
use kodora_core::graph::NodeInfo;
use kodora_core::names::{check_node_name, normalize_topic};
use kodora_project::config::{FILE_NAME, NodeConfig, Robot};
use kodora_project::edit::{self, Change, Source};
use kodora_project::plan::{self, Plan};

use crate::layout::Item;
use crate::project::{Snapshot, snapshot};

/// The project's files are looked at this often.
const CHECK_EVERY: Duration = Duration::from_secs(1);

/// A message type the code computes (see [`kodora_project::plan`]).
const UNKNOWN: &str = "?";

/// `robot.yaml` and the graph it describes, as last read.
pub struct Planned {
    /// The text of robot.yaml.
    pub yaml: String,
    /// robot.yaml, or why it cannot be read.
    pub robot: Result<Robot, kodora_project::Error>,
    /// The graph of the last robot.yaml that could be read.
    pub plan: Plan,
}

/// The graph of a project, kept up to date, and the changes made to it.
#[derive(Default)]
pub struct ProjectGraph {
    root: Option<PathBuf>,
    /// Reads the code of the nodes.
    python: Option<PathBuf>,
    planned: Option<Planned>,
    /// The files when they were last read.
    seen: Option<Snapshot>,
    checked_at: Option<Instant>,
    job: Option<Receiver<Planned>>,
    /// robot.yaml as the running robot read it.
    running_yaml: Option<String>,
    /// What the last change did, or why it failed.
    pub message: Option<Result<String, String>>,
}

impl ProjectGraph {
    /// Follows the project in `root` (`None`: a robot of the network, which
    /// cannot be changed). `python` reads the code of its nodes.
    pub fn set_project(&mut self, root: Option<PathBuf>, python: Option<PathBuf>) {
        *self = Self {
            root,
            python,
            ..Self::default()
        };
    }

    /// The project folder, if the graph can be changed.
    pub fn root(&self) -> Option<&Path> {
        self.root.as_deref()
    }

    /// robot.yaml and its graph, once read.
    pub fn planned(&self) -> Option<&Planned> {
        self.planned.as_ref()
    }

    /// robot.yaml, if it can be read.
    pub fn robot(&self) -> Option<&Robot> {
        self.planned.as_ref()?.robot.as_ref().ok()
    }

    /// The node `name` of robot.yaml.
    pub fn config(&self, name: &str) -> Option<&NodeConfig> {
        self.robot()?.nodes.iter().find(|node| node.name == name)
    }

    /// The planned description of the node `name`: its parameters as
    /// robot.yaml and the code give them.
    pub fn planned_node(&self, name: &str) -> Option<&NodeInfo> {
        let planned = self.planned.as_ref()?;
        planned.plan.nodes.iter().find(|node| node.name == name)
    }

    /// Remembers robot.yaml as the robot reads it now: it starts or
    /// restarts.
    pub fn robot_started(&mut self) {
        self.running_yaml = self
            .root
            .as_ref()
            .and_then(|root| std::fs::read_to_string(root.join(FILE_NAME)).ok());
    }

    /// Whether robot.yaml changed since the robot started: the graph then
    /// shows robot.yaml, not what runs. A robot.yaml with an error does
    /// not count: the graph shows what runs, and the error.
    pub fn changed_since_start(&self) -> bool {
        match (&self.planned, &self.running_yaml) {
            (Some(planned), Some(running)) => planned.robot.is_ok() && planned.yaml != *running,
            _ => false,
        }
    }

    /// Reads robot.yaml and the code again if they changed; call it once
    /// per frame.
    pub fn refresh(&mut self, ctx: &egui::Context) {
        let Some(root) = self.root.clone() else {
            return;
        };
        if let Some(job) = &self.job {
            match job.try_recv() {
                Ok(mut planned) => {
                    // A robot.yaml with an error: the last graph stays.
                    if planned.robot.is_err()
                        && let Some(before) = self.planned.take()
                    {
                        planned.plan = before.plan;
                    }
                    self.planned = Some(planned);
                    self.job = None;
                }
                Err(TryRecvError::Empty) => return,
                Err(TryRecvError::Disconnected) => self.job = None,
            }
        }
        if self
            .checked_at
            .is_some_and(|checked| checked.elapsed() < CHECK_EVERY)
        {
            return;
        }
        self.checked_at = Some(Instant::now());
        let files = snapshot(&root);
        if self.seen.as_ref() == Some(&files) {
            return;
        }
        self.seen = Some(files);
        let (sender, receiver) = mpsc::channel();
        let python = self.python.clone();
        let ctx = ctx.clone();
        let started = thread::Builder::new()
            .name("kodora-view-plan".to_owned())
            .spawn(move || {
                // The window may have closed meanwhile.
                let _ = sender.send(read(&root, python.as_deref()));
                ctx.request_repaint();
            });
        if started.is_ok() {
            self.job = Some(receiver);
        }
    }

    /// Reads robot.yaml again at the next frame.
    fn reread(&mut self) {
        self.seen = None;
        self.checked_at = None;
    }

    /// Makes `change` to robot.yaml; `done` says what it did.
    pub fn apply(&mut self, change: &Change, done: String) {
        let Some(root) = &self.root else {
            return;
        };
        self.message = Some(
            edit::apply_to_file(&root.join(FILE_NAME), change)
                .map(|()| done)
                .map_err(|err| err.to_string()),
        );
        self.reread();
    }

    /// Adds the ready-made node `card` to robot.yaml.
    pub fn add_ready_made(&mut self, card: &str) {
        let Some(robot) = self.robot() else {
            return;
        };
        let name = unique_name(robot, card);
        let change = Change::AddNode {
            name: name.clone(),
            source: Source::Use(card.to_owned()),
            params: serde_json::Map::new(),
        };
        self.apply(&change, format!("added the node `{name}` (use: {card})"));
    }

    /// Creates `nodes/<name>.py` and adds it to robot.yaml. Returns the
    /// file, to open it.
    pub fn add_python_node(&mut self, name: &str) -> Option<PathBuf> {
        let (Some(root), Some(robot)) = (self.root.clone(), self.robot()) else {
            return None;
        };
        let simulated = robot.simulator.is_some();
        match new_python_node(&root, robot, name, simulated) {
            Ok(file) => {
                let change = Change::AddNode {
                    name: name.to_owned(),
                    source: Source::Run(file.clone()),
                    params: serde_json::Map::new(),
                };
                self.apply(
                    &change,
                    format!("created {file} and added the node `{name}`"),
                );
                matches!(self.message, Some(Ok(_))).then(|| root.join(file))
            }
            Err(err) => {
                self.message = Some(Err(err));
                None
            }
        }
    }

    /// Copies the ready-made node that `node` uses into the project, and
    /// makes `node` run the copy. Returns the file, to open it.
    pub fn copy_into_project(&mut self, node: &str, card: &str) -> Option<PathBuf> {
        let root = self.root.clone()?;
        let copied = kodora_project::catalog::copy_into_project(&root, card, &[node.to_owned()]);
        self.reread();
        match copied {
            Ok(file) => {
                self.message = Some(Ok(format!(
                    "copied `{card}` to {file}: `{node}` now runs it, change it as you like"
                )));
                Some(root.join(file))
            }
            Err(err) => {
                self.message = Some(Err(err.to_string()));
                None
            }
        }
    }
}

/// Reads robot.yaml in `root` and computes its graph.
fn read(root: &Path, python: Option<&Path>) -> Planned {
    let root = std::path::absolute(root).unwrap_or_else(|_| root.to_path_buf());
    let path = root.join(FILE_NAME);
    let yaml = std::fs::read_to_string(&path).unwrap_or_default();
    let robot = if path.is_file() {
        Robot::parse(&yaml, &root)
    } else {
        Robot::load_from_dir(&root)
    };
    let plan = match &robot {
        Ok(robot) => plan::plan(robot, python),
        Err(_) => Plan::default(),
    };
    Planned { yaml, robot, plan }
}

/// What a wire drawn in the graph does.
#[derive(Debug, Clone, PartialEq)]
pub enum Wire {
    /// This change, and what it does.
    Change(Change, String),
    /// Several topics of the node fit: the user chooses one.
    Choose(Vec<(Change, String)>),
    /// It cannot be done, and why.
    Refused(String),
}

/// What a wire from `from` to `to` changes in robot.yaml. `nodes` are the
/// nodes shown in the graph.
pub fn wire(robot: &Robot, nodes: &[NodeInfo], from: &Item, to: &Item) -> Wire {
    let (node, topic, publishes) = match (from, to) {
        (Item::Node(node), Item::Topic(topic)) => (node, topic, true),
        (Item::Topic(topic), Item::Node(node)) => (node, topic, false),
        _ => {
            return Wire::Refused(
                "draw a wire from a node to a topic (it publishes there), \
                 or from a topic to a node (it listens to it)"
                    .to_owned(),
            );
        }
    };
    let Some(config) = robot.nodes.iter().find(|config| &config.name == node) else {
        return Wire::Refused(if node == plan::SIMULATOR {
            format!(
                "the simulator's topics cannot be changed: connect the other \
                 node to {topic} instead"
            )
        } else {
            format!("`{node}` is not in robot.yaml: it cannot be changed here")
        });
    };
    let Some(info) = nodes.iter().find(|info| &info.name == node) else {
        return Wire::Refused(format!("`{node}` is not in the graph"));
    };
    // The type of the topic, from the other nodes.
    let types: Vec<&str> = nodes
        .iter()
        .filter(|other| &other.name != node)
        .flat_map(|other| other.publishers.iter().chain(&other.subscribers))
        .filter(|info| &info.topic == topic && info.type_name != UNKNOWN)
        .map(|info| info.type_name.as_str())
        .collect();
    let ports = if publishes {
        &info.publishers
    } else {
        &info.subscribers
    };
    let fits =
        |type_name: &str| types.is_empty() || type_name == UNKNOWN || types.contains(&type_name);
    let candidates: Vec<_> = ports
        .iter()
        .filter(|port| &port.topic != topic && fits(&port.type_name))
        .collect();
    let (verb, kind) = if publishes {
        ("publishes on", "publishes")
    } else {
        ("listens to", "listens to")
    };
    if candidates.is_empty() {
        let message = if ports.iter().any(|port| &port.topic == topic) {
            format!("`{node}` already {verb} {topic}")
        } else if ports.is_empty() {
            format!("`{node}` {kind} no topic")
        } else {
            format!(
                "`{node}` {kind} no {} message: it cannot be connected to {topic}",
                types.first().copied().unwrap_or("such")
            )
        };
        return Wire::Refused(message);
    }
    let mut options: Vec<(Change, String)> = candidates
        .into_iter()
        .map(|port| {
            let code = code_topic(config, &port.topic);
            let done = format!(
                "`{node}` now {verb} {topic} (instead of {}): restart to apply",
                port.topic
            );
            (rename(node, &code, topic), done)
        })
        .collect();
    if options.len() == 1 {
        let (change, done) = options.remove(0);
        Wire::Change(change, done)
    } else {
        Wire::Choose(options)
    }
}

/// The change that makes `node` use `topic` where its code says `code`
/// (as written in robot.yaml, or in the code).
pub fn rename(node: &str, code: &str, topic: &str) -> Change {
    let target = topic.strip_prefix('/').unwrap_or(topic).to_owned();
    if normalize_topic(code).ok().as_deref() == Some(topic) {
        // Back to the name of the code: no renaming needed.
        Change::RemoveTopic {
            node: node.to_owned(),
            topic: code.to_owned(),
        }
    } else {
        Change::SetTopic {
            node: node.to_owned(),
            topic: code.to_owned(),
            to: target,
        }
    }
}

/// The name the code of `config` uses for the topic it uses as `used`
/// (`/cmd_vel/in`): the key of `topics:` that renames it, as robot.yaml
/// writes it, or else `used` itself (`cmd_vel/in`).
pub fn code_topic(config: &NodeConfig, used: &str) -> String {
    config
        .topics
        .iter()
        .find(|(_, to)| normalize_topic(to).ok().as_deref() == Some(used))
        .map(|(code, _)| code.clone())
        .unwrap_or_else(|| used.strip_prefix('/').unwrap_or(used).to_owned())
}

/// `base`, or `base_2`, `base_3`… : a name no node of `robot` has.
pub fn unique_name(robot: &Robot, base: &str) -> String {
    let taken = |name: &str| robot.nodes.iter().any(|node| node.name == name);
    if !taken(base) {
        return base.to_owned();
    }
    (2..)
        .map(|number| format!("{base}_{number}"))
        .find(|name| !taken(name))
        .unwrap_or_else(|| base.to_owned())
}

/// Writes `nodes/<name>.py`, the start of a new node, for robot.yaml's
/// `run:`. A robot with a simulator gets a node that reads the lidar and
/// drives; the others, one that prints every second.
pub fn new_python_node(
    root: &Path,
    robot: &Robot,
    name: &str,
    simulated: bool,
) -> Result<String, String> {
    check_node_name(name).map_err(|err| err.to_string())?;
    if robot.nodes.iter().any(|node| node.name == name) {
        return Err(format!("robot.yaml already has a node `{name}`"));
    }
    let file = format!("nodes/{name}.py");
    let path = root.join(&file);
    if path.exists() {
        return Err(format!(
            "{file} exists already: choose another name, or add `run: {file}` in robot.yaml"
        ));
    }
    let code = if simulated {
        DRIVING_NODE
    } else {
        PRINTING_NODE
    };
    std::fs::create_dir_all(root.join("nodes"))
        .and_then(|()| std::fs::write(&path, code.replace("NAME", name)))
        .map_err(|err| format!("cannot write {file}: {err}"))?;
    Ok(file)
}

/// A new node of a simulated robot.
const DRIVING_NODE: &str = r#""""NAME: what does this node do?"""

from kodora import Node
from kodora.msgs import LaserScan, Twist

node = Node("NAME")
cmd = node.publisher("cmd_vel", Twist)
speed = node.param("speed", 0.2)  # m/s


@node.subscribe("scan")
def on_scan(scan: LaserScan) -> None:
    # The distances seen ahead (from 0.3 rad to the right to 0.3 rad to the left).
    ahead = min(scan.ranges_between(-0.3, 0.3), default=10.0)
    if ahead > 0.5:
        cmd.publish(Twist.drive(node.params["speed"], 0.0))
    else:
        cmd.publish(Twist.drive(0.0, 1.0))


node.spin()
"#;

/// A new node of a robot without simulator.
const PRINTING_NODE: &str = r#""""NAME: what does this node do?"""

from kodora import Node

node = Node("NAME")


@node.every(1.0)
def tick() -> None:
    print("hello from NAME")


node.spin()
"#;

#[cfg(test)]
mod tests {
    use super::*;
    use kodora_core::graph::TopicInfo;

    fn topic(name: &str, type_name: &str) -> TopicInfo {
        TopicInfo {
            topic: name.to_owned(),
            type_name: type_name.to_owned(),
            signature: String::new(),
        }
    }

    /// The mobile robot of the template, with safety_stop added.
    fn rover() -> (tempfile::TempDir, Robot, Vec<NodeInfo>) {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path();
        std::fs::create_dir_all(root.join("nodes")).unwrap();
        std::fs::create_dir_all(root.join("worlds")).unwrap();
        std::fs::write(root.join("worlds/room.yaml"), "size: [8, 6]\n").unwrap();
        std::fs::write(root.join("nodes/avoid.py"), "").unwrap();
        std::fs::write(
            root.join(FILE_NAME),
            "name: rover\nsimulator:\n  world: worlds/room.yaml\nnodes:\n  \
             avoid:\n    run: nodes/avoid.py\n  safety:\n    use: safety_stop\n",
        )
        .unwrap();
        let robot = Robot::load_from_dir(root).unwrap();
        let mut avoid = NodeInfo {
            name: "avoid".to_owned(),
            ..NodeInfo::default()
        };
        avoid.publishers = vec![topic("/cmd_vel", "Twist")];
        avoid.subscribers = vec![topic("/scan", "LaserScan")];
        let plan = plan::plan(&robot, None);
        let mut nodes = plan.nodes;
        nodes[0] = avoid;
        (tmp, robot, nodes)
    }

    fn node(name: &str) -> Item {
        Item::Node(name.to_owned())
    }

    fn topic_item(name: &str) -> Item {
        Item::Topic(name.to_owned())
    }

    #[test]
    fn a_wire_from_a_node_to_a_topic_renames_its_output() {
        let (tmp, robot, nodes) = rover();
        // avoid → /cmd_vel/in: safety_stop now stands between avoid and
        // the simulator.
        let wire = wire(&robot, &nodes, &node("avoid"), &topic_item("/cmd_vel/in"));
        let Wire::Change(change, done) = wire else {
            panic!("{wire:?}");
        };
        assert_eq!(
            change,
            Change::SetTopic {
                node: "avoid".into(),
                topic: "cmd_vel".into(),
                to: "cmd_vel/in".into()
            }
        );
        assert_eq!(
            done,
            "`avoid` now publishes on /cmd_vel/in (instead of /cmd_vel): restart to apply"
        );
        let path = tmp.path().join(FILE_NAME);
        edit::apply_to_file(&path, &change).unwrap();
        let robot = Robot::load_from_dir(tmp.path()).unwrap();
        assert_eq!(robot.nodes[0].topics["cmd_vel"], "cmd_vel/in");

        // And back: the renaming goes away.
        let mut nodes = nodes;
        nodes[0].publishers = vec![topic("/cmd_vel/in", "Twist")];
        let wire = super::wire(&robot, &nodes, &node("avoid"), &topic_item("/cmd_vel"));
        assert_eq!(
            wire,
            Wire::Change(
                Change::RemoveTopic {
                    node: "avoid".into(),
                    topic: "cmd_vel".into()
                },
                "`avoid` now publishes on /cmd_vel (instead of /cmd_vel/in): restart to apply"
                    .into()
            )
        );
    }

    #[test]
    fn a_wire_from_a_topic_to_a_node_renames_its_input() {
        let (_tmp, robot, nodes) = rover();
        let wire = wire(&robot, &nodes, &topic_item("/cmd_vel"), &node("safety"));
        // safety_stop listens to /cmd_vel/in (Twist) and /scan (LaserScan):
        // only the Twist fits.
        assert_eq!(
            wire,
            Wire::Change(
                Change::SetTopic {
                    node: "safety".into(),
                    topic: "cmd_vel/in".into(),
                    to: "cmd_vel".into()
                },
                "`safety` now listens to /cmd_vel (instead of /cmd_vel/in): restart to apply"
                    .into()
            )
        );
    }

    #[test]
    fn wires_that_cannot_be_made_say_why() {
        let (_tmp, robot, nodes) = rover();
        let refused = |from: Item, to: Item| match wire(&robot, &nodes, &from, &to) {
            Wire::Refused(why) => why,
            other => panic!("{other:?}"),
        };
        assert!(refused(node("sim"), topic_item("/x")).starts_with("the simulator's topics"));
        assert!(refused(node("avoid"), node("safety")).starts_with("draw a wire from a node"));
        assert_eq!(
            refused(node("avoid"), topic_item("/odom")),
            "`avoid` publishes no Odometry message: it cannot be connected to /odom"
        );
        assert_eq!(
            refused(node("avoid"), topic_item("/cmd_vel")),
            "`avoid` already publishes on /cmd_vel"
        );
    }

    #[test]
    fn several_fitting_topics_are_a_choice() {
        let (_tmp, robot, mut nodes) = rover();
        nodes[0].publishers.push(topic("/cmd_vel/slow", "Twist"));
        let Wire::Choose(options) =
            wire(&robot, &nodes, &node("avoid"), &topic_item("/cmd_vel/in"))
        else {
            panic!("a choice");
        };
        assert_eq!(options.len(), 2);
    }

    #[test]
    fn the_code_name_comes_back_from_the_renaming() {
        let (tmp, _robot, _nodes) = rover();
        std::fs::write(
            tmp.path().join(FILE_NAME),
            "name: rover\nnodes:\n  avoid:\n    run: nodes/avoid.py\n    \
             topics: { /cmd_vel: robot1/cmd_vel }\n",
        )
        .unwrap();
        let robot = Robot::load_from_dir(tmp.path()).unwrap();
        let config = &robot.nodes[0];
        assert_eq!(code_topic(config, "/robot1/cmd_vel"), "/cmd_vel");
        assert_eq!(code_topic(config, "/scan"), "scan");
        assert_eq!(
            rename("avoid", "/cmd_vel", "/cmd_vel"),
            Change::RemoveTopic {
                node: "avoid".into(),
                topic: "/cmd_vel".into()
            }
        );
    }

    #[test]
    fn new_nodes_get_a_free_name_and_a_file() {
        let (tmp, robot, _nodes) = rover();
        assert_eq!(unique_name(&robot, "avoid"), "avoid_2");
        assert_eq!(unique_name(&robot, "patrol"), "patrol");

        let root = tmp.path();
        let file = new_python_node(root, &robot, "brain", true).unwrap();
        assert_eq!(file, "nodes/brain.py");
        let code = std::fs::read_to_string(root.join(&file)).unwrap();
        assert!(code.contains("Node(\"brain\")") && code.contains("LaserScan"));
        let plain = new_python_node(root, &robot, "clock", false).unwrap();
        let code = std::fs::read_to_string(root.join(plain)).unwrap();
        assert!(code.contains("hello from clock") && !code.contains("LaserScan"));

        let err = |name| new_python_node(root, &robot, name, true).unwrap_err();
        assert!(err("brain").starts_with("nodes/brain.py exists already"));
        assert_eq!(err("avoid"), "robot.yaml already has a node `avoid`");
        assert!(err("my-node").contains("my-node"));
    }

    #[test]
    fn the_graph_follows_robot_yaml() {
        let (tmp, _robot, _nodes) = rover();
        let mut graph = ProjectGraph::default();
        graph.set_project(Some(tmp.path().to_path_buf()), None);
        let ctx = egui::Context::default();
        let deadline = Instant::now() + Duration::from_secs(10);
        while graph.robot().is_none() {
            assert!(Instant::now() < deadline, "robot.yaml never read");
            graph.refresh(&ctx);
            thread::sleep(Duration::from_millis(10));
        }
        let names: Vec<&str> = graph
            .planned()
            .unwrap()
            .plan
            .nodes
            .iter()
            .map(|n| n.name.as_str())
            .collect();
        assert_eq!(names, ["avoid", "safety", "sim"]);
        graph.robot_started();
        assert!(!graph.changed_since_start());

        graph.add_ready_made("safety_stop");
        assert_eq!(
            graph.message,
            Some(Ok(
                "added the node `safety_stop` (use: safety_stop)".to_owned()
            ))
        );
        while graph.robot().is_none_or(|robot| robot.nodes.len() < 3) {
            assert!(Instant::now() < deadline, "robot.yaml never read again");
            graph.refresh(&ctx);
            thread::sleep(Duration::from_millis(10));
        }
        assert!(graph.changed_since_start());
        assert_eq!(
            graph.planned_node("safety_stop").unwrap().program,
            "use: safety_stop"
        );

        // A mistake in robot.yaml: the last graph stays, with the error.
        std::fs::write(tmp.path().join(FILE_NAME), "name: rover\nnodes: [\n").unwrap();
        graph.reread();
        while graph.planned().unwrap().robot.is_ok() {
            assert!(Instant::now() < deadline, "robot.yaml never read again");
            graph.refresh(&ctx);
            thread::sleep(Duration::from_millis(10));
        }
        assert_eq!(graph.planned().unwrap().plan.nodes.len(), 4);
        assert!(!graph.changed_since_start(), "the graph shows what runs");
    }
}

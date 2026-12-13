//! Changing the graph of a project from the Graph tab.
//!
//! [`ProjectGraph`] reads `robot.yaml` again whenever the project's files
//! change, and computes its graph in the background
//! ([`kodora_project::plan`]): the Graph tab shows it while the robot does
//! not run, or when `robot.yaml` changed since the robot started. Every
//! change the user makes (a node added or removed, a wire, a parameter) is
//! written to `robot.yaml` ([`kodora_project::edit`]): it applies when the
//! robot starts or restarts. A parameter changed while the robot runs
//! applies at once, and is saved too ([`ProjectGraph::apply_live`]).
//! Every change can be undone and redone ([`ProjectGraph::undo`]).
//!
//! Where the user put the nodes, and which are folded, is kept in
//! `.kodora/graph.json` ([`Arrangement`]).
//!
//! A wire is a topic that a node publishes and another listens to: it
//! renames a topic of one of them (`topics:` in robot.yaml). See
//! [`connect`] and [`disconnect`].

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::thread;
use std::time::{Duration, Instant};

use eframe::egui;
use eframe::egui::{Pos2, pos2};
use kodora_core::graph::NodeInfo;
use kodora_core::names::{check_node_name, normalize_topic};
use kodora_project::Error;
use kodora_project::config::{FILE_NAME, NodeConfig, Robot};
use kodora_project::edit::{self, Change, Source};
use kodora_project::plan::{self, Plan};
use serde_json::Value as Json;

use crate::project::{FileState, Snapshot, file_state, snapshot};

/// The project's files are looked at this often.
const CHECK_EVERY: Duration = Duration::from_secs(1);

/// A message type the code computes (see [`kodora_project::plan`]).
const UNKNOWN: &str = "?";

/// How many changes can be undone.
const UNDO_STEPS: usize = 100;

/// Where the positions of the nodes are kept, in the project.
const ARRANGEMENT: [&str; 2] = [".kodora", "graph.json"];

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
    /// robot.yaml saved with values the running robot already has: how
    /// the file was before and after (see [`Self::apply_live`]).
    live_saves: Vec<(Option<FileState>, Option<FileState>)>,
    /// The changes that can be undone, the last one at the end.
    undo: Vec<Step>,
    /// The changes undone, that can be made again.
    redo: Vec<Step>,
}

/// A change made from the graph, to undo or redo it.
#[derive(Debug, Clone)]
struct Step {
    /// robot.yaml before and after the change.
    before: String,
    after: String,
    /// What the change does, as in "undone: adding the node `brain`".
    what: String,
    /// A file the change created, which undoing leaves.
    file: Option<String>,
    /// The parameter it set in the running robot.
    live: Option<LiveParam>,
}

/// A parameter of the running robot changed with robot.yaml: undoing the
/// change sets `before` in the node again, redoing it sets `after`.
#[derive(Debug, Clone, PartialEq)]
pub struct LiveParam {
    pub node: String,
    pub param: String,
    pub before: Json,
    pub after: Json,
}

/// A value to set in a running node: (node, parameter, value).
pub type SetLive = (String, String, Json);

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

    /// Remembers robot.yaml as the robot reads it now: it starts or
    /// restarts.
    pub fn robot_started(&mut self) {
        self.running_yaml = self
            .root
            .as_ref()
            .and_then(|root| std::fs::read_to_string(root.join(FILE_NAME)).ok());
        // The changes that waited for a restart are applied now: a message
        // that still says to restart would mislead.
        if matches!(&self.message, Some(Ok(done)) if done.contains("restart to apply")) {
            self.message = None;
        }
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

    /// The path of robot.yaml, if the graph can be changed.
    fn robot_yaml(&self) -> Option<PathBuf> {
        Some(self.root.as_ref()?.join(FILE_NAME))
    }

    /// Makes `change` to robot.yaml; `done` says what it did.
    pub fn apply(&mut self, change: &Change, done: String) {
        self.change(change, done, None, None);
    }

    /// Makes `change`, a value the running robot already has (`live`), to
    /// robot.yaml: it does not count as a change to apply by restarting.
    pub fn apply_live(&mut self, change: &Change, done: String, live: LiveParam) {
        self.change(change, done, None, Some(live));
    }

    /// Makes `change` to robot.yaml, which can then be undone. `file`: a
    /// file created with it.
    fn change(
        &mut self,
        change: &Change,
        done: String,
        file: Option<String>,
        live: Option<LiveParam>,
    ) {
        let Some(path) = self.robot_yaml() else {
            return;
        };
        let changed = std::fs::read_to_string(&path)
            .map_err(|err| {
                Error::new("KD0501", format!("cannot read {}: {err}", path.display())).to_string()
            })
            .and_then(|before| {
                let after = edit::apply(&before, change).map_err(|err| err.to_string())?;
                self.write(&path, &before, &after, live.is_some())?;
                Ok((before, after))
            });
        match changed {
            Ok((before, after)) => {
                self.message = Some(Ok(done));
                self.remember(Step {
                    before,
                    after,
                    what: what(change),
                    file,
                    live,
                });
            }
            Err(why) => self.message = Some(Err(why)),
        }
        self.reread();
    }

    /// Writes `after` to robot.yaml, which is now `before`. `live`: the
    /// running robot already has what changes (see [`Self::apply_live`]).
    fn write(&mut self, path: &Path, before: &str, after: &str, live: bool) -> Result<(), String> {
        let before_state = file_state(path);
        std::fs::write(path, after).map_err(|err| {
            Error::new("KD0604", format!("cannot write {}: {err}", path.display())).to_string()
        })?;
        if live {
            if self.running_yaml.as_deref() == Some(before) {
                self.running_yaml = Some(after.to_owned());
            }
            self.live_saves.push((before_state, file_state(path)));
        }
        Ok(())
    }

    /// Keeps `step` to undo it; the changes undone can no longer be made
    /// again.
    fn remember(&mut self, step: Step) {
        if step.before == step.after {
            return;
        }
        self.undo.push(step);
        if self.undo.len() > UNDO_STEPS {
            self.undo.remove(0);
        }
        self.redo.clear();
    }

    /// How many changes can be undone: give it to [`Self::join_since`].
    pub fn undo_mark(&self) -> usize {
        self.undo.len()
    }

    /// Makes the changes since `mark` one: they are undone together.
    pub fn join_since(&mut self, mark: usize) {
        if self.undo.len() <= mark + 1 {
            return;
        }
        let joined: Vec<Step> = self.undo.drain(mark..).collect();
        let (Some(first), Some(last)) = (joined.first(), joined.last()) else {
            return;
        };
        let whats: Vec<&str> = joined.iter().map(|step| step.what.as_str()).collect();
        let step = Step {
            before: first.before.clone(),
            after: last.after.clone(),
            what: whats.join(" and "),
            file: joined.iter().find_map(|step| step.file.clone()),
            live: None,
        };
        self.undo.push(step);
    }

    /// Whether a change can be undone, or redone.
    pub fn can_undo(&self) -> (bool, bool) {
        (!self.undo.is_empty(), !self.redo.is_empty())
    }

    /// Undoes the last change made from the graph (Ctrl+Z). `running`: the
    /// robot runs. Returns the value to set in a running node, when the
    /// change set a parameter there.
    pub fn undo(&mut self, running: bool) -> Option<SetLive> {
        self.travel(false, running)
    }

    /// Makes the last change undone again (Ctrl+Shift+Z).
    pub fn redo(&mut self, running: bool) -> Option<SetLive> {
        self.travel(true, running)
    }

    /// Undoes (or redoes, `forward`) a change, unless robot.yaml changed
    /// elsewhere since: then no change can be undone any more.
    fn travel(&mut self, forward: bool, running: bool) -> Option<SetLive> {
        let path = self.robot_yaml()?;
        let step = if forward {
            self.redo.pop()?
        } else {
            self.undo.pop()?
        };
        let (from, to) = if forward {
            (&step.before, &step.after)
        } else {
            (&step.after, &step.before)
        };
        let now = std::fs::read_to_string(&path).unwrap_or_default();
        if now != *from {
            self.undo.clear();
            self.redo.clear();
            self.message = Some(Err(format!(
                "robot.yaml was changed outside the graph: `{}` and the changes before it \
                 can no longer be undone here",
                step.what
            )));
            return None;
        }
        let live = step.live.clone().filter(|_| running);
        if let Err(why) = self.write(&path, from, to, live.is_some()) {
            self.message = Some(Err(why));
            return None;
        }
        self.reread();
        let mut done = format!(
            "{}: {}",
            if forward { "redone" } else { "undone" },
            step.what
        );
        if let Some(file) = step.file.as_ref().filter(|_| !forward) {
            done.push_str(&format!(" ({file} stays)"));
        }
        self.message = Some(Ok(done));
        if forward {
            self.undo.push(step);
        } else {
            self.redo.push(step);
        }
        live.map(|live| {
            let value = if forward { live.after } else { live.before };
            (live.node, live.param, value)
        })
    }

    /// The saves of [`Self::apply_live`] since the last call.
    pub fn take_live_saves(&mut self) -> Vec<(Option<FileState>, Option<FileState>)> {
        std::mem::take(&mut self.live_saves)
    }

    /// Adds the ready-made node `card` to robot.yaml. Returns its name.
    pub fn add_ready_made(&mut self, card: &str) -> Option<String> {
        let name = unique_name(self.robot()?, card);
        let change = Change::AddNode {
            name: name.clone(),
            source: Source::Use(card.to_owned()),
            params: serde_json::Map::new(),
        };
        self.apply(&change, format!("added the node `{name}` (use: {card})"));
        matches!(self.message, Some(Ok(_))).then_some(name)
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
                let done = format!("created {file} and added the node `{name}`");
                self.change(&change, done, Some(file.clone()), None);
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
        let path = root.join(FILE_NAME);
        let before = std::fs::read_to_string(&path).ok();
        let copied = kodora_project::catalog::copy_into_project(&root, card, &[node.to_owned()]);
        self.reread();
        match copied {
            Ok(file) => {
                self.message = Some(Ok(format!(
                    "copied `{card}` to {file}: `{node}` now runs it, change it as you like"
                )));
                if let (Some(before), Ok(after)) = (before, std::fs::read_to_string(&path)) {
                    self.remember(Step {
                        before,
                        after,
                        what: format!("copying `{card}` into the project"),
                        file: Some(file.clone()),
                        live: None,
                    });
                }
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

/// What `change` does, to say it was undone or redone.
pub fn what(change: &Change) -> String {
    match change {
        Change::AddNode { name, .. } => format!("adding the node `{name}`"),
        Change::RemoveNode { name } => format!("removing the node `{name}`"),
        Change::SetSource { node, .. } => format!("changing the code of `{node}`"),
        Change::SetParam { node, param, value } => {
            let value = serde_json::to_string(value).unwrap_or_default();
            format!("setting {node}.{param} to {value}")
        }
        Change::RemoveParam { node, param } => {
            format!("putting {node}.{param} back to the value of its code")
        }
        Change::SetTopic { node, topic, to } => {
            format!("making `{node}` use /{to} for {topic}")
        }
        Change::RemoveTopic { node, topic } => format!("making `{node}` use {topic} again"),
        Change::AddPart { key, .. } => format!("adding the part `{key}`"),
        Change::SetPartField { key, field, .. } | Change::RemovePartField { key, field } => {
            format!("changing `{field}:` of the part `{key}`")
        }
        Change::RemovePart { key } => format!("removing the part `{key}`"),
    }
}

/// Where the user put the nodes in the Graph tab, and which are folded:
/// kept in the project's `.kodora/graph.json`, which git ignores.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Arrangement {
    /// The top left corner of each node, in the graph.
    pub places: BTreeMap<String, Pos2>,
    pub folded: BTreeSet<String>,
}

impl Arrangement {
    /// The arrangement of the project `root`: empty when it has none, or
    /// when its file cannot be read.
    pub fn load(root: &Path) -> Self {
        let path = ARRANGEMENT
            .iter()
            .fold(root.to_path_buf(), |p, part| p.join(part));
        let Ok(text) = std::fs::read_to_string(path) else {
            return Self::default();
        };
        let json: Json = serde_json::from_str(&text).unwrap_or(Json::Null);
        let places = json["places"]
            .as_object()
            .into_iter()
            .flatten()
            .filter_map(|(name, at)| {
                let x = at.get(0)?.as_f64()? as f32;
                let y = at.get(1)?.as_f64()? as f32;
                (x.is_finite() && y.is_finite()).then(|| (name.clone(), pos2(x, y)))
            })
            .collect();
        let folded = json["folded"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(|name| Some(name.as_str()?.to_owned()))
            .collect();
        Self { places, folded }
    }

    /// Writes the arrangement in the project `root`.
    pub fn save(&self, root: &Path) -> std::io::Result<()> {
        let places: serde_json::Map<String, Json> = self
            .places
            .iter()
            .map(|(name, at)| {
                // Whole points: the file stays short and readable.
                let at = [at.x.round(), at.y.round()];
                (name.clone(), Json::from(at.to_vec()))
            })
            .collect();
        let json = serde_json::json!({ "places": places, "folded": self.folded });
        let text = serde_json::to_string_pretty(&json).map_err(std::io::Error::other)?;
        let path = ARRANGEMENT
            .iter()
            .fold(root.to_path_buf(), |p, part| p.join(part));
        if let Some(folder) = path.parent() {
            std::fs::create_dir_all(folder)?;
        }
        std::fs::write(path, text + "\n")
    }
}

/// One end of a wire: a topic that a node publishes (an output, on the
/// right of the node) or listens to (an input, on its left).
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Port {
    pub node: String,
    pub topic: String,
}

impl Port {
    pub fn new(node: &str, topic: &str) -> Self {
        Self {
            node: node.to_owned(),
            topic: topic.to_owned(),
        }
    }
}

/// A change of robot.yaml, and what it does.
pub type Edit = (Change, String);

/// What connecting `output` to `input` changes in robot.yaml, or why it
/// cannot be done. `nodes` are the nodes shown in the graph.
///
/// A wire is a topic that both use: one of them is renamed (`topics:`).
/// The input follows the output (the node listens to the output's topic),
/// unless that node publishes this topic itself: then the output follows
/// the input. So one wire from `avoid` to `safety_stop` puts `safety_stop`
/// between `avoid` and the simulator, whose topics never change.
pub fn connect(
    robot: &Robot,
    nodes: &[NodeInfo],
    output: &Port,
    input: &Port,
) -> Result<Edit, String> {
    if output.node == input.node {
        return Err(format!("`{}` cannot listen to itself", output.node));
    }
    for port in [output, input] {
        if port.topic == UNKNOWN {
            return Err(format!(
                "the code of `{}` computes the name of this topic: it cannot be connected here",
                port.node
            ));
        }
    }
    if output.topic == input.topic {
        return Err(format!(
            "`{}` already listens to `{}` on {}",
            input.node, output.node, output.topic
        ));
    }
    let sent = port_type(nodes, output, true);
    let wanted = port_type(nodes, input, false);
    if let (Some(sent), Some(wanted)) = (sent, wanted)
        && sent != wanted
    {
        return Err(format!(
            "`{}` publishes {sent} messages on {}, but `{}` listens to {wanted} messages on {}: \
             they cannot be connected",
            output.node, output.topic, input.node, input.topic
        ));
    }
    let config = |node: &str| robot.nodes.iter().find(|config| config.name == node);
    let publishes = |node: &str, topic: &str| uses(nodes, node, topic, true);
    let listens = |node: &str, topic: &str| uses(nodes, node, topic, false);

    // The input follows the output.
    if let Some(config) = config(&input.node)
        && !publishes(&input.node, &output.topic)
    {
        let code = code_topic(config, &input.topic);
        let lost = users(nodes, &input.topic, true, &[&input.node, &output.node]);
        let mut done = format!(
            "`{}` now listens to {} (instead of {})",
            input.node, output.topic, input.topic
        );
        if !lost.is_empty() {
            done.push_str(&format!(", and no longer hears {}", names(&lost)));
        }
        done.push_str(": restart to apply");
        return Ok((rename(&input.node, &code, &output.topic), done));
    }
    // Or the output follows the input.
    if let Some(config) = config(&output.node)
        && !listens(&output.node, &input.topic)
    {
        let code = code_topic(config, &output.topic);
        let lost = users(nodes, &output.topic, false, &[&input.node, &output.node]);
        let mut done = format!(
            "`{}` now publishes on {} (instead of {})",
            output.node, input.topic, output.topic
        );
        if !lost.is_empty() {
            done.push_str(&format!(", and no longer reaches {}", names(&lost)));
        }
        done.push_str(": restart to apply");
        return Ok((rename(&output.node, &code, &input.topic), done));
    }
    Err(match (config(&output.node), config(&input.node)) {
        (None, None) => not_in_robot_yaml(robot, &output.node, &input.node),
        _ => format!(
            "`{}` publishes {} itself: listening to it would make a loop",
            input.node, output.topic
        ),
    })
}

/// What removing the wire from `output` to `input` (the same topic)
/// changes in robot.yaml, or why it cannot be done. One of the nodes gets
/// a topic of its own: the name of its code if no other node uses it,
/// else `/<node>/<name>`. The input is changed, unless it hears other
/// nodes on this topic: then the output is.
pub fn disconnect(
    robot: &Robot,
    nodes: &[NodeInfo],
    output: &Port,
    input: &Port,
) -> Result<Edit, String> {
    let topic = &output.topic;
    let config = |node: &str| robot.nodes.iter().find(|config| config.name == node);
    let hears_others = !users(nodes, topic, true, &[&input.node, &output.node]).is_empty();
    let sides = if hears_others {
        [false, true]
    } else {
        [true, false]
    };
    for input_side in sides {
        let (port, other) = if input_side {
            (input, output)
        } else {
            (output, input)
        };
        let Some(config) = config(&port.node) else {
            continue;
        };
        let code = code_topic(config, topic);
        let free = free_topic(nodes, &port.node, &code, topic, !input_side);
        let done = if input_side {
            format!(
                "`{}` now listens to {free}, and no longer hears `{}`: restart to apply",
                port.node, other.node
            )
        } else {
            format!(
                "`{}` now publishes on {free}, and no longer reaches `{}`: restart to apply",
                port.node, other.node
            )
        };
        return Ok((rename(&port.node, &code, &free), done));
    }
    Err(not_in_robot_yaml(robot, &output.node, &input.node))
}

/// Why the topics of the nodes `a` and `b` cannot be changed.
fn not_in_robot_yaml(robot: &Robot, a: &str, b: &str) -> String {
    let part = |node: &str| {
        robot
            .parts
            .as_ref()
            .is_some_and(|parts| parts.nodes.iter().any(|part| part.name == node))
    };
    let what = |node: &str| {
        if node == plan::SIMULATOR {
            String::from("the simulator's topics never change")
        } else if part(node) {
            format!("`{node}` is a part: rename its topics under its `topics:` in robot.yaml")
        } else {
            format!("`{node}` is not in robot.yaml")
        }
    };
    format!(
        "{} and {}: this wire cannot be changed here",
        what(a),
        what(b)
    )
}

/// The type of the messages `port` publishes (`output`) or listens to,
/// when known.
fn port_type<'a>(nodes: &'a [NodeInfo], port: &Port, output: bool) -> Option<&'a str> {
    nodes
        .iter()
        .filter(|node| node.name == port.node)
        .flat_map(|node| {
            if output {
                &node.publishers
            } else {
                &node.subscribers
            }
        })
        .find(|info| info.topic == port.topic)
        .map(|info| info.type_name.as_str())
        .filter(|type_name| *type_name != UNKNOWN)
}

/// Whether `node` publishes (`output`) or listens to `topic`.
fn uses(nodes: &[NodeInfo], node: &str, topic: &str, output: bool) -> bool {
    nodes
        .iter()
        .filter(|info| info.name == node)
        .flat_map(|info| {
            if output {
                &info.publishers
            } else {
                &info.subscribers
            }
        })
        .any(|info| info.topic == topic)
}

/// The nodes, but `except`, that publish (`output`) or listen to `topic`.
fn users(nodes: &[NodeInfo], topic: &str, output: bool, except: &[&str]) -> Vec<String> {
    let mut found: Vec<String> = nodes
        .iter()
        .filter(|node| !except.contains(&node.name.as_str()))
        .filter(|node| uses(nodes, &node.name, topic, output))
        .map(|node| node.name.clone())
        .collect();
    found.dedup();
    found
}

/// `` `a` ``, `` `a` and `b` ``, `` `a`, `b` and `c` ``.
pub fn names(nodes: &[String]) -> String {
    let quoted: Vec<String> = nodes.iter().map(|node| format!("`{node}`")).collect();
    match quoted.as_slice() {
        [] => String::new(),
        [one] => one.clone(),
        [first @ .., last] => format!("{} and {last}", first.join(", ")),
    }
}

/// A topic for the port of `node` named `code` in its code, now on
/// `used`, that connects it to nothing: the code's own name when no other
/// node uses it on the other side, else `/<node>/<name>`.
fn free_topic(nodes: &[NodeInfo], node: &str, code: &str, used: &str, output: bool) -> String {
    let own = normalize_topic(code).unwrap_or_else(|_| format!("/{code}"));
    let taken = |topic: &str| !users(nodes, topic, !output, &[node]).is_empty();
    if own != used && !taken(&own) {
        return own;
    }
    let anywhere = |topic: &str| {
        nodes.iter().any(|info| {
            info.publishers
                .iter()
                .chain(&info.subscribers)
                .any(|port| port.topic == topic)
        })
    };
    let base = format!("/{node}{own}");
    if !anywhere(&base) {
        return base;
    }
    (2..)
        .map(|number| format!("{base}_{number}"))
        .find(|topic| !anywhere(topic))
        .unwrap_or(base)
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

/// `base`, or `base_2`, `base_3`… : a name that no node and no part of
/// `robot` has, and not the simulator's.
pub fn unique_name(robot: &Robot, base: &str) -> String {
    let taken = |name: &str| {
        name == kodora_project::plan::SIMULATOR
            || robot.nodes.iter().any(|node| node.name == name)
            || robot
                .parts
                .as_ref()
                .is_some_and(|parts| parts.entries.contains_key(name))
    };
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

    fn port(node: &str, topic: &str) -> Port {
        Port::new(node, topic)
    }

    /// Applies `change` to robot.yaml, and reads it again.
    fn apply(tmp: &tempfile::TempDir, change: &Change) -> Robot {
        edit::apply_to_file(&tmp.path().join(FILE_NAME), change).unwrap();
        Robot::load_from_dir(tmp.path()).unwrap()
    }

    #[test]
    fn the_input_follows_the_output() {
        let (tmp, robot, mut nodes) = rover();
        nodes[0].subscribers.push(topic("/odom_in", "Odometry"));
        let (change, done) = connect(
            &robot,
            &nodes,
            &port("sim", "/odom"),
            &port("avoid", "/odom_in"),
        )
        .unwrap();
        assert_eq!(
            change,
            Change::SetTopic {
                node: "avoid".into(),
                topic: "odom_in".into(),
                to: "odom".into()
            }
        );
        assert_eq!(
            done,
            "`avoid` now listens to /odom (instead of /odom_in): restart to apply"
        );
        let robot = apply(&tmp, &change);
        assert_eq!(robot.nodes[0].topics["odom_in"], "odom");

        // Taken off again, it gets back the name of its code.
        nodes[0].subscribers[1].topic = "/odom".into();
        let (change, done) = disconnect(
            &robot,
            &nodes,
            &port("sim", "/odom"),
            &port("avoid", "/odom"),
        )
        .unwrap();
        assert_eq!(
            change,
            Change::RemoveTopic {
                node: "avoid".into(),
                topic: "odom_in".into()
            }
        );
        assert_eq!(
            done,
            "`avoid` now listens to /odom_in, and no longer hears `sim`: restart to apply"
        );
    }

    #[test]
    fn an_input_that_publishes_the_topic_makes_the_output_follow() {
        // avoid → safety: safety_stop publishes /cmd_vel itself, so avoid
        // moves to /cmd_vel/in, and safety_stop stands between avoid and
        // the simulator.
        let (tmp, robot, nodes) = rover();
        let (change, done) = connect(
            &robot,
            &nodes,
            &port("avoid", "/cmd_vel"),
            &port("safety", "/cmd_vel/in"),
        )
        .unwrap();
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
            "`avoid` now publishes on /cmd_vel/in (instead of /cmd_vel), and no longer \
             reaches `sim`: restart to apply"
        );
        let robot = apply(&tmp, &change);
        assert_eq!(robot.nodes[0].topics["cmd_vel"], "cmd_vel/in");
    }

    #[test]
    fn the_simulator_never_changes() {
        let (_tmp, robot, mut nodes) = rover();
        // To the simulator's other input: avoid changes, not the simulator.
        let (change, _) = connect(
            &robot,
            &nodes,
            &port("avoid", "/cmd_vel"),
            &port("sim", "/cmd_vel/teleop"),
        )
        .unwrap();
        assert_eq!(
            change,
            Change::SetTopic {
                node: "avoid".into(),
                topic: "cmd_vel".into(),
                to: "cmd_vel/teleop".into()
            }
        );
        // Between the simulator and a node robot.yaml does not run.
        let mut other = NodeInfo {
            name: "other".to_owned(),
            ..NodeInfo::default()
        };
        other.subscribers = vec![topic("/pose", "Odometry")];
        nodes.push(other);
        assert_eq!(
            connect(
                &robot,
                &nodes,
                &port("sim", "/odom"),
                &port("other", "/pose")
            ),
            Err(
                "the simulator's topics never change and `other` is not in robot.yaml: \
                 this wire cannot be changed here"
                    .into()
            )
        );
    }

    #[test]
    fn wires_that_cannot_be_made_say_why() {
        let (_tmp, robot, mut nodes) = rover();
        let refused = |nodes: &[NodeInfo], output: Port, input: Port| {
            connect(&robot, nodes, &output, &input).unwrap_err()
        };
        assert_eq!(
            refused(&nodes, port("avoid", "/cmd_vel"), port("safety", "/scan")),
            "`avoid` publishes Twist messages on /cmd_vel, but `safety` listens to LaserScan \
             messages on /scan: they cannot be connected"
        );
        assert_eq!(
            refused(&nodes, port("sim", "/scan"), port("avoid", "/scan")),
            "`avoid` already listens to `sim` on /scan"
        );
        assert_eq!(
            refused(&nodes, port("avoid", "/cmd_vel"), port("avoid", "/scan")),
            "`avoid` cannot listen to itself"
        );
        // avoid also listens to /cmd_vel/in: neither side can follow.
        nodes[0].subscribers.push(topic("/cmd_vel/in", "Twist"));
        assert_eq!(
            refused(
                &nodes,
                port("avoid", "/cmd_vel"),
                port("safety", "/cmd_vel/in")
            ),
            "`safety` publishes /cmd_vel itself: listening to it would make a loop"
        );
    }

    #[test]
    fn a_wire_taken_off_gets_a_topic_of_its_own() {
        let (_tmp, robot, mut nodes) = rover();
        // The input changes: the simulator never does.
        let (change, done) = disconnect(
            &robot,
            &nodes,
            &port("sim", "/scan"),
            &port("avoid", "/scan"),
        )
        .unwrap();
        assert_eq!(
            change,
            Change::SetTopic {
                node: "avoid".into(),
                topic: "scan".into(),
                to: "avoid/scan".into()
            }
        );
        assert_eq!(
            done,
            "`avoid` now listens to /avoid/scan, and no longer hears `sim`: restart to apply"
        );
        // An input that hears other nodes keeps its topic: the output moves.
        let mut publisher = NodeInfo {
            name: "safety".to_owned(),
            ..NodeInfo::default()
        };
        publisher.publishers = vec![topic("/cmd_vel", "Twist")];
        nodes[1] = publisher;
        let (change, done) = disconnect(
            &robot,
            &nodes,
            &port("avoid", "/cmd_vel"),
            &port("sim", "/cmd_vel"),
        )
        .unwrap();
        assert_eq!(
            change,
            Change::SetTopic {
                node: "avoid".into(),
                topic: "cmd_vel".into(),
                to: "avoid/cmd_vel".into()
            }
        );
        assert_eq!(
            done,
            "`avoid` now publishes on /avoid/cmd_vel, and no longer reaches `sim`: restart to \
             apply"
        );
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

    /// A [`ProjectGraph`] of the rover, and robot.yaml as it is.
    fn rover_graph() -> (tempfile::TempDir, ProjectGraph, String) {
        let (tmp, _robot, _nodes) = rover();
        let mut graph = ProjectGraph::default();
        graph.set_project(Some(tmp.path().to_path_buf()), None);
        let yaml = std::fs::read_to_string(tmp.path().join(FILE_NAME)).unwrap();
        (tmp, graph, yaml)
    }

    fn speed(value: f64) -> Change {
        Change::SetParam {
            node: "avoid".into(),
            param: "speed".into(),
            value: Json::from(value),
        }
    }

    #[test]
    fn changes_are_undone_and_redone() {
        let (tmp, mut graph, original) = rover_graph();
        let read = || std::fs::read_to_string(tmp.path().join(FILE_NAME)).unwrap();
        assert_eq!(graph.can_undo(), (false, false));
        assert_eq!(graph.undo(false), None, "nothing to undo");

        graph.apply(&speed(0.4), "avoid.speed = 0.4".into());
        let changed = read();
        assert!(changed.contains("speed: 0.4"), "{changed}");
        assert_eq!(graph.can_undo(), (true, false));

        assert_eq!(graph.undo(false), None);
        assert_eq!(read(), original);
        assert_eq!(
            graph.message,
            Some(Ok("undone: setting avoid.speed to 0.4".into()))
        );
        assert_eq!(graph.can_undo(), (false, true));

        graph.redo(false);
        assert_eq!(read(), changed);
        assert_eq!(
            graph.message,
            Some(Ok("redone: setting avoid.speed to 0.4".into()))
        );

        // A new change: what was undone can no longer be made again.
        graph.undo(false);
        graph.apply(&speed(0.2), "avoid.speed = 0.2".into());
        assert_eq!(graph.can_undo(), (true, false));

        // A change that fails is not kept.
        let missing = Change::RemoveNode {
            name: "nobody".into(),
        };
        graph.apply(&missing, String::new());
        assert!(matches!(graph.message, Some(Err(_))));
        graph.undo(false);
        assert_eq!(read(), original);
    }

    #[test]
    fn starting_the_robot_drops_the_message_that_says_to_restart() {
        let (_tmp, mut graph, _) = rover_graph();
        let wire = Change::SetTopic {
            node: "avoid".into(),
            topic: "cmd_vel".into(),
            to: "cmd_vel/in".into(),
        };
        graph.apply(
            &wire,
            "`avoid` now publishes on /cmd_vel/in: restart to apply".into(),
        );
        graph.robot_started();
        assert_eq!(graph.message, None, "the robot runs with the wire now");

        // Other messages stay: they do not wait for a restart.
        graph.apply(&speed(0.4), "avoid.speed = 0.4".into());
        graph.robot_started();
        assert_eq!(graph.message, Some(Ok("avoid.speed = 0.4".into())));
    }

    #[test]
    fn undo_is_refused_once_robot_yaml_changed_elsewhere() {
        let (tmp, mut graph, _original) = rover_graph();
        graph.apply(&speed(0.4), String::new());
        let path = tmp.path().join(FILE_NAME);
        let elsewhere = std::fs::read_to_string(&path).unwrap() + "# a comment\n";
        std::fs::write(&path, &elsewhere).unwrap();
        assert_eq!(graph.undo(false), None);
        assert_eq!(
            graph.message,
            Some(Err(
                "robot.yaml was changed outside the graph: `setting avoid.speed to 0.4` \
                      and the changes before it can no longer be undone here"
                    .into()
            ))
        );
        assert_eq!(std::fs::read_to_string(&path).unwrap(), elsewhere);
        assert_eq!(graph.can_undo(), (false, false));
    }

    #[test]
    fn changes_joined_are_undone_together() {
        let (tmp, mut graph, original) = rover_graph();
        let mark = graph.undo_mark();
        graph.apply(&speed(0.4), String::new());
        graph.apply(&rename("avoid", "scan", "lidar"), String::new());
        graph.join_since(mark);
        graph.undo(false);
        assert_eq!(
            std::fs::read_to_string(tmp.path().join(FILE_NAME)).unwrap(),
            original
        );
        assert_eq!(
            graph.message,
            Some(Ok(
                "undone: setting avoid.speed to 0.4 and making `avoid` use /lidar \
                     for scan"
                    .into()
            ))
        );
    }

    #[test]
    fn undoing_a_parameter_of_the_running_robot_gives_its_value_back() {
        let (_tmp, mut graph, _original) = rover_graph();
        graph.robot_started();
        let live = LiveParam {
            node: "avoid".into(),
            param: "speed".into(),
            before: Json::from(0.3),
            after: Json::from(0.4),
        };
        graph.apply_live(&speed(0.4), String::new(), live);
        assert_eq!(graph.take_live_saves().len(), 1);

        // The robot still runs: the node gets its value back, and robot.yaml
        // is saved as the robot already is.
        let back = Some(("avoid".into(), "speed".into(), Json::from(0.3)));
        assert_eq!(graph.undo(true), back);
        assert_eq!(graph.take_live_saves().len(), 1);
        let again = Some(("avoid".into(), "speed".into(), Json::from(0.4)));
        assert_eq!(graph.redo(true), again);

        // Stopped: robot.yaml only.
        assert_eq!(graph.undo(false), None);
        assert!(graph.take_live_saves().len() == 1, "the redo, not the undo");
    }

    #[test]
    fn a_new_python_node_undone_leaves_its_file() {
        let (tmp, mut graph, original) = rover_graph();
        let ctx = egui::Context::default();
        let deadline = Instant::now() + Duration::from_secs(10);
        while graph.robot().is_none() {
            assert!(Instant::now() < deadline, "robot.yaml never read");
            graph.refresh(&ctx);
            thread::sleep(Duration::from_millis(10));
        }
        let file = graph.add_python_node("brain").unwrap();
        graph.undo(false);
        assert_eq!(
            std::fs::read_to_string(tmp.path().join(FILE_NAME)).unwrap(),
            original
        );
        assert!(file.is_file());
        assert_eq!(
            graph.message,
            Some(Ok(
                "undone: adding the node `brain` (nodes/brain.py stays)".into()
            ))
        );
    }

    #[test]
    fn the_arrangement_is_kept_in_the_project() {
        let tmp = tempfile::tempdir().unwrap();
        assert_eq!(Arrangement::load(tmp.path()), Arrangement::default());
        let arrangement = Arrangement {
            places: BTreeMap::from([
                ("avoid".to_owned(), pos2(10.0, -20.0)),
                ("sim".to_owned(), pos2(300.4, 40.6)),
            ]),
            folded: BTreeSet::from(["sim".to_owned()]),
        };
        arrangement.save(tmp.path()).unwrap();
        let file = tmp.path().join(".kodora").join("graph.json");
        let text = std::fs::read_to_string(&file).unwrap();
        assert!(text.contains("\"folded\""), "{text}");
        let read = Arrangement::load(tmp.path());
        assert_eq!(read.folded, arrangement.folded);
        assert_eq!(read.places["avoid"], pos2(10.0, -20.0));
        assert_eq!(read.places["sim"], pos2(300.0, 41.0), "whole points");

        // A file that cannot be read: no arrangement, the graph places the
        // nodes itself.
        std::fs::write(&file, "{ not json").unwrap();
        assert_eq!(Arrangement::load(tmp.path()), Arrangement::default());
        std::fs::write(
            &file,
            r#"{"places": {"a": [1], "b": [1, 2]}, "folded": [3]}"#,
        )
        .unwrap();
        let read = Arrangement::load(tmp.path());
        assert_eq!(read.places.len(), 1);
        assert!(read.folded.is_empty());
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

        assert_eq!(
            graph.add_ready_made("safety_stop"),
            Some("safety_stop".into())
        );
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
        let planned = &graph.planned().unwrap().plan.nodes;
        let added = planned.iter().find(|node| node.name == "safety_stop");
        assert_eq!(added.unwrap().program, "use: safety_stop");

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

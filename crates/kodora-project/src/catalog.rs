//! The ready-made nodes of Kodora: `use: avoid` in robot.yaml, instead of
//! `run:` and a script of the project.
//!
//! The nodes are Python programs of the `kodora` package
//! (`python/kodora/nodes/`), run with `python -m kodora.nodes.<name>`.
//! Their cards (`catalog.yaml`, next to them) say what each node listens
//! to, publishes and can be set with, so that the window shows them before
//! the robot runs. Both are built into the program: the window and `kd`
//! know the nodes without asking Python, and "Copy into my project" writes
//! the same code as the one that runs.

use std::path::{Path, PathBuf};
use std::sync::OnceLock;

use indexmap::IndexMap;
use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::Error;
use crate::config::FILE_NAME;
use crate::edit::{self, Change, Source};

/// The cards, as written in `python/kodora/nodes/catalog.yaml`.
const CATALOG: &str = include_str!("../../../python/kodora/nodes/catalog.yaml");

/// The code of each node.
const CODE: [(&str, &str); 6] = [
    (
        "avoid",
        include_str!("../../../python/kodora/nodes/avoid.py"),
    ),
    (
        "wall_follower",
        include_str!("../../../python/kodora/nodes/wall_follower.py"),
    ),
    (
        "go_to",
        include_str!("../../../python/kodora/nodes/go_to.py"),
    ),
    (
        "patrol",
        include_str!("../../../python/kodora/nodes/patrol.py"),
    ),
    (
        "wander",
        include_str!("../../../python/kodora/nodes/wander.py"),
    ),
    (
        "safety_stop",
        include_str!("../../../python/kodora/nodes/safety_stop.py"),
    ),
];

/// A ready-made node, as its card describes it. In JSON (`kd catalog
/// --json`), without its code.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Card {
    /// What to write after `use:`.
    pub name: String,
    /// A few words, for the library: "Avoid obstacles".
    pub title: String,
    /// What it does, in a sentence or two.
    pub summary: String,
    /// The topics it listens to, by the name its code uses.
    pub inputs: IndexMap<String, Port>,
    /// The topics it publishes, by the name its code uses.
    pub outputs: IndexMap<String, Port>,
    pub params: IndexMap<String, ParamCard>,
    /// Its Python code.
    #[serde(skip)]
    pub code: &'static str,
}

/// A topic of a ready-made node.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Port {
    /// The message type: a standard message of `kodora.msgs`.
    #[serde(rename = "type")]
    pub type_name: String,
    /// What it carries.
    #[serde(default)]
    pub about: String,
}

/// A parameter of a ready-made node.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ParamCard {
    /// The value when robot.yaml does not set it.
    pub default: Value,
    /// The unit of a number: `m`, `m/s`, `rad/s`.
    #[serde(default)]
    pub unit: Option<String>,
    /// The useful range of a number.
    #[serde(default)]
    pub min: Option<f64>,
    #[serde(default)]
    pub max: Option<f64>,
    /// The values a text can take.
    #[serde(default)]
    pub choices: Vec<String>,
    /// What it changes.
    #[serde(default)]
    pub about: String,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawCard {
    title: String,
    summary: String,
    #[serde(default)]
    inputs: IndexMap<String, Port>,
    #[serde(default)]
    outputs: IndexMap<String, Port>,
    #[serde(default)]
    params: IndexMap<String, ParamCard>,
}

/// Every ready-made node, in the order of the catalog.
pub fn cards() -> &'static [Card] {
    static CARDS: OnceLock<Vec<Card>> = OnceLock::new();
    CARDS.get_or_init(|| parse(CATALOG).unwrap_or_default())
}

/// The ready-made node `name`.
pub fn card(name: &str) -> Option<&'static Card> {
    cards().iter().find(|card| card.name == name)
}

/// The Python module that runs the ready-made node `name`.
pub fn module(name: &str) -> String {
    format!("kodora.nodes.{name}")
}

/// The cards of `text`, with their code. A card without code, or code
/// without a card, is an error: the catalog and the nodes go together.
fn parse(text: &str) -> Result<Vec<Card>, String> {
    let raw: IndexMap<String, RawCard> =
        serde_saphyr::from_str(text).map_err(|err| err.to_string())?;
    let mut cards = Vec::with_capacity(raw.len());
    for (name, card) in raw {
        let code = CODE
            .iter()
            .find(|(node, _)| *node == name)
            .map(|(_, code)| *code)
            .ok_or_else(|| format!("no code for the ready-made node `{name}`"))?;
        cards.push(Card {
            name,
            title: card.title,
            summary: card.summary,
            inputs: card.inputs,
            outputs: card.outputs,
            params: card.params,
            code,
        });
    }
    if let Some((name, _)) = CODE
        .iter()
        .find(|(name, _)| !cards.iter().any(|card| card.name == *name))
    {
        return Err(format!("no card for the ready-made node `{name}`"));
    }
    Ok(cards)
}

/// The error of a `use:` that names no ready-made node.
pub fn unknown(node: &str, name: &str) -> Error {
    let names = || cards().iter().map(|card| card.name.as_str());
    let err = Error::new(
        "KD0510",
        format!("node `{node}`: Kodora has no ready-made node `{name}`"),
    );
    match kodora_core::names::did_you_mean(name, names()) {
        Some(close) => err.with_fix(format!("did you mean `use: {close}`?")),
        None => {
            let all: Vec<&str> = names().collect();
            err.with_fix(format!(
                "the ready-made nodes are: {} (see `kd catalog`)",
                all.join(", ")
            ))
        }
    }
}

/// Copies the code of the ready-made node `name` into the project in
/// `root` (`nodes/<name>.py`, or another free name), so that it can be
/// changed. Returns the file, relative to the project, as `run:` writes it.
///
/// A file of the same name with the same code is used as it is.
pub fn copy_code(root: &Path, name: &str) -> Result<String, Error> {
    let card = card(name).ok_or_else(|| unknown(name, name))?;
    let folder = root.join("nodes");
    std::fs::create_dir_all(&folder).map_err(|err| {
        Error::new(
            "KD0512",
            format!("cannot create the folder {}: {err}", folder.display()),
        )
    })?;
    let mut number = 1;
    loop {
        let file = if number == 1 {
            format!("{name}.py")
        } else {
            format!("{name}_{number}.py")
        };
        let path: PathBuf = folder.join(&file);
        match std::fs::read_to_string(&path) {
            Ok(existing) if existing == card.code => return Ok(format!("nodes/{file}")),
            Ok(_) => number += 1,
            Err(_) if path.exists() => number += 1,
            Err(_) => {
                std::fs::write(&path, card.code).map_err(|err| {
                    Error::new("KD0512", format!("cannot write {}: {err}", path.display()))
                })?;
                return Ok(format!("nodes/{file}"));
            }
        }
    }
}

/// Copies the ready-made node `name` into the project, and makes the nodes
/// `nodes` of robot.yaml run the copy (`run:` instead of `use:`). Returns
/// the file, as `run:` writes it.
pub fn copy_into_project(root: &Path, name: &str, nodes: &[String]) -> Result<String, Error> {
    let file = copy_code(root, name)?;
    let robot_yaml = root.join(FILE_NAME);
    for node in nodes {
        edit::apply_to_file(
            &robot_yaml,
            &Change::SetSource {
                node: node.clone(),
                source: Source::Run(file.clone()),
            },
        )?;
    }
    Ok(file)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_node_has_a_card_and_code() {
        let cards = parse(CATALOG).unwrap();
        let names: Vec<&str> = cards.iter().map(|card| card.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "avoid",
                "wall_follower",
                "go_to",
                "patrol",
                "wander",
                "safety_stop"
            ]
        );
        assert_eq!(cards, super::cards());
        for card in &cards {
            assert!(!card.title.is_empty() && !card.summary.is_empty());
            assert!(!card.outputs.is_empty(), "{}", card.name);
            assert!(
                card.code.contains(&format!("Node(\"{}\")", card.name)),
                "{}",
                card.name
            );
            for (param, info) in &card.params {
                assert!(
                    card.code.contains(&format!("node.param(\"{param}\"")),
                    "{}.{param}",
                    card.name
                );
                if let (Some(min), Some(max)) = (info.min, info.max) {
                    assert!(min < max, "{}.{param}", card.name);
                }
            }
        }
        assert_eq!(card("safety_stop").unwrap().inputs.len(), 2);
        assert_eq!(module("go_to"), "kodora.nodes.go_to");
    }

    #[test]
    fn unknown_nodes_get_a_suggestion() {
        let err = unknown("brain", "avoyd");
        assert_eq!(err.code, "KD0510");
        assert_eq!(err.fix.as_deref(), Some("did you mean `use: avoid`?"));
        let err = unknown("brain", "fly");
        assert!(err.fix.unwrap().contains("avoid, wall_follower"));
    }

    #[test]
    fn copies_never_replace_a_file() {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path();
        assert_eq!(copy_code(root, "avoid").unwrap(), "nodes/avoid.py");
        let code = std::fs::read_to_string(root.join("nodes/avoid.py")).unwrap();
        assert_eq!(code, card("avoid").unwrap().code);
        // The same code: used again.
        assert_eq!(copy_code(root, "avoid").unwrap(), "nodes/avoid.py");
        // Changed: kept, and the copy goes elsewhere.
        std::fs::write(root.join("nodes/avoid.py"), "# mine\n").unwrap();
        assert_eq!(copy_code(root, "avoid").unwrap(), "nodes/avoid_2.py");
        assert_eq!(
            std::fs::read_to_string(root.join("nodes/avoid.py")).unwrap(),
            "# mine\n"
        );
        assert_eq!(copy_code(root, "nope").unwrap_err().code, "KD0510");
    }

    #[test]
    fn copied_nodes_run_their_copy() {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path();
        let yaml = "name: rover\nnodes:\n  brain:\n    use: wander  # explores\n    params: { speed: 0.2 }\n  other:\n    use: wander\n";
        std::fs::write(root.join(FILE_NAME), yaml).unwrap();
        let file = copy_into_project(root, "wander", &["brain".to_owned()]).unwrap();
        assert_eq!(file, "nodes/wander.py");
        let text = std::fs::read_to_string(root.join(FILE_NAME)).unwrap();
        assert_eq!(
            text,
            "name: rover\nnodes:\n  brain:\n    run: nodes/wander.py  # explores\n    params: { speed: 0.2 }\n  other:\n    use: wander\n"
        );
        let robot = crate::config::Robot::load_from_dir(root).unwrap();
        assert_eq!(robot.nodes.len(), 2);
    }
}

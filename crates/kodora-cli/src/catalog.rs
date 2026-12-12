//! `kd catalog`: the ready-made nodes of Kodora (`use:` in robot.yaml).

use std::path::Path;

use anstyle::Style;
use kodora_project::catalog::{self, Card, ParamCard, Port};
use kodora_project::config::{Program, Robot};
use serde_json::Value;

use crate::error::CliError;
use crate::nodes::format_table;

/// What `kd catalog` does.
pub struct CatalogOptions<'a> {
    /// A node to show (or copy); all of them when `None`.
    pub name: Option<&'a str>,
    /// Copy the node into the project of the current folder.
    pub copy: bool,
    /// Print the cards in JSON (for tests).
    pub json: bool,
}

/// Lists the ready-made nodes, shows one, or copies one into the project
/// in `project`.
pub fn run(project: &Path, options: &CatalogOptions) -> Result<i32, CliError> {
    let cards: Vec<&Card> = match options.name {
        None => catalog::cards().iter().collect(),
        Some(name) => vec![catalog::card(name).ok_or_else(|| catalog::unknown(name, name))?],
    };
    match (options.name, options.copy) {
        // The command line asks for a name with `--copy`.
        (Some(name), true) => copy(project, name),
        _ if options.json => {
            // Cards are plain data: turning them into JSON cannot fail.
            let text = serde_json::to_string_pretty(&cards).unwrap_or_default();
            println!("{text}");
            Ok(0)
        }
        (Some(_), _) => {
            anstream::print!("{}", show(cards[0]));
            Ok(0)
        }
        (None, _) => {
            anstream::print!("{}", list(&cards));
            Ok(0)
        }
    }
}

/// Every node, one per line.
fn list(cards: &[&Card]) -> String {
    let rows: Vec<Vec<String>> = cards
        .iter()
        .map(|card| {
            vec![
                card.name.clone(),
                card.title.clone(),
                names(&card.inputs),
                names(&card.outputs),
            ]
        })
        .collect();
    let mut out = format_table(&["NODE", "WHAT IT DOES", "LISTENS TO", "PUBLISHES"], &rows);
    out.push_str(
        "\nUse one in robot.yaml with `use: NODE`. \
         `kd catalog NODE` tells more about it.\n",
    );
    out
}

fn names(ports: &indexmap::IndexMap<String, Port>) -> String {
    if ports.is_empty() {
        return String::from("-");
    }
    ports.keys().cloned().collect::<Vec<_>>().join(" ")
}

/// Everything about one node, and how to use it.
fn show(card: &Card) -> String {
    let bold = Style::new().bold();
    let mut out = format!(
        "{bold}{}{bold:#} (use: {})\n{}\n",
        card.title, card.name, card.summary
    );
    let ports = |title: &str, ports: &indexmap::IndexMap<String, Port>| {
        let rows: Vec<Vec<String>> = ports
            .iter()
            .map(|(name, port)| vec![name.clone(), port.type_name.clone(), port.about.clone()])
            .collect();
        format_table(&[title, "TYPE", ""], &rows)
    };
    if !card.inputs.is_empty() {
        out.push('\n');
        out.push_str(&ports("LISTENS TO", &card.inputs));
    }
    if !card.outputs.is_empty() {
        out.push('\n');
        out.push_str(&ports("PUBLISHES", &card.outputs));
    }
    if !card.params.is_empty() {
        let rows: Vec<Vec<String>> = card
            .params
            .iter()
            .map(|(name, param)| {
                vec![
                    name.clone(),
                    default(param),
                    range(param),
                    param.about.clone(),
                ]
            })
            .collect();
        out.push('\n');
        out.push_str(&format_table(&["PARAMETER", "DEFAULT", "RANGE", ""], &rows));
    }
    out.push_str(&format!(
        "\nAdd it to robot.yaml:\n\n  nodes:\n    {name}:\n      use: {name}\n\n\
         To change its code, copy it into your project: kd catalog {name} --copy\n",
        name = card.name
    ));
    out
}

/// The default value of a parameter, with its unit.
fn default(param: &ParamCard) -> String {
    let value = match &param.default {
        Value::String(text) => text.clone(),
        other => other.to_string(),
    };
    match &param.unit {
        Some(unit) => format!("{value} {unit}"),
        None => value,
    }
}

/// The useful values of a parameter: `0.1 to 3` or `left, right`.
fn range(param: &ParamCard) -> String {
    if !param.choices.is_empty() {
        return param.choices.join(", ");
    }
    match (param.min, param.max) {
        (Some(min), Some(max)) => format!("{min} to {max}"),
        (Some(min), None) => format!("from {min}"),
        (None, Some(max)) => format!("up to {max}"),
        (None, None) => String::from("-"),
    }
}

/// Copies the node `name` into the project, and makes the nodes that use
/// it run the copy.
fn copy(project: &Path, name: &str) -> Result<i32, CliError> {
    let robot = Robot::load_from_dir(project)?;
    let users: Vec<String> = robot
        .nodes
        .iter()
        .filter(|node| node.program == Program::ReadyMade(name.to_owned()))
        .map(|node| node.name.clone())
        .collect();
    let file = catalog::copy_into_project(&robot.root, name, &users)?;
    println!("Copied `{name}` to {file}: change it as you like.");
    if users.is_empty() {
        println!("No node of robot.yaml uses `{name}`: run it with `run: {file}`.");
    }
    for user in users {
        println!("Node `{user}` now runs {file} (robot.yaml changed).");
    }
    Ok(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plain(text: String) -> String {
        anstream::adapter::strip_str(&text).to_string()
    }

    /// Whether `text` has a line made of these words (spaces ignored).
    fn has_row(text: &str, words: &[&str]) -> bool {
        text.lines()
            .any(|line| line.split_whitespace().collect::<Vec<_>>() == words)
    }

    #[test]
    fn lists_every_node() {
        let cards: Vec<&Card> = catalog::cards().iter().collect();
        let text = plain(list(&cards));
        assert!(text.starts_with("NODE"), "{text}");
        assert!(
            has_row(
                &text,
                &[
                    "safety_stop",
                    "Safety",
                    "stop",
                    "cmd_vel/in",
                    "scan",
                    "cmd_vel"
                ]
            ),
            "{text}"
        );
        assert!(text.contains("use: NODE"), "{text}");
    }

    #[test]
    fn shows_a_node_and_how_to_use_it() {
        let text = plain(show(catalog::card("wall_follower").unwrap()));
        assert!(
            text.starts_with("Follow a wall (use: wall_follower)"),
            "{text}"
        );
        assert!(
            has_row(&text, &["scan", "LaserScan", "the", "lidar"]),
            "{text}"
        );
        let side = [
            "side", "right", "left,", "right", "the", "side", "of", "the", "wall",
        ];
        assert!(has_row(&text, &side), "{text}");
        let distance = [
            "distance", "0.5", "m", "0.2", "to", "2", "distance", "kept", "from", "the", "wall",
        ];
        assert!(has_row(&text, &distance), "{text}");
        assert!(text.contains("      use: wall_follower\n"), "{text}");
        assert!(text.contains("kd catalog wall_follower --copy"), "{text}");
    }

    #[test]
    fn copies_into_the_project() {
        let tmp = tempfile::tempdir().unwrap();
        std::fs::write(
            tmp.path().join("robot.yaml"),
            "name: rover\nnodes:\n  brain:\n    use: avoid\n",
        )
        .unwrap();
        let options = CatalogOptions {
            name: Some("avoid"),
            copy: true,
            json: false,
        };
        assert_eq!(run(tmp.path(), &options).unwrap(), 0);
        let robot = Robot::load_from_dir(tmp.path()).unwrap();
        assert_eq!(robot.nodes[0].program.label(), "nodes/avoid.py");
        let err = run(
            tmp.path(),
            &CatalogOptions {
                name: Some("avod"),
                ..options
            },
        )
        .unwrap_err();
        assert_eq!(err.fix.as_deref(), Some("did you mean `use: avoid`?"));
    }
}

//! `kd param`: see and change the parameters of the running robot.

use std::path::Path;

use kodora_core::graph::{Graph, NodeInfo};
use kodora_core::names::did_you_mean;
use serde_json::{Map, Value as Json};

use crate::error::CliError;
use crate::live;
use crate::nodes::format_table;

/// Prints the parameters of the robot running in the project containing
/// `dir`. `all` also shows those of the hidden tool nodes.
pub fn list(dir: &Path, all: bool) -> Result<i32, CliError> {
    let node = live::connect("param", dir)?;
    let graph = Graph::watch(&node)?;
    let nodes: Vec<NodeInfo> = graph
        .nodes()
        .into_iter()
        .filter(|node| all || !node.is_hidden())
        .collect();
    let rows = rows(&nodes);
    if rows.is_empty() {
        println!("No node has parameters.");
        return Ok(0);
    }
    anstream::print!("{}", format_table(&["PARAMETER", "VALUE"], &rows));
    Ok(0)
}

/// One row per parameter: `node.param`, value.
fn rows(nodes: &[NodeInfo]) -> Vec<Vec<String>> {
    nodes
        .iter()
        .flat_map(|node| {
            node.params
                .iter()
                .map(|(param, value)| vec![format!("{}.{param}", node.name), value.to_string()])
        })
        .collect()
}

/// Prints the value of a parameter, written `node.param`.
pub fn get(dir: &Path, path: &str) -> Result<i32, CliError> {
    let (node_name, param) = split(path)?;
    let node = live::connect("param", dir)?;
    let graph = Graph::watch(&node)?;
    let nodes = graph.nodes();
    let targets = find_nodes(&nodes, node_name)?;
    let value = targets[0]
        .params
        .get(param)
        .ok_or_else(|| unknown_param(targets[0], param))?;
    println!("{value}");
    Ok(0)
}

/// Changes a parameter, written `node.param`, to `value` (in YAML).
pub fn set(dir: &Path, path: &str, value: &str) -> Result<i32, CliError> {
    let (node_name, param) = split(path)?;
    let value: Json = serde_saphyr::from_str(value).map_err(|err| {
        CliError::new("KD0910", format!("cannot read the value `{value}`: {err}"))
            .with_fix("write a number (0.5), text (fast), true or false, or a list ([1, 2])")
    })?;
    let node = live::connect("param", dir)?;
    let graph = Graph::watch(&node)?;
    let nodes = graph.nodes();
    for target in find_nodes(&nodes, node_name)? {
        let before = target.params.get(param);
        let mut change = Map::new();
        change.insert(param.to_owned(), value.clone());
        let now = node.set_params_of(target, change)?;
        let after = now.get(param).unwrap_or(&value);
        match before {
            Some(before) if before != after => {
                println!("{node_name}.{param}: {before} → {after}");
            }
            _ => println!("{node_name}.{param}: {after}"),
        }
    }
    println!("(changed while the robot runs: robot.yaml is not modified)");
    Ok(0)
}

/// `avoid.speed` as (`avoid`, `speed`).
fn split(path: &str) -> Result<(&str, &str), CliError> {
    path.split_once('.')
        .filter(|(node, param)| !node.is_empty() && !param.is_empty())
        .ok_or_else(|| {
            CliError::new(
                "KD0909",
                format!("`{path}` does not say which node the parameter belongs to"),
            )
            .with_fix("write the node, a dot and the parameter, for example `avoid.speed`")
        })
}

/// The running nodes named `name` (several nodes may share a name).
fn find_nodes<'a>(nodes: &'a [NodeInfo], name: &str) -> Result<Vec<&'a NodeInfo>, CliError> {
    let found: Vec<&NodeInfo> = nodes.iter().filter(|node| node.name == name).collect();
    if !found.is_empty() {
        return Ok(found);
    }
    let visible = || {
        nodes
            .iter()
            .filter(|node| !node.is_hidden())
            .map(|node| node.name.as_str())
    };
    let err = CliError::new("KD0908", format!("no node named `{name}` is running"));
    Err(match did_you_mean(name, visible()) {
        Some(close) => err.with_fix(format!("did you mean `{close}`?")),
        None => {
            let names: Vec<String> = visible().map(|name| format!("`{name}`")).collect();
            err.with_fix(format!("the running nodes are: {}", names.join(", ")))
        }
    })
}

fn unknown_param(node: &NodeInfo, param: &str) -> CliError {
    let known = || node.params.keys().map(String::as_str);
    let err = CliError::new(
        "KD0906",
        format!("node `{}` has no parameter `{param}`", node.name),
    );
    match did_you_mean(param, known()) {
        Some(close) => err.with_fix(format!("did you mean `{}.{close}`?", node.name)),
        None if node.params.is_empty() => err.with_fix(format!(
            "node `{}` has no parameters; declare them under `params:` in robot.yaml",
            node.name
        )),
        None => {
            let names: Vec<String> = known().map(|name| format!("`{name}`")).collect();
            err.with_fix(format!("its parameters are {}", names.join(", ")))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn node(name: &str, params: Json) -> NodeInfo {
        let Json::Object(params) = params else {
            panic!("not an object");
        };
        NodeInfo {
            name: name.to_owned(),
            params: params.into_iter().collect(),
            ..NodeInfo::default()
        }
    }

    #[test]
    fn parameters_are_listed_as_node_dot_param() {
        let nodes = [
            node("avoid", json!({"speed": 0.3, "label": "fast"})),
            node("sim", json!({})),
        ];
        assert_eq!(
            rows(&nodes),
            [["avoid.label", "\"fast\""], ["avoid.speed", "0.3"]]
        );
    }

    #[test]
    fn names_are_checked_with_suggestions() {
        assert_eq!(split("avoid.speed").unwrap(), ("avoid", "speed"));
        assert_eq!(split("speed").unwrap_err().code, "KD0909");
        assert_eq!(split("avoid.").unwrap_err().code, "KD0909");

        let nodes = [
            node("avoid", json!({"speed": 0.3})),
            node("_kd_x", json!({})),
        ];
        let err = find_nodes(&nodes, "avod").unwrap_err();
        assert_eq!(err.code, "KD0908");
        assert_eq!(err.fix.unwrap(), "did you mean `avoid`?");
        let err = find_nodes(&nodes, "lidar").unwrap_err();
        assert_eq!(err.fix.unwrap(), "the running nodes are: `avoid`");

        let err = unknown_param(&nodes[0], "sped");
        assert_eq!(err.code, "KD0906");
        assert_eq!(err.fix.unwrap(), "did you mean `avoid.speed`?");
    }
}

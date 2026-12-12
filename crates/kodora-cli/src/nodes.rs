//! `kd node list`: the nodes of the running robot.

use anstyle::Style;
use kodora_core::graph::{Graph, NodeInfo, host_name};

use crate::error::CliError;
use crate::live::{self, Target};

/// Prints the nodes of the robot that `target` names.
/// `all` also shows the hidden tool nodes (`_…`); `json` prints their
/// descriptions in JSON instead of a table.
pub fn list(target: &Target, all: bool, json: bool) -> Result<i32, CliError> {
    let node = live::connect("node", target)?;
    let graph = Graph::watch(&node)?;
    let nodes: Vec<NodeInfo> = graph
        .nodes()
        .into_iter()
        .filter(|node| all || !node.is_hidden())
        .collect();
    if json {
        // Descriptions are plain data: turning them into JSON cannot fail.
        println!(
            "{}",
            serde_json::to_string_pretty(&nodes).unwrap_or_default()
        );
        return Ok(0);
    }
    if nodes.is_empty() {
        println!("No node is running.");
        return Ok(0);
    }
    anstream::print!("{}", table(&nodes, &host_name()));
    Ok(0)
}

/// The nodes as a table. The computer of each node is shown only when one
/// of them runs on another computer than `this_host`.
pub fn table(nodes: &[NodeInfo], this_host: &str) -> String {
    let topics = |infos: &[kodora_core::graph::TopicInfo]| {
        let names: Vec<&str> = infos.iter().map(|info| info.topic.as_str()).collect();
        if names.is_empty() {
            String::from("-")
        } else {
            names.join(" ")
        }
    };
    let show_services = nodes.iter().any(|node| !node.services.is_empty());
    let show_host = nodes.iter().any(|node| node.host != this_host);
    let mut header = vec!["NODE", "PROGRAM", "PUBLISHES", "LISTENS TO"];
    if show_services {
        header.push("SERVICES");
    }
    if show_host {
        header.push("COMPUTER");
    }
    let rows: Vec<Vec<String>> = nodes
        .iter()
        .map(|node| {
            let mut row = vec![
                node.name.clone(),
                node.program.clone(),
                topics(&node.publishers),
                topics(&node.subscribers),
            ];
            if show_services {
                let names: Vec<&str> = node.services.iter().map(|s| s.name.as_str()).collect();
                row.push(if names.is_empty() {
                    String::from("-")
                } else {
                    names.join(" ")
                });
            }
            if show_host {
                row.push(node.host.clone());
            }
            row
        })
        .collect();
    format_table(&header, &rows)
}

/// Lines up `rows` under a bold `header`, two spaces between columns.
pub fn format_table(header: &[&str], rows: &[Vec<String>]) -> String {
    let mut widths: Vec<usize> = header.iter().map(|title| title.chars().count()).collect();
    for row in rows {
        for (width, cell) in widths.iter_mut().zip(row) {
            *width = (*width).max(cell.chars().count());
        }
    }
    let line = |cells: Vec<String>| {
        let last = cells.len().saturating_sub(1);
        let mut text = String::new();
        for (i, (cell, width)) in cells.iter().zip(&widths).enumerate() {
            text.push_str(cell);
            if i < last {
                let padding = width - cell.chars().count() + 2;
                text.push_str(&" ".repeat(padding));
            }
        }
        text.push('\n');
        text
    };
    let bold = Style::new().bold();
    let mut out = format!(
        "{bold}{}{bold:#}",
        line(header.iter().map(|title| (*title).to_owned()).collect()).trim_end()
    );
    out.push('\n');
    for row in rows {
        out.push_str(&line(row.clone()));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use kodora_core::graph::TopicInfo;

    fn topic(name: &str) -> TopicInfo {
        TopicInfo {
            topic: name.to_owned(),
            type_name: "Twist".to_owned(),
            signature: String::new(),
        }
    }

    fn node(name: &str, program: &str, host: &str) -> NodeInfo {
        NodeInfo {
            name: name.to_owned(),
            id: String::new(),
            program: program.to_owned(),
            pid: 1,
            host: host.to_owned(),
            version: String::new(),
            publishers: vec![],
            subscribers: vec![],
            ..NodeInfo::default()
        }
    }

    /// The table without its styles (bold header).
    fn plain(text: &str) -> String {
        let bold = Style::new().bold();
        text.replace(&bold.render().to_string(), "")
            .replace(&bold.render_reset().to_string(), "")
    }

    #[test]
    fn nodes_are_lined_up() {
        let mut avoid = node("avoid", "nodes/avoid.py", "pc");
        avoid.publishers.push(topic("/cmd_vel"));
        avoid.subscribers.push(topic("/scan"));
        let mut sim = node("sim", "simulator", "pc");
        sim.publishers = vec![topic("/scan"), topic("/odom")];
        let text = plain(&table(&[avoid, sim], "pc"));
        assert_eq!(
            text,
            "NODE   PROGRAM         PUBLISHES    LISTENS TO\n\
             avoid  nodes/avoid.py  /cmd_vel     /scan\n\
             sim    simulator       /scan /odom  -\n"
        );
    }

    #[test]
    fn services_are_shown_when_a_node_offers_one() {
        let mut sim = node("sim", "simulator", "pc");
        let empty = kodora_core::graph::TypeInfo {
            type_name: "Empty".to_owned(),
            signature: String::new(),
        };
        sim.services.push(kodora_core::graph::ServiceInfo {
            name: "/sim/reset".to_owned(),
            request: empty.clone(),
            response: empty,
        });
        let text = plain(&table(&[node("avoid", "a.py", "pc"), sim], "pc"));
        assert_eq!(
            text,
            "NODE   PROGRAM    PUBLISHES  LISTENS TO  SERVICES\n\
             avoid  a.py       -          -           -\n\
             sim    simulator  -          -           /sim/reset\n"
        );
    }

    #[test]
    fn the_computer_is_shown_when_nodes_run_elsewhere() {
        let nodes = [node("avoid", "a.py", "pc"), node("lidar", "l.py", "robot")];
        let text = plain(&table(&nodes, "pc"));
        assert!(text.starts_with("NODE   PROGRAM  PUBLISHES  LISTENS TO  COMPUTER\n"));
        assert!(text.ends_with("lidar  l.py     -          -           robot\n"));
    }
}

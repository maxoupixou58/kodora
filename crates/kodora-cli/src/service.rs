//! `kd service`: see and call the services of the running robot.

use std::path::Path;
use std::time::Duration;

use kodora_core::graph::{Graph, NodeInfo, ServiceInfo};
use kodora_core::names::normalize_service;
use kodora_core::service::unknown_service;
use kodora_core::signature::parse_signature;
use kodora_core::text;

use crate::error::CliError;
use crate::live;
use crate::nodes::format_table;
use crate::topic::parse_message;

/// Prints the services offered by the robot running in the project
/// containing `dir`. `all` also shows those of the hidden tool nodes.
pub fn list(dir: &Path, all: bool) -> Result<i32, CliError> {
    let node = live::connect("service", dir)?;
    let graph = Graph::watch(&node)?;
    let nodes: Vec<NodeInfo> = graph
        .nodes()
        .into_iter()
        .filter(|node| all || !node.is_hidden())
        .collect();
    let rows = rows(&nodes);
    if rows.is_empty() {
        println!("No service is offered.");
        return Ok(0);
    }
    anstream::print!(
        "{}",
        format_table(&["SERVICE", "REQUEST", "ANSWER", "NODE"], &rows)
    );
    Ok(0)
}

/// One row per service: name, request type, answer type, node.
fn rows(nodes: &[NodeInfo]) -> Vec<Vec<String>> {
    let mut rows: Vec<Vec<String>> = nodes
        .iter()
        .flat_map(|node| {
            node.services.iter().map(|service| {
                vec![
                    service.name.clone(),
                    service.request.type_name.clone(),
                    service.response.type_name.clone(),
                    node.name.clone(),
                ]
            })
        })
        .collect();
    rows.sort();
    rows
}

/// Options of `kd service call`.
pub struct CallOptions {
    /// The request in YAML; `None` sends a request whose fields are all 0.
    pub request: Option<String>,
    /// How long to wait for the answer.
    pub timeout: Duration,
}

/// Calls `service` and prints its answer.
pub fn call(dir: &Path, service: &str, options: &CallOptions) -> Result<i32, CliError> {
    let service = normalize_service(service)?;
    let node = live::connect("service", dir)?;
    let graph = Graph::watch(&node)?;
    let nodes = graph.nodes();
    let Some(info) = find(&nodes, &service) else {
        return Err(unknown_service(&service, &nodes).into());
    };
    let request = parse_signature(&info.request.signature)?;
    let value = parse_message(&request, options.request.as_deref())?;
    let answer = node.call(&service, &request, &value, options.timeout)?;
    let (schema, value) = answer.decode()?;
    if schema.fields().is_empty() {
        anstream::println!(
            "Called {service}: done (`{}` answered {}).",
            answer.node,
            schema.name()
        );
    } else {
        anstream::println!(
            "Answer of {service} ({} from `{}`):",
            schema.name(),
            answer.node
        );
        anstream::print!("{}", text::to_text(&schema, &value, None));
    }
    Ok(0)
}

fn find<'a>(nodes: &'a [NodeInfo], service: &str) -> Option<&'a ServiceInfo> {
    nodes
        .iter()
        .flat_map(|node| &node.services)
        .find(|info| info.name == service)
}

#[cfg(test)]
mod tests {
    use super::*;
    use kodora_core::graph::TypeInfo;
    use kodora_core::msgs::{Empty, Message, Vector3};

    fn node(name: &str, services: &[&str]) -> NodeInfo {
        let empty = Empty::schema();
        let vector = Vector3::schema();
        let services = services
            .iter()
            .map(|service| ServiceInfo {
                name: (*service).to_owned(),
                request: TypeInfo {
                    type_name: "Empty".to_owned(),
                    signature: empty.full_signature(),
                },
                response: TypeInfo {
                    type_name: "Vector3".to_owned(),
                    signature: vector.full_signature(),
                },
            })
            .collect();
        serde_json::from_value::<NodeInfo>(serde_json::json!({"name": name, "id": "1"}))
            .map(|info| NodeInfo { services, ..info })
            .unwrap()
    }

    #[test]
    fn services_are_listed_by_name() {
        let nodes = [
            node("sim", &["/sim/reset"]),
            node("arm", &["/arm/home", "/a"]),
        ];
        let rows = rows(&nodes);
        let names: Vec<&str> = rows.iter().map(|row| row[0].as_str()).collect();
        assert_eq!(names, ["/a", "/arm/home", "/sim/reset"]);
        assert_eq!(rows[2], ["/sim/reset", "Empty", "Vector3", "sim"]);
        assert!(find(&nodes, "/arm/home").is_some());
        assert!(find(&nodes, "/arm/homes").is_none());
    }
}

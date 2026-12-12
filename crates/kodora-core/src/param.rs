//! Parameters: values of a node that the tools can read and change while
//! it runs (`kd param set avoid.speed 0.5`, the window).
//!
//! Only declared parameters exist: those of `robot.yaml` (`params:`) and
//! those a node declares with a default value. A new value must be of the
//! same kind as the current one; an integer is accepted for a number.
//!
//! Each node answers a Zenoh queryable on `kd/@param/<name>/<id>`: a query
//! with the JSON payload `{"set": {"speed": 0.5}}` changes parameters, and
//! the answer is the JSON of all the node's parameters. The current values
//! are also part of the node's description ([`NodeInfo::params`]).

use std::collections::BTreeMap;
use std::sync::Arc;
use std::time::Duration;

use serde::{Deserialize, Serialize};
use serde_json::{Map, Value as Json};
use zenoh::Wait;

use crate::error::{Error, Result};
use crate::graph::{NodeInfo, Presence};
use crate::names::{check_param_name, did_you_mean};
use crate::node::Node;

/// How long a tool waits for a node to apply new parameter values.
const SET_TIMEOUT: Duration = Duration::from_secs(2);

/// Zenoh key of the parameters of a node.
pub(crate) fn param_key(name: &str, id: &str) -> String {
    format!("kd/@param/{name}/{id}")
}

/// The parameters of a node, and the changes made by tools that the node
/// has not seen yet.
#[derive(Debug, Default)]
pub(crate) struct ParamTable {
    values: BTreeMap<String, Json>,
    changes: Vec<(String, Json)>,
}

impl ParamTable {
    pub(crate) fn values(&self) -> &BTreeMap<String, Json> {
        &self.values
    }

    /// Declares `name` with `default`, unless it exists already (from
    /// `robot.yaml`): its value is then kept, if of the same kind.
    fn declare(&mut self, name: &str, default: Json) -> Result<Json, ParamFailure> {
        let value = match self.values.get(name) {
            Some(current) => convert(name, &default, current.clone())?,
            None => default,
        };
        self.values.insert(name.to_owned(), value.clone());
        Ok(value)
    }

    fn get(&self, name: &str) -> Result<Json, ParamFailure> {
        self.values
            .get(name)
            .cloned()
            .ok_or_else(|| self.unknown(name))
    }

    /// Sets the parameters in `new`, all or none.
    fn set(&mut self, new: Map<String, Json>) -> Result<Vec<(String, Json)>, ParamFailure> {
        let mut checked = Vec::with_capacity(new.len());
        for (name, value) in new {
            let current = self.values.get(&name).ok_or_else(|| self.unknown(&name))?;
            let value = convert(&name, current, value)?;
            checked.push((name, value));
        }
        for (name, value) in &checked {
            self.values.insert(name.clone(), value.clone());
        }
        Ok(checked)
    }

    fn unknown(&self, name: &str) -> ParamFailure {
        ParamFailure::Unknown {
            param: name.to_owned(),
            known: self.values.keys().cloned().collect(),
        }
    }
}

/// `value` as the node `node` would take it for its parameter `name`,
/// whose value is `current`: converted to the same kind (an integer
/// becomes a number), or the error the node would answer (KD0907). Tools
/// check a value with it before they save it.
///
/// ```
/// use kodora_core::check_param_value;
/// use serde_json::json;
///
/// assert_eq!(check_param_value("avoid", "speed", &json!(0.3), json!(1)).unwrap(), json!(1.0));
/// let error = check_param_value("avoid", "speed", &json!(0.3), json!("fast")).unwrap_err();
/// assert_eq!(error.code(), "KD0907");
/// ```
pub fn check_param_value(node: &str, name: &str, current: &Json, value: Json) -> Result<Json> {
    convert(name, current, value).map_err(|failure| failure.into_error(node))
}

/// `value`, converted to the kind of `current` (an integer becomes a
/// number), or why it cannot be.
fn convert(name: &str, current: &Json, value: Json) -> Result<Json, ParamFailure> {
    let wrong = |value: &Json| ParamFailure::WrongType {
        param: name.to_owned(),
        expected: format!("{} (it is {current})", kind(current)),
        got: format!("{} {value}", kind(value)),
    };
    match (current, &value) {
        // A parameter declared without value takes anything.
        (Json::Null, _) => Ok(value),
        (Json::Number(now), Json::Number(new)) if now.is_f64() => {
            new.as_f64().map(Json::from).ok_or_else(|| wrong(&value))
        }
        (Json::Number(_), Json::Number(new)) if new.is_f64() => Err(wrong(&value)),
        (Json::Number(_), Json::Number(_))
        | (Json::Bool(_), Json::Bool(_))
        | (Json::String(_), Json::String(_))
        | (Json::Array(_), Json::Array(_))
        | (Json::Object(_), Json::Object(_)) => Ok(value),
        _ => Err(wrong(&value)),
    }
}

/// The kind of a value, for error messages.
fn kind(value: &Json) -> &'static str {
    match value {
        Json::Null => "nothing",
        Json::Bool(_) => "true or false",
        Json::Number(number) if number.is_f64() => "a number",
        Json::Number(_) => "an integer",
        Json::String(_) => "text",
        Json::Array(_) => "a list",
        Json::Object(_) => "a table",
    }
}

/// Why parameters could not be read or changed, as sent to tools in JSON.
#[derive(Debug, Serialize, Deserialize)]
#[serde(tag = "code")]
enum ParamFailure {
    #[serde(rename = "KD0906")]
    Unknown { param: String, known: Vec<String> },
    #[serde(rename = "KD0907")]
    WrongType {
        param: String,
        expected: String,
        got: String,
    },
}

impl ParamFailure {
    fn into_error(self, node: &str) -> Error {
        match self {
            ParamFailure::Unknown { param, known } => {
                let hint = if let Some(close) =
                    did_you_mean(&param, known.iter().map(String::as_str))
                {
                    format!("Fix: did you mean `{close}`?")
                } else if known.is_empty() {
                    format!(
                        "Fix: node `{node}` has no parameters; declare them under `params:` \
                         in robot.yaml, or in the node with `node.param(\"{param}\", <default value>)`."
                    )
                } else {
                    let known: Vec<String> = known.iter().map(|name| format!("`{name}`")).collect();
                    format!("Fix: its parameters are {}.", known.join(", "))
                };
                Error::UnknownParam {
                    node: node.to_owned(),
                    param,
                    hint,
                }
            }
            ParamFailure::WrongType {
                param,
                expected,
                got,
            } => Error::WrongParamType {
                node: node.to_owned(),
                param,
                expected,
                got,
            },
        }
    }
}

/// What a tool asks a node.
#[derive(Debug, Default, Serialize, Deserialize)]
struct ParamRequest {
    /// New values; nothing means "only tell me the values".
    #[serde(default)]
    set: Map<String, Json>,
}

/// Answers the tools' queries about the parameters of the node.
pub(crate) fn serve(
    session: &zenoh::Session,
    presence: &Arc<Presence>,
    name: &str,
    id: &str,
) -> Result<zenoh::query::Queryable<()>> {
    let key = param_key(name, id);
    let presence = Arc::clone(presence);
    let reply_key = key.clone();
    let queryable = session
        .declare_queryable(key)
        .callback(move |query| {
            let request: ParamRequest = query
                .payload()
                .and_then(|payload| serde_json::from_slice(&payload.to_bytes()).ok())
                .unwrap_or_default();
            let result = if request.set.is_empty() {
                Ok(presence.params(|table| table.values().clone()))
            } else {
                set_from_tool(&presence, request.set)
            };
            // Serializing JSON values cannot fail. A tool that stopped
            // waiting is not a problem of this node.
            let _ = match result {
                Ok(values) => query
                    .reply(&reply_key, serde_json::to_vec(&values).unwrap_or_default())
                    .wait(),
                Err(failure) => query
                    .reply_err(serde_json::to_vec(&failure).unwrap_or_default())
                    .wait(),
            };
        })
        .wait()?;
    Ok(queryable)
}

fn set_from_tool(
    presence: &Presence,
    new: Map<String, Json>,
) -> Result<BTreeMap<String, Json>, ParamFailure> {
    let values = presence.params(|table| {
        let changed = table.set(new)?;
        table.changes.extend(changed);
        Ok(table.values().clone())
    })?;
    presence.announce();
    Ok(values)
}

impl Node {
    /// Declares the parameter `name` with a `default` value, and returns its
    /// value: the one from `robot.yaml` when there is one (it must be of
    /// the same kind as `default`), else `default`.
    pub fn declare_param(&self, name: &str, default: Json) -> Result<Json> {
        check_param_name(name)?;
        let value = self
            .presence()
            .params(|table| table.declare(name, default))
            .map_err(|failure| failure.into_error(self.name()))?;
        self.presence().announce();
        Ok(value)
    }

    /// The current value of the parameter `name`.
    pub fn param(&self, name: &str) -> Result<Json> {
        self.presence()
            .params(|table| table.get(name))
            .map_err(|failure| failure.into_error(self.name()))
    }

    /// Changes the parameter `name` (it must be declared, and `value` of the
    /// same kind as its current value). Returns the value stored.
    pub fn set_param(&self, name: &str, value: Json) -> Result<Json> {
        let mut new = Map::new();
        new.insert(name.to_owned(), value);
        let mut changed = self
            .presence()
            .params(|table| table.set(new))
            .map_err(|failure| failure.into_error(self.name()))?;
        self.presence().announce();
        Ok(changed.pop().map(|(_, value)| value).unwrap_or_default())
    }

    /// All the parameters and their current values.
    pub fn params(&self) -> BTreeMap<String, Json> {
        self.presence().params(|table| table.values().clone())
    }

    /// The parameters changed by tools since the last call, in order, with
    /// their new value. A node calls it to react to changes.
    pub fn param_changes(&self) -> Vec<(String, Json)> {
        self.presence()
            .params(|table| std::mem::take(&mut table.changes))
    }

    /// Changes parameters of another node (seen in a [`Graph`]), as a tool
    /// does. All are changed, or none. Returns all the parameters of that
    /// node, with their new values.
    ///
    /// [`Graph`]: crate::graph::Graph
    pub fn set_params_of(
        &self,
        node: &NodeInfo,
        values: Map<String, Json>,
    ) -> Result<BTreeMap<String, Json>> {
        let request = serde_json::to_vec(&ParamRequest { set: values }).unwrap_or_default();
        let replies = self
            .session()
            .get(param_key(&node.name, &node.id))
            .payload(request)
            .timeout(SET_TIMEOUT)
            .wait()?;
        let reply = replies.recv().map_err(|_| {
            Error::Transport(format!(
                "node `{}` did not answer (it may have stopped)",
                node.name
            ))
        })?;
        match reply.result() {
            Ok(sample) => serde_json::from_slice(&sample.payload().to_bytes())
                .map_err(|err| Error::Transport(format!("unreadable answer: {err}"))),
            Err(error) => {
                let payload = error.payload().to_bytes();
                Err(match serde_json::from_slice::<ParamFailure>(&payload) {
                    Ok(failure) => failure.into_error(&node.name),
                    Err(_) => Error::Transport(format!(
                        "node `{}`: {}",
                        node.name,
                        String::from_utf8_lossy(&payload)
                    )),
                })
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn table(values: Json) -> ParamTable {
        let Json::Object(values) = values else {
            panic!("not an object");
        };
        ParamTable {
            values: values.into_iter().collect(),
            changes: Vec::new(),
        }
    }

    fn set(table: &mut ParamTable, values: Json) -> Result<Vec<(String, Json)>, ParamFailure> {
        let Json::Object(values) = values else {
            panic!("not an object");
        };
        table.set(values)
    }

    #[test]
    fn robot_yaml_values_win_over_defaults() {
        let mut params = table(json!({"speed": 0.5, "count": 3}));
        assert_eq!(params.declare("speed", json!(0.3)).unwrap(), json!(0.5));
        assert_eq!(
            params.declare("label", json!("fast")).unwrap(),
            json!("fast")
        );
        // `speed: 1` in robot.yaml for a number parameter.
        let mut params = table(json!({"speed": 1}));
        assert_eq!(params.declare("speed", json!(0.3)).unwrap(), json!(1.0));
        assert!(params.values()["speed"].is_f64());
        // Text in robot.yaml for a number parameter.
        let mut params = table(json!({"speed": "fast"}));
        let err = params.declare("speed", json!(0.3)).unwrap_err();
        assert!(matches!(err, ParamFailure::WrongType { .. }), "{err:?}");
    }

    #[test]
    fn values_keep_their_kind() {
        let mut params = table(json!({
            "speed": 0.3, "count": 3, "on": true, "label": "a", "gains": [1.0], "any": null
        }));
        let changed = set(&mut params, json!({"speed": 1, "count": 4, "any": "x"})).unwrap();
        assert_eq!(changed.len(), 3);
        assert!(params.values()["speed"].is_f64());
        assert_eq!(params.values()["any"], json!("x"));
        for wrong in [
            json!({"speed": "fast"}),
            json!({"count": 0.5}),
            json!({"on": 1}),
            json!({"label": 2}),
            json!({"gains": 1.0}),
        ] {
            assert!(set(&mut params, wrong.clone()).is_err(), "{wrong}");
        }
        let Err(ParamFailure::WrongType { expected, got, .. }) =
            set(&mut params, json!({"speed": "fast"}))
        else {
            panic!("expected a wrong type");
        };
        assert_eq!(expected, "a number (it is 1.0)");
        assert_eq!(got, "text \"fast\"");
    }

    #[test]
    fn a_failed_change_changes_nothing() {
        let mut params = table(json!({"a": 1, "b": 2}));
        assert!(set(&mut params, json!({"a": 5, "b": "x"})).is_err());
        assert_eq!(params.values()["a"], json!(1));
        let err = set(&mut params, json!({"c": 1})).unwrap_err();
        let ParamFailure::Unknown { known, .. } = &err else {
            panic!("{err:?}");
        };
        assert_eq!(known, &["a", "b"]);
    }

    #[test]
    fn unknown_parameters_suggest_close_names() {
        let close = ParamFailure::Unknown {
            param: "sped".into(),
            known: vec!["speed".into(), "safe_distance".into()],
        };
        let message = close.into_error("avoid").to_string();
        assert!(message.contains("did you mean `speed`?"), "{message}");

        let none = ParamFailure::Unknown {
            param: "speed".into(),
            known: vec![],
        };
        let message = none.into_error("talker").to_string();
        assert!(
            message.contains("node `talker` has no parameters"),
            "{message}"
        );
    }
}

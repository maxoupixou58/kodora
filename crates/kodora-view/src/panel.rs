//! The panel of the node selected in the graph: its parameters, which can
//! be changed while the robot runs, and its services, which can be called.

use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;
use std::time::Duration;

use eframe::egui::{self, Key, RichText, TextEdit};
use kodora_core::diagnose::Warning;
use kodora_core::graph::{NodeInfo, ServiceInfo};
use kodora_core::msgs::{Empty, Message};
use kodora_core::{Node, text};
use kodora_project::catalog;
use kodora_project::config::{NodeConfig, Program};
use kodora_project::edit::Change;
use serde_json::{Map, Value as Json};

use crate::graph_edit::ProjectGraph;
use crate::style::{ERROR, GOOD, MUTED, WARNING};

/// How long a service called from the window may take, as in
/// `kd service call`.
const CALL_TIMEOUT: Duration = Duration::from_secs(5);

/// What the window asked a node, done in the background so that the
/// window never freezes.
struct Job {
    /// What is being done, shown while waiting: "setting speed".
    doing: String,
    result: Arc<Mutex<Option<Result<String, String>>>>,
}

#[derive(Default)]
pub struct NodePanel {
    /// The node shown; the rest belongs to it.
    node: String,
    /// What is typed in the fields being edited, by parameter.
    edits: HashMap<String, String>,
    job: Option<Job>,
    /// "Remove the node" was clicked: it asks once more.
    removing: bool,
}

/// What the user did in the panel.
#[derive(Debug, Clone, PartialEq)]
pub enum PanelAction {
    Close,
    /// Open this file in the Code tab.
    OpenFile(PathBuf),
}

impl NodePanel {
    /// Shows the node `info`. `live` is the window's connection while the
    /// robot runs; `project`, the project, when the node can be changed in
    /// robot.yaml.
    pub fn show(
        &mut self,
        ui: &mut egui::Ui,
        info: &NodeInfo,
        live: Option<&Arc<Node>>,
        warnings: &[&Warning],
        mut project: Option<&mut ProjectGraph>,
    ) -> Option<PanelAction> {
        if self.node != info.name {
            *self = Self {
                node: info.name.clone(),
                ..Self::default()
            };
        }
        let mut action = None;
        ui.horizontal(|ui| {
            ui.heading(&info.name);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.small_button("✕").on_hover_text("close").clicked() {
                    action = Some(PanelAction::Close);
                }
            });
        });
        if live.is_some() {
            ui.colored_label(
                MUTED,
                format!("{} · pid {} · {}", info.program, info.pid, info.host),
            );
        } else {
            ui.colored_label(MUTED, format!("{} · not running", info.program));
        }
        let config = project
            .as_deref()
            .and_then(|project| project.config(&info.name))
            .cloned();
        let card = match config.as_ref().map(|config| &config.program) {
            Some(Program::ReadyMade(name)) => catalog::card(name),
            _ => None,
        };
        if let Some(card) = card {
            ui.label(RichText::new(&card.title).strong());
            ui.colored_label(MUTED, &card.summary);
        }
        for warning in warnings {
            ui.add_space(4.0);
            ui.colored_label(WARNING, format!("⚠ {}", warning.message))
                .on_hover_text(&warning.hint);
        }

        ui.add_space(8.0);
        ui.label(RichText::new("PARAMETERS").small().color(MUTED));
        if info.params.is_empty() {
            ui.colored_label(MUTED, "none");
        } else {
            // The values robot.yaml gives, to save the ones changed live.
            let saved = project
                .as_deref()
                .and_then(|project| project.planned_node(&info.name))
                .map(|planned| planned.params.clone())
                .unwrap_or_default();
            let mut changes = Vec::new();
            egui::Grid::new("params")
                .num_columns(3)
                .spacing([12.0, 6.0])
                .show(ui, |ui| {
                    for (name, value) in &info.params {
                        let about = card.and_then(|card| card.params.get(name));
                        let label = ui.label(name);
                        if let Some(about) = about.filter(|about| !about.about.is_empty()) {
                            label.on_hover_text(&about.about);
                        }
                        let choices = about.map(|about| about.choices.as_slice()).unwrap_or(&[]);
                        let new = if choices.is_empty() {
                            self.param_field(ui, name, value)
                        } else {
                            choice_field(ui, (&self.node, name), value, choices)
                        };
                        ui.horizontal(|ui| {
                            if let Some(unit) = about.and_then(|about| about.unit.as_ref()) {
                                ui.colored_label(MUTED, unit);
                            }
                            if config.is_none() {
                                return;
                            }
                            let differs = saved.get(name).is_some_and(|saved| saved != value);
                            if live.is_some() && differs {
                                let save = ui
                                    .small_button("Save")
                                    .on_hover_text("save this value in robot.yaml");
                                if save.clicked() {
                                    changes.push((name.clone(), Some(value.clone())));
                                }
                            }
                            let in_robot_yaml = config
                                .as_ref()
                                .is_some_and(|config| config.params.contains_key(name));
                            if in_robot_yaml {
                                let reset = ui.small_button("↺").on_hover_text(
                                    "remove it from robot.yaml: the node takes the value \
                                     of its code",
                                );
                                if reset.clicked() {
                                    changes.push((name.clone(), None));
                                }
                            }
                        });
                        if let Some(new) = new {
                            match live {
                                Some(node) => self.set_param(ui.ctx(), node, info, name, new),
                                None => changes.push((name.clone(), Some(new))),
                            }
                        }
                        ui.end_row();
                    }
                });
            let hint = match (live.is_some(), config.is_some()) {
                (true, true) => {
                    "Enter changes the value while the robot runs; Save keeps it in robot.yaml."
                }
                (true, false) => {
                    "Enter changes the value while the robot runs (robot.yaml is not modified)."
                }
                (false, _) => {
                    "Enter saves the value in robot.yaml: it applies when the robot starts."
                }
            };
            ui.colored_label(MUTED, hint);
            if let Some(project) = project.as_deref_mut() {
                for (param, value) in changes {
                    let node = info.name.clone();
                    match value {
                        Some(value) => {
                            let done = format!("{node}.{param} = {value} in robot.yaml");
                            project.apply(&Change::SetParam { node, param, value }, done);
                        }
                        None => {
                            let done = format!("{node}.{param} removed from robot.yaml");
                            project.apply(&Change::RemoveParam { node, param }, done);
                        }
                    }
                }
            }
        }

        if let (Some(config), Some(project)) = (&config, project.as_deref_mut()) {
            ui.add_space(8.0);
            ui.label(
                RichText::new("CONNECTED TO OTHER TOPICS")
                    .small()
                    .color(MUTED),
            );
            if config.topics.is_empty() {
                ui.colored_label(MUTED, "none: drag ● from a box to a topic to connect it");
            }
            let mut reset = None;
            for (code, to) in &config.topics {
                ui.horizontal(|ui| {
                    ui.label(format!("{code} → {to}"))
                        .on_hover_text(format!("the code says {code}; robot.yaml makes it {to}"));
                    if ui
                        .small_button("✕")
                        .on_hover_text(format!("use {code} again, as the code says"))
                        .clicked()
                    {
                        reset = Some(code.clone());
                    }
                });
            }
            if let Some(topic) = reset {
                let done = format!("`{}` uses {topic} again: restart to apply", info.name);
                let change = Change::RemoveTopic {
                    node: info.name.clone(),
                    topic,
                };
                project.apply(&change, done);
            }
        }

        ui.add_space(8.0);
        ui.label(RichText::new("SERVICES").small().color(MUTED));
        if info.services.is_empty() {
            ui.colored_label(MUTED, "none");
        }
        for service in &info.services {
            match live {
                Some(node) if takes_no_request(service) => {
                    if ui
                        .button(&service.name)
                        .on_hover_text(format!("call {}", service.name))
                        .clicked()
                    {
                        self.call(ui.ctx(), node, &service.name);
                    }
                }
                Some(_) => {
                    ui.label(&service.name);
                    ui.colored_label(
                        MUTED,
                        format!(
                            "needs a {}: kd service call {} '{{…}}'",
                            service.request.type_name, service.name
                        ),
                    );
                }
                None => {
                    ui.label(&service.name);
                }
            }
        }

        if let (Some(config), Some(project)) = (&config, project) {
            ui.add_space(12.0);
            ui.separator();
            if let Some(opened) = self.node_buttons(ui, config, project) {
                action = Some(opened);
            }
        }

        if let Some(job) = &self.job {
            ui.add_space(8.0);
            ui.separator();
            match lock(&job.result).as_ref() {
                None => {
                    ui.colored_label(MUTED, format!("{}…", job.doing));
                }
                Some(Ok(done)) => {
                    ui.colored_label(GOOD, format!("✔ {done}"));
                }
                Some(Err(error)) => {
                    ui.colored_label(ERROR, error);
                }
            }
        }
        action
    }

    /// Open or copy the code of the node, remove it from robot.yaml.
    fn node_buttons(
        &mut self,
        ui: &mut egui::Ui,
        config: &NodeConfig,
        project: &mut ProjectGraph,
    ) -> Option<PanelAction> {
        let mut action = None;
        ui.horizontal_wrapped(|ui| {
            match &config.program {
                Program::Script { path, .. } => {
                    if ui.button("Open the code").clicked() {
                        action = Some(PanelAction::OpenFile(path.clone()));
                    }
                }
                Program::ReadyMade(card) => {
                    let copy = ui.button("Copy into my project").on_hover_text(
                        "write its code into nodes/ to change it: the node then runs your copy",
                    );
                    if copy.clicked()
                        && let Some(file) = project.copy_into_project(&config.name, card)
                    {
                        action = Some(PanelAction::OpenFile(file));
                    }
                }
            }
            if self.removing {
                ui.colored_label(WARNING, "Remove it from robot.yaml?");
                if ui.button("Remove").clicked() {
                    let done = format!("removed the node `{}` from robot.yaml", config.name);
                    let change = Change::RemoveNode {
                        name: config.name.clone(),
                    };
                    project.apply(&change, done);
                    self.removing = false;
                    action = Some(PanelAction::Close);
                }
                if ui.button("Cancel").clicked() {
                    self.removing = false;
                }
            } else if ui
                .button("Remove the node")
                .on_hover_text("remove it from robot.yaml (its file stays)")
                .clicked()
            {
                self.removing = true;
            }
        });
        action
    }

    /// The field of one parameter. Returns the new value when the user
    /// changed it.
    fn param_field(&mut self, ui: &mut egui::Ui, name: &str, value: &Json) -> Option<Json> {
        if let Json::Bool(current) = value {
            let mut checked = *current;
            let changed = ui.checkbox(&mut checked, "").changed();
            return changed.then_some(Json::Bool(checked));
        }
        let id = ui.make_persistent_id(("param", &self.node, name));
        let editing = ui.memory(|memory| memory.has_focus(id));
        // While the field is edited, it shows what is typed; otherwise the
        // node's current value.
        let mut typed = match self.edits.get(name) {
            Some(typed) if editing => typed.clone(),
            _ => value_text(value),
        };
        let response = ui.add(TextEdit::singleline(&mut typed).id(id).desired_width(140.0));
        if response.has_focus() {
            self.edits.insert(name.to_owned(), typed);
            return None;
        }
        let typed = self.edits.remove(name)?;
        let entered = response.lost_focus() && ui.input(|input| input.key_pressed(Key::Enter));
        (entered && typed != value_text(value)).then(|| parse_value(&typed, value))
    }

    fn set_param(
        &mut self,
        ctx: &egui::Context,
        node: &Arc<Node>,
        info: &NodeInfo,
        name: &str,
        new: Json,
    ) {
        let before = info.params.get(name).cloned().unwrap_or(Json::Null);
        let (node, info, name) = (Arc::clone(node), info.clone(), name.to_owned());
        self.start(ctx, format!("setting {name}"), move || {
            let values = Map::from_iter([(name.clone(), new)]);
            let after = node.set_params_of(&info, values).map_err(error_text)?;
            let now = after.get(&name).cloned().unwrap_or(Json::Null);
            Ok(format!("{name}: {before} → {now}"))
        });
    }

    fn call(&mut self, ctx: &egui::Context, node: &Arc<Node>, service: &str) {
        let (node, service) = (Arc::clone(node), service.to_owned());
        self.start(ctx, format!("calling {service}"), move || {
            let answer = node
                .call(&service, &Empty::schema(), &Empty.to_value(), CALL_TIMEOUT)
                .map_err(error_text)?;
            let (schema, value) = answer.decode().map_err(error_text)?;
            Ok(answer_text(&service, &answer.node, &schema, &value))
        });
    }

    /// Runs `work` in a background thread; its result is shown when done.
    fn start(
        &mut self,
        ctx: &egui::Context,
        doing: String,
        work: impl FnOnce() -> Result<String, String> + Send + 'static,
    ) {
        let result = Arc::new(Mutex::new(None));
        let slot = Arc::clone(&result);
        let ctx = ctx.clone();
        let started = thread::Builder::new()
            .name("kodora-view-job".to_owned())
            .spawn(move || {
                let outcome = work();
                *lock(&slot) = Some(outcome);
                ctx.request_repaint();
            });
        if let Err(err) = started {
            *lock(&result) = Some(Err(format!("cannot start: {err}")));
        }
        self.job = Some(Job { doing, result });
    }
}

/// A parameter that takes one of a few texts (`side: left or right`).
/// Returns the new value when the user picked another one.
fn choice_field(
    ui: &mut egui::Ui,
    id: (&str, &str),
    value: &Json,
    choices: &[String],
) -> Option<Json> {
    let current = value_text(value);
    let mut picked = current.clone();
    egui::ComboBox::from_id_salt(("choice", id.0, id.1))
        .selected_text(&current)
        .show_ui(ui, |ui| {
            for choice in choices {
                ui.selectable_value(&mut picked, choice.clone(), choice);
            }
        });
    (picked != current).then_some(Json::String(picked))
}

/// Services without request (`Empty`) get a button.
fn takes_no_request(service: &ServiceInfo) -> bool {
    service.request.signature == Empty::schema().full_signature()
}

/// The text of a parameter value in its field: text without quotes, the
/// rest in JSON.
pub fn value_text(value: &Json) -> String {
    match value {
        Json::String(text) => text.clone(),
        other => other.to_string(),
    }
}

/// What the user typed for a parameter whose value is `current`. Text
/// parameters take the text as it is; anything else is read as JSON
/// (`0.5`, `true`, `[1, 2]`), or else sent as text, and the node explains
/// why it does not fit (KD0907).
pub fn parse_value(typed: &str, current: &Json) -> Json {
    if current.is_string() {
        return Json::String(typed.to_owned());
    }
    let typed = typed.trim();
    serde_json::from_str(typed).unwrap_or_else(|_| Json::String(typed.to_owned()))
}

/// "called /sim/reset: done", or the answer when there is one.
fn answer_text(
    service: &str,
    from: &str,
    schema: &kodora_core::Schema,
    value: &kodora_core::Value,
) -> String {
    if schema.full_signature() == Empty::schema().full_signature() {
        format!("called {service}: done (`{from}` answered)")
    } else {
        format!(
            "called {service}: `{from}` answered {} {}",
            schema.name(),
            text::to_inline(schema, value)
        )
    }
}

/// An error as the command line shows it: `error[KD0907]: …`.
fn error_text(error: kodora_core::Error) -> String {
    format!("error[{}]: {error}", error.code())
}

/// Locks a mutex, even if another thread panicked while holding it.
fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

#[cfg(test)]
mod tests {
    use super::*;
    use kodora_core::graph::{Graph, TypeInfo};
    use kodora_core::msgs::Pose;
    use kodora_core::{Inbox, Router};
    use serde_json::json;

    /// The result of the panel's job, once done.
    fn outcome(panel: &NodePanel) -> Result<String, String> {
        let job = panel.job.as_ref().expect("a job was started");
        let deadline = std::time::Instant::now() + Duration::from_secs(10);
        loop {
            if let Some(result) = lock(&job.result).clone() {
                return result;
            }
            assert!(
                std::time::Instant::now() < deadline,
                "{} never ended",
                job.doing
            );
            thread::sleep(Duration::from_millis(10));
        }
    }

    #[test]
    fn the_panel_sets_parameters_and_calls_services() {
        let router = Router::start_on_free_port().unwrap();
        let robot = Node::connect("avoid", router.endpoint()).unwrap();
        robot.declare_param("speed", json!(0.3)).unwrap();
        let inbox = Inbox::new();
        let _reset = robot
            .service("reset", Empty::schema(), Empty::schema(), &inbox)
            .unwrap();
        thread::spawn(move || {
            while let Some(received) = inbox.recv_timeout(Duration::from_secs(20)) {
                if let Some(responder) = received.reply {
                    responder.reply(&Empty.to_value()).unwrap();
                }
            }
        });

        let window = Arc::new(Node::connect("_view", router.endpoint()).unwrap());
        let graph = Graph::watch(&window).unwrap();
        let info = graph
            .nodes()
            .into_iter()
            .find(|info| info.name == "avoid")
            .unwrap();
        let ctx = egui::Context::default();
        let mut panel = NodePanel::default();

        panel.set_param(&ctx, &window, &info, "speed", json!(0.5));
        assert_eq!(outcome(&panel), Ok("speed: 0.3 → 0.5".to_owned()));
        assert_eq!(robot.param("speed").unwrap(), json!(0.5));

        panel.set_param(
            &ctx,
            &window,
            &info,
            "speed",
            parse_value("fast", &json!(0.5)),
        );
        let error = outcome(&panel).unwrap_err();
        assert!(
            error.starts_with("error[KD0907]: the parameter `speed`"),
            "{error}"
        );

        panel.call(&ctx, &window, "/reset");
        assert_eq!(
            outcome(&panel),
            Ok("called /reset: done (`avoid` answered)".to_owned())
        );
        panel.call(&ctx, &window, "/nothing");
        let error = outcome(&panel).unwrap_err();
        assert!(error.starts_with("error[KD0901]"), "{error}");
    }

    #[test]
    fn values_are_shown_and_read_back() {
        assert_eq!(value_text(&json!(0.3)), "0.3");
        assert_eq!(value_text(&json!("fast")), "fast");
        assert_eq!(value_text(&json!([1, 2])), "[1,2]");
        assert_eq!(parse_value(" 0.5 ", &json!(0.3)), json!(0.5));
        assert_eq!(parse_value("2", &json!(1)), json!(2));
        assert_eq!(parse_value("[1, 2, 3]", &json!([1])), json!([1, 2, 3]));
        // Text stays text, even when it looks like a number.
        assert_eq!(parse_value("42", &json!("name")), json!("42"));
        // Not a number: sent as text, the node says why it does not fit.
        assert_eq!(parse_value("fast", &json!(0.3)), json!("fast"));
    }

    #[test]
    fn only_services_without_request_get_a_button() {
        let service = |request: &Arc<kodora_core::Schema>| ServiceInfo {
            name: "/sim/reset".to_owned(),
            request: TypeInfo {
                type_name: request.name().to_owned(),
                signature: request.full_signature(),
            },
            response: TypeInfo {
                type_name: "Empty".to_owned(),
                signature: Empty::schema().full_signature(),
            },
        };
        assert!(takes_no_request(&service(&Empty::schema())));
        assert!(!takes_no_request(&service(&Pose::schema())));
    }

    #[test]
    fn answers_are_spelled_out() {
        let empty = Empty::schema();
        assert_eq!(
            answer_text("/sim/reset", "sim", &empty, &Empty.to_value()),
            "called /sim/reset: done (`sim` answered)"
        );
        let pose = Pose::schema();
        let text = answer_text(
            "/where",
            "sim",
            &pose,
            &Pose::planar(1.0, 2.0, 0.0).to_value(),
        );
        assert!(
            text.starts_with("called /where: `sim` answered Pose {position: "),
            "{text}"
        );
    }
}

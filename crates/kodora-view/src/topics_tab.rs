//! The Topics tab: every topic with its type, rate and nodes; the latest
//! message of the selected one.

use eframe::egui::{self, Label, RichText};
use kodora_core::graph::{TopicInfo, TopicSummary};
use kodora_core::text;

use crate::style::{ERROR, MUTED};
use crate::watch::TopicWatch;

/// Longer lists (a lidar scan has hundreds of ranges) are cut, as in
/// `kd topic echo`.
const LIST_ITEMS: usize = 32;

#[derive(Default)]
pub struct TopicsTab {
    /// The topic whose messages are shown.
    pub selected: Option<String>,
}

impl TopicsTab {
    pub fn show(&mut self, ui: &mut egui::Ui, summaries: &[TopicSummary], watch: &TopicWatch) {
        if summaries.is_empty() {
            ui.centered_and_justified(|ui| {
                ui.colored_label(
                    MUTED,
                    "No topic yet: the nodes have not published or subscribed to any.",
                );
            });
            return;
        }
        egui::Panel::top("topic_table")
            .resizable(true)
            .default_size(220.0)
            .show(ui, |ui| {
                egui::ScrollArea::vertical()
                    .auto_shrink([false, false])
                    .show(ui, |ui| self.table(ui, summaries, watch));
            });
        egui::CentralPanel::default().show(ui, |ui| self.echo(ui, summaries, watch));
    }

    fn table(&mut self, ui: &mut egui::Ui, summaries: &[TopicSummary], watch: &TopicWatch) {
        egui::Grid::new("topics")
            .striped(true)
            .num_columns(4)
            .spacing([28.0, 6.0])
            .show(ui, |ui| {
                for title in ["TOPIC", "TYPE", "RATE", "FROM → TO"] {
                    ui.label(RichText::new(title).small().color(MUTED));
                }
                ui.end_row();
                for summary in summaries {
                    let topic = &summary.topic;
                    let selected = self.selected.as_ref() == Some(topic);
                    if ui.selectable_label(selected, topic).clicked() {
                        self.selected = Some(topic.clone());
                    }
                    let types: Vec<&str> = summary.type_names().into_iter().collect();
                    if types.len() > 1 {
                        ui.colored_label(ERROR, types.join(" ≠ "))
                            .on_hover_text("The nodes do not use the same type on this topic: messages are refused.");
                    } else {
                        ui.label(types.join(""));
                    }
                    ui.label(watch.rate(topic).text());
                    ui.label(format!(
                        "{} → {}",
                        names(&summary.publishers),
                        names(&summary.subscribers)
                    ));
                    ui.end_row();
                }
            });
    }

    /// The latest message of the selected topic.
    fn echo(&self, ui: &mut egui::Ui, summaries: &[TopicSummary], watch: &TopicWatch) {
        let Some(topic) = &self.selected else {
            ui.colored_label(MUTED, "Click a topic to see its messages.");
            return;
        };
        if !summaries.iter().any(|summary| &summary.topic == topic) {
            ui.colored_label(MUTED, format!("{topic} is no longer used by any node."));
            return;
        }
        let Some(message) = watch.latest(topic) else {
            ui.colored_label(MUTED, format!("Waiting for a message on {topic}…"));
            return;
        };
        match message.decode() {
            Ok((schema, value)) => {
                ui.label(
                    RichText::new(format!(
                        "{topic}   {} from {}   ({} messages)",
                        schema.name(),
                        message.publisher,
                        watch.count(topic)
                    ))
                    .strong(),
                );
                ui.separator();
                egui::ScrollArea::both()
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        let text = text::to_text(&schema, &value, Some(LIST_ITEMS));
                        ui.add(Label::new(RichText::new(text).monospace()).extend());
                    });
            }
            Err(err) => {
                ui.colored_label(
                    ERROR,
                    format!("Cannot read the latest message of {topic}: {err}"),
                );
            }
        }
    }
}

/// The names of the nodes, or "nobody".
fn names(entries: &[(String, TopicInfo)]) -> String {
    if entries.is_empty() {
        return String::from("nobody");
    }
    let names: Vec<&str> = entries.iter().map(|(node, _)| node.as_str()).collect();
    names.join(", ")
}

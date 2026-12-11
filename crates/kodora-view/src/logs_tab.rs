//! The Logs tab: what the nodes print, and the warnings of `kd run`.

use std::collections::BTreeSet;

use eframe::egui::{self, Label, RichText, TextStyle};
use kodora_core::log::{Level, LogFeed, LogLine};

use crate::style::{ERROR, MUTED, WARNING};

/// Where the Logs tab reads its lines: what `kd run` publishes
/// ([`LogFeed`]), or the output of the `kd run` the app started.
pub trait LogSource {
    /// Changes every time a line is added.
    fn changes(&self) -> u64;
    /// The lines, oldest first.
    fn lines(&self) -> Vec<LogLine>;
}

impl LogSource for LogFeed {
    fn changes(&self) -> u64 {
        LogFeed::changes(self)
    }

    fn lines(&self) -> Vec<LogLine> {
        LogFeed::lines(self)
    }
}

/// Which lines are shown.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct LogFilter {
    /// Only the lines of this node (or of `kd run`).
    pub node: Option<String>,
    /// Only warnings and errors.
    pub problems_only: bool,
    /// Only the lines that contain this text, whatever the case.
    pub search: String,
}

impl LogFilter {
    pub fn keeps(&self, line: &LogLine) -> bool {
        if self.node.as_ref().is_some_and(|node| node != &line.node) {
            return false;
        }
        if self.problems_only && line.level == Level::Info {
            return false;
        }
        let search = self.search.trim().to_lowercase();
        search.is_empty()
            || line.text.to_lowercase().contains(&search)
            || line.node.to_lowercase().contains(&search)
    }

    /// The lines kept, in order.
    pub fn apply<'a>(&self, lines: &'a [LogLine]) -> Vec<&'a LogLine> {
        lines.iter().filter(|line| self.keeps(line)).collect()
    }
}

#[derive(Default)]
pub struct LogsTab {
    filter: LogFilter,
    lines: Vec<LogLine>,
    /// [`LogSource::changes`] when `lines` was copied.
    copied_at: Option<u64>,
}

impl LogsTab {
    pub fn show(&mut self, ui: &mut egui::Ui, source: &dyn LogSource) {
        let changes = source.changes();
        if self.copied_at != Some(changes) {
            self.lines = source.lines();
            self.copied_at = Some(changes);
        }
        let count = self.filter.apply(&self.lines).len();
        egui::Panel::top("log_filter").show(ui, |ui| {
            ui.horizontal(|ui| self.filter_bar(ui, count));
        });
        // The filter may have just changed.
        let shown = self.filter.apply(&self.lines);
        egui::CentralPanel::default().show(ui, |ui| {
            if self.lines.is_empty() {
                ui.colored_label(MUTED, "No output yet: what the nodes print appears here.");
                return;
            }
            let width = shown
                .iter()
                .map(|line| line.node.chars().count())
                .max()
                .unwrap_or(0);
            let row_height = ui.text_style_height(&TextStyle::Monospace);
            egui::ScrollArea::both()
                .auto_shrink([false, false])
                .stick_to_bottom(true)
                .show_rows(ui, row_height, shown.len(), |ui, rows| {
                    for line in &shown[rows] {
                        ui.horizontal(|ui| row(ui, line, width));
                    }
                });
        });
    }

    fn filter_bar(&mut self, ui: &mut egui::Ui, shown: usize) {
        let nodes: BTreeSet<&str> = self.lines.iter().map(|line| line.node.as_str()).collect();
        let current = self
            .filter
            .node
            .clone()
            .unwrap_or_else(|| "all nodes".to_owned());
        egui::ComboBox::from_id_salt("log_node")
            .selected_text(current)
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut self.filter.node, None, "all nodes");
                for node in nodes {
                    ui.selectable_value(&mut self.filter.node, Some(node.to_owned()), node);
                }
            });
        ui.checkbox(&mut self.filter.problems_only, "warnings and errors only");
        ui.add(
            egui::TextEdit::singleline(&mut self.filter.search)
                .hint_text("search")
                .desired_width(160.0),
        );
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.colored_label(MUTED, format!("{shown} of {} lines", self.lines.len()));
        });
    }
}

/// One line: who printed it, then what, colored by level.
fn row(ui: &mut egui::Ui, line: &LogLine, width: usize) {
    let color = match line.level {
        Level::Info => ui.visuals().text_color(),
        Level::Warning => WARNING,
        Level::Error => ERROR,
    };
    ui.label(
        RichText::new(format!("[{:<width$}]", line.node))
            .monospace()
            .color(MUTED),
    );
    ui.add(Label::new(RichText::new(&line.text).monospace().color(color)).extend());
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(seq: u64, node: &str, text: &str, level: Level) -> LogLine {
        LogLine {
            seq,
            node: node.to_owned(),
            text: text.to_owned(),
            level,
        }
    }

    fn lines() -> Vec<LogLine> {
        vec![
            line(0, "talker", "sent hello 0", Level::Info),
            line(1, "listener", "heard hello 0", Level::Info),
            line(
                2,
                "kd run",
                "warning[KD1102]: node `listener` listens to /chater",
                Level::Warning,
            ),
            line(
                3,
                "talker",
                "Traceback (most recent call last):",
                Level::Error,
            ),
        ]
    }

    fn seqs(filter: &LogFilter, lines: &[LogLine]) -> Vec<u64> {
        filter.apply(lines).iter().map(|line| line.seq).collect()
    }

    #[test]
    fn everything_is_shown_by_default() {
        assert_eq!(seqs(&LogFilter::default(), &lines()), [0, 1, 2, 3]);
    }

    #[test]
    fn lines_are_filtered_by_node_level_and_text() {
        let lines = lines();
        let talker = LogFilter {
            node: Some("talker".to_owned()),
            ..LogFilter::default()
        };
        assert_eq!(seqs(&talker, &lines), [0, 3]);
        let problems = LogFilter {
            problems_only: true,
            ..LogFilter::default()
        };
        assert_eq!(seqs(&problems, &lines), [2, 3]);
        let search = LogFilter {
            search: " HELLO ".to_owned(),
            ..LogFilter::default()
        };
        assert_eq!(seqs(&search, &lines), [0, 1]);
        // The node name is searched too.
        let by_name = LogFilter {
            search: "kd run".to_owned(),
            ..LogFilter::default()
        };
        assert_eq!(seqs(&by_name, &lines), [2]);
        let all = LogFilter {
            node: Some("talker".to_owned()),
            problems_only: true,
            search: "traceback".to_owned(),
        };
        assert_eq!(seqs(&all, &lines), [3]);
    }
}

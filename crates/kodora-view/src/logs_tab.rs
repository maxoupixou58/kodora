//! The Logs tab: what the nodes print, and the warnings of `kd run`. A
//! line that points to a file of the project (a Python traceback) opens it
//! in the Code tab when clicked.

use std::collections::{BTreeSet, HashMap};
use std::path::{Path, PathBuf};

use eframe::egui::{self, CursorIcon, Label, RichText, Sense, TextStyle};
use kodora_core::log::{Level, LogFeed, LogLine};

use crate::code_files::output_location;
use crate::style::{ERROR, MUTED, WARNING};

/// A file of the project, and a line.
type Location = Option<(PathBuf, usize)>;
/// Enough places remembered; more are looked for again.
const KEPT_LOCATIONS: usize = 10_000;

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
    /// The file each line points to, by line number ([`LogLine::seq`]).
    locations: HashMap<u64, Location>,
}

impl LogsTab {
    /// Shows the lines of `source`. `root`: the project folder, whose files
    /// can be opened from the lines that point to them; returns the one
    /// clicked.
    pub fn show(
        &mut self,
        ui: &mut egui::Ui,
        source: &dyn LogSource,
        root: Option<&Path>,
    ) -> Location {
        let changes = source.changes();
        if self.copied_at != Some(changes) {
            self.lines = source.lines();
            self.copied_at = Some(changes);
        }
        if self.locations.len() > KEPT_LOCATIONS {
            self.locations.clear();
        }
        let mut clicked = None;
        let count = self.filter.apply(&self.lines).len();
        egui::Panel::top("log_filter").show(ui, |ui| {
            ui.horizontal(|ui| self.filter_bar(ui, count));
        });
        // The filter may have just changed.
        let shown = self.filter.apply(&self.lines);
        let locations = &mut self.locations;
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
                        let location = match root {
                            Some(root) => locations
                                .entry(line.seq)
                                .or_insert_with(|| output_location(&line.text, root))
                                .as_ref(),
                            None => None,
                        };
                        let opened = ui.horizontal(|ui| row(ui, line, width, location)).inner;
                        if opened {
                            clicked = location.cloned();
                        }
                    }
                });
        });
        clicked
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

/// One line: who printed it, then what, colored by level. Returns true
/// when the file it points to is to be opened.
fn row(
    ui: &mut egui::Ui,
    line: &LogLine,
    width: usize,
    location: Option<&(PathBuf, usize)>,
) -> bool {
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
    let text = RichText::new(&line.text).monospace().color(color);
    match location {
        Some((path, number)) => {
            let name = path
                .file_name()
                .map(|name| name.to_string_lossy().into_owned())
                .unwrap_or_default();
            ui.add(Label::new(text.underline()).extend().sense(Sense::click()))
                .on_hover_cursor(CursorIcon::PointingHand)
                .on_hover_text(format!("open {name} at line {number}"))
                .clicked()
        }
        None => {
            ui.add(Label::new(text).extend());
            false
        }
    }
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

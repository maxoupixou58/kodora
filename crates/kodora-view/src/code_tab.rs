//! The Code tab: the text files of the project, edited in the window
//! (colors, line numbers, Ctrl+S). Saving checks the syntax: a Python file
//! is compiled by the Python where Kodora is installed, robot.yaml and the
//! worlds are read as `kd run` reads them; the error shows at its line. A
//! file changed by another program is read again, or the user chooses
//! when it has unsaved changes here.

use std::path::{Path, PathBuf};
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::thread;
use std::time::{Duration, Instant};

use eframe::egui::text::{CCursor, CCursorRange};
use eframe::egui::{
    self, Align, Align2, Color32, Id, Key, KeyboardShortcut, Modifiers, RichText, Sense, Shape,
    TextBuffer, TextStyle, Ui, text_edit::TextEditState,
};
use kodora_project::check::{Problem, check_python, check_yaml};

use crate::code_files::{
    DiskChange, Document, dedent, first_file, indent, line_char_index, new_line, project_files,
};
use crate::highlight::{Cache, Language};
use crate::style::{ERROR, GOOD, MUTED, WARNING};

/// Files changed elsewhere are noticed within this time.
const DISK_EVERY: Duration = Duration::from_secs(1);
/// New and deleted files show in the list within this time.
const LIST_EVERY: Duration = Duration::from_secs(2);
const SAVE: KeyboardShortcut = KeyboardShortcut::new(Modifiers::COMMAND, Key::S);

/// A file open in the tab: kept while the window is open, so that unsaved
/// changes survive going to another file.
struct OpenFile {
    document: Document,
    /// The syntax error found at the last check.
    problem: Option<Problem>,
    /// Why the last check could not be made.
    not_checked: Option<String>,
    /// A check running in the background (Python).
    checking: Option<Receiver<Result<Option<Problem>, String>>>,
    /// Was checked at least once.
    checked: bool,
    /// Changed on disk while it has unsaved changes here.
    conflict: bool,
    /// Deleted or renamed by another program.
    gone: bool,
}

#[derive(Default)]
pub struct CodeTab {
    root: Option<PathBuf>,
    /// The Python that checks Python files.
    python: Option<PathBuf>,
    /// The files of the project, relative to it.
    files: Vec<PathBuf>,
    listed_at: Option<Instant>,
    open: Vec<OpenFile>,
    current: Option<usize>,
    /// A line to show at the next frame.
    goto: Option<usize>,
    cache: Cache,
    disk_checked_at: Option<Instant>,
    /// The latest problem with a file (cannot open or save it).
    message: Option<String>,
}

/// The editing keys handled here, not by the text field.
enum EditKey {
    Indent,
    Dedent,
    NewLine,
}

impl CodeTab {
    /// The project whose files are shown, and the Python that checks them.
    pub fn set_project(&mut self, root: Option<PathBuf>, python: Option<PathBuf>) {
        self.root = root;
        self.python = python;
        self.listed_at = None;
    }

    /// Whether the tab can show something: the project is on this
    /// computer.
    pub fn available(&self) -> bool {
        self.root.is_some()
    }

    /// The project folder.
    pub fn root(&self) -> Option<&Path> {
        self.root.as_deref()
    }

    /// Opens `path` (in the project), at `line` if given.
    pub fn open(&mut self, path: &Path, line: Option<usize>) {
        let index = match self
            .open
            .iter()
            .position(|open| same_file(&open.document.path, path))
        {
            Some(index) => index,
            None => match Document::open(path) {
                Ok(document) => {
                    let mut open = OpenFile {
                        document,
                        problem: None,
                        not_checked: None,
                        checking: None,
                        checked: false,
                        conflict: false,
                        gone: false,
                    };
                    self.check(&mut open);
                    self.open.push(open);
                    self.open.len() - 1
                }
                Err(err) => {
                    self.message = Some(err);
                    return;
                }
            },
        };
        self.current = Some(index);
        self.goto = line;
        self.message = None;
    }

    /// The files with unsaved changes, relative to the project.
    pub fn unsaved(&self) -> Vec<String> {
        self.open
            .iter()
            .filter(|open| open.document.dirty())
            .map(|open| self.display_name(&open.document.path))
            .collect()
    }

    /// Saves every file with unsaved changes (before the robot starts).
    pub fn save_all(&mut self) -> Result<(), String> {
        let mut result = Ok(());
        for index in 0..self.open.len() {
            if self.open[index].document.dirty()
                && let Err(err) = self.save(index)
            {
                result = Err(err);
            }
        }
        result
    }

    fn save(&mut self, index: usize) -> Result<(), String> {
        let mut open = self.open.swap_remove(index);
        let result = open.document.save();
        match &result {
            Ok(()) => {
                open.conflict = false;
                open.gone = false;
                self.message = None;
                self.check(&mut open);
            }
            Err(err) => self.message = Some(err.clone()),
        }
        // Back in its place.
        self.open.push(open);
        let last = self.open.len() - 1;
        self.open.swap(index, last);
        result
    }

    /// Checks the syntax of the file as it is now.
    fn check(&self, open: &mut OpenFile) {
        let document = &open.document;
        open.not_checked = None;
        match document.language {
            Language::Python => {
                let python = self
                    .python
                    .clone()
                    .unwrap_or_else(|| PathBuf::from("python"));
                let path = PathBuf::from(self.display_name(&document.path));
                let text = document.text.clone();
                let (sender, receiver) = mpsc::channel();
                thread::spawn(move || {
                    // The tab may be gone meanwhile.
                    let _ = sender.send(check_python(&python, &path, &text));
                });
                open.checking = Some(receiver);
            }
            Language::Yaml => {
                if let Some(root) = &self.root {
                    open.problem = check_yaml(root, &document.path, &document.text);
                    open.checked = true;
                }
            }
            Language::Toml | Language::Plain => {}
        }
    }

    /// `path` as shown: relative to the project.
    fn display_name(&self, path: &Path) -> String {
        let relative = self
            .root
            .as_deref()
            .and_then(|root| path.strip_prefix(root).ok())
            .unwrap_or(path);
        relative.to_string_lossy().replace('\\', "/")
    }

    /// Follows the checks, the files changed elsewhere and the list of
    /// files; call it once per frame while the tab is shown.
    fn update(&mut self) {
        let Some(root) = self.root.clone() else {
            return;
        };
        if self
            .listed_at
            .is_none_or(|listed| listed.elapsed() >= LIST_EVERY)
        {
            self.files = project_files(&root);
            self.listed_at = Some(Instant::now());
        }
        if self.current.is_none()
            && self.message.is_none()
            && let Some(first) = first_file(&self.files)
        {
            let path = root.join(first);
            self.open(&path, None);
        }
        for open in &mut self.open {
            if let Some(receiver) = &open.checking {
                match receiver.try_recv() {
                    Ok(Ok(problem)) => {
                        open.problem = problem;
                        open.checked = true;
                        open.checking = None;
                    }
                    Ok(Err(why)) => {
                        open.not_checked = Some(why);
                        open.checking = None;
                    }
                    Err(TryRecvError::Empty) => {}
                    Err(TryRecvError::Disconnected) => open.checking = None,
                }
            }
        }
        if self
            .disk_checked_at
            .is_none_or(|checked| checked.elapsed() >= DISK_EVERY)
        {
            self.disk_checked_at = Some(Instant::now());
            for index in 0..self.open.len() {
                match self.open[index].document.check_disk() {
                    Some(DiskChange::Reloaded) => {
                        let mut open = self.open.swap_remove(index);
                        open.gone = false;
                        self.check(&mut open);
                        self.open.push(open);
                        let last = self.open.len() - 1;
                        self.open.swap(index, last);
                    }
                    Some(DiskChange::Conflict) => self.open[index].conflict = true,
                    Some(DiskChange::Gone) => self.open[index].gone = true,
                    None => {}
                }
            }
        }
    }

    pub fn show(&mut self, ui: &mut Ui) {
        self.update();
        if self.root.is_none() {
            ui.centered_and_justified(|ui| {
                ui.colored_label(MUTED, "The project is not on this computer.");
            });
            return;
        }
        if let Some(index) = self.current
            && ui.input_mut(|input| input.consume_shortcut(&SAVE))
        {
            let _ = self.save(index);
        }
        egui::Panel::left("code_files")
            .resizable(true)
            .default_size(190.0)
            .show(ui, |ui| self.file_list(ui));
        let Some(index) = self.current else {
            egui::CentralPanel::default().show(ui, |ui| {
                let text = self
                    .message
                    .clone()
                    .unwrap_or_else(|| "No file to show.".to_owned());
                ui.colored_label(MUTED, text);
            });
            return;
        };
        egui::Panel::top("code_file_bar").show(ui, |ui| self.file_bar(ui, index));
        egui::Panel::bottom("code_check").show(ui, |ui| self.check_bar(ui, index));
        let background = ui.visuals().extreme_bg_color;
        egui::CentralPanel::default()
            .frame(egui::Frame::new().fill(background))
            .show(ui, |ui| self.editor(ui, index));
    }

    fn file_list(&mut self, ui: &mut Ui) {
        let mut chosen = None;
        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                let mut folder: Option<&Path> = None;
                for file in &self.files {
                    let parent = file
                        .parent()
                        .filter(|parent| !parent.as_os_str().is_empty());
                    if parent != folder {
                        if let Some(parent) = parent {
                            ui.add_space(4.0);
                            ui.colored_label(
                                MUTED,
                                format!("{}/", parent.to_string_lossy().replace('\\', "/")),
                            );
                        }
                        folder = parent;
                    }
                    let path = self.root.as_deref().map(|root| root.join(file));
                    let open = path.as_deref().and_then(|path| {
                        self.open
                            .iter()
                            .position(|open| same_file(&open.document.path, path))
                    });
                    let state = open.map(|index| &self.open[index]);
                    let name = file
                        .file_name()
                        .map(|name| name.to_string_lossy().into_owned())
                        .unwrap_or_default();
                    let mut text = RichText::new(format!(
                        "{}{name}",
                        if parent.is_some() { "  " } else { "" }
                    ));
                    if state.is_some_and(|state| state.problem.is_some()) {
                        text = text.color(ERROR);
                    }
                    if state.is_some_and(|state| state.document.dirty()) {
                        text = RichText::new(format!("{}  ●", text.text())).color(
                            if state.is_some_and(|state| state.problem.is_some()) {
                                ERROR
                            } else {
                                ui.visuals().text_color()
                            },
                        );
                    }
                    let selected = open.is_some() && open == self.current;
                    let response = ui.selectable_label(selected, text);
                    let response = if state.is_some_and(|state| state.document.dirty()) {
                        response.on_hover_text("unsaved changes (Ctrl+S saves)")
                    } else {
                        response
                    };
                    if response.clicked()
                        && let Some(path) = path
                    {
                        chosen = Some(path);
                    }
                }
            });
        if let Some(path) = chosen {
            self.open(&path, None);
        }
    }

    fn file_bar(&mut self, ui: &mut Ui, index: usize) {
        let mut save = false;
        let mut reload = false;
        let mut keep = false;
        let open = &self.open[index];
        let name = self.display_name(&open.document.path);
        ui.horizontal(|ui| {
            ui.label(RichText::new(&name).monospace().strong());
            if let Some(why) = &open.document.read_only {
                ui.colored_label(MUTED, format!("· {why}"));
            } else if open.document.dirty() {
                ui.colored_label(WARNING, "● unsaved");
            }
            ui.with_layout(egui::Layout::right_to_left(Align::Center), |ui| {
                let can_save = open.document.dirty();
                save = ui
                    .add_enabled(can_save, egui::Button::new("Save"))
                    .on_hover_text("Ctrl+S")
                    .clicked();
                if let Some(message) = &self.message {
                    ui.colored_label(ERROR, message);
                }
            });
        });
        if open.conflict {
            ui.horizontal(|ui| {
                ui.colored_label(
                    WARNING,
                    "This file was changed by another program, and it has unsaved changes here.",
                );
                reload = ui
                    .button("Reload")
                    .on_hover_text("read the file again: the changes made here are lost")
                    .clicked();
                keep = ui
                    .button("Keep mine")
                    .on_hover_text("keep the changes made here; saving replaces the file")
                    .clicked();
            });
        }
        if open.gone {
            ui.colored_label(
                WARNING,
                "This file was deleted or renamed by another program: saving writes it again.",
            );
        }
        if save {
            let _ = self.save(index);
        }
        if reload {
            let mut open = self.open.swap_remove(index);
            if let Err(err) = open.document.read() {
                self.message = Some(err);
            }
            open.conflict = false;
            self.check(&mut open);
            self.open.push(open);
            let last = self.open.len() - 1;
            self.open.swap(index, last);
        }
        if keep {
            self.open[index].conflict = false;
        }
    }

    fn check_bar(&mut self, ui: &mut Ui, index: usize) {
        let open = &self.open[index];
        let mut goto = None;
        ui.horizontal(|ui| {
            if open.checking.is_some() {
                ui.spinner();
                ui.colored_label(MUTED, "checking…");
            } else if let Some(problem) = &open.problem {
                let place = match (problem.line, problem.column) {
                    (Some(line), Some(column)) => format!("line {line}, column {column}: "),
                    (Some(line), None) => format!("line {line}: "),
                    _ => String::new(),
                };
                let text = RichText::new(format!("✖ {place}{}", problem.message))
                    .color(ERROR)
                    .monospace();
                let label = egui::Label::new(text).sense(Sense::click());
                let mut response = ui.add(label);
                if problem.line.is_some() {
                    response = response.on_hover_text("show the line");
                }
                if response.clicked() {
                    goto = problem.line;
                }
            } else if let Some(why) = &open.not_checked {
                ui.colored_label(WARNING, format!("not checked: {why}"));
            } else if open.checked {
                ui.colored_label(GOOD, "✔ no syntax error");
            } else {
                ui.colored_label(MUTED, "saved files are checked here");
            }
        });
        if let Some(fix) = open
            .problem
            .as_ref()
            .and_then(|problem| problem.fix.as_ref())
        {
            ui.colored_label(MUTED, format!("fix: {fix}"));
        }
        if goto.is_some() {
            self.goto = goto;
        }
    }

    fn editor(&mut self, ui: &mut Ui, index: usize) {
        let ctx = ui.ctx().clone();
        let id = ui.make_persistent_id(("code_editor", &self.open[index].document.path));
        let language = self.open[index].document.language;
        let editable = self.open[index].document.read_only.is_none();
        if editable && ui.memory(|memory| memory.has_focus(id)) {
            self.editing_keys(&ctx, id, index);
        }
        if let Some(line) = self.goto {
            let text = &self.open[index].document.text;
            let at = CCursor::new(line_char_index(text, line));
            let mut state = TextEditState::load(&ctx, id).unwrap_or_default();
            state.cursor.set_char_range(Some(CCursorRange::one(at)));
            state.store(&ctx, id);
            ui.memory_mut(|memory| memory.request_focus(id));
        }
        let font = TextStyle::Monospace.resolve(ui.style());
        let dark = ui.visuals().dark_mode;
        let plain = ui.visuals().text_color();
        let viewport = ui.available_size();
        let lines = self.open[index].document.text.lines().count().max(1);
        let digits = lines.to_string().len().max(3);
        let char_width = ui.ctx().fonts_mut(|fonts| fonts.glyph_width(&font, '0'));
        let gutter_width = digits as f32 * char_width + 16.0;
        let problem_line = self.open[index]
            .problem
            .as_ref()
            .and_then(|problem| problem.line);
        let problem_column = self.open[index]
            .problem
            .as_ref()
            .and_then(|problem| problem.column);
        let goto = self.goto.take();
        // Two fields of `self` used at once (the cache by the layout, the
        // text by the field): Rust allows it, as they are distinct.
        let cache = &mut self.cache;
        let document = &mut self.open[index].document;
        egui::ScrollArea::both()
            .id_salt(("code_scroll", &document.path))
            .auto_shrink([false, false])
            .show(ui, |ui| {
                ui.horizontal_top(|ui| {
                    ui.spacing_mut().item_spacing.x = 0.0;
                    let (gutter, _) = ui
                        .allocate_exact_size(egui::vec2(gutter_width, viewport.y), Sense::hover());
                    // Painted behind the text once its place is known.
                    let behind = ui.painter().add(Shape::Noop);
                    let mut layouter = |ui: &Ui, text: &dyn TextBuffer, _wrap: f32| {
                        let job = cache.job(language, text.as_str(), font.clone(), dark, plain);
                        ui.ctx().fonts_mut(|fonts| fonts.layout_job(job))
                    };
                    let field_size = egui::vec2((viewport.x - gutter_width).max(0.0), viewport.y);
                    let output = if editable {
                        egui::TextEdit::multiline(&mut document.text)
                            .id(id)
                            .code_editor()
                            .frame(egui::Frame::NONE)
                            .desired_width(f32::INFINITY)
                            .min_size(field_size)
                            .layouter(&mut layouter)
                            .show(ui)
                    } else {
                        // Shown, selectable, not editable.
                        let mut shown: &str = &document.text;
                        egui::TextEdit::multiline(&mut shown)
                            .id(id)
                            .code_editor()
                            .frame(egui::Frame::NONE)
                            .desired_width(f32::INFINITY)
                            .min_size(field_size)
                            .layouter(&mut layouter)
                            .show(ui)
                    };
                    let galley = &output.galley;
                    let origin = output.galley_pos;
                    let clip = ui.clip_rect();
                    let painter = ui.painter();
                    let mut line = 1;
                    let mut new_line = true;
                    for row in &galley.rows {
                        let rect = row.rect().translate(origin.to_vec2());
                        let is_problem = problem_line == Some(line);
                        if is_problem && new_line {
                            let band = egui::Rect::from_x_y_ranges(
                                gutter.left()..=clip.right().max(rect.right()),
                                rect.y_range(),
                            );
                            painter.set(
                                behind,
                                Shape::rect_filled(
                                    band,
                                    0.0,
                                    Color32::from_rgba_unmultiplied(255, 90, 90, 40),
                                ),
                            );
                        }
                        if goto == Some(line) && new_line {
                            ui.scroll_to_rect(rect.expand(40.0), Some(Align::Center));
                        }
                        if new_line && rect.bottom() >= clip.top() && rect.top() <= clip.bottom() {
                            let color = if is_problem { ERROR } else { MUTED };
                            painter.text(
                                egui::pos2(gutter.right() - 8.0, rect.top()),
                                Align2::RIGHT_TOP,
                                line.to_string(),
                                font.clone(),
                                color,
                            );
                        }
                        new_line = row.ends_with_newline;
                        if new_line {
                            line += 1;
                        }
                    }
                    // A mark under the column of the error.
                    if let (Some(line), Some(column)) = (problem_line, problem_column) {
                        let length = document
                            .text
                            .split('\n')
                            .nth(line.saturating_sub(1))
                            .map_or(0, |text| text.chars().count());
                        let start = line_char_index(&document.text, line)
                            + column.saturating_sub(1).min(length);
                        let at = galley.pos_from_cursor(CCursor::new(start));
                        let next = galley.pos_from_cursor(CCursor::new(start + 1));
                        let width = (next.left() - at.left()).max(char_width);
                        let left = origin.x + at.left();
                        let bottom = origin.y + at.bottom();
                        painter.line_segment(
                            [egui::pos2(left, bottom), egui::pos2(left + width, bottom)],
                            egui::Stroke::new(2.0, ERROR),
                        );
                    }
                });
            });
    }

    /// Tab, Shift+Tab and Enter, before the text field sees them.
    fn editing_keys(&mut self, ctx: &egui::Context, id: Id, index: usize) {
        let key = ctx.input_mut(|input| {
            // Shift+Tab first: Tab alone would match it too.
            if input.consume_key(Modifiers::SHIFT, Key::Tab) {
                Some(EditKey::Dedent)
            } else if input.consume_key(Modifiers::NONE, Key::Tab) {
                Some(EditKey::Indent)
            } else if input.consume_key(Modifiers::NONE, Key::Enter) {
                Some(EditKey::NewLine)
            } else {
                None
            }
        });
        let Some(key) = key else {
            return;
        };
        let mut state = TextEditState::load(ctx, id).unwrap_or_default();
        let document = &mut self.open[index].document;
        let end = document.text.chars().count();
        let range = state
            .cursor
            .char_range()
            .unwrap_or_else(|| CCursorRange::one(CCursor::new(end)));
        let selection = (
            range.secondary.index.0.min(end),
            range.primary.index.0.min(end),
        );
        let step = document.language.indent();
        let edit = match key {
            EditKey::Indent => indent(&document.text, selection, step),
            EditKey::Dedent => dedent(&document.text, selection, step),
            EditKey::NewLine => new_line(&document.text, selection, document.language),
        };
        document.text = edit.text;
        state.cursor.set_char_range(Some(CCursorRange::two(
            CCursor::new(edit.selection.0),
            CCursor::new(edit.selection.1),
        )));
        state.store(ctx, id);
    }
}

/// Whether two paths are the same file.
fn same_file(a: &Path, b: &Path) -> bool {
    a == b
        || std::fs::canonicalize(a)
            .ok()
            .zip(std::fs::canonicalize(b).ok())
            .is_some_and(|(a, b)| a == b)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn project() -> tempfile::TempDir {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path();
        std::fs::create_dir_all(root.join("nodes")).unwrap();
        std::fs::write(
            root.join("robot.yaml"),
            "name: rover\nnodes:\n  avoid:\n    run: nodes/avoid.py\n",
        )
        .unwrap();
        std::fs::write(root.join("nodes/avoid.py"), "x = 1\n").unwrap();
        tmp
    }

    #[test]
    fn the_first_node_opens_first_and_unsaved_files_are_saved() {
        let tmp = project();
        let root = tmp.path();
        let mut tab = CodeTab::default();
        tab.set_project(Some(root.to_path_buf()), None);
        tab.update();
        let index = tab.current.unwrap();
        assert!(same_file(
            &tab.open[index].document.path,
            &root.join("nodes/avoid.py")
        ));
        assert!(tab.unsaved().is_empty());

        tab.open[index].document.text.push_str("y = 2\n");
        tab.open(&root.join("robot.yaml"), Some(2));
        assert_eq!(tab.goto, Some(2));
        assert_eq!(tab.unsaved(), ["nodes/avoid.py"]);
        tab.save_all().unwrap();
        assert!(tab.unsaved().is_empty());
        assert_eq!(
            std::fs::read_to_string(root.join("nodes/avoid.py")).unwrap(),
            "x = 1\ny = 2\n"
        );
        // Opened once only.
        tab.open(&root.join("nodes/avoid.py"), None);
        assert_eq!(tab.open.len(), 2);
    }

    #[test]
    fn yaml_is_checked_when_opened_and_saved() {
        let tmp = project();
        let root = tmp.path();
        let mut tab = CodeTab::default();
        tab.set_project(Some(root.to_path_buf()), None);
        tab.open(&root.join("robot.yaml"), None);
        let index = tab.current.unwrap();
        assert!(tab.open[index].checked);
        assert_eq!(tab.open[index].problem, None);
        tab.open[index].document.text =
            "name: rover\nnodes:\n  avoid:\n   run: x\n    y: 1\n".to_owned();
        tab.save_all().unwrap();
        let problem = tab.open[index].problem.clone().unwrap();
        assert!(problem.line.is_some(), "{problem:?}");
    }

    #[test]
    fn a_file_that_cannot_be_opened_is_reported() {
        let tmp = project();
        let mut tab = CodeTab::default();
        tab.set_project(Some(tmp.path().to_path_buf()), None);
        tab.open(&tmp.path().join("nope.py"), Some(3));
        assert!(tab.message.as_ref().unwrap().contains("cannot read"));
        assert_eq!(tab.current, None);
    }
}

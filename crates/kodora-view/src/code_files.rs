//! What the Code tab works on, without the window: the text files of a
//! project, a file being edited (saved as it was written: line endings,
//! byte order mark), the places of errors in the output of the nodes, and
//! the editing keys (Tab, Shift+Tab, Enter that keeps the indentation).

use std::path::{Path, PathBuf};
use std::time::SystemTime;

use crate::highlight::Language;

/// The files shown, by extension.
const TEXT_FILES: [&str; 10] = [
    "py", "yaml", "yml", "toml", "md", "txt", "json", "cfg", "ini", "csv",
];
/// Larger files are shown, not edited.
pub const MAX_EDITED: u64 = 1024 * 1024;
/// Enough for any project.
const MAX_LISTED: usize = 500;

/// The text files of the project in `root`, relative to it: robot.yaml
/// first, then the others by folder. Not the environment, caches and other
/// hidden folders.
pub fn project_files(root: &Path) -> Vec<PathBuf> {
    let mut files = Vec::new();
    let mut folders = vec![(PathBuf::new(), 0)];
    while let Some((folder, depth)) = folders.pop() {
        let Ok(entries) = std::fs::read_dir(root.join(&folder)) else {
            continue;
        };
        for entry in entries.flatten() {
            let name = entry.file_name();
            let text = name.to_string_lossy();
            let Ok(kind) = entry.file_type() else {
                continue;
            };
            let relative = folder.join(&name);
            if kind.is_dir() {
                if depth < 6 && !text.starts_with('.') && text != "__pycache__" {
                    folders.push((relative, depth + 1));
                }
            } else if relative.extension().is_some_and(|extension| {
                let extension = extension.to_string_lossy().to_ascii_lowercase();
                TEXT_FILES.contains(&extension.as_str())
            }) && files.len() < MAX_LISTED
            {
                files.push(relative);
            }
        }
    }
    files.sort_by_key(|path| sort_key(path));
    files
}

/// robot.yaml first, then the files of the project's top folder, then
/// those of each folder.
fn sort_key(path: &Path) -> (u8, Option<PathBuf>, String) {
    let is_robot_yaml = path == Path::new(kodora_project::config::FILE_NAME);
    let folder = path
        .parent()
        .filter(|folder| !folder.as_os_str().is_empty());
    let name = path
        .file_name()
        .map(|name| name.to_string_lossy().to_lowercase())
        .unwrap_or_default();
    (
        u8::from(!is_robot_yaml),
        folder.map(Path::to_path_buf),
        name,
    )
}

/// The file the Code tab opens first: the first node, else robot.yaml.
pub fn first_file(files: &[PathBuf]) -> Option<&PathBuf> {
    files
        .iter()
        .find(|path| {
            path.starts_with("nodes") && path.extension().is_some_and(|extension| extension == "py")
        })
        .or_else(|| files.first())
}

/// When a file was last modified, and its size: it changed on disk when
/// they change.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Stamp {
    modified: Option<SystemTime>,
    len: u64,
}

impl Stamp {
    pub fn of(path: &Path) -> Option<Self> {
        let metadata = std::fs::metadata(path).ok()?;
        Some(Self {
            modified: metadata.modified().ok(),
            len: metadata.len(),
        })
    }
}

/// A file being edited.
pub struct Document {
    /// The file, in the project.
    pub path: PathBuf,
    pub language: Language,
    /// The text, with `\n` line endings.
    pub text: String,
    /// The text as it is on disk.
    saved: String,
    /// The file had `\r\n` line endings (Windows): it is saved with them.
    crlf: bool,
    /// The file started with a UTF-8 byte order mark: it is saved with it.
    bom: bool,
    /// What the file was on disk when read or saved.
    stamp: Option<Stamp>,
    /// Why the file is shown but cannot be edited.
    pub read_only: Option<String>,
}

/// The file changed on disk.
#[derive(Debug, PartialEq, Eq)]
pub enum DiskChange {
    /// Read again: it had no unsaved changes.
    Reloaded,
    /// Changed on disk, and here too: the user chooses.
    Conflict,
    /// It was deleted, or renamed.
    Gone,
}

impl Document {
    /// Reads the file at `path`.
    pub fn open(path: &Path) -> Result<Self, String> {
        let mut document = Self {
            path: path.to_path_buf(),
            language: Language::of(path),
            text: String::new(),
            saved: String::new(),
            crlf: false,
            bom: false,
            stamp: None,
            read_only: None,
        };
        document.read()?;
        Ok(document)
    }

    /// Reads the file again; unsaved changes are lost.
    pub fn read(&mut self) -> Result<(), String> {
        let stamp = Stamp::of(&self.path);
        let bytes = std::fs::read(&self.path)
            .map_err(|err| format!("cannot read {}: {err}", self.path.display()))?;
        self.read_only = None;
        let bytes = if bytes.len() as u64 > MAX_EDITED {
            self.read_only = Some(format!(
                "this file is too large to edit here ({} KB)",
                bytes.len() / 1024
            ));
            &bytes[..MAX_EDITED as usize]
        } else {
            &bytes[..]
        };
        self.bom = bytes.starts_with(b"\xEF\xBB\xBF");
        let bytes = if self.bom { &bytes[3..] } else { bytes };
        let text = match std::str::from_utf8(bytes) {
            Ok(text) => text.to_owned(),
            Err(_) => {
                self.read_only.get_or_insert_with(|| {
                    "this file is not UTF-8 text: it is shown, not edited".to_owned()
                });
                String::from_utf8_lossy(bytes).into_owned()
            }
        };
        self.crlf = text.contains("\r\n");
        let text = if self.crlf {
            text.replace("\r\n", "\n")
        } else {
            text
        };
        self.text.clone_from(&text);
        self.saved = text;
        self.stamp = stamp;
        Ok(())
    }

    /// The text differs from the file.
    pub fn dirty(&self) -> bool {
        self.read_only.is_none() && self.text != self.saved
    }

    /// Writes the text to the file, with its line endings.
    pub fn save(&mut self) -> Result<(), String> {
        if let Some(why) = &self.read_only {
            return Err(why.clone());
        }
        let mut bytes = Vec::with_capacity(self.text.len() + 3);
        if self.bom {
            bytes.extend_from_slice(b"\xEF\xBB\xBF");
        }
        if self.crlf {
            bytes.extend_from_slice(self.text.replace('\n', "\r\n").as_bytes());
        } else {
            bytes.extend_from_slice(self.text.as_bytes());
        }
        std::fs::write(&self.path, bytes)
            .map_err(|err| format!("cannot save {}: {err}", self.path.display()))?;
        self.saved.clone_from(&self.text);
        self.stamp = Stamp::of(&self.path);
        Ok(())
    }

    /// Looks whether the file changed on disk since it was read or saved;
    /// reads it again if nothing here would be lost.
    pub fn check_disk(&mut self) -> Option<DiskChange> {
        let stamp = Stamp::of(&self.path);
        if stamp == self.stamp {
            return None;
        }
        if stamp.is_none() {
            // Reported once.
            self.stamp = None;
            return Some(DiskChange::Gone);
        }
        // Touched, or saved with the same text: nothing to do.
        let same = std::fs::read(&self.path)
            .ok()
            .map(|bytes| self.matches_saved(&bytes));
        if same == Some(true) {
            self.stamp = stamp;
            return None;
        }
        if self.dirty() {
            // Asked once, until the user chooses.
            self.stamp = stamp;
            Some(DiskChange::Conflict)
        } else {
            match self.read() {
                Ok(()) => Some(DiskChange::Reloaded),
                Err(_) => Some(DiskChange::Gone),
            }
        }
    }

    /// Whether `bytes` are the text last read or saved.
    fn matches_saved(&self, bytes: &[u8]) -> bool {
        let bytes = bytes.strip_prefix(b"\xEF\xBB\xBF").unwrap_or(bytes);
        std::str::from_utf8(bytes).is_ok_and(|text| {
            if self.crlf {
                text.replace("\r\n", "\n") == self.saved
            } else {
                text == self.saved
            }
        })
    }
}

/// The file and line that a line of output points to, when it is a file
/// of the project: `File "…/nodes/avoid.py", line 12, in on_scan` (a
/// Python traceback), or `robot.yaml is not valid: line 5 column 4`.
pub fn output_location(text: &str, root: &Path) -> Option<(PathBuf, usize)> {
    if let Some(found) = traceback_location(text, root) {
        return Some(found);
    }
    let rest = text.split_once("robot.yaml is not valid: line ")?.1;
    let line = leading_number(rest)?;
    let path = root.join(kodora_project::config::FILE_NAME);
    path.is_file().then_some((path, line))
}

fn traceback_location(text: &str, root: &Path) -> Option<(PathBuf, usize)> {
    let rest = text.split_once("File \"")?.1;
    let (file, rest) = rest.split_once('"')?;
    let line = leading_number(rest.strip_prefix(", line ")?)?;
    let path = Path::new(file);
    let path = if path.is_absolute() {
        path.to_path_buf()
    } else {
        root.join(path)
    };
    let relative = relative_to(&path, root)?;
    // Not the files of the environment (.venv) or of Python's caches.
    let hidden = relative.components().any(|part| {
        let part = part.as_os_str().to_string_lossy();
        part.starts_with('.') || part == "__pycache__"
    });
    (!hidden && path.is_file()).then_some((root.join(relative), line))
}

/// `path` relative to `root`, if it is inside it (the same folder may be
/// written in two ways: `C:\Users` and `c:\users`, a link).
fn relative_to(path: &Path, root: &Path) -> Option<PathBuf> {
    if let Ok(relative) = path.strip_prefix(root) {
        return Some(relative.to_path_buf());
    }
    let path = std::fs::canonicalize(path).ok()?;
    let root = std::fs::canonicalize(root).ok()?;
    path.strip_prefix(&root).ok().map(Path::to_path_buf)
}

fn leading_number(text: &str) -> Option<usize> {
    let digits = text.chars().take_while(char::is_ascii_digit).count();
    text[..digits].parse().ok().filter(|line| *line > 0)
}

/// A change made by an editing key: the new text, and where the cursor and
/// the selection go (in characters).
#[derive(Debug, PartialEq, Eq)]
pub struct Edit {
    pub text: String,
    pub selection: (usize, usize),
}

/// Byte offset of the character `index` of `text`.
fn byte_at(text: &str, index: usize) -> usize {
    text.char_indices()
        .nth(index)
        .map_or(text.len(), |(byte, _)| byte)
}

fn char_count(text: &str) -> usize {
    text.chars().count()
}

/// The start of the line holding the byte `at`.
fn line_start(text: &str, at: usize) -> usize {
    text[..at].rfind('\n').map_or(0, |found| found + 1)
}

/// The byte ranges where the lines touched by the selection start.
fn selected_lines(text: &str, from: usize, to: usize) -> Vec<usize> {
    let first = line_start(text, from);
    // A selection that ends at the start of a line does not touch it.
    let last_byte = if to > from && text[..to].ends_with('\n') {
        to - 1
    } else {
        to
    };
    let mut starts = vec![first];
    for (offset, _) in text[first..last_byte].match_indices('\n') {
        starts.push(first + offset + 1);
    }
    starts
}

/// Tab: spaces up to the next indentation step, or every selected line
/// indented when the selection spans several lines.
pub fn indent(text: &str, selection: (usize, usize), step: usize) -> Edit {
    let (from, to) = ordered(selection);
    let (from_byte, to_byte) = (byte_at(text, from), byte_at(text, to));
    if !text[from_byte..to_byte].contains('\n') {
        let column = char_count(&text[line_start(text, from_byte)..from_byte]);
        let spaces = step - column % step;
        let mut new = String::with_capacity(text.len() + spaces);
        new.push_str(&text[..from_byte]);
        new.extend(std::iter::repeat_n(' ', spaces));
        new.push_str(&text[to_byte..]);
        return Edit {
            text: new,
            selection: (from + spaces, from + spaces),
        };
    }
    let starts = selected_lines(text, from_byte, to_byte);
    let pad = " ".repeat(step);
    let mut new = String::with_capacity(text.len() + starts.len() * step);
    let mut copied = 0;
    for start in &starts {
        new.push_str(&text[copied..*start]);
        // Empty lines stay empty.
        if !matches!(text[*start..].chars().next(), Some('\n') | None) {
            new.push_str(&pad);
        }
        copied = *start;
    }
    new.push_str(&text[copied..]);
    let added = char_count(&new) - char_count(text);
    let first_added = if matches!(text[starts[0]..].chars().next(), Some('\n') | None) {
        0
    } else {
        step
    };
    Edit {
        text: new,
        selection: (from + first_added.min(added), to + added),
    }
}

/// Shift+Tab: up to one indentation step removed from every line the
/// selection touches.
pub fn dedent(text: &str, selection: (usize, usize), step: usize) -> Edit {
    let (from, to) = ordered(selection);
    let (from_byte, to_byte) = (byte_at(text, from), byte_at(text, to));
    let starts = selected_lines(text, from_byte, to_byte);
    let mut new = String::with_capacity(text.len());
    let mut copied = 0;
    let mut removed_before_from = 0;
    let mut removed = 0;
    for start in &starts {
        new.push_str(&text[copied..*start]);
        let spaces = text[*start..]
            .bytes()
            .take(step)
            .take_while(|byte| *byte == b' ')
            .count();
        // A tab counts as one step.
        let cut = if spaces == 0 && text[*start..].starts_with('\t') {
            1
        } else {
            spaces
        };
        if *start <= from_byte {
            removed_before_from = cut.min(from_byte - start);
        }
        removed += cut;
        copied = start + cut;
    }
    new.push_str(&text[copied..]);
    Edit {
        text: new,
        selection: (
            from - removed_before_from,
            to.saturating_sub(removed).max(from - removed_before_from),
        ),
    }
}

/// Enter: a new line indented like the current one, one step more after a
/// line that opens a block (`def f():`, `nodes:`).
pub fn new_line(text: &str, selection: (usize, usize), language: Language) -> Edit {
    let (from, to) = ordered(selection);
    let (from_byte, to_byte) = (byte_at(text, from), byte_at(text, to));
    let start = line_start(text, from_byte);
    let before = &text[start..from_byte];
    let indentation: String = before
        .chars()
        .take_while(|c| *c == ' ' || *c == '\t')
        .collect();
    let code = before.split(" #").next().unwrap_or(before).trim_end();
    let opens = match language {
        Language::Python => code.ends_with(':') || code.ends_with(['(', '[', '{']),
        Language::Yaml => code.ends_with(':') || code.ends_with(": |") || code.ends_with(": >"),
        Language::Toml | Language::Plain => false,
    };
    let mut inserted = String::from("\n");
    inserted.push_str(&indentation);
    if opens {
        inserted.extend(std::iter::repeat_n(' ', language.indent()));
    }
    let mut new = String::with_capacity(text.len() + inserted.len());
    new.push_str(&text[..from_byte]);
    new.push_str(&inserted);
    new.push_str(&text[to_byte..]);
    let cursor = from + char_count(&inserted);
    Edit {
        text: new,
        selection: (cursor, cursor),
    }
}

fn ordered((a, b): (usize, usize)) -> (usize, usize) {
    if a <= b { (a, b) } else { (b, a) }
}

/// The character index where line `line` (from 1) starts.
pub fn line_char_index(text: &str, line: usize) -> usize {
    if line <= 1 {
        return 0;
    }
    let mut index = 0;
    let mut current = 1;
    for c in text.chars() {
        index += 1;
        if c == '\n' {
            current += 1;
            if current == line {
                return index;
            }
        }
    }
    index
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn project_files_are_listed_robot_yaml_first() {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path();
        for file in [
            "robot.yaml",
            "pyproject.toml",
            "README.md",
            "nodes/avoid.py",
            "nodes/Big.py",
            "worlds/room.yaml",
            "worlds/room.png",
            ".venv/lib/site.py",
            ".kodora/run.json",
            "nodes/__pycache__/avoid.cpython-313.pyc",
            "nodes/__pycache__/x.py",
        ] {
            let path = root.join(file);
            std::fs::create_dir_all(path.parent().unwrap()).unwrap();
            std::fs::write(path, "x\n").unwrap();
        }
        let files = project_files(root);
        let expected: Vec<PathBuf> = [
            "robot.yaml",
            "pyproject.toml",
            "README.md",
            "nodes/avoid.py",
            "nodes/Big.py",
            "worlds/room.yaml",
        ]
        .iter()
        .map(PathBuf::from)
        .collect();
        assert_eq!(files, expected);
        assert_eq!(first_file(&files), Some(&PathBuf::from("nodes/avoid.py")));
        assert_eq!(first_file(&files[..2]), Some(&PathBuf::from("robot.yaml")));
        assert_eq!(first_file(&[]), None);
    }

    #[test]
    fn files_are_saved_as_they_were_written() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("avoid.py");
        std::fs::write(&path, b"\xEF\xBB\xBFa = 1\r\nb = 2\r\n").unwrap();
        let mut document = Document::open(&path).unwrap();
        assert_eq!(document.text, "a = 1\nb = 2\n");
        assert!(!document.dirty());
        document.text.push_str("c = 'é'\n");
        assert!(document.dirty());
        document.save().unwrap();
        assert!(!document.dirty());
        assert_eq!(
            std::fs::read(&path).unwrap(),
            "\u{feff}a = 1\r\nb = 2\r\nc = 'é'\r\n".as_bytes()
        );

        let unix = tmp.path().join("unix.py");
        std::fs::write(&unix, "x\n").unwrap();
        let mut document = Document::open(&unix).unwrap();
        document.text = "y\n".to_owned();
        document.save().unwrap();
        assert_eq!(std::fs::read(&unix).unwrap(), b"y\n");
    }

    #[test]
    fn files_that_cannot_be_edited_are_shown() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("data.csv");
        std::fs::write(&path, b"caf\xE9\n").unwrap();
        let mut document = Document::open(&path).unwrap();
        assert!(document.read_only.is_some());
        assert_eq!(document.text, "caf\u{FFFD}\n");
        document.text.push('x');
        assert!(!document.dirty());
        assert!(document.save().is_err());
        assert_eq!(std::fs::read(&path).unwrap(), b"caf\xE9\n");

        let large = tmp.path().join("large.txt");
        std::fs::write(&large, "x".repeat(MAX_EDITED as usize + 10)).unwrap();
        let document = Document::open(&large).unwrap();
        assert!(document.read_only.as_ref().unwrap().contains("too large"));
        assert_eq!(document.text.len(), MAX_EDITED as usize);
    }

    /// Changes the file's modification time, as another program saving it
    /// would (some file systems keep times to the second).
    fn write_later(path: &Path, text: &str, seconds: u64) {
        std::fs::write(path, text).unwrap();
        let file = std::fs::File::options().write(true).open(path).unwrap();
        let later = SystemTime::now() + std::time::Duration::from_secs(seconds);
        file.set_modified(later).unwrap();
    }

    #[test]
    fn changes_made_elsewhere_are_noticed() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("avoid.py");
        std::fs::write(&path, "a = 1\n").unwrap();
        let mut document = Document::open(&path).unwrap();
        assert_eq!(document.check_disk(), None);

        // Nothing unsaved here: read again.
        write_later(&path, "a = 2\n", 5);
        assert_eq!(document.check_disk(), Some(DiskChange::Reloaded));
        assert_eq!(document.text, "a = 2\n");
        assert_eq!(document.check_disk(), None);

        // Unsaved changes here: asked once.
        document.text.push_str("b = 3\n");
        write_later(&path, "a = 4\n", 10);
        assert_eq!(document.check_disk(), Some(DiskChange::Conflict));
        assert_eq!(document.check_disk(), None);
        assert_eq!(document.text, "a = 2\nb = 3\n");

        // Touched with the same text: nothing.
        let mut fresh = Document::open(&path).unwrap();
        write_later(&path, "a = 4\n", 15);
        assert_eq!(fresh.check_disk(), None);

        std::fs::remove_file(&path).unwrap();
        assert_eq!(fresh.check_disk(), Some(DiskChange::Gone));
        assert_eq!(fresh.check_disk(), None);
    }

    #[test]
    fn tracebacks_point_to_the_files_of_the_project() {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path();
        std::fs::create_dir_all(root.join("nodes")).unwrap();
        std::fs::create_dir_all(root.join(".venv/lib")).unwrap();
        std::fs::write(root.join("nodes/avoid.py"), "x\n").unwrap();
        std::fs::write(root.join(".venv/lib/node.py"), "x\n").unwrap();
        std::fs::write(root.join("robot.yaml"), "x\n").unwrap();
        let avoid = root.join("nodes/avoid.py");

        let line = format!("  File \"{}\", line 12, in on_scan", avoid.display());
        assert_eq!(output_location(&line, root), Some((avoid.clone(), 12)));
        // Relative to the project, as `kd run` starts the nodes.
        let relative = format!(
            "  File \"{}\", line 3",
            Path::new("nodes").join("avoid.py").display()
        );
        assert_eq!(output_location(&relative, root), Some((avoid, 3)));
        // Kodora's own files, Python's, files that do not exist: not
        // followed.
        let library = format!(
            "  File \"{}\", line 40, in spin",
            root.join(".venv/lib/node.py").display()
        );
        assert_eq!(output_location(&library, root), None);
        assert_eq!(
            output_location("  File \"/usr/lib/python3.13/json.py\", line 1", root),
            None
        );
        assert_eq!(
            output_location("  File \"nodes/nope.py\", line 1", root),
            None
        );
        assert_eq!(output_location("heard hello 12", root), None);

        let invalid =
            "error[KD0502]: robot.yaml is not valid: line 5 column 4: did not find expected key";
        assert_eq!(
            output_location(invalid, root),
            Some((root.join("robot.yaml"), 5))
        );
    }

    #[test]
    fn tab_indents_to_the_next_step() {
        let edit = indent("ab\n", (1, 1), 4);
        assert_eq!(edit.text, "a   b\n");
        assert_eq!(edit.selection, (4, 4));
        // A selection on one line is replaced.
        let edit = indent("abcd", (3, 1), 4);
        assert_eq!(edit.text, "a   d");
        assert_eq!(edit.selection, (4, 4));
    }

    #[test]
    fn tab_and_shift_tab_move_selected_lines() {
        let text = "def f():\nx = 1\n\ny = 2\nz";
        // From inside line 2 to inside line 4.
        let edit = indent(text, (10, 18), 4);
        assert_eq!(edit.text, "def f():\n    x = 1\n\n    y = 2\nz");
        assert_eq!(edit.selection, (14, 26));
        let back = dedent(&edit.text, edit.selection, 4);
        assert_eq!(back.text, text);
        assert_eq!(back.selection, (10, 18));
        // A selection that ends at the start of a line leaves that line.
        let edit = indent("a\nb\n", (0, 2), 2);
        assert_eq!(edit.text, "  a\nb\n");
    }

    #[test]
    fn shift_tab_removes_at_most_one_step() {
        let edit = dedent("      x = 1", (8, 8), 4);
        assert_eq!(edit.text, "  x = 1");
        assert_eq!(edit.selection, (4, 4));
        let edit = dedent("  x", (3, 3), 4);
        assert_eq!(edit.text, "x");
        assert_eq!(edit.selection, (1, 1));
        let edit = dedent("\tx", (2, 2), 4);
        assert_eq!(edit.text, "x");
        let edit = dedent("x", (0, 0), 4);
        assert_eq!(edit.text, "x");
        assert_eq!(edit.selection, (0, 0));
        // The cursor in the indentation stays at the start.
        let edit = dedent("    x", (2, 2), 4);
        assert_eq!(edit.selection, (0, 0));
    }

    #[test]
    fn enter_keeps_the_indentation() {
        let python = "def f():\n    if x:  # check";
        let edit = new_line(python, (8, 8), Language::Python);
        assert_eq!(edit.text, "def f():\n    \n    if x:  # check");
        assert_eq!(edit.selection, (13, 13));
        let end = char_count(python);
        let edit = new_line(python, (end, end), Language::Python);
        assert!(edit.text.ends_with("# check\n        "), "{:?}", edit.text);
        let edit = new_line("    x = 1", (9, 9), Language::Python);
        assert_eq!(edit.text, "    x = 1\n    ");
        let edit = new_line("nodes:", (6, 6), Language::Yaml);
        assert_eq!(edit.text, "nodes:\n  ");
        let edit = new_line("  name: rover", (13, 13), Language::Yaml);
        assert_eq!(edit.text, "  name: rover\n  ");
        // The selection is replaced.
        let edit = new_line("ab", (0, 2), Language::Plain);
        assert_eq!(edit.text, "\n");
        assert_eq!(edit.selection, (1, 1));
    }

    #[test]
    fn lines_start_at_characters() {
        let text = "ab\ncé\n\nd";
        assert_eq!(line_char_index(text, 1), 0);
        assert_eq!(line_char_index(text, 2), 3);
        assert_eq!(line_char_index(text, 3), 6);
        assert_eq!(line_char_index(text, 4), 7);
        assert_eq!(line_char_index(text, 99), 8);
    }
}

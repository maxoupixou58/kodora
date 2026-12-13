//! Changing `robot.yaml` from the window, without losing what the user wrote.
//!
//! The window adds and removes nodes, sets parameters and renames topics,
//! and adds, changes and removes the parts of the robot (`parts:`).
//! Rewriting the whole file would lose the comments that explain it, so each
//! change touches only the lines it needs:
//!
//! - the file is read as lines, with their indentation;
//! - the change finds its place by following keys (`nodes:`, then `avoid:`,
//!   then `params:`);
//! - the new text is parsed again, and the change is refused if it does not
//!   give the expected value: the file is then left as it was.
//!
//! Only the block style that `kd new` writes is understood, plus `{ … }` on
//! one line for `params:` and `topics:`, and for each part of `parts:`.
//! Anything else (`nodes:` written as `{ … }`, lists, quoted keys) is
//! refused with KD0508, which says to change the file in the Code tab
//! instead.

use std::path::Path;

use indexmap::IndexMap;
use serde_json::{Map, Value};

use crate::Error;
use crate::config::FILE_NAME;

/// What a node runs: one of its own scripts, or a node that comes with
/// Kodora.
#[derive(Debug, Clone, PartialEq)]
pub enum Source {
    /// `run: nodes/avoid.py`: a script of the project.
    Run(String),
    /// `use: avoid`: a ready-made node of Kodora.
    Use(String),
}

impl Source {
    fn key(&self) -> &'static str {
        match self {
            Source::Run(_) => "run",
            Source::Use(_) => "use",
        }
    }

    fn value(&self) -> &str {
        match self {
            Source::Run(value) | Source::Use(value) => value,
        }
    }
}

/// One change to `robot.yaml`.
#[derive(Debug, Clone, PartialEq)]
pub enum Change {
    /// Adds a node at the end of `nodes:`.
    AddNode {
        name: String,
        source: Source,
        params: Map<String, Value>,
    },
    /// Removes a node, with the comment lines just above it.
    RemoveNode { name: String },
    /// Replaces what a node runs (`run:` or `use:`).
    SetSource { node: String, source: Source },
    /// Sets a parameter of a node (in `params:`).
    SetParam {
        node: String,
        param: String,
        value: Value,
    },
    /// Removes a parameter of a node.
    RemoveParam { node: String, param: String },
    /// Renames a topic of a node (in `topics:`): the node uses `to` where
    /// its code says `topic`.
    SetTopic {
        node: String,
        topic: String,
        to: String,
    },
    /// Removes the renaming of a topic of a node.
    RemoveTopic { node: String, topic: String },
    /// Adds a part at the end of `parts:`, on one line:
    /// `key: { part: rplidar-a1, at: [0.04, 0] }`. Without `parts:`, the
    /// section is made before `simulator:` or `nodes:`.
    AddPart {
        key: String,
        /// Its fields, in this order (`part:` or `shape:` first).
        fields: Vec<(String, Value)>,
    },
    /// Sets a field of a part (`at:`, `turn:`, `size:`…), in the order of
    /// [`kodora_parts::Entry::FIELDS`] when it is new.
    SetPartField {
        key: String,
        field: String,
        value: Value,
    },
    /// Removes a field of a part.
    RemovePartField { key: String, field: String },
    /// Removes a part, with the comment lines just above it.
    RemovePart { key: String },
}

/// Applies `change` to the file `path`.
pub fn apply_to_file(path: &Path, change: &Change) -> Result<(), Error> {
    let text = std::fs::read_to_string(path)
        .map_err(|err| Error::new("KD0501", format!("cannot read {}: {err}", path.display())))?;
    let changed = apply(&text, change)?;
    std::fs::write(path, changed)
        .map_err(|err| Error::new("KD0604", format!("cannot write {}: {err}", path.display())))
}

/// Applies `change` to the text of a `robot.yaml`, and returns the new text.
pub fn apply(text: &str, change: &Change) -> Result<String, Error> {
    let mut doc = Doc::parse(text);
    match change {
        Change::AddNode {
            name,
            source,
            params,
        } => doc.add_node(name, source, params)?,
        Change::RemoveNode { name } => doc.remove_node(name)?,
        Change::SetSource { node, source } => doc.set_source(node, source)?,
        Change::SetParam { node, param, value } => {
            doc.set_entry(node, "params", param, &to_yaml(value))?
        }
        Change::RemoveParam { node, param } => doc.remove_entry(node, "params", param)?,
        Change::SetTopic { node, topic, to } => {
            doc.set_entry(node, "topics", topic, &to_yaml(&Value::String(to.clone())))?
        }
        Change::RemoveTopic { node, topic } => doc.remove_entry(node, "topics", topic)?,
        Change::AddPart { key, fields } => doc.add_part(key, fields)?,
        Change::SetPartField { key, field, value } => {
            doc.set_part_field(key, field, Some(&to_yaml(value)))?
        }
        Change::RemovePartField { key, field } => doc.set_part_field(key, field, None)?,
        Change::RemovePart { key } => doc.remove_part(key)?,
    }
    let changed = doc.render();
    check(&changed, change)?;
    Ok(changed)
}

/// The error for a file that this module cannot change safely.
fn cannot(why: impl Into<String>) -> Error {
    Error::new(
        "KD0508",
        format!("cannot change {FILE_NAME} automatically: {}", why.into()),
    )
    .with_fix(format!(
        "make this change by hand in {FILE_NAME} (in the Code tab of the window): \
         the window only changes files written like the ones of `kd new`"
    ))
}

// -- reading the lines --------------------------------------------------------

#[derive(Debug, Clone, PartialEq)]
enum Kind {
    Blank,
    Comment,
    /// `key: value  # comment` (value and comment may be empty).
    Key {
        key: String,
        value: String,
        /// Byte column of `#`, when there is a comment.
        comment_at: Option<usize>,
    },
    /// Anything else: list items, flow values on several lines…
    Other,
}

#[derive(Debug, Clone)]
struct Line {
    text: String,
    indent: usize,
    kind: Kind,
}

impl Line {
    fn new(text: String) -> Self {
        let indent = text.len() - text.trim_start_matches(' ').len();
        let body = &text[indent..];
        let kind = if body.trim().is_empty() {
            Kind::Blank
        } else if body.starts_with('#') || body.trim_end() == "---" {
            Kind::Comment
        } else {
            match split_key(body) {
                Some((key, rest)) => {
                    let (value, comment) = split_comment(rest);
                    let comment_at = comment.map(|offset| text.len() - rest.len() + offset);
                    Kind::Key {
                        key: key.to_owned(),
                        value: value.to_owned(),
                        comment_at,
                    }
                }
                None => Kind::Other,
            }
        };
        Self { text, indent, kind }
    }

    fn key(&self) -> Option<&str> {
        match &self.kind {
            Kind::Key { key, .. } => Some(key),
            _ => None,
        }
    }

    fn value(&self) -> &str {
        match &self.kind {
            Kind::Key { value, .. } => value,
            _ => "",
        }
    }

    /// Content (not blank, not a comment).
    fn is_content(&self) -> bool {
        matches!(self.kind, Kind::Key { .. } | Kind::Other)
    }

    /// This line with another value. Its comment stays in its column, or
    /// two spaces after a value too long for it.
    fn with_value(&self, value: &str) -> Line {
        self.with_key_and_value(self.key().unwrap_or_default(), value)
    }

    fn with_key_and_value(&self, key: &str, value: &str) -> Line {
        let mut text = format!("{}{key}:", " ".repeat(self.indent));
        if !value.is_empty() {
            text.push(' ');
            text.push_str(value);
        }
        if let Kind::Key {
            comment_at: Some(column),
            ..
        } = self.kind
        {
            let comment = &self.text[column..];
            let padding = if text.len() < column {
                column - text.len()
            } else {
                2
            };
            text.push_str(&" ".repeat(padding));
            text.push_str(comment);
        }
        Line::new(text)
    }
}

/// `key: rest` → (`key`, `rest`), for plain keys only.
fn split_key(body: &str) -> Option<(&str, &str)> {
    let end = body.find(|c: char| !is_key_char(c))?;
    let (key, rest) = body.split_at(end);
    if key.is_empty() || key.starts_with('-') {
        return None;
    }
    let rest = rest.strip_prefix(':')?;
    if !(rest.is_empty() || rest.starts_with(' ')) {
        return None;
    }
    Some((key, rest))
}

fn is_key_char(c: char) -> bool {
    c.is_ascii_alphanumeric() || matches!(c, '_' | '-' | '.' | '/')
}

/// Splits ` value  # comment` into the trimmed value and the byte offset of
/// `#` in `rest` (outside quotes, after a space).
fn split_comment(rest: &str) -> (&str, Option<usize>) {
    let mut quote: Option<char> = None;
    let mut previous = ' ';
    for (offset, c) in rest.char_indices() {
        match quote {
            Some(open) if c == open => quote = None,
            Some(_) => {}
            None if c == '"' || c == '\'' => quote = Some(c),
            None if c == '#' && previous.is_whitespace() => {
                return (rest[..offset].trim(), Some(offset));
            }
            None => {}
        }
        previous = c;
    }
    (rest.trim(), None)
}

// -- the document ---------------------------------------------------------------

struct Doc {
    lines: Vec<Line>,
    /// `\r\n` when the file uses Windows line endings.
    newline: &'static str,
    /// The file ends with a line break.
    final_newline: bool,
    /// Indentation step of the file (2 by default).
    step: usize,
}

impl Doc {
    fn parse(text: &str) -> Self {
        let newline = if text.contains("\r\n") { "\r\n" } else { "\n" };
        let final_newline = text.ends_with('\n') || text.is_empty();
        let body = text.strip_suffix('\n').unwrap_or(text);
        let lines: Vec<Line> = if body.is_empty() {
            Vec::new()
        } else {
            body.split('\n')
                .map(|line| Line::new(line.trim_end_matches('\r').to_owned()))
                .collect()
        };
        let step = lines
            .iter()
            .filter(|line| line.is_content())
            .map(|line| line.indent)
            .find(|&indent| indent > 0)
            .unwrap_or(2);
        Self {
            lines,
            newline,
            final_newline,
            step,
        }
    }

    fn render(&self) -> String {
        let mut text = self
            .lines
            .iter()
            .map(|line| line.text.as_str())
            .collect::<Vec<_>>()
            .join(self.newline);
        if self.final_newline {
            text.push_str(self.newline);
        }
        text
    }

    /// One past the last line of the block that starts at `at`: the lines
    /// below it that are more indented (blank lines at its end excluded).
    fn block_end(&self, at: usize) -> usize {
        let indent = self.lines[at].indent;
        let mut end = at + 1;
        for (index, line) in self.lines.iter().enumerate().skip(at + 1) {
            match line.kind {
                Kind::Blank => {}
                _ if line.indent > indent => end = index + 1,
                _ => break,
            }
        }
        end
    }

    /// Indentation of the content lines of the block at `at`, if it has
    /// any; an error if they are not all `key:` lines at one indentation.
    fn child_indent(&self, at: usize) -> Result<Option<usize>, Error> {
        let mut indent = None;
        for line in &self.lines[at + 1..self.block_end(at)] {
            if !line.is_content() {
                continue;
            }
            let first = *indent.get_or_insert(line.indent);
            if line.indent == first && line.key().is_none() {
                return Err(cannot(format!(
                    "line `{}` is not `key: value`",
                    line.text.trim()
                )));
            }
        }
        Ok(indent)
    }

    /// The line of `key` directly in the block at `parent` (the top level
    /// when `None`).
    fn find(&self, parent: Option<usize>, key: &str) -> Result<Option<usize>, Error> {
        let (range, indent) = match parent {
            None => (0..self.lines.len(), Some(0)),
            Some(at) => (at + 1..self.block_end(at), self.child_indent(at)?),
        };
        let Some(indent) = indent else {
            return Ok(None);
        };
        let mut found = None;
        for index in range {
            let line = &self.lines[index];
            if line.indent == indent && line.key() == Some(key) {
                if found.is_some() {
                    return Err(cannot(format!("`{key}:` appears twice")));
                }
                found = Some(index);
            }
        }
        Ok(found)
    }

    /// The `nodes:` line, which must be a block (or `{}`, made a block).
    fn nodes(&mut self) -> Result<Option<usize>, Error> {
        let Some(at) = self.find(None, "nodes")? else {
            return Ok(None);
        };
        match self.lines[at].value() {
            "" => {}
            "{}" => self.lines[at] = self.lines[at].with_value(""),
            _ => return Err(cannot("`nodes:` is written on one line")),
        }
        Ok(Some(at))
    }

    fn node(&mut self, name: &str) -> Result<usize, Error> {
        let nodes = self.nodes()?;
        match nodes {
            Some(nodes) => self.find(Some(nodes), name)?,
            None => None,
        }
        .ok_or_else(|| cannot(format!("there is no node `{name}`")))
    }

    /// Indentation for new lines in the block at `at`.
    fn indent_in(&self, at: usize) -> Result<usize, Error> {
        Ok(self
            .child_indent(at)?
            .unwrap_or(self.lines[at].indent + self.step))
    }

    fn insert(&mut self, at: usize, lines: Vec<String>) {
        let new = lines.into_iter().map(Line::new);
        self.lines.splice(at..at, new);
    }

    fn add_node(
        &mut self,
        name: &str,
        source: &Source,
        params: &Map<String, Value>,
    ) -> Result<(), Error> {
        check_key(name)?;
        let nodes = match self.nodes()? {
            Some(at) => at,
            None => {
                // After the last line with content: trailing blank lines stay
                // at the end.
                let at = self
                    .lines
                    .iter()
                    .rposition(|line| !matches!(line.kind, Kind::Blank))
                    .map_or(0, |last| last + 1);
                self.insert(at, vec!["nodes:".to_owned()]);
                at
            }
        };
        if self.find(Some(nodes), name)?.is_some() {
            return Err(cannot(format!("there is already a node `{name}`")));
        }
        let indent = self.indent_in(nodes)?;
        let (node, inner) = (" ".repeat(indent), " ".repeat(indent + self.step));
        let mut lines = vec![
            format!("{node}{name}:"),
            format!(
                "{inner}{}: {}",
                source.key(),
                to_yaml_string(source.value())
            ),
        ];
        if !params.is_empty() {
            lines.push(format!("{inner}params:"));
            let entry = " ".repeat(indent + 2 * self.step);
            for (param, value) in params {
                check_key(param)?;
                lines.push(format!("{entry}{param}: {}", to_yaml(value)));
            }
        }
        let end = self.block_end(nodes);
        self.insert(end, lines);
        Ok(())
    }

    /// The `parts:` line, which must be a block (or `{}`, made a block).
    fn parts(&mut self) -> Result<Option<usize>, Error> {
        let Some(at) = self.find(None, "parts")? else {
            return Ok(None);
        };
        match self.lines[at].value() {
            "" => {}
            "{}" => self.lines[at] = self.lines[at].with_value(""),
            _ => return Err(cannot("`parts:` is written on one line")),
        }
        Ok(Some(at))
    }

    fn add_part(&mut self, key: &str, fields: &[(String, Value)]) -> Result<(), Error> {
        check_key(key)?;
        let parts = match self.parts()? {
            Some(at) => at,
            None => {
                // Before the simulator or the nodes, and the comments just
                // above them, which are about them; else at the end.
                let mut at = None;
                for section in ["simulator", "nodes"] {
                    if let Some(found) = self.find(None, section)? {
                        at = Some(at.map_or(found, |at: usize| at.min(found)));
                    }
                }
                match at {
                    Some(mut at) => {
                        while at > 0 && self.lines[at - 1].kind == Kind::Comment {
                            at -= 1;
                        }
                        // Set apart as the section it comes before is.
                        let mut lines = vec!["parts:".to_owned()];
                        if at > 0 && self.lines[at - 1].kind == Kind::Blank {
                            lines.push(String::new());
                        }
                        self.insert(at, lines);
                        at
                    }
                    None => {
                        let at = self
                            .lines
                            .iter()
                            .rposition(|line| !matches!(line.kind, Kind::Blank))
                            .map_or(0, |last| last + 1);
                        self.insert(at, vec!["parts:".to_owned()]);
                        at
                    }
                }
            }
        };
        if self.find(Some(parts), key)?.is_some() {
            return Err(cannot(format!("there is already a part `{key}`")));
        }
        let mut entries = IndexMap::new();
        for (field, value) in fields {
            check_key(field)?;
            entries.insert(field.clone(), to_yaml(value));
        }
        let indent = " ".repeat(self.indent_in(parts)?);
        let end = self.block_end(parts);
        self.insert(end, vec![format!("{indent}{key}: {}", flow(&entries))]);
        Ok(())
    }

    /// The line of the part `key` in `parts:`.
    fn part(&mut self, key: &str) -> Result<usize, Error> {
        let parts = self.parts()?;
        match parts {
            Some(parts) => self.find(Some(parts), key)?,
            None => None,
        }
        .ok_or_else(|| cannot(format!("there is no part `{key}`")))
    }

    /// Sets the field `field` of the part `key` to `value` (YAML on one
    /// line), or removes it (`None`). A part on one line stays on one
    /// line.
    fn set_part_field(&mut self, key: &str, field: &str, value: Option<&str>) -> Result<(), Error> {
        check_key(field)?;
        let at = self.part(key)?;
        if let Some(entries) = self.flow_entries(at)? {
            let mut entries = entries;
            match value {
                Some(value) => {
                    entries.insert(field.to_owned(), value.to_owned());
                    entries = in_order(entries);
                }
                None => {
                    entries.shift_remove(field);
                }
            }
            self.lines[at] = self.lines[at].with_value(&flow(&entries));
            return Ok(());
        }
        match (self.find(Some(at), field)?, value) {
            (Some(line), Some(value)) => self.lines[line] = self.lines[line].with_value(value),
            (Some(line), None) => {
                let end = self.block_end(line);
                self.lines.drain(line..end);
            }
            (None, Some(value)) => {
                let indent = " ".repeat(self.indent_in(at)?);
                let end = self.block_end(at);
                self.insert(end, vec![format!("{indent}{field}: {value}")]);
            }
            (None, None) => {}
        }
        Ok(())
    }

    fn remove_part(&mut self, key: &str) -> Result<(), Error> {
        let at = self.part(key)?;
        self.remove_block(at);
        let parts = self.find(None, "parts")?;
        if let Some(parts) = parts
            && self.child_indent(parts)?.is_none()
        {
            self.lines[parts] = self.lines[parts].with_value("{}");
        }
        Ok(())
    }

    /// Removes the block at `at`, with the comments just above it, which
    /// are about it.
    fn remove_block(&mut self, at: usize) {
        let indent = self.lines[at].indent;
        let mut start = at;
        while start > 0
            && self.lines[start - 1].kind == Kind::Comment
            && self.lines[start - 1].indent == indent
        {
            start -= 1;
        }
        let end = self.block_end(at);
        self.lines.drain(start..end);
    }

    fn remove_node(&mut self, name: &str) -> Result<(), Error> {
        let at = self.node(name)?;
        self.remove_block(at);
        let nodes = self.find(None, "nodes")?;
        if let Some(nodes) = nodes
            && self.child_indent(nodes)?.is_none()
        {
            self.lines[nodes] = self.lines[nodes].with_value("{}");
        }
        Ok(())
    }

    fn set_source(&mut self, node: &str, source: &Source) -> Result<(), Error> {
        let at = self.node(node)?;
        let value = to_yaml_string(source.value());
        let run = self.find(Some(at), "run")?;
        let used = self.find(Some(at), "use")?;
        match (run, used) {
            (Some(line), None) | (None, Some(line)) => {
                self.lines[line] = self.lines[line].with_key_and_value(source.key(), &value);
            }
            (None, None) => {
                let indent = " ".repeat(self.indent_in(at)?);
                self.insert(at + 1, vec![format!("{indent}{}: {value}", source.key())]);
            }
            (Some(_), Some(_)) => {
                return Err(cannot(format!("node `{node}` has both `run:` and `use:`")));
            }
        }
        Ok(())
    }

    /// Sets `key: value` in the section (`params:` or `topics:`) of a node.
    fn set_entry(
        &mut self,
        node: &str,
        section: &str,
        key: &str,
        value: &str,
    ) -> Result<(), Error> {
        check_key(key)?;
        let at = self.node(node)?;
        let Some(section_at) = self.find(Some(at), section)? else {
            let indent = self.indent_in(at)?;
            let lines = vec![
                format!("{}{section}:", " ".repeat(indent)),
                format!("{}{key}: {value}", " ".repeat(indent + self.step)),
            ];
            let end = self.block_end(at);
            self.insert(end, lines);
            return Ok(());
        };
        if let Some(mut entries) = self.flow_entries(section_at)? {
            entries.insert(key.to_owned(), value.to_owned());
            self.lines[section_at] = self.lines[section_at].with_value(&flow(&entries));
            return Ok(());
        }
        match self.find(Some(section_at), key)? {
            Some(line) => self.lines[line] = self.lines[line].with_value(value),
            None => {
                let indent = " ".repeat(self.indent_in(section_at)?);
                let end = self.block_end(section_at);
                self.insert(end, vec![format!("{indent}{key}: {value}")]);
            }
        }
        Ok(())
    }

    fn remove_entry(&mut self, node: &str, section: &str, key: &str) -> Result<(), Error> {
        let at = self.node(node)?;
        let Some(section_at) = self.find(Some(at), section)? else {
            return Ok(());
        };
        if let Some(mut entries) = self.flow_entries(section_at)? {
            entries.shift_remove(key);
            if entries.is_empty() {
                self.lines.remove(section_at);
            } else {
                self.lines[section_at] = self.lines[section_at].with_value(&flow(&entries));
            }
            return Ok(());
        }
        if let Some(line) = self.find(Some(section_at), key)? {
            let end = self.block_end(line);
            self.lines.drain(line..end);
        }
        if self.child_indent(section_at)?.is_none() {
            let end = self.block_end(section_at);
            self.lines.drain(section_at..end);
        }
        Ok(())
    }

    /// The entries of `section: { a: 1, b: x }` written on one line, as
    /// YAML texts; `None` for a block section.
    fn flow_entries(&self, at: usize) -> Result<Option<IndexMap<String, String>>, Error> {
        let value = self.lines[at].value();
        if value.is_empty() {
            return Ok(None);
        }
        if !value.starts_with('{') {
            return Err(cannot(format!("`{}` is not a list of `key: value`", value)));
        }
        let map: IndexMap<String, Value> = serde_saphyr::from_str(value)
            .map_err(|err| cannot(format!("cannot read `{value}`: {err}")))?;
        Ok(Some(
            map.into_iter()
                .map(|(key, value)| (key, to_yaml(&value)))
                .collect(),
        ))
    }
}

/// The fields of a part in the order robot.yaml writes them: `part:`
/// first, then its sizes, where it is, its power…; unknown ones last.
fn in_order(entries: IndexMap<String, String>) -> IndexMap<String, String> {
    let rank = |field: &str| {
        kodora_parts::Entry::FIELDS
            .iter()
            .position(|known| *known == field)
            .unwrap_or(usize::MAX)
    };
    let mut entries: Vec<(String, String)> = entries.into_iter().collect();
    // A stable sort: fields of the same rank keep their order.
    entries.sort_by_key(|(field, _)| rank(field));
    entries.into_iter().collect()
}

fn flow(entries: &IndexMap<String, String>) -> String {
    if entries.is_empty() {
        return "{}".to_owned();
    }
    let inner: Vec<String> = entries
        .iter()
        .map(|(key, value)| format!("{key}: {value}"))
        .collect();
    format!("{{ {} }}", inner.join(", "))
}

fn check_key(key: &str) -> Result<(), Error> {
    if key.is_empty() || key.starts_with('-') || !key.chars().all(is_key_char) {
        return Err(cannot(format!("`{key}` cannot be written as a key")));
    }
    Ok(())
}

// -- values ---------------------------------------------------------------------

/// `value` written in YAML, on one line.
pub fn to_yaml(value: &Value) -> String {
    match value {
        Value::Null => "null".to_owned(),
        Value::Bool(value) => value.to_string(),
        Value::Number(number) => number.to_string(),
        Value::String(text) => to_yaml_string(text),
        Value::Array(items) => {
            let items: Vec<String> = items.iter().map(to_yaml).collect();
            format!("[{}]", items.join(", "))
        }
        Value::Object(map) => {
            if map.is_empty() {
                return "{}".to_owned();
            }
            let entries: Vec<String> = map
                .iter()
                .map(|(key, value)| format!("{}: {}", to_yaml_string(key), to_yaml(value)))
                .collect();
            format!("{{ {} }}", entries.join(", "))
        }
    }
}

/// A string in YAML: as it is when that is unambiguous (`nodes/avoid.py`),
/// else between double quotes.
fn to_yaml_string(text: &str) -> String {
    const SPECIAL: [&str; 10] = [
        "true", "false", "null", "yes", "no", "on", "off", "y", "n", "~",
    ];
    let plain = text
        .chars()
        .next()
        .is_some_and(|c| c.is_ascii_alphabetic() || c == '_' || c == '/')
        && text
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || matches!(c, '_' | '-' | '.' | '/'))
        && !SPECIAL.contains(&text.to_ascii_lowercase().as_str());
    if plain {
        text.to_owned()
    } else {
        // A JSON string is a valid YAML double-quoted string.
        Value::String(text.to_owned()).to_string()
    }
}

// -- checking the result --------------------------------------------------------

/// Parses the changed text and checks that it holds what `change` asked for.
fn check(text: &str, change: &Change) -> Result<(), Error> {
    let doc: Value = serde_saphyr::from_str(text)
        .map_err(|err| cannot(format!("the result would not be valid YAML ({err})")))?;
    let node = |name: &str| doc.get("nodes").and_then(|nodes| nodes.get(name));
    let part = |key: &str| doc.get("parts").and_then(|parts| parts.get(key));
    let entry = |name: &str, section: &str, key: &str| {
        node(name)
            .and_then(|node| node.get(section))
            .and_then(|section| section.get(key))
    };
    let ok = match change {
        Change::AddNode {
            name,
            source,
            params,
        } => node(name).is_some_and(|node| {
            node.get(source.key()).and_then(Value::as_str) == Some(source.value())
                && params
                    .iter()
                    .all(|(key, value)| node.get("params").and_then(|p| p.get(key)) == Some(value))
        }),
        Change::RemoveNode { name } => node(name).is_none(),
        Change::SetSource { node: name, source } => node(name).is_some_and(|node| {
            node.get(source.key()).and_then(Value::as_str) == Some(source.value())
        }),
        Change::SetParam {
            node: name,
            param,
            value,
        } => entry(name, "params", param).is_some_and(|found| same(found, value)),
        Change::RemoveParam { node: name, param } => entry(name, "params", param).is_none(),
        Change::SetTopic {
            node: name,
            topic,
            to,
        } => entry(name, "topics", topic).and_then(Value::as_str) == Some(to),
        Change::RemoveTopic { node: name, topic } => entry(name, "topics", topic).is_none(),
        Change::AddPart { key, fields } => part(key).is_some_and(|part| {
            fields
                .iter()
                .all(|(field, value)| part.get(field).is_some_and(|found| same(found, value)))
        }),
        Change::SetPartField { key, field, value } => part(key)
            .and_then(|part| part.get(field))
            .is_some_and(|found| same(found, value)),
        Change::RemovePartField { key, field } => {
            part(key).is_some_and(|part| part.get(field).is_none())
        }
        Change::RemovePart { key } => part(key).is_none(),
    };
    if ok {
        Ok(())
    } else {
        Err(cannot(
            "the file is not written in a way this change understands",
        ))
    }
}

/// Equal values, where numbers compare by value (`1` and `1.0`), in
/// lists too.
fn same(a: &Value, b: &Value) -> bool {
    match (a, b) {
        (Value::Array(a), Value::Array(b)) => {
            a.len() == b.len() && a.iter().zip(b).all(|(a, b)| same(a, b))
        }
        _ => match (a.as_f64(), b.as_f64()) {
            (Some(x), Some(y)) => x == y,
            _ => a == b,
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    const HELLO: &str = "\
# Your robot: the nodes to start and their parameters.
# Start everything with: kd run
name: hello
nodes:
  talker:
    run: nodes/talker.py
    params:
      rate_hz: 2
  listener:
    run: nodes/listener.py
";

    const ROVER: &str = "\
# Your robot: a simulated mobile robot and the nodes that drive it.
name: rover
simulator:
  world: worlds/room.yaml   # or worlds/maze.yaml, a world drawn as an image
  noise: true               # false: perfect lidar and wheels
nodes:
  avoid:
    run: nodes/avoid.py
    params:
      speed: 0.3            # m/s
      safe_distance: 0.5    # m
";

    fn change(text: &str, change: Change) -> String {
        apply(text, &change).unwrap()
    }

    fn set_param(node: &str, param: &str, value: Value) -> Change {
        Change::SetParam {
            node: node.into(),
            param: param.into(),
            value,
        }
    }

    /// Every comment of `before` is still in `after`.
    fn keeps_comments(before: &str, after: &str) {
        for line in before.lines() {
            if let Some(at) = line.find('#') {
                assert!(
                    after.contains(&line[at..]),
                    "lost `{}` in:\n{after}",
                    &line[at..]
                );
            }
        }
    }

    #[test]
    fn a_parameter_changes_in_place_and_keeps_its_comment() {
        let after = change(ROVER, set_param("avoid", "speed", json!(0.5)));
        assert_eq!(
            after,
            ROVER.replace(
                "      speed: 0.3            # m/s",
                "      speed: 0.5            # m/s"
            )
        );
        // A longer value pushes the comment, which stays on its line.
        let after = change(ROVER, set_param("avoid", "speed", json!(0.123456789012345)));
        assert!(
            after.contains("      speed: 0.123456789012345  # m/s\n"),
            "{after}"
        );
    }

    #[test]
    fn a_new_parameter_goes_at_the_end_of_params() {
        let after = change(ROVER, set_param("avoid", "turn", json!(1.0)));
        assert!(
            after.ends_with("      safe_distance: 0.5    # m\n      turn: 1.0\n"),
            "{after}"
        );
        // A node without params gets the section.
        let after = change(HELLO, set_param("listener", "verbose", json!(true)));
        assert!(
            after.ends_with(
                "  listener:\n    run: nodes/listener.py\n    params:\n      verbose: true\n"
            ),
            "{after}"
        );
        keeps_comments(HELLO, &after);
    }

    #[test]
    fn params_on_one_line_stay_on_one_line() {
        let text = "name: hello\nnodes:\n  talker:\n    run: nodes/talker.py\n    \
                    params: { rate_hz: 2 }   # per second\n";
        let after = change(text, set_param("talker", "label", json!("fast lane")));
        assert!(
            after.contains("    params: { rate_hz: 2, label: \"fast lane\" }  # per second\n"),
            "{after}"
        );
        let after = change(
            &after,
            Change::RemoveParam {
                node: "talker".into(),
                param: "rate_hz".into(),
            },
        );
        assert!(
            after.contains("    params: { label: \"fast lane\" }"),
            "{after}"
        );
        let after = change(
            &after,
            Change::RemoveParam {
                node: "talker".into(),
                param: "label".into(),
            },
        );
        assert!(!after.contains("params"), "{after}");
    }

    #[test]
    fn values_are_written_so_that_they_read_back_the_same() {
        for value in [
            json!(2),
            json!(-0.25),
            json!(true),
            json!("no"),
            json!("1.5"),
            json!("nodes/avoid.py"),
            json!("with: colon # and hash"),
            json!([1.0, 2.5]),
            json!({"x": 1, "y": "a b"}),
            json!(null),
        ] {
            let after = change(HELLO, set_param("talker", "value", value.clone()));
            let doc: Value = serde_saphyr::from_str(&after).unwrap();
            assert!(
                same(&doc["nodes"]["talker"]["params"]["value"], &value),
                "{value} → {after}"
            );
        }
    }

    #[test]
    fn nodes_are_added_at_the_end() {
        let after = change(
            ROVER,
            Change::AddNode {
                name: "safety".into(),
                source: Source::Use("safety_stop".into()),
                params: Map::from_iter([("distance".to_owned(), json!(0.3))]),
            },
        );
        assert_eq!(
            after,
            format!("{ROVER}  safety:\n    use: safety_stop\n    params:\n      distance: 0.3\n")
        );
        // Without nodes yet.
        let text = "name: rover\nsimulator:\n  world: worlds/room.yaml\n\n";
        let after = change(
            text,
            Change::AddNode {
                name: "avoid".into(),
                source: Source::Run("nodes/avoid.py".into()),
                params: Map::new(),
            },
        );
        assert_eq!(
            after,
            "name: rover\nsimulator:\n  world: worlds/room.yaml\nnodes:\n  avoid:\n    \
             run: nodes/avoid.py\n\n"
        );
    }

    #[test]
    fn a_node_cannot_be_added_twice() {
        let err = apply(
            HELLO,
            &Change::AddNode {
                name: "talker".into(),
                source: Source::Run("nodes/talker.py".into()),
                params: Map::new(),
            },
        )
        .unwrap_err();
        assert_eq!(err.code, "KD0508");
        assert!(err.message.contains("already a node `talker`"), "{err}");
    }

    #[test]
    fn nodes_are_removed_with_the_comments_above_them() {
        let text = "name: hello\nnodes:\n  talker:\n    run: nodes/talker.py\n  \
                    # prints what it hears\n  listener:\n    run: nodes/listener.py\n    \
                    params:\n      verbose: true\n# the end\n";
        let after = change(
            text,
            Change::RemoveNode {
                name: "listener".into(),
            },
        );
        assert_eq!(
            after,
            "name: hello\nnodes:\n  talker:\n    run: nodes/talker.py\n# the end\n"
        );
        let after = change(
            &after,
            Change::RemoveNode {
                name: "talker".into(),
            },
        );
        assert_eq!(after, "name: hello\nnodes: {}\n# the end\n");
        // And added again.
        let after = change(
            &after,
            Change::AddNode {
                name: "talker".into(),
                source: Source::Run("nodes/talker.py".into()),
                params: Map::new(),
            },
        );
        assert_eq!(
            after,
            "name: hello\nnodes:\n  talker:\n    run: nodes/talker.py\n# the end\n"
        );
    }

    #[test]
    fn topics_are_renamed_and_put_back() {
        let rename = Change::SetTopic {
            node: "avoid".into(),
            topic: "cmd_vel".into(),
            to: "cmd_vel/raw".into(),
        };
        let after = change(ROVER, rename);
        assert!(
            after.ends_with(
                "      safe_distance: 0.5    # m\n    topics:\n      cmd_vel: cmd_vel/raw\n"
            ),
            "{after}"
        );
        let after = change(
            &after,
            Change::RemoveTopic {
                node: "avoid".into(),
                topic: "cmd_vel".into(),
            },
        );
        assert_eq!(after, ROVER);
    }

    #[test]
    fn what_a_node_runs_can_change() {
        let text = "name: rover\nnodes:\n  avoid:\n    use: avoid   # from Kodora\n";
        let after = change(
            text,
            Change::SetSource {
                node: "avoid".into(),
                source: Source::Run("nodes/avoid.py".into()),
            },
        );
        assert_eq!(
            after,
            "name: rover\nnodes:\n  avoid:\n    run: nodes/avoid.py  # from Kodora\n"
        );
    }

    #[test]
    fn parts_are_added_on_one_line_each() {
        // No `parts:` yet: it comes before the simulator.
        let text = change(
            ROVER,
            Change::AddPart {
                key: "chassis".to_owned(),
                fields: vec![("part".to_owned(), json!("chassis-2wd-acrylic"))],
            },
        );
        assert!(
            text.contains(
                "name: rover\nparts:\n  chassis: { part: chassis-2wd-acrylic }\nsimulator:\n"
            ),
            "{text}"
        );
        let text = change(
            &text,
            Change::AddPart {
                key: "lidar".to_owned(),
                fields: vec![
                    ("part".to_owned(), json!("rplidar-a1")),
                    ("at".to_owned(), json!([0.045, -0.01])),
                ],
            },
        );
        assert!(
            text.contains(
                "  chassis: { part: chassis-2wd-acrylic }\n  lidar: { part: rplidar-a1, at: [0.045, -0.01] }\nsimulator:"
            ),
            "{text}"
        );
        // The rest is untouched.
        assert!(
            text.contains("      speed: 0.3            # m/s\n"),
            "{text}"
        );
        let robot: Value = serde_saphyr::from_str(&text).unwrap();
        assert_eq!(robot["parts"]["lidar"]["at"], json!([0.045, -0.01]));

        let again = apply(
            &text,
            &Change::AddPart {
                key: "lidar".to_owned(),
                fields: vec![("part".to_owned(), json!("ld19"))],
            },
        );
        assert!(
            again
                .unwrap_err()
                .to_string()
                .contains("already a part `lidar`")
        );
    }

    #[test]
    fn a_part_changes_in_place() {
        let text = "name: rover\nparts:\n  base: { part: chassis-2wd-acrylic }\n  \
                    # The lidar, in front.\n  lidar: { part: rplidar-a1, at: [0.04, 0] }\n\
                    nodes:\n  a:\n    run: a.py\n";
        let set = |text: &str, field: &str, value: Value| {
            change(
                text,
                Change::SetPartField {
                    key: "lidar".to_owned(),
                    field: field.to_owned(),
                    value,
                },
            )
        };
        // A field changes where it is; a new one goes in its place among
        // the others.
        let text = set(text, "at", json!([0.05, 0, 0.01]));
        let text = set(&text, "turn", json!(90));
        let text = set(&text, "on", json!("base"));
        assert!(
            text.contains(
                "  lidar: { part: rplidar-a1, on: base, at: [0.05, 0, 0.01], turn: 90 }\n"
            ),
            "{text}"
        );
        let text = change(
            &text,
            Change::RemovePartField {
                key: "lidar".to_owned(),
                field: "on".to_owned(),
            },
        );
        assert!(
            text.contains("  lidar: { part: rplidar-a1, at: [0.05, 0, 0.01], turn: 90 }\n"),
            "{text}"
        );
        // A part written as a block stays a block.
        let block = "parts:\n  base:\n    part: chassis-2wd-acrylic   # the kit\n";
        let changed = change(
            block,
            Change::SetPartField {
                key: "base".to_owned(),
                field: "part".to_owned(),
                value: json!("chassis-4wd-acrylic"),
            },
        );
        assert_eq!(
            changed,
            "parts:\n  base:\n    part: chassis-4wd-acrylic   # the kit\n"
        );
        let changed = change(
            &changed,
            Change::SetPartField {
                key: "base".to_owned(),
                field: "color".to_owned(),
                value: json!("red"),
            },
        );
        assert!(changed.ends_with("    color: red\n"), "{changed}");

        // A part goes with the comment above it; the last one leaves `{}`.
        let text = change(
            &text,
            Change::RemovePart {
                key: "lidar".to_owned(),
            },
        );
        assert_eq!(
            text,
            "name: rover\nparts:\n  base: { part: chassis-2wd-acrylic }\nnodes:\n  a:\n    run: a.py\n"
        );
        let text = change(
            &text,
            Change::RemovePart {
                key: "base".to_owned(),
            },
        );
        assert!(text.starts_with("name: rover\nparts: {}\nnodes:"), "{text}");
        let err = apply(
            &text,
            &Change::RemovePart {
                key: "base".to_owned(),
            },
        )
        .unwrap_err();
        assert!(err.to_string().contains("there is no part `base`"), "{err}");
    }

    #[test]
    fn a_new_parts_section_keeps_the_comments_with_their_section() {
        let text = "name: rover\n\n# What runs.\nnodes:\n  a:\n    run: a.py\nparts: {}\n";
        // `parts: {}` becomes a block.
        let added = change(
            text,
            Change::AddPart {
                key: "chassis".to_owned(),
                fields: vec![("part".to_owned(), json!("chassis-2wd-acrylic"))],
            },
        );
        assert!(
            added.ends_with("parts:\n  chassis: { part: chassis-2wd-acrylic }\n"),
            "{added}"
        );
        // Without one, it comes before the comment about the nodes.
        let added = change(
            "name: rover\n\n# What runs.\nnodes:\n  a:\n    run: a.py\n",
            Change::AddPart {
                key: "chassis".to_owned(),
                fields: vec![("part".to_owned(), json!("chassis-2wd-acrylic"))],
            },
        );
        assert!(
            added.starts_with(
                "name: rover\n\nparts:\n  chassis: { part: chassis-2wd-acrylic }\n\n# What runs.\nnodes:\n"
            ),
            "{added}"
        );
    }

    #[test]
    fn windows_line_endings_are_kept() {
        let text = ROVER.replace('\n', "\r\n");
        let after = change(&text, set_param("avoid", "speed", json!(0.4)));
        assert_eq!(after, text.replace("speed: 0.3", "speed: 0.4"));
    }

    #[test]
    fn four_space_files_get_four_space_lines() {
        let text = "name: hello\nnodes:\n    talker:\n        run: nodes/talker.py\n";
        let after = change(text, set_param("talker", "rate_hz", json!(5)));
        assert!(
            after.ends_with(
                "        run: nodes/talker.py\n        params:\n            rate_hz: 5\n"
            ),
            "{after}"
        );
    }

    #[test]
    fn files_written_another_way_are_refused() {
        for text in [
            "name: hello\nnodes: { talker: { run: nodes/talker.py } }\n",
            "name: hello\nnodes:\n  talker:\n    run: nodes/talker.py\n    params:\n      - 1\n",
            "name: hello\nnodes:\n  talker:\n    run: nodes/talker.py\n    params: &shared\n      a: 1\n",
            "name: hello\nnodes:\n  talker:\n    run: nodes/a.py\n  talker:\n    run: nodes/b.py\n",
        ] {
            let err = apply(text, &set_param("talker", "rate_hz", json!(5))).unwrap_err();
            assert_eq!(err.code, "KD0508", "{text}\n{err}");
            assert!(err.to_string().contains("Code tab"), "{err}");
        }
        let err = apply(HELLO, &set_param("nobody", "rate_hz", json!(5))).unwrap_err();
        assert!(err.message.contains("no node `nobody`"), "{err}");
    }

    #[test]
    fn the_templates_can_be_changed() {
        for template in [
            crate::new::Template::Hello,
            crate::new::Template::MobileRobot,
        ] {
            let tmp = tempfile::tempdir().unwrap();
            let dir = tmp.path().join("robot");
            crate::new::create(&dir, template, None).unwrap();
            let path = dir.join(FILE_NAME);
            let before = std::fs::read_to_string(&path).unwrap();
            let robot = crate::config::Robot::load(&path).unwrap();
            let first = robot.nodes[0].name.clone();
            let crate::config::Program::Script { run, .. } = &robot.nodes[0].program else {
                panic!("the templates run scripts of the project");
            };
            for change in [
                set_param(&first, "extra", json!(1.5)),
                Change::SetTopic {
                    node: first.clone(),
                    topic: "scan".into(),
                    to: "front/scan".into(),
                },
                Change::AddNode {
                    name: "copy".into(),
                    source: Source::Run(run.clone()),
                    params: Map::new(),
                },
            ] {
                apply_to_file(&path, &change).unwrap();
            }
            let after = std::fs::read_to_string(&path).unwrap();
            keeps_comments(&before, &after);
            let robot = crate::config::Robot::load(&path).unwrap();
            assert_eq!(robot.nodes.last().unwrap().name, "copy");
            assert_eq!(robot.nodes[0].params["extra"], json!(1.5));
            assert_eq!(robot.nodes[0].topics["scan"], "front/scan");
        }
    }
}

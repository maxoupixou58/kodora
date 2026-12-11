//! Colors for the code of the Code tab: Python, YAML and TOML, recognized
//! by small hand-written scanners (good enough for colors; the syntax is
//! checked by Python and by Kodora's YAML reader, see
//! `kodora_project::check`).

use std::ops::Range;

use eframe::egui::{Color32, FontId, text::LayoutJob, text::TextFormat};

/// The languages that get colors.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Language {
    Python,
    Yaml,
    Toml,
    /// No colors.
    Plain,
}

impl Language {
    /// The language of a file, from its extension.
    pub fn of(path: &std::path::Path) -> Self {
        let extension = path
            .extension()
            .map(|extension| extension.to_string_lossy().to_ascii_lowercase());
        match extension.as_deref() {
            Some("py") => Self::Python,
            Some("yaml" | "yml") => Self::Yaml,
            Some("toml") => Self::Toml,
            _ => Self::Plain,
        }
    }

    /// The spaces added by Tab, and after a line that opens a block.
    pub fn indent(self) -> usize {
        match self {
            Self::Python => 4,
            _ => 2,
        }
    }
}

/// What a piece of code is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Plain,
    /// `def`, `if`, `import`...
    Keyword,
    /// The name after `def` or `class`.
    Definition,
    /// `print`, `len`, `self`...
    Builtin,
    /// `@node.subscribe(...)`.
    Decorator,
    String,
    Number,
    /// `True`, `null`, `false`...
    Constant,
    Comment,
    /// A YAML or TOML key, a TOML `[section]`.
    Key,
}

/// The pieces of `text`, in order, without gaps: byte ranges and what
/// they are.
pub fn tokens(language: Language, text: &str) -> Vec<(Range<usize>, Kind)> {
    let mut found = match language {
        Language::Python => python(text),
        Language::Yaml => config(text, b':'),
        Language::Toml => config(text, b'='),
        Language::Plain => Vec::new(),
    };
    fill_gaps(&mut found, text.len());
    found
}

/// Adds [`Kind::Plain`] pieces between the pieces found.
fn fill_gaps(found: &mut Vec<(Range<usize>, Kind)>, len: usize) {
    let mut all = Vec::with_capacity(found.len() * 2 + 1);
    let mut at = 0;
    for (range, kind) in found.drain(..) {
        if range.start > at {
            all.push((at..range.start, Kind::Plain));
        }
        at = range.end;
        all.push((range, kind));
    }
    if at < len {
        all.push((at..len, Kind::Plain));
    }
    *found = all;
}

const PYTHON_KEYWORDS: &[&str] = &[
    "and", "as", "assert", "async", "await", "break", "case", "class", "continue", "def", "del",
    "elif", "else", "except", "finally", "for", "from", "global", "if", "import", "in", "is",
    "lambda", "match", "nonlocal", "not", "or", "pass", "raise", "return", "try", "while", "with",
    "yield",
];
const PYTHON_CONSTANTS: &[&str] = &["True", "False", "None"];
const PYTHON_BUILTINS: &[&str] = &[
    "abs",
    "all",
    "any",
    "bool",
    "dict",
    "enumerate",
    "float",
    "int",
    "isinstance",
    "len",
    "list",
    "max",
    "min",
    "open",
    "print",
    "range",
    "reversed",
    "round",
    "self",
    "set",
    "sorted",
    "str",
    "sum",
    "super",
    "tuple",
    "type",
    "zip",
];

/// The pieces of Python code worth a color.
fn python(text: &str) -> Vec<(Range<usize>, Kind)> {
    let bytes = text.as_bytes();
    let mut found = Vec::new();
    let mut at = 0;
    // The previous word was `def` or `class`.
    let mut defining = false;
    // Only spaces since the start of the line (a decorator can start).
    let mut line_start = true;
    while at < bytes.len() {
        let byte = bytes[at];
        let start = at;
        match byte {
            b'\n' => {
                line_start = true;
                at += 1;
                continue;
            }
            b' ' | b'\t' | b'\r' => {
                at += 1;
                continue;
            }
            b'#' => {
                at = line_end(bytes, at);
                found.push((start..at, Kind::Comment));
            }
            b'@' if line_start => {
                at += 1;
                while at < bytes.len() && (is_word(bytes[at]) || bytes[at] == b'.') {
                    at += 1;
                }
                found.push((start..at, Kind::Decorator));
            }
            b'\'' | b'"' => {
                at = python_string_end(bytes, at);
                found.push((start..at, Kind::String));
            }
            b'0'..=b'9' => {
                at = number_end(bytes, at);
                found.push((start..at, Kind::Number));
            }
            b'.' if bytes.get(at + 1).is_some_and(u8::is_ascii_digit) => {
                at = number_end(bytes, at + 1);
                found.push((start..at, Kind::Number));
            }
            _ if is_word_start(byte) => {
                at = word_end(bytes, at);
                let word = &text[start..at];
                // A string prefix: r"...", f'...', b"...", rb'...'.
                if word.len() <= 2
                    && word.chars().all(|c| "rRbBfFuU".contains(c))
                    && matches!(bytes.get(at), Some(b'\'' | b'"'))
                {
                    at = python_string_end(bytes, at);
                    found.push((start..at, Kind::String));
                } else if defining {
                    found.push((start..at, Kind::Definition));
                } else if PYTHON_KEYWORDS.contains(&word) {
                    found.push((start..at, Kind::Keyword));
                } else if PYTHON_CONSTANTS.contains(&word) {
                    found.push((start..at, Kind::Constant));
                } else if PYTHON_BUILTINS.contains(&word) {
                    found.push((start..at, Kind::Builtin));
                }
                defining = word == "def" || word == "class";
                line_start = false;
                continue;
            }
            _ => {
                // One character, whatever its length in bytes.
                at += text[at..].chars().next().map_or(1, char::len_utf8);
            }
        }
        defining = false;
        line_start = false;
    }
    found
}

/// The end of the Python string that starts at `at` (on its quote): after
/// its closing quote, or at the end of the line (or of the text, for a
/// triple-quoted string) when it is not closed.
fn python_string_end(bytes: &[u8], at: usize) -> usize {
    let quote = bytes[at];
    let triple = bytes.get(at + 1) == Some(&quote) && bytes.get(at + 2) == Some(&quote);
    let mut i = at + if triple { 3 } else { 1 };
    while i < bytes.len() {
        match bytes[i] {
            b'\\' => i += 2,
            b'\n' if !triple => return i,
            byte if byte == quote => {
                if !triple {
                    return i + 1;
                }
                if bytes.get(i + 1) == Some(&quote) && bytes.get(i + 2) == Some(&quote) {
                    return i + 3;
                }
                i += 1;
            }
            _ => i += 1,
        }
    }
    bytes.len()
}

/// The pieces of YAML (`separator` `:`) or TOML (`=`) worth a color.
fn config(text: &str, separator: u8) -> Vec<(Range<usize>, Kind)> {
    let bytes = text.as_bytes();
    let mut found = Vec::new();
    let mut line_start = 0;
    while line_start < bytes.len() {
        let end = line_end(bytes, line_start);
        config_line(text, line_start, end, separator, &mut found);
        line_start = end + 1;
    }
    found
}

fn config_line(
    text: &str,
    start: usize,
    end: usize,
    separator: u8,
    found: &mut Vec<(Range<usize>, Kind)>,
) {
    let bytes = text.as_bytes();
    let mut at = start;
    while at < end && matches!(bytes[at], b' ' | b'\t') {
        at += 1;
    }
    // YAML list items: "- key: value".
    while separator == b':'
        && at < end
        && bytes[at] == b'-'
        && matches!(bytes.get(at + 1), Some(b' ' | b'\t' | b'\n' | b'\r') | None)
    {
        at += 1;
        while at < end && matches!(bytes[at], b' ' | b'\t') {
            at += 1;
        }
    }
    // A TOML section: [tool.uv], [[bin]].
    if separator == b'=' && bytes.get(at) == Some(&b'[') {
        let close = text[at..end].rfind(']').map_or(end, |found| at + found + 1);
        found.push((at..close, Kind::Key));
        at = close;
    } else if let Some(key_end) = key_end(bytes, at, end, separator) {
        found.push((at..key_end, Kind::Key));
        at = key_end;
    }
    while at < end {
        let byte = bytes[at];
        let token_start = at;
        match byte {
            // A comment starts a line or follows a space.
            b'#' if at == start || matches!(bytes[at - 1], b' ' | b'\t') => {
                found.push((at..end, Kind::Comment));
                return;
            }
            b'\'' | b'"' => {
                let mut i = at + 1;
                while i < end && bytes[i] != byte {
                    // In YAML, only double-quoted strings have escapes.
                    i += if bytes[i] == b'\\' && (byte == b'"' || separator == b'=') {
                        2
                    } else {
                        1
                    };
                }
                at = (i + 1).min(end);
                found.push((token_start..at, Kind::String));
            }
            b'0'..=b'9' | b'-' | b'+' | b'.' => {
                let word = scalar_end(bytes, at, end);
                if text[at..word].parse::<f64>().is_ok() || is_hex(&text[at..word]) {
                    found.push((at..word, Kind::Number));
                    at = word;
                } else {
                    at += 1;
                }
            }
            _ if byte.is_ascii_alphabetic() || byte == b'~' => {
                let word = scalar_end(bytes, at, end);
                let value = &text[at..word];
                if matches!(
                    value,
                    "true" | "false" | "True" | "False" | "null" | "Null" | "~" | "yes" | "no"
                ) {
                    found.push((at..word, Kind::Constant));
                }
                at = word;
            }
            _ => at += text[at..].chars().next().map_or(1, char::len_utf8),
        }
    }
}

/// The end of a key starting at `at`: just before `separator`, if the line
/// has one there (followed by a space or the end of the line, for YAML).
fn key_end(bytes: &[u8], at: usize, end: usize, separator: u8) -> Option<usize> {
    let mut i = at;
    if matches!(bytes.get(i), Some(b'"' | b'\'')) {
        let quote = bytes[i];
        i += 1;
        while i < end && bytes[i] != quote {
            i += 1;
        }
        i += 1;
    }
    while i < end {
        let byte = bytes[i];
        if byte == separator {
            let followed = bytes.get(i + 1);
            let ends = separator == b'='
                || matches!(followed, Some(b' ' | b'\t' | b'\n' | b'\r') | None)
                || i + 1 == end;
            let key = trim_end(bytes, at, i);
            return (ends && key > at).then_some(key);
        }
        if matches!(byte, b'#' | b'{' | b'[' | b'"' | b'\'' | b',') {
            return None;
        }
        i += 1;
    }
    None
}

/// `end`, without the spaces before it.
fn trim_end(bytes: &[u8], start: usize, mut end: usize) -> usize {
    while end > start && matches!(bytes[end - 1], b' ' | b'\t') {
        end -= 1;
    }
    end
}

/// The end of a plain scalar: a number, `true`...
fn scalar_end(bytes: &[u8], at: usize, end: usize) -> usize {
    let mut i = at;
    while i < end && !matches!(bytes[i], b' ' | b'\t' | b',' | b']' | b'}' | b'#' | b'\r') {
        i += 1;
    }
    i
}

fn is_hex(text: &str) -> bool {
    text.strip_prefix("0x")
        .is_some_and(|digits| !digits.is_empty() && digits.chars().all(|c| c.is_ascii_hexdigit()))
}

fn line_end(bytes: &[u8], at: usize) -> usize {
    bytes[at..]
        .iter()
        .position(|byte| *byte == b'\n')
        .map_or(bytes.len(), |found| at + found)
}

fn is_word_start(byte: u8) -> bool {
    byte.is_ascii_alphabetic() || byte == b'_' || byte >= 0x80
}

fn is_word(byte: u8) -> bool {
    byte.is_ascii_alphanumeric() || byte == b'_' || byte >= 0x80
}

fn word_end(bytes: &[u8], mut at: usize) -> usize {
    while at < bytes.len() && is_word(bytes[at]) {
        at += 1;
    }
    at
}

fn number_end(bytes: &[u8], mut at: usize) -> usize {
    while at < bytes.len() {
        let byte = bytes[at];
        let sign_of_exponent = matches!(byte, b'+' | b'-')
            && matches!(bytes[at - 1], b'e' | b'E')
            && !is_hex_number(bytes, at);
        if byte.is_ascii_alphanumeric() || byte == b'_' || byte == b'.' || sign_of_exponent {
            at += 1;
        } else {
            break;
        }
    }
    at
}

/// Whether the number before `at` is hexadecimal (`0x1e` has no exponent).
fn is_hex_number(bytes: &[u8], at: usize) -> bool {
    let start = bytes[..at]
        .iter()
        .rposition(|byte| !(byte.is_ascii_alphanumeric() || *byte == b'_' || *byte == b'.'))
        .map_or(0, |found| found + 1);
    bytes[start..at].starts_with(b"0x") || bytes[start..at].starts_with(b"0X")
}

/// The colors of the pieces, for a dark or a light background.
fn color(kind: Kind, dark: bool, plain: Color32) -> Color32 {
    let (dark_color, light_color) = match kind {
        Kind::Plain => return plain,
        Kind::Keyword => ((198, 120, 221), (166, 38, 164)),
        Kind::Definition => ((97, 175, 239), (64, 120, 242)),
        Kind::Builtin => ((86, 182, 194), (1, 132, 188)),
        Kind::Decorator => ((229, 192, 123), (152, 104, 1)),
        Kind::String => ((152, 195, 121), (80, 140, 60)),
        Kind::Number | Kind::Constant => ((209, 154, 102), (180, 90, 10)),
        Kind::Comment => ((127, 132, 142), (130, 135, 145)),
        Kind::Key => ((224, 108, 117), (200, 60, 50)),
    };
    let (r, g, b) = if dark { dark_color } else { light_color };
    Color32::from_rgb(r, g, b)
}

/// Lays out `text` with its colors. `plain` is the color of the rest.
pub fn layout_job(
    language: Language,
    text: &str,
    font: FontId,
    dark: bool,
    plain: Color32,
) -> LayoutJob {
    let mut job = LayoutJob::default();
    for (range, kind) in tokens(language, text) {
        let format = TextFormat {
            font_id: font.clone(),
            color: color(kind, dark, plain),
            italics: kind == Kind::Comment,
            ..TextFormat::default()
        };
        job.append(&text[range], 0.0, format);
    }
    if text.is_empty() {
        job.append(
            "",
            0.0,
            TextFormat {
                font_id: font,
                color: plain,
                ..TextFormat::default()
            },
        );
    }
    // Code is not wrapped: long lines scroll.
    job.wrap.max_width = f32::INFINITY;
    job
}

/// The last layout made, kept while the text does not change (the editor
/// asks for it at every frame).
#[derive(Default)]
pub struct Cache {
    key: Option<(Language, bool, Color32, f32)>,
    text: String,
    job: Option<LayoutJob>,
}

impl Cache {
    pub fn job(
        &mut self,
        language: Language,
        text: &str,
        font: FontId,
        dark: bool,
        plain: Color32,
    ) -> LayoutJob {
        let key = Some((language, dark, plain, font.size));
        if self.key != key || self.text != text || self.job.is_none() {
            self.job = Some(layout_job(language, text, font, dark, plain));
            self.key = key;
            text.clone_into(&mut self.text);
        }
        self.job.clone().unwrap_or_default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The colored pieces, as text.
    fn colored(language: Language, text: &str) -> Vec<(&'static str, String)> {
        tokens(language, text)
            .into_iter()
            .filter(|(_, kind)| *kind != Kind::Plain)
            .map(|(range, kind)| {
                let name = match kind {
                    Kind::Plain => "plain",
                    Kind::Keyword => "keyword",
                    Kind::Definition => "definition",
                    Kind::Builtin => "builtin",
                    Kind::Decorator => "decorator",
                    Kind::String => "string",
                    Kind::Number => "number",
                    Kind::Constant => "constant",
                    Kind::Comment => "comment",
                    Kind::Key => "key",
                };
                (name, text[range].to_owned())
            })
            .collect()
    }

    fn pairs(expected: &[(&'static str, &str)]) -> Vec<(&'static str, String)> {
        expected
            .iter()
            .map(|(kind, text)| (*kind, (*text).to_owned()))
            .collect()
    }

    #[test]
    fn pieces_cover_the_whole_text() {
        let text = "def f(x):\n    return x  # é\n";
        let pieces = tokens(Language::Python, text);
        let mut at = 0;
        for (range, _) in &pieces {
            assert_eq!(range.start, at);
            at = range.end;
        }
        assert_eq!(at, text.len());
        assert_eq!(tokens(Language::Plain, "abc"), vec![(0..3, Kind::Plain)]);
        assert!(tokens(Language::Plain, "").is_empty());
    }

    #[test]
    fn python_is_colored() {
        let code = "@node.subscribe(\"scan\")\ndef on_scan(scan):  # closest\n    if min(scan.ranges) < 0.5e-1:\n        print(f'stop {x}', True, 0x1e+2)\n";
        assert_eq!(
            colored(Language::Python, code),
            pairs(&[
                ("decorator", "@node.subscribe"),
                ("string", "\"scan\""),
                ("keyword", "def"),
                ("definition", "on_scan"),
                ("comment", "# closest"),
                ("keyword", "if"),
                ("builtin", "min"),
                ("number", "0.5e-1"),
                ("builtin", "print"),
                ("string", "f'stop {x}'"),
                ("constant", "True"),
                ("number", "0x1e"),
                ("number", "2"),
            ])
        );
    }

    #[test]
    fn python_strings_end_where_python_ends_them() {
        let code = "a = '''one\ntwo''' + \"it's \\\"x\\\"\" # c\nb = 'open\nc = 1";
        assert_eq!(
            colored(Language::Python, code),
            pairs(&[
                ("string", "'''one\ntwo'''"),
                ("string", "\"it's \\\"x\\\"\""),
                ("comment", "# c"),
                ("string", "'open"),
                ("number", "1"),
            ])
        );
        // A decorator only at the start of a line: here `@` multiplies.
        assert_eq!(
            colored(Language::Python, "x = a @ b"),
            Vec::<(&str, String)>::new()
        );
    }

    #[test]
    fn yaml_is_colored() {
        let yaml = "# robot\nname: rover\nnodes:\n  avoid:\n    run: nodes/avoid.py  # the brain\n    params: {speed: 0.3, on: true}\n  - \"quoted key\": -2\nurl: http://x#y\n";
        assert_eq!(
            colored(Language::Yaml, yaml),
            pairs(&[
                ("comment", "# robot"),
                ("key", "name"),
                ("key", "nodes"),
                ("key", "avoid"),
                ("key", "run"),
                ("comment", "# the brain"),
                ("key", "params"),
                ("number", "0.3"),
                ("constant", "true"),
                ("key", "\"quoted key\""),
                ("number", "-2"),
                ("key", "url"),
            ])
        );
    }

    #[test]
    fn toml_is_colored() {
        let toml = "[project]\nname = \"rover\" # n\nversion = 1.5\n[[tool.x]]\nok = false\n";
        assert_eq!(
            colored(Language::Toml, toml),
            pairs(&[
                ("key", "[project]"),
                ("key", "name"),
                ("string", "\"rover\""),
                ("comment", "# n"),
                ("key", "version"),
                ("number", "1.5"),
                ("key", "[[tool.x]]"),
                ("key", "ok"),
                ("constant", "false"),
            ])
        );
    }

    #[test]
    fn languages_come_from_extensions() {
        use std::path::Path;
        assert_eq!(Language::of(Path::new("nodes/avoid.py")), Language::Python);
        assert_eq!(Language::of(Path::new("robot.YAML")), Language::Yaml);
        assert_eq!(Language::of(Path::new("w.yml")), Language::Yaml);
        assert_eq!(Language::of(Path::new("pyproject.toml")), Language::Toml);
        assert_eq!(Language::of(Path::new("README.md")), Language::Plain);
        assert_eq!(Language::Python.indent(), 4);
        assert_eq!(Language::Yaml.indent(), 2);
    }
}

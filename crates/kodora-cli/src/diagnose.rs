//! Finding why nodes do not talk to each other: the rules are in
//! [`kodora_core::diagnose`], shared with the window. `kd run` prints the
//! warnings, `kd doctor` lists them.

use anstyle::{AnsiColor, Style};
pub use kodora_core::diagnose::{QUIET_TIME, Warning, check};
pub use kodora_core::names::did_you_mean;

/// Prints a warning about the parts of the robot (`kodora_parts`), its
/// code in yellow.
pub fn print_part(warning: &kodora_parts::Warning) {
    let yellow = Style::new().fg_color(Some(AnsiColor::Yellow.into())).bold();
    anstream::println!(
        "{yellow}warning[{}]{yellow:#}: {}\n  fix: {}",
        warning.code,
        warning.message,
        warning.fix
    );
}

/// Prints a warning, its code in yellow.
pub fn print(warning: &Warning) {
    let yellow = Style::new().fg_color(Some(AnsiColor::Yellow.into())).bold();
    anstream::println!(
        "{yellow}warning[{}]{yellow:#}: {}\n  {}",
        warning.code,
        warning.message,
        warning.hint
    );
}

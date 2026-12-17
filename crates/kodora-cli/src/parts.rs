//! `kd parts`: the parts library, the real parts a robot is built from.

use std::path::Path;

use anstyle::Style;
use kodora_parts::{Interface, Library, Part, Ports, SPECS};

use crate::error::CliError;
use crate::nodes::format_table;

/// What `kd parts` does.
pub struct PartsOptions<'a> {
    /// A part to show; all of them when `None`.
    pub id: Option<&'a str>,
    /// Only the parts whose name, category or maker contain this text.
    pub search: Option<&'a str>,
    /// Print the parts in JSON (for tests and tools).
    pub json: bool,
}

/// Lists the parts, or shows one. The parts of the project in `project`
/// (its `parts/` folder) are listed with the library's.
pub fn run(project: &Path, options: &PartsOptions) -> Result<i32, CliError> {
    let library = Library::load(project)?;
    let parts: Vec<&Part> = match (options.id, options.search) {
        (Some(id), _) => vec![library.find(id)?],
        (None, Some(text)) => library.search(text),
        (None, None) => library.parts().iter().collect(),
    };
    if options.json {
        // Parts are plain data: turning them into JSON cannot fail.
        let text = match options.id {
            Some(_) => serde_json::to_string_pretty(&parts[0]),
            None => serde_json::to_string_pretty(&parts),
        };
        println!("{}", text.unwrap_or_default());
    } else if options.id.is_some() {
        anstream::print!("{}", show(parts[0]));
    } else if parts.is_empty() {
        println!(
            "No part matches `{}`. `kd parts` lists every part.",
            options.search.unwrap_or_default()
        );
    } else {
        anstream::print!("{}", list(&parts));
    }
    Ok(0)
}

/// The robot of robot.yaml in `project`, made of parts.
fn assembly(project: &Path) -> Result<kodora_parts::Assembly, CliError> {
    let robot = kodora_project::config::Robot::load_from_dir(project)?;
    robot.parts.ok_or_else(|| {
        CliError::new("KD1211", "robot.yaml has no `parts:`").with_fix(
            "build the robot in the Build tab of the window, or write `parts:` in robot.yaml",
        )
    })
}

/// `kd parts --check`: what would go wrong with the real robot.
pub fn check(project: &Path) -> Result<i32, CliError> {
    let parts = assembly(project)?;
    let warnings = parts.checks();
    for warning in &warnings {
        crate::diagnose::print_part(warning);
    }
    for note in &parts.notes {
        println!("note: {note}");
    }
    println!("robot: {}", parts.budget().text());
    match warnings.len() {
        0 => println!("No problem found: wired like this, the real robot should work."),
        1 => println!("1 problem: the simulated robot runs, the real one may not."),
        count => println!("{count} problems: the simulated robot runs, the real one may not."),
    }
    Ok(0)
}

/// `kd parts --shopping-list`: the parts to buy, and their prices.
pub fn shopping_list(project: &Path, csv: bool) -> Result<i32, CliError> {
    let parts = assembly(project)?;
    let lines = parts.shopping_list();
    if csv {
        print!("{}", kodora_parts::csv(&lines));
        return Ok(0);
    }
    let rows: Vec<Vec<String>> = lines
        .iter()
        .map(|line| {
            let price = |value: f64| {
                let about = if line.estimated { "~" } else { "" };
                format!("{about}{value:.0} EUR")
            };
            vec![
                line.quantity.to_string(),
                line.part.clone(),
                line.name.clone(),
                line.price.map_or_else(|| "made".to_owned(), price),
                line.price
                    .map_or_else(String::new, |each| price(each * line.quantity as f64)),
            ]
        })
        .collect();
    let mut out = format_table(&["QTY", "PART", "NAME", "EACH", "TOTAL"], &rows);
    let budget = parts.budget();
    out.push_str(&format!(
        "\nTotal: about {:.0} EUR (indicative prices; `~`: estimated).\n\
         `kd parts --shopping-list --csv > shopping-list.csv` makes a file for a spreadsheet.\n",
        budget.price
    ));
    anstream::print!("{out}");
    Ok(0)
}

/// Every part, one per line, by category.
fn list(parts: &[&Part]) -> String {
    let rows: Vec<Vec<String>> = parts
        .iter()
        .map(|part| {
            vec![
                part.id.clone(),
                part.name.clone(),
                part.category.join(" › "),
                part.price.text().replace("about ", "~"),
            ]
        })
        .collect();
    let mut out = format_table(&["PART", "NAME", "CATEGORY", "PRICE"], &rows);
    let unchecked = parts.iter().filter(|part| !part.checked).count();
    let which = match unchecked {
        0 => None,
        _ if unchecked == parts.len() => Some(String::from("None of these parts is checked yet")),
        _ => Some(format!(
            "{unchecked} of these {} parts are not checked yet",
            parts.len()
        )),
    };
    if let Some(which) = which {
        out.push_str(&format!(
            "\n{which}: their values come from the sources each part names, \
             but nobody has compared them with the datasheets.\n"
        ));
    }
    out.push_str(
        "`kd parts PART` shows a part: its specifications, how it connects, its sources.\n",
    );
    out
}

/// Everything about one part.
fn show(part: &Part) -> String {
    let bold = Style::new().bold();
    let mut facts = vec![part.category.join(" › "), part.kind.label().to_owned()];
    facts.extend(part.maker.clone());
    facts.push(part.price.text());
    let mut out = format!(
        "{bold}{}{bold:#} ({})\n{}\n{}\n",
        part.name,
        part.id,
        facts.join(" · "),
        part.summary
    );
    if !part.specs.is_empty() {
        let rows: Vec<Vec<String>> = part
            .specs
            .iter()
            .map(|(name, spec)| {
                let about = SPECS
                    .iter()
                    .find(|info| info.name == name)
                    .map_or(name.as_str(), |info| info.about);
                let from = match (&spec.source, spec.estimated) {
                    (Some(source), false) => source.clone(),
                    (Some(source), true) => format!("estimate ({source})"),
                    (None, _) => String::from("estimate"),
                };
                vec![
                    about.to_owned(),
                    spec.text(),
                    from,
                    spec.note.clone().unwrap_or_default(),
                ]
            })
            .collect();
        out.push('\n');
        out.push_str(&format_table(
            &["SPECIFICATION", "VALUE", "FROM", "NOTE"],
            &rows,
        ));
    }
    let needs = interface(&part.interface);
    if !needs.is_empty() {
        out.push_str(&format!(
            "\nConnects to a board with: {}.\n",
            needs.join(", ")
        ));
    }
    let offers = ports(&part.ports);
    if !offers.is_empty() {
        out.push_str(&format!("\nOffers: {}.\n", offers.join(", ")));
    }
    if !part.sources.is_empty() {
        out.push_str("\nSources:\n");
        let width = part
            .sources
            .keys()
            .map(|name| name.chars().count())
            .max()
            .unwrap_or(0);
        for (name, link) in &part.sources {
            out.push_str(&format!("  {name:width$}  {link}\n"));
        }
    }
    if !part.checked {
        out.push_str(
            "\nNot checked yet: nobody has compared these values with the datasheets. \
             \"about\" marks an estimate.\n",
        );
    }
    out
}

/// What a part needs of a board, in words.
fn interface(interface: &Interface) -> Vec<String> {
    let mut words = Vec::new();
    count(&mut words, interface.usb, "USB port", "USB ports");
    count(&mut words, interface.uart, "UART", "UARTs");
    if let Some(first) = interface.i2c.first() {
        let others: Vec<String> = interface.i2c[1..]
            .iter()
            .map(|address| format!("{address:#04x}"))
            .collect();
        words.push(match others.as_slice() {
            [] => format!("I²C (address {first:#04x})"),
            _ => format!("I²C (address {first:#04x}, or {})", others.join(", ")),
        });
    }
    count(&mut words, interface.gpio, "GPIO pin", "GPIO pins");
    count(&mut words, interface.pwm, "PWM output", "PWM outputs");
    count(
        &mut words,
        interface.analog,
        "analog input",
        "analog inputs",
    );
    count(
        &mut words,
        interface.csi,
        "camera connector",
        "camera connectors",
    );
    words
}

/// What a board offers, in words.
fn ports(ports: &Ports) -> Vec<String> {
    let mut words = Vec::new();
    count(&mut words, ports.usb, "USB port", "USB ports");
    count(&mut words, ports.uart, "UART", "UARTs");
    count(&mut words, ports.i2c, "I²C bus", "I²C buses");
    count(&mut words, ports.gpio, "GPIO pin", "GPIO pins");
    count(&mut words, ports.pwm, "PWM output", "PWM outputs");
    count(&mut words, ports.analog, "analog input", "analog inputs");
    count(
        &mut words,
        ports.csi,
        "camera connector",
        "camera connectors",
    );
    words
}

fn count(words: &mut Vec<String>, number: u32, one: &str, several: &str) {
    match number {
        0 => {}
        1 => words.push(format!("1 {one}")),
        _ => words.push(format!("{number} {several}")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn part(id: &str) -> &'static Part {
        Library::builtin().get(id).expect("a part of the library")
    }

    /// The text with every run of spaces made one, so that tests do not
    /// depend on the width of the columns.
    fn words(text: &str) -> String {
        text.lines()
            .map(|line| line.split_whitespace().collect::<Vec<_>>().join(" "))
            .collect::<Vec<_>>()
            .join("\n")
    }

    #[test]
    fn a_part_shows_its_values_their_sources_and_how_it_connects() {
        let text = words(&show(part("vl53l0x")));
        assert!(
            text.contains("VL53L0X time-of-flight distance sensor"),
            "{text}"
        );
        assert!(
            text.contains("Sensors › Distance sensors · distance sensor · STMicroelectronics"),
            "{text}"
        );
        assert!(
            text.contains("farthest distance measured 2 m product"),
            "{text}"
        );
        assert!(text.contains("about 30 Hz"), "{text}");
        assert!(
            text.contains("Connects to a board with: I²C (address 0x29)."),
            "{text}"
        );
        assert!(
            text.contains("https://www.st.com/resource/en/datasheet/vl53l0x.pdf"),
            "{text}"
        );
        assert!(text.contains("Not checked yet"), "{text}");
    }

    #[test]
    fn a_board_shows_what_it_offers() {
        let text = show(part("raspberry-pi-4b"));
        assert!(
            text.contains("Offers: 4 USB ports, 1 UART, 1 I²C bus, 26 GPIO pins, 2 PWM outputs, 1 camera connector."),
            "{text}"
        );
        let text = show(part("mpu-6050"));
        assert!(text.contains("I²C (address 0x68, or 0x69)"), "{text}");
    }

    #[test]
    fn the_list_says_how_many_parts_are_not_checked() {
        let parts: Vec<&Part> = Library::builtin().parts().iter().collect();
        let text = words(&list(&parts));
        assert!(
            text.contains("rplidar-a1 Slamtec RPLIDAR A1 Sensors › Lidars ~99 EUR"),
            "{text}"
        );
        assert!(
            text.contains("None of these parts is checked yet"),
            "{text}"
        );
        let text = list(&parts[..1]);
        assert!(text.contains("None of these parts"), "{text}");
    }
}

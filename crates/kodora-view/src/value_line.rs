//! A message on one short line, for the ports of the graph's nodes:
//! `linear.x 0.30 · angular.z 0.50`, `ranges 360 values, min 0.42`.
//!
//! Lists of numbers (what sensors send) come first, then the numbers that
//! are not zero, then the rest. The whole message is shown on hover
//! ([`kodora_core::text::to_text`]).

use kodora_core::{FieldType, Schema, Value};

/// One value of a message, with the path of its field (`linear.x`).
enum Leaf {
    Number(String, f64),
    Numbers(String, Vec<f64>),
    Text(String, String),
}

/// `value`, a message of type `schema`, on one line.
pub fn line(schema: &Schema, value: &Value) -> String {
    let mut leaves = Vec::new();
    collect(schema, value, "", &mut leaves);
    let mut parts = Vec::new();
    for leaf in &leaves {
        if let Leaf::Numbers(path, numbers) = leaf {
            parts.push(numbers_text(path, numbers));
        }
    }
    let mut zeros = 0;
    for leaf in &leaves {
        match leaf {
            Leaf::Number(_, number) if *number == 0.0 => zeros += 1,
            Leaf::Number(path, number) => parts.push(format!("{path} {}", number_text(*number))),
            _ => {}
        }
    }
    for leaf in &leaves {
        if let Leaf::Text(path, text) = leaf {
            parts.push(format!("{path} {text}"));
        }
    }
    if parts.is_empty() {
        return if zeros > 0 {
            String::from("all 0")
        } else {
            String::from("empty message")
        };
    }
    parts.join(" · ")
}

/// The leaves of `value`, depth first, in the order of the fields.
fn collect(schema: &Schema, value: &Value, prefix: &str, leaves: &mut Vec<Leaf>) {
    let Value::Message(values) = value else {
        return;
    };
    for (field, value) in schema.fields().iter().zip(values) {
        let path = if prefix.is_empty() {
            field.name.clone()
        } else {
            format!("{prefix}.{}", field.name)
        };
        match (&field.ty, value) {
            (FieldType::Message(inner), _) => collect(inner, value, &path, leaves),
            (FieldType::List(_), Value::List(items)) => {
                let numbers: Option<Vec<f64>> = items.iter().map(number).collect();
                match numbers {
                    Some(numbers) => leaves.push(Leaf::Numbers(short(&path), numbers)),
                    None => leaves.push(Leaf::Text(short(&path), count(items.len(), "item"))),
                }
            }
            (_, Value::Bytes(bytes)) => {
                leaves.push(Leaf::Text(short(&path), count(bytes.len(), "byte")));
            }
            (_, Value::String(text)) => leaves.push(Leaf::Text(short(&path), format!("{text:?}"))),
            (_, Value::Bool(flag)) => leaves.push(Leaf::Text(short(&path), flag.to_string())),
            (_, value) => {
                if let Some(number) = number(value) {
                    leaves.push(Leaf::Number(short(&path), number));
                }
            }
        }
    }
}

/// The last two names of a path: `pose.position.x` → `position.x`.
fn short(path: &str) -> String {
    let names: Vec<&str> = path.split('.').collect();
    let start = names.len().saturating_sub(2);
    names[start..].join(".")
}

fn number(value: &Value) -> Option<f64> {
    Some(match value {
        Value::I8(n) => f64::from(*n),
        Value::I16(n) => f64::from(*n),
        Value::I32(n) => f64::from(*n),
        Value::I64(n) => *n as f64,
        Value::U8(n) => f64::from(*n),
        Value::U16(n) => f64::from(*n),
        Value::U32(n) => f64::from(*n),
        Value::U64(n) => *n as f64,
        Value::F32(n) => f64::from(*n),
        Value::F64(n) => *n,
        _ => return None,
    })
}

/// `0.30`, `12`, `1250`, `∞`.
pub fn number_text(number: f64) -> String {
    if number.is_infinite() {
        return String::from(if number > 0.0 { "∞" } else { "-∞" });
    }
    if number.fract() == 0.0 && number.abs() < 1e9 {
        return format!("{number:.0}");
    }
    if number.abs() >= 100.0 {
        format!("{number:.0}")
    } else {
        format!("{number:.2}")
    }
}

/// `ranges 360 values, min 0.42`: the smallest is what a lidar is for.
fn numbers_text(path: &str, numbers: &[f64]) -> String {
    let min = numbers
        .iter()
        .copied()
        .filter(|number| !number.is_nan())
        .fold(f64::INFINITY, f64::min);
    match numbers.len() {
        0 => format!("{path} empty"),
        1..=3 => {
            let all: Vec<String> = numbers.iter().map(|n| number_text(*n)).collect();
            format!("{path} [{}]", all.join(", "))
        }
        len => format!("{path} {len} values, min {}", number_text(min)),
    }
}

fn count(len: usize, what: &str) -> String {
    if len == 1 {
        format!("1 {what}")
    } else {
        format!("{len} {what}s")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kodora_core::msgs::{Empty, LaserScan, Message, Odometry, Twist};

    #[test]
    fn a_speed_command_shows_what_is_not_zero() {
        let drive = Twist::drive(0.3, 0.5);
        assert_eq!(
            line(&Twist::schema(), &drive.to_value()),
            "linear.x 0.30 · angular.z 0.50"
        );
        let stop = Twist::drive(0.0, 0.0);
        assert_eq!(line(&Twist::schema(), &stop.to_value()), "all 0");
    }

    #[test]
    fn a_scan_shows_how_close_things_are() {
        let mut ranges = vec![f64::INFINITY; 360];
        ranges[90] = 0.42;
        ranges[91] = 1.5;
        let scan = LaserScan {
            angle_min: -std::f64::consts::PI,
            angle_max: std::f64::consts::PI,
            range_min: 0.12,
            range_max: 8.0,
            ranges,
        };
        let text = line(&LaserScan::schema(), &scan.to_value());
        assert!(
            text.starts_with("ranges 360 values, min 0.42 · angle_min -3.14"),
            "{text}"
        );
        let nothing = LaserScan {
            ranges: vec![f64::INFINITY; 4],
            ..scan
        };
        let text = line(&LaserScan::schema(), &nothing.to_value());
        assert!(text.starts_with("ranges 4 values, min ∞"), "{text}");
    }

    #[test]
    fn nested_fields_keep_their_last_two_names() {
        let mut odom = Odometry::default();
        odom.pose.position.x = 1.2;
        odom.twist.linear.x = 0.3;
        assert_eq!(
            line(&Odometry::schema(), &odom.to_value()),
            "position.x 1.20 · linear.x 0.30"
        );
        assert_eq!(line(&Empty::schema(), &Empty.to_value()), "empty message");
    }

    #[test]
    fn numbers_are_short() {
        assert_eq!(number_text(0.3), "0.30");
        assert_eq!(number_text(12.0), "12");
        assert_eq!(number_text(1234.56), "1235");
        assert_eq!(number_text(-0.126), "-0.13");
        assert_eq!(number_text(f64::INFINITY), "∞");
    }
}

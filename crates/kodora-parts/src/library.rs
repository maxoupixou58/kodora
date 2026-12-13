//! The library: the parts built into the program, and a project's own.

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::OnceLock;

use crate::error::PartError;
use crate::part::{CATEGORIES, Part};

// `FILES`: the files of `parts/`, listed by build.rs.
include!(concat!(env!("OUT_DIR"), "/library.rs"));

/// The folder of a project where its own parts go.
pub const PROJECT_FOLDER: &str = "parts";

/// Where a part comes from.
#[derive(Debug, Clone, Default, PartialEq)]
pub enum Origin {
    /// The library of Kodora, built into the program.
    #[default]
    Library,
    /// A file of the project, in its `parts/` folder.
    Project(PathBuf),
}

/// Parts to build robots from: the library of Kodora, and maybe the parts
/// of a project.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Library {
    parts: Vec<Part>,
}

impl Library {
    /// The parts of Kodora, built into the program. Every file is checked
    /// by a test, so none is missing here.
    pub fn builtin() -> &'static Library {
        static LIBRARY: OnceLock<Library> = OnceLock::new();
        LIBRARY.get_or_init(|| {
            let mut parts: Vec<Part> = FILES
                .iter()
                .filter_map(|(path, text)| parse(path, text).ok())
                .collect();
            sort(&mut parts);
            Library { parts }
        })
    }

    /// The library with the parts of the project in `root` (its `parts/`
    /// folder). A part of the project replaces the library's part with the
    /// same id: that is how a project changes a part ("Duplicate and
    /// edit").
    pub fn load(root: &Path) -> Result<Library, PartError> {
        let mut parts = Self::builtin().parts.clone();
        let mut files = Vec::new();
        collect(&root.join(PROJECT_FOLDER), &mut files);
        files.sort();
        for path in files {
            let shown = path
                .strip_prefix(root)
                .unwrap_or(&path)
                .display()
                .to_string();
            let text = fs::read_to_string(&path).map_err(|err| {
                PartError::new("KD1201", format!("cannot read {shown}: {err}"))
                    .with_fix("check that the file exists and is readable")
            })?;
            let mut part = parse(&shown, &text)?;
            part.origin = Origin::Project(path);
            match parts.iter_mut().find(|known| known.id == part.id) {
                Some(known) => *known = part,
                None => parts.push(part),
            }
        }
        sort(&mut parts);
        Ok(Library { parts })
    }

    /// Every part, by category (in the order of [`CATEGORIES`]), then by
    /// name.
    pub fn parts(&self) -> &[Part] {
        &self.parts
    }

    /// The part `id`, if the library has it.
    pub fn get(&self, id: &str) -> Option<&Part> {
        self.parts.iter().find(|part| part.id == id)
    }

    /// The part `id`, or an error that suggests a close one.
    pub fn find(&self, id: &str) -> Result<&Part, PartError> {
        self.get(id).ok_or_else(|| {
            let ids = self.parts.iter().map(|part| part.id.as_str());
            let fix = match kodora_core::names::did_you_mean(id, ids) {
                Some(close) => format!("did you mean `{close}`? `kd parts` lists every part"),
                None => String::from("`kd parts` lists every part"),
            };
            PartError::new("KD1203", format!("unknown part `{id}`")).with_fix(fix)
        })
    }

    /// The parts whose id, name, maker or category contain `text`
    /// (letter case ignored).
    pub fn search(&self, text: &str) -> Vec<&Part> {
        let text = text.trim().to_lowercase();
        self.parts
            .iter()
            .filter(|part| {
                let mut words = vec![part.id.clone(), part.name.clone(), part.summary.clone()];
                words.extend(part.maker.clone());
                words.extend(part.category.iter().cloned());
                words.push(part.kind.label().to_owned());
                words.iter().any(|word| word.to_lowercase().contains(&text))
            })
            .collect()
    }
}

/// Reads the text of a part's file. `path` names the file in errors; its
/// file name, without `.yaml`, must be the part's id.
pub fn parse(path: &str, text: &str) -> Result<Part, PartError> {
    let part: Part = serde_saphyr::from_str(text).map_err(|err| {
        PartError::new("KD1201", format!("{path} is not a valid part file: {err}"))
            .with_fix("compare it with a part of the library (`kd parts ID` shows one)")
    })?;
    let stem = Path::new(path)
        .file_stem()
        .map(|stem| stem.to_string_lossy().into_owned())
        .unwrap_or_default();
    let problems = part.problems(&stem);
    if problems.is_empty() {
        Ok(part)
    } else {
        Err(PartError::new(
            "KD1202",
            format!(
                "{path} is not a valid part:\n  - {}",
                problems.join("\n  - ")
            ),
        )
        .with_fix("correct the file: every value has a unit, and a source or `estimated: true`"))
    }
}

fn sort(parts: &mut [Part]) {
    let rank = |part: &Part| {
        let first = part
            .category
            .first()
            .map(String::as_str)
            .unwrap_or_default();
        CATEGORIES
            .iter()
            .position(|category| *category == first)
            .unwrap_or(CATEGORIES.len())
    };
    parts.sort_by(|a, b| {
        (rank(a), &a.category, a.name.to_lowercase()).cmp(&(
            rank(b),
            &b.category,
            b.name.to_lowercase(),
        ))
    });
}

/// The `.yaml` files under `dir`, if it exists.
fn collect(dir: &Path, files: &mut Vec<PathBuf>) {
    let Ok(entries) = fs::read_dir(dir) else {
        return;
    };
    for entry in entries.flatten() {
        let path = entry.path();
        if path.is_dir() {
            collect(&path, files);
        } else if path
            .extension()
            .is_some_and(|extension| extension == "yaml")
        {
            files.push(path);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::part::Kind;

    /// The CI checks every file of the library: units, sources, shapes.
    #[test]
    fn every_file_of_the_library_is_valid() {
        let errors: Vec<String> = FILES
            .iter()
            .filter_map(|(path, text)| parse(path, text).err())
            .map(|err| err.to_string())
            .collect();
        assert!(errors.is_empty(), "{}", errors.join("\n\n"));
        assert_eq!(Library::builtin().parts().len(), FILES.len());
    }

    #[test]
    fn ids_are_unique() {
        let mut ids: Vec<&str> = FILES
            .iter()
            .map(|(path, _)| path.rsplit('/').next().unwrap_or(path))
            .collect();
        let count = ids.len();
        ids.sort_unstable();
        ids.dedup();
        assert_eq!(ids.len(), count, "two files have the same name");
    }

    /// The parts of the roadmap's first library.
    #[test]
    fn the_library_has_the_parts_students_buy_most() {
        let library = Library::builtin();
        for id in [
            "raspberry-pi-4b",
            "raspberry-pi-5",
            "arduino-uno-r3",
            "esp32-devkitc",
            "hc-sr04",
            "vl53l0x",
            "sharp-gp2y0a21yk0f",
            "rplidar-a1",
            "ld19",
            "mpu-6050",
            "bno055",
            "qtr-8a",
            "microswitch-bumper",
            "pi-camera-3",
            "tt-motor-1-48",
            "n20-encoder-100",
            "jga25-370-encoder",
            "sg90",
            "mg996r",
            "l298n",
            "tb6612fng",
            "pca9685",
            "holder-4xaa",
            "holder-2x18650",
            "lipo-2s-2200",
            "lm2596",
            "chassis-2wd-acrylic",
            "chassis-4wd-acrylic",
            "wheel-65mm",
            "ball-caster",
        ] {
            assert!(library.get(id).is_some(), "the library has no `{id}`");
        }
    }

    #[test]
    fn parts_are_sorted_by_category() {
        let parts = Library::builtin().parts();
        let first = parts.first().map(|part| part.category[0].as_str());
        let last = parts.last().map(|part| part.category[0].as_str());
        assert_eq!(first, Some("Computers"));
        assert_eq!(last, Some("Mechanics"));
    }

    #[test]
    fn i2c_addresses_are_read_in_hexadecimal() {
        let sensor = Library::builtin().get("vl53l0x").expect("in the library");
        assert_eq!(sensor.interface.i2c.first(), Some(&0x29));
    }

    const OWN: &str = r#"
id: my-sensor
name: My sensor
category: [Sensors, Distance sensors]
kind: distance
summary: A sensor I made.
price: { value: 2, unit: EUR, estimated: true }
specs:
  range_min: { value: 0.05, unit: m, estimated: true }
  range_max: { value: 1, unit: m, estimated: true }
  field_of_view: { value: 20, unit: deg, estimated: true }
  supply_voltage: { min: 3.3, max: 5, unit: V, estimated: true }
  current: { value: 0.01, unit: A, estimated: true }
shape:
  - box: { size: [0.02, 0.01, 0.01], at: [0, 0, 0.005], color: blue }
"#;

    #[test]
    fn a_project_adds_its_own_parts_and_replaces_the_library_s() {
        let dir = tempfile::tempdir().expect("a folder");
        let folder = dir.path().join("parts");
        fs::create_dir_all(&folder).expect("parts/");
        fs::write(folder.join("my-sensor.yaml"), OWN).expect("written");
        let changed = OWN
            .replace("id: my-sensor", "id: hc-sr04")
            .replace("name: My sensor", "name: My HC-SR04");
        fs::write(folder.join("hc-sr04.yaml"), changed).expect("written");

        let library = Library::load(dir.path()).expect("valid parts");
        let own = library.get("my-sensor").expect("the project's part");
        assert_eq!(own.kind, Kind::Distance);
        assert_eq!(own.origin, Origin::Project(folder.join("my-sensor.yaml")));
        assert_eq!(
            library.get("hc-sr04").map(|part| part.name.as_str()),
            Some("My HC-SR04")
        );
        assert_eq!(library.parts().len(), Library::builtin().parts().len() + 1);
    }

    #[test]
    fn a_wrong_part_says_every_problem() {
        let wrong = OWN
            .replace(
                "unit: m, estimated: true }\n  range_max",
                "unit: cm }\n  range_max",
            )
            .replace("field_of_view", "fov");
        let err = parse("parts/my-sensor.yaml", &wrong).expect_err("two problems");
        assert_eq!(err.code, "KD1202");
        assert!(
            err.message.contains("`range_min` is in m, not in cm"),
            "{err}"
        );
        assert!(
            err.message.contains("`range_min`: give its `source`"),
            "{err}"
        );
        assert!(err.message.contains("unknown specification `fov`"), "{err}");
        assert!(
            err.message
                .contains("a distance sensor gives `field_of_view`"),
            "{err}"
        );

        let err = parse("parts/other.yaml", OWN).expect_err("id and file differ");
        assert!(
            err.message
                .contains("differs from the file's name `other.yaml`"),
            "{err}"
        );

        let one_level = OWN.replace("[Sensors, Distance sensors]", "[Sensors]");
        let err = parse("parts/my-sensor.yaml", &one_level).expect_err("no type");
        assert!(err.message.contains("two levels"), "{err}");

        let err = parse("parts/my-sensor.yaml", "id: [").expect_err("not YAML");
        assert_eq!(err.code, "KD1201");
    }

    #[test]
    fn a_part_is_drawn_with_every_form() {
        let shapes = OWN.replace(
            "  - box: { size: [0.02, 0.01, 0.01], at: [0, 0, 0.005], color: blue }",
            "  - box: { size: [0.02, 0.01, 0.01], at: [0, 0, 0.005], yaw: 90, color: blue }
  - cylinder: { radius: 0.01, height: 0.02, at: [0, 0, 0.02], color: gray }
  - sphere: { radius: 0.01, at: [0, 0, 0.01], color: silver }
  - torus: { radius: 0.02, tube: 0.005, at: [0, 0.01, 0.02], axis: y, color: black }
  - pyramid: { size: [0.02, 0.02, 0.03], at: [0, 0, 0.015], color: red }
  - cone: { radius: 0.01, height: 0.04, at: [0.02, 0, 0.01], axis: x, color: white }",
        );
        let part = parse("parts/my-sensor.yaml", &shapes).expect("valid");
        let solids: Vec<_> = part.shape.iter().map(|block| block.solid()).collect();
        assert_eq!(solids.len(), 6);
        // Each stands on the middle of its base: `at` is its center.
        let origins: Vec<[f64; 3]> = solids.iter().map(|(_, frame)| frame.origin).collect();
        assert_eq!(
            origins,
            [
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 0.01],
                [0.0, 0.0, 0.0],
                [0.0, 0.005, 0.02],
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 0.01],
            ]
        );
        // The box turned by 90°, the cone's tip toward +x.
        let (_, turned) = solids[0];
        assert!(turned.x[0].abs() < 1e-12 && (turned.x[1] - 1.0).abs() < 1e-12);
        assert_eq!(solids[5].1.z, [1.0, 0.0, 0.0]);

        let flat = shapes.replace("tube: 0.005", "tube: 0");
        let err = parse("parts/my-sensor.yaml", &flat).expect_err("no tube");
        assert!(err.message.contains("block 4: sizes are above 0"), "{err}");
    }

    #[test]
    fn an_unknown_part_suggests_a_close_one() {
        let err = Library::builtin().find("rplidar-a2").expect_err("unknown");
        assert_eq!(err.code, "KD1203");
        assert_eq!(
            err.fix.as_deref(),
            Some("did you mean `rplidar-a1`? `kd parts` lists every part")
        );
    }

    #[test]
    fn search_looks_at_names_categories_and_makers() {
        let library = Library::builtin();
        let ids = |text: &str| -> Vec<String> {
            library
                .search(text)
                .iter()
                .map(|part| part.id.clone())
                .collect()
        };
        assert!(ids("lidar").contains(&String::from("rplidar-a1")));
        assert!(ids("LIDAR").contains(&String::from("ld19")));
        assert!(ids("slamtec").contains(&String::from("rplidar-a1")));
        // By the type a student looks for.
        assert_eq!(ids("accelerometer"), ["bno055", "mpu-6050"]);
        assert!(ids("nothing like this").is_empty());
    }
}

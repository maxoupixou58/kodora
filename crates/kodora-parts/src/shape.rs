//! The basic shapes of robot.yaml: a box (a plate or a bar, by its sizes),
//! a cylinder, a ball, a ring, a pyramid and a cone, made of a material
//! that gives their mass. A shape is a part without a file: robot.yaml
//! gives its sizes.
//!
//! ```yaml
//! parts:
//!   plate: { shape: box, size: [0.2, 0.15, 0.003], material: acrylic }
//!   mast:  { shape: cylinder, radius: 0.005, height: 0.1, material: aluminium }
//! ```

use std::f64::consts::PI;

use indexmap::IndexMap;
use serde::{Deserialize, Serialize};

use crate::{Axis, Block, Color, Interface, Kind, Part, Ports, Spec};

/// The basic shapes, as robot.yaml names them.
pub const SHAPES: &[&str] = &["box", "cylinder", "sphere", "torus", "pyramid", "cone"];

/// What a basic shape is made of.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Material {
    /// The plastic of most 3D printers.
    #[default]
    Pla,
    Petg,
    Abs,
    Acrylic,
    Aluminium,
    Steel,
    /// Plywood.
    Wood,
}

impl Material {
    /// Every material, in the order the window shows them.
    pub const ALL: [Material; 7] = [
        Material::Pla,
        Material::Petg,
        Material::Abs,
        Material::Acrylic,
        Material::Aluminium,
        Material::Steel,
        Material::Wood,
    ];

    /// Its usual density (kg/m³).
    pub fn density(self) -> f64 {
        match self {
            Material::Pla => 1240.0,
            Material::Petg => 1270.0,
            Material::Abs => 1040.0,
            Material::Acrylic => 1180.0,
            Material::Aluminium => 2700.0,
            Material::Steel => 7850.0,
            Material::Wood => 600.0,
        }
    }

    /// Its name for people: "PLA", "aluminium".
    pub fn label(self) -> &'static str {
        match self {
            Material::Pla => "PLA",
            Material::Petg => "PETG",
            Material::Abs => "ABS",
            Material::Acrylic => "acrylic",
            Material::Aluminium => "aluminium",
            Material::Steel => "steel",
            Material::Wood => "plywood",
        }
    }

    /// The colour it is drawn in, unless robot.yaml says another.
    pub fn color(self) -> Color {
        match self {
            Material::Pla => Color::Orange,
            Material::Petg => Color::Blue,
            Material::Abs => Color::Dark,
            Material::Acrylic => Color::Clear,
            Material::Aluminium => Color::Silver,
            Material::Steel => Color::Gray,
            Material::Wood => Color::Brown,
        }
    }
}

/// The sizes of a basic shape, as robot.yaml gives them, in meters.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Sizes {
    /// A box's or a pyramid's sizes along x, y and z.
    pub size: Option<Vec<f64>>,
    pub radius: Option<f64>,
    pub height: Option<f64>,
    /// A ring's tube: its radius.
    pub tube: Option<f64>,
}

/// The part of the basic shape `name` (`box`…) of `sizes`, made of
/// `material`: standing on the middle of its base, like every part. The
/// error says what is missing, and how to write it.
pub fn shape_part(
    name: &str,
    sizes: &Sizes,
    material: Material,
    color: Option<Color>,
) -> Result<Part, (String, String)> {
    let color = color.unwrap_or(material.color());
    let positive = |value: Option<f64>, field: &str, example: &str| match value {
        Some(value) if value.is_finite() && value > 0.0 => Ok(value),
        Some(_) => Err((
            format!("`{field}:` is not above 0"),
            format!("write it in meters, for example `{field}: {example}`"),
        )),
        None => Err((
            format!("a {name} needs `{field}:`"),
            format!("write it in meters, for example `{field}: {example}`"),
        )),
    };
    let three = |field: &str| match sizes.size.as_deref() {
        Some([x, y, z]) if [x, y, z].iter().all(|v| v.is_finite() && **v > 0.0) => Ok([*x, *y, *z]),
        _ => Err((
            format!("a {name} needs `{field}:`, three sizes above 0"),
            format!(
                "write them in meters along x, y and z, for example `{field}: [0.2, 0.15, 0.003]`"
            ),
        )),
    };
    let (block, volume, words) = match name {
        "box" => {
            let size = three("size")?;
            (
                Block::Box {
                    size,
                    at: [0.0, 0.0, size[2] / 2.0],
                    yaw: 0.0,
                    color,
                },
                size[0] * size[1] * size[2],
                format!("box {}", millimeters(&size)),
            )
        }
        "pyramid" => {
            let size = three("size")?;
            (
                Block::Pyramid {
                    size,
                    at: [0.0, 0.0, size[2] / 2.0],
                    yaw: 0.0,
                    color,
                },
                size[0] * size[1] * size[2] / 3.0,
                format!("pyramid {}", millimeters(&size)),
            )
        }
        "cylinder" | "cone" => {
            let radius = positive(sizes.radius, "radius", "0.02")?;
            let height = positive(sizes.height, "height", "0.05")?;
            let at = [0.0, 0.0, height / 2.0];
            let axis = Axis::Z;
            let block = if name == "cylinder" {
                Block::Cylinder {
                    radius,
                    height,
                    at,
                    axis,
                    color,
                }
            } else {
                Block::Cone {
                    radius,
                    height,
                    at,
                    axis,
                    color,
                }
            };
            let volume = PI * radius * radius * height / if name == "cone" { 3.0 } else { 1.0 };
            (
                block,
                volume,
                format!(
                    "{name} ⌀{} × {}",
                    millimeters(&[2.0 * radius]),
                    millimeters(&[height])
                ),
            )
        }
        "sphere" => {
            let radius = positive(sizes.radius, "radius", "0.02")?;
            (
                Block::Sphere {
                    radius,
                    at: [0.0, 0.0, radius],
                    color,
                },
                4.0 / 3.0 * PI * radius.powi(3),
                format!("ball ⌀{}", millimeters(&[2.0 * radius])),
            )
        }
        "torus" => {
            let radius = positive(sizes.radius, "radius", "0.03")?;
            let tube = positive(sizes.tube, "tube", "0.005")?;
            (
                Block::Torus {
                    radius,
                    tube,
                    at: [0.0, 0.0, tube],
                    axis: Axis::Z,
                    color,
                },
                2.0 * PI * PI * radius * tube * tube,
                format!(
                    "ring ⌀{} × {}",
                    millimeters(&[2.0 * (radius + tube)]),
                    millimeters(&[2.0 * tube])
                ),
            )
        }
        other => {
            return Err((
                format!("there is no basic shape `{other}`"),
                format!("the basic shapes are {}", SHAPES.join(", ")),
            ));
        }
    };
    let mass = volume * material.density();
    Ok(Part {
        id: name.to_owned(),
        name: format!("{words}, {}", material.label()),
        category: vec!["Shapes".to_owned(), plural(name).to_owned()],
        kind: Kind::Shape,
        maker: None,
        summary: format!(
            "A basic {name} of {}: printed, cut or bought as a plain piece.",
            material.label()
        ),
        price: Spec {
            value: None,
            min: None,
            max: None,
            unit: "EUR".to_owned(),
            source: None,
            estimated: true,
            note: Some("made, not bought as a part".to_owned()),
        },
        checked: false,
        sources: IndexMap::new(),
        specs: IndexMap::from([(
            "mass".to_owned(),
            Spec {
                value: Some(mass),
                min: None,
                max: None,
                unit: "kg".to_owned(),
                source: None,
                estimated: true,
                note: Some(format!(
                    "its volume × {:.0} kg/m³ ({}), solid: a 3D-printed part with \
                     little infill is lighter",
                    material.density(),
                    material.label()
                )),
            },
        )]),
        interface: Interface::default(),
        ports: Ports::default(),
        shape: vec![block],
        mounts: IndexMap::new(),
        origin: Default::default(),
    })
}

/// The name of the shapes `name` in the plural, as the library shows them.
pub fn plural(name: &str) -> &'static str {
    match name {
        "box" => "Boxes, plates and bars",
        "cylinder" => "Cylinders",
        "sphere" => "Balls",
        "torus" => "Rings",
        "pyramid" => "Pyramids",
        _ => "Cones",
    }
}

/// Sizes in meters written in millimeters: "200 × 150 × 3 mm".
fn millimeters(sizes: &[f64]) -> String {
    let words: Vec<String> = sizes
        .iter()
        .map(|size| {
            let mm = size * 1000.0;
            if (mm - mm.round()).abs() < 0.05 {
                format!("{mm:.0}")
            } else {
                format!("{mm:.1}")
            }
        })
        .collect();
    format!("{} mm", words.join(" × "))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    fn sizes(size: Option<Vec<f64>>, radius: Option<f64>, height: Option<f64>) -> Sizes {
        Sizes {
            size,
            radius,
            height,
            tube: None,
        }
    }

    #[test]
    fn a_shape_weighs_its_volume_of_its_material() {
        let plate = shape_part(
            "box",
            &sizes(Some(vec![0.2, 0.15, 0.003]), None, None),
            Material::Acrylic,
            None,
        )
        .unwrap();
        assert_eq!(plate.name, "box 200 × 150 × 3 mm, acrylic");
        assert_eq!(plate.kind, Kind::Shape);
        let mass = plate.spec("mass").and_then(Spec::typical).unwrap();
        assert!(close(mass, 0.2 * 0.15 * 0.003 * 1180.0), "{mass}");
        // It stands on the middle of its base, drawn in its material's
        // colour; parts go on its top.
        assert_eq!(
            plate.shape,
            [Block::Box {
                size: [0.2, 0.15, 0.003],
                at: [0.0, 0.0, 0.0015],
                yaw: 0.0,
                color: Color::Clear
            }]
        );
        assert!(close(plate.anchor()[2], 0.003));

        let ball = shape_part(
            "sphere",
            &sizes(None, Some(0.01), None),
            Material::Steel,
            None,
        )
        .unwrap();
        let mass = ball.spec("mass").and_then(Spec::typical).unwrap();
        assert!(close(mass, 4.0 / 3.0 * PI * 1e-6 * 7850.0), "{mass}");
        assert_eq!(ball.name, "ball ⌀20 mm, steel");

        let bar = shape_part(
            "cylinder",
            &sizes(None, Some(0.004), Some(0.25)),
            Material::Aluminium,
            Some(Color::Red),
        )
        .unwrap();
        assert_eq!(bar.name, "cylinder ⌀8 mm × 250 mm, aluminium");
        assert!(matches!(
            bar.shape[0],
            Block::Cylinder {
                color: Color::Red,
                ..
            }
        ));
    }

    #[test]
    fn a_shape_without_its_sizes_says_how_to_write_them() {
        let (why, fix) = shape_part("box", &Sizes::default(), Material::Pla, None).unwrap_err();
        assert_eq!(why, "a box needs `size:`, three sizes above 0");
        assert!(fix.contains("`size: [0.2, 0.15, 0.003]`"), "{fix}");
        let (why, _) =
            shape_part("cone", &sizes(None, Some(0.01), None), Material::Pla, None).unwrap_err();
        assert_eq!(why, "a cone needs `height:`");
        let (why, fix) = shape_part("cube", &Sizes::default(), Material::Pla, None).unwrap_err();
        assert_eq!(why, "there is no basic shape `cube`");
        assert!(fix.contains("box, cylinder, sphere"), "{fix}");
    }
}

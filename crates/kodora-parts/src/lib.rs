//! The parts library of Kodora: the real parts a robot is built from.
//!
//! Each part is one YAML file under `parts/` at the root of the repository
//! (`parts/sensors/rplidar-a1.yaml`), built into the program. A file
//! gives the part's key specifications, each with its unit and its source
//! (or marked as estimated), how it connects to a board, its shape as
//! coloured blocks, and an indicative price. A project can add its own
//! parts, or replace one of the library, in its own `parts/` folder.
//!
//! This crate reads and checks the files, and turns the `parts:` section
//! of robot.yaml into a robot ([`Assembly`]): its shape, its speed, its
//! sensors where they are, the settings of the simulator and the look of
//! the robot for the window. It has no network and no window.
//!
//! ```
//! let library = kodora_parts::Library::builtin();
//! let lidar = library.get("rplidar-a1").expect("a part of the library");
//! assert_eq!(lidar.kind, kodora_parts::Kind::Lidar);
//! assert_eq!(lidar.spec("range_max").and_then(|spec| spec.value), Some(12.0));
//! ```

mod assembly;
mod checks;
mod error;
mod joint;
mod library;
mod mechanism;
mod part;
mod shape;

pub use assembly::{Assembly, At, Drive, Entry, Handle, ImuSensor, Lidar, PartNode, Placed};
pub use checks::{Budget, Line, Warning, csv};
pub use error::PartError;
pub use joint::{JointKind, JointSpec, LinkSpec, Motion, Numbers, PITCH, SLIDE, TURN, axes_along};
pub use library::{Library, Origin, PROJECT_FOLDER, parse};
pub use mechanism::{Joint, Link, Mobility};
pub use part::{
    Axis, Block, CATEGORIES, Color, Interface, Kind, Mount, OUTPUT, Part, Ports, SPECS, Spec,
    SpecInfo, Turn,
};
pub use shape::{Material, SHAPES, Sizes, shape_part};

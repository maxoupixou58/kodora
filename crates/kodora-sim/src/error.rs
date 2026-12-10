use std::path::PathBuf;

use thiserror::Error;

/// A problem with a world file or with the simulation settings.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum SimError {
    #[error("world file {} not found", path.display())]
    WorldNotFound { path: PathBuf },

    #[error("world file {} is not valid: {message}", path.display())]
    InvalidWorld { path: PathBuf, message: String },

    #[error("cannot read the world image {}: {reason}", path.display())]
    ImageUnreadable { path: PathBuf, reason: String },

    #[error("the world has no size")]
    NoSize,

    #[error("the robot starts inside an obstacle, at ({x:.2}, {y:.2})")]
    StartBlocked { x: f64, y: f64 },

    #[error("the robot starts at ({x:.2}, {y:.2}), outside the {width} × {height} m world")]
    StartOutside {
        x: f64,
        y: f64,
        width: f64,
        height: f64,
    },

    #[error("invalid {what}: {message}")]
    InvalidValue { what: String, message: String },
}

impl SimError {
    /// Stable error code, shown to users so they can search for it.
    pub fn code(&self) -> &'static str {
        match self {
            SimError::WorldNotFound { .. } => "KD0801",
            SimError::InvalidWorld { .. } => "KD0802",
            SimError::ImageUnreadable { .. } => "KD0803",
            SimError::NoSize => "KD0804",
            SimError::StartBlocked { .. } => "KD0805",
            SimError::StartOutside { .. } => "KD0806",
            SimError::InvalidValue { .. } => "KD0807",
        }
    }

    /// How to fix the problem.
    pub fn fix(&self) -> String {
        match self {
            SimError::WorldNotFound { .. } => "check `world:` in the `simulator:` section of \
                 robot.yaml; the path is relative to the folder that contains robot.yaml"
                .to_owned(),
            SimError::InvalidWorld { .. } | SimError::NoSize => {
                format!("compare with this example:\n\n{}\n", indent(WORLD_EXAMPLE))
            }
            SimError::ImageUnreadable { .. } => {
                "use a PNG image (black = obstacle, white = free); \
                 its path is relative to the world file"
                    .to_owned()
            }
            SimError::StartBlocked { .. } | SimError::StartOutside { .. } => {
                "change `start: [x, y, yaw]` in the world file: the robot needs a free spot \
                 inside the world (positions are in meters, from the bottom-left corner)"
                    .to_owned()
            }
            SimError::InvalidValue { .. } => {
                "sizes, radii and resolutions are in meters and must be positive".to_owned()
            }
        }
    }
}

/// An example world file, shown when a world file is not valid.
pub(crate) const WORLD_EXAMPLE: &str = "size: [8, 6]                # meters; walls all around
start: [1.0, 1.0, 0.0]      # robot x, y, heading (radians)
boxes:
  - { center: [4, 3], size: [1, 0.5], angle: 0.3 }
cylinders:
  - { center: [6, 2], radius: 0.25 }
walls:
  - [[2, 0], [2, 3]]        # a wall from (2, 0) to (2, 3)
# image: map.png            # optional map: black = obstacle
# resolution: 0.05          # meters per pixel of the image";

fn indent(text: &str) -> String {
    text.lines()
        .map(|line| format!("    {line}"))
        .collect::<Vec<_>>()
        .join("\n")
}

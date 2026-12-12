//! The world the robot lives in, described by a YAML file:
//!
//! ```yaml
//! size: [8, 6]                # meters; walls all around
//! start: [1.0, 1.0, 0.0]      # robot x, y, heading (radians)
//! boxes:
//!   - { center: [4, 3], size: [1, 0.5], angle: 0.3 }
//! cylinders:
//!   - { center: [6, 2], radius: 0.25 }
//! walls:
//!   - [[2, 0], [2, 3]]
//! image: map.png              # optional map: black = obstacle
//! resolution: 0.05            # meters per pixel of the image
//! ```
//!
//! Positions are in meters, from the bottom-left corner of the world.

use std::fs::File;
use std::io::BufReader;
use std::path::Path;

use serde::{Deserialize, Serialize};

use crate::error::SimError;
use crate::geometry::{Circle, Footprint, Point, Rect, Segment, segment_touches_polygon};

/// Meters per pixel of a map image, when the world file does not say.
pub const DEFAULT_RESOLUTION: f64 = 0.05;

/// A world: a rectangle with walls all around and obstacles inside.
///
/// It can be serialized (in JSON for example): the simulator sends it to
/// the window, which may run on another computer.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct World {
    /// Size along x, in meters.
    pub width: f64,
    /// Size along y, in meters.
    pub height: f64,
    /// Where the robot starts.
    pub start: Point,
    /// The heading of the robot at the start, in radians.
    pub start_yaw: f64,
    /// Walls of the world file (the border walls are not included).
    pub walls: Vec<Segment>,
    pub boxes: Vec<Rect>,
    pub cylinders: Vec<Circle>,
    /// Obstacles from the map image, if any.
    pub grid: Option<Grid>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawWorld {
    size: Option<[f64; 2]>,
    start: Option<Vec<f64>>,
    #[serde(default)]
    walls: Vec<[[f64; 2]; 2]>,
    #[serde(default)]
    boxes: Vec<RawBox>,
    #[serde(default)]
    cylinders: Vec<RawCylinder>,
    image: Option<String>,
    resolution: Option<f64>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawBox {
    center: [f64; 2],
    size: [f64; 2],
    #[serde(default)]
    angle: f64,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawCylinder {
    center: [f64; 2],
    radius: f64,
}

impl World {
    /// Loads a world file. A map image is looked up next to it.
    pub fn load(path: &Path) -> Result<Self, SimError> {
        let text = std::fs::read_to_string(path).map_err(|_| SimError::WorldNotFound {
            path: path.to_path_buf(),
        })?;
        let folder = path.parent().unwrap_or(Path::new("."));
        Self::parse(&text, path, folder)
    }

    /// Parses the content of the world file `path`; images are looked up
    /// in `folder`.
    pub fn parse(text: &str, path: &Path, folder: &Path) -> Result<Self, SimError> {
        let raw: RawWorld = serde_saphyr::from_str(text).map_err(|err| {
            let file_name = path.file_name().map_or_else(
                || "the world file".to_owned(),
                |name| name.to_string_lossy().into(),
            );
            let message = err.to_string();
            let message = message.strip_prefix("error: ").unwrap_or(&message);
            SimError::InvalidWorld {
                path: path.to_path_buf(),
                message: message.replace("<input>", &file_name),
            }
        })?;

        let grid = match &raw.image {
            None => None,
            Some(image) => {
                let resolution = raw.resolution.unwrap_or(DEFAULT_RESOLUTION);
                positive("resolution", resolution)?;
                Some(Grid::from_png(&folder.join(image), resolution)?)
            }
        };
        let [width, height] = match (raw.size, &grid) {
            (Some(size), _) => size,
            (None, Some(grid)) => [grid.width(), grid.height()],
            (None, None) => return Err(SimError::NoSize),
        };
        positive("size", width)?;
        positive("size", height)?;

        let (start, start_yaw) = match raw.start.as_deref() {
            None => (Point::new(width / 2.0, height / 2.0), 0.0),
            Some([x, y]) => (Point::new(*x, *y), 0.0),
            Some([x, y, yaw]) => (Point::new(*x, *y), *yaw),
            Some(other) => {
                return Err(SimError::InvalidValue {
                    what: "start".to_owned(),
                    message: format!(
                        "expected [x, y] or [x, y, heading], got {} numbers",
                        other.len()
                    ),
                });
            }
        };

        let mut boxes = Vec::with_capacity(raw.boxes.len());
        for raw_box in raw.boxes {
            positive("box size", raw_box.size[0])?;
            positive("box size", raw_box.size[1])?;
            boxes.push(Rect {
                center: point(raw_box.center),
                width: raw_box.size[0],
                height: raw_box.size[1],
                angle: raw_box.angle,
            });
        }
        let mut cylinders = Vec::with_capacity(raw.cylinders.len());
        for cylinder in raw.cylinders {
            positive("cylinder radius", cylinder.radius)?;
            cylinders.push(Circle {
                center: point(cylinder.center),
                radius: cylinder.radius,
            });
        }
        let walls = raw
            .walls
            .iter()
            .map(|[a, b]| Segment::new(point(*a), point(*b)))
            .collect();

        Ok(Self {
            width,
            height,
            start,
            start_yaw,
            walls,
            boxes,
            cylinders,
            grid,
        })
    }

    /// An empty world of the given size, with the robot in the middle.
    pub fn empty(width: f64, height: f64) -> Self {
        Self {
            width,
            height,
            start: Point::new(width / 2.0, height / 2.0),
            start_yaw: 0.0,
            walls: Vec::new(),
            boxes: Vec::new(),
            cylinders: Vec::new(),
            grid: None,
        }
    }

    /// The four walls around the world.
    pub fn border(&self) -> [Segment; 4] {
        let (w, h) = (self.width, self.height);
        let corners = [
            Point::new(0.0, 0.0),
            Point::new(w, 0.0),
            Point::new(w, h),
            Point::new(0.0, h),
        ];
        [
            Segment::new(corners[0], corners[1]),
            Segment::new(corners[1], corners[2]),
            Segment::new(corners[2], corners[3]),
            Segment::new(corners[3], corners[0]),
        ]
    }

    /// Whether `p` is inside the world's border.
    pub fn contains(&self, p: Point) -> bool {
        (0.0..=self.width).contains(&p.x) && (0.0..=self.height).contains(&p.y)
    }

    /// Distance along the ray (`origin`, unit vector `dir`) to the closest
    /// obstacle, if one is closer than `max`.
    pub fn ray_hit(&self, origin: Point, dir: Point, max: f64) -> Option<f64> {
        let segments = self.border().into_iter().chain(self.walls.iter().copied());
        let hits = segments
            .filter_map(|wall| wall.ray_hit(origin, dir))
            .chain(self.boxes.iter().filter_map(|b| b.ray_hit(origin, dir)))
            .chain(self.cylinders.iter().filter_map(|c| c.ray_hit(origin, dir)))
            .chain(self.grid.iter().filter_map(|g| g.ray_hit(origin, dir, max)));
        hits.filter(|&distance| distance <= max).reduce(f64::min)
    }

    /// Whether a disc of `radius` at `center` (the robot) touches an
    /// obstacle or a border wall.
    pub fn touches_disc(&self, center: Point, radius: f64) -> bool {
        self.border()
            .iter()
            .chain(&self.walls)
            .any(|wall| wall.distance_to(center) < radius)
            || self.boxes.iter().any(|b| b.touches_disc(center, radius))
            || self
                .cylinders
                .iter()
                .any(|c| c.touches_disc(center, radius))
            || self
                .grid
                .as_ref()
                .is_some_and(|grid| grid.touches_disc(center, radius))
    }

    /// Whether the convex polygon `corners` (a robot made of parts, where
    /// it is) touches an obstacle or a border wall.
    pub fn touches_polygon(&self, corners: &[Point]) -> bool {
        self.border()
            .iter()
            .chain(&self.walls)
            .any(|wall| segment_touches_polygon(wall, corners))
            || self.boxes.iter().any(|b| b.touches_polygon(corners))
            || self.cylinders.iter().any(|c| c.touches_polygon(corners))
            || self
                .grid
                .as_ref()
                .is_some_and(|grid| grid.touches_polygon(corners))
    }

    /// Whether a robot of shape `footprint` at `position`, heading `yaw`,
    /// touches an obstacle or a border wall.
    pub fn touches(&self, footprint: &Footprint, position: Point, yaw: f64) -> bool {
        match footprint {
            Footprint::Disc { radius } => self.touches_disc(position, *radius),
            Footprint::Polygon { .. } => self.touches_polygon(&footprint.corners_at(position, yaw)),
        }
    }
}

fn point([x, y]: [f64; 2]) -> Point {
    Point::new(x, y)
}

fn positive(what: &str, value: f64) -> Result<(), SimError> {
    if value > 0.0 && value.is_finite() {
        Ok(())
    } else {
        Err(SimError::InvalidValue {
            what: what.to_owned(),
            message: format!("{value} is not a positive number"),
        })
    }
}

/// Obstacles from a map image: a grid of square cells, each one free or
/// occupied. Cell (0, 0) is at the bottom-left corner of the world.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(into = "GridData", from = "GridData")]
pub struct Grid {
    columns: usize,
    rows: usize,
    resolution: f64,
    /// Row by row, starting with the bottom row.
    cells: Vec<bool>,
}

/// A grid as serialized: rows of `#` (obstacle) and `.` (free), top row
/// first, as in the image.
#[derive(Serialize, Deserialize)]
struct GridData {
    resolution: f64,
    rows: Vec<String>,
}

impl From<Grid> for GridData {
    fn from(grid: Grid) -> Self {
        let rows = (0..grid.rows)
            .rev()
            .map(|row| {
                (0..grid.columns)
                    .map(|column| {
                        if grid.cells[row * grid.columns + column] {
                            '#'
                        } else {
                            '.'
                        }
                    })
                    .collect()
            })
            .collect();
        Self {
            resolution: grid.resolution,
            rows,
        }
    }
}

impl From<GridData> for Grid {
    fn from(data: GridData) -> Self {
        let rows: Vec<Vec<bool>> = data
            .rows
            .iter()
            .map(|row| row.chars().map(|cell| cell == '#').collect())
            .collect();
        Grid::from_rows(&rows, data.resolution)
    }
}

impl Grid {
    /// A grid from rows of cells given top row first, as they appear in an
    /// image.
    pub fn from_rows(rows_top_first: &[Vec<bool>], resolution: f64) -> Self {
        let rows = rows_top_first.len();
        let columns = rows_top_first.first().map_or(0, Vec::len);
        let mut cells = Vec::with_capacity(rows * columns);
        for row in rows_top_first.iter().rev() {
            cells.extend(
                row.iter()
                    .copied()
                    .chain(std::iter::repeat(false))
                    .take(columns),
            );
        }
        Self {
            columns,
            rows,
            resolution,
            cells,
        }
    }

    /// Loads a PNG image: dark pixels are obstacles, light or transparent
    /// pixels are free.
    pub fn from_png(path: &Path, resolution: f64) -> Result<Self, SimError> {
        let unreadable = |reason: String| SimError::ImageUnreadable {
            path: path.to_path_buf(),
            reason,
        };
        let file = File::open(path).map_err(|err| unreadable(err.to_string()))?;
        let mut decoder = png::Decoder::new(BufReader::new(file));
        // Whatever the PNG flavor (palette, 16 bits...), get 8-bit channels.
        decoder.set_transformations(png::Transformations::normalize_to_color8());
        let mut reader = decoder
            .read_info()
            .map_err(|err| unreadable(err.to_string()))?;
        let size = reader
            .output_buffer_size()
            .ok_or_else(|| unreadable("image too large".to_owned()))?;
        let mut buffer = vec![0; size];
        let info = reader
            .next_frame(&mut buffer)
            .map_err(|err| unreadable(err.to_string()))?;
        let channels = info.color_type.samples();
        let rows: Vec<Vec<bool>> = buffer[..info.buffer_size()]
            .chunks(info.line_size)
            .map(|line| {
                line.chunks(channels)
                    .take(info.width as usize)
                    .map(is_obstacle)
                    .collect()
            })
            .collect();
        Ok(Self::from_rows(&rows, resolution))
    }

    pub fn columns(&self) -> usize {
        self.columns
    }

    pub fn rows(&self) -> usize {
        self.rows
    }

    /// Size of one cell, in meters.
    pub fn resolution(&self) -> f64 {
        self.resolution
    }

    pub fn width(&self) -> f64 {
        self.columns as f64 * self.resolution
    }

    pub fn height(&self) -> f64 {
        self.rows as f64 * self.resolution
    }

    /// Whether the cell is an obstacle. Cells outside the grid are free.
    pub fn is_occupied(&self, column: i64, row: i64) -> bool {
        if column < 0 || row < 0 {
            return false;
        }
        let (column, row) = (column as usize, row as usize);
        column < self.columns && row < self.rows && self.cells[row * self.columns + column]
    }

    /// Distance along the ray to the first occupied cell, if closer than
    /// `max`. Walks the ray cell by cell (Amanatides-Woo algorithm).
    pub fn ray_hit(&self, origin: Point, dir: Point, max: f64) -> Option<f64> {
        let size = self.resolution;
        let mut column = (origin.x / size).floor() as i64;
        let mut row = (origin.y / size).floor() as i64;
        if self.is_occupied(column, row) {
            return Some(0.0);
        }
        // For each axis: which way we step, how far along the ray one cell
        // is, and how far the next cell border is.
        let axis = |position: f64, direction: f64, cell: i64| {
            if direction > 0.0 {
                (
                    1,
                    size / direction,
                    ((cell + 1) as f64 * size - position) / direction,
                )
            } else if direction < 0.0 {
                (
                    -1,
                    -size / direction,
                    (cell as f64 * size - position) / direction,
                )
            } else {
                (0, f64::INFINITY, f64::INFINITY)
            }
        };
        let (step_column, delta_column, mut next_column) = axis(origin.x, dir.x, column);
        let (step_row, delta_row, mut next_row) = axis(origin.y, dir.y, row);
        loop {
            let distance = if next_column < next_row {
                column += step_column;
                let distance = next_column;
                next_column += delta_column;
                distance
            } else {
                row += step_row;
                let distance = next_row;
                next_row += delta_row;
                distance
            };
            if distance > max {
                return None;
            }
            if self.is_occupied(column, row) {
                return Some(distance);
            }
        }
    }

    /// Whether the convex polygon `corners` overlaps an occupied cell.
    pub fn touches_polygon(&self, corners: &[Point]) -> bool {
        let size = self.resolution;
        let cell = |value: f64| (value / size).floor() as i64;
        let (mut low, mut high) = (
            Point::new(f64::MAX, f64::MAX),
            Point::new(f64::MIN, f64::MIN),
        );
        for corner in corners {
            low = Point::new(low.x.min(corner.x), low.y.min(corner.y));
            high = Point::new(high.x.max(corner.x), high.y.max(corner.y));
        }
        (cell(low.y)..=cell(high.y)).any(|row| {
            (cell(low.x)..=cell(high.x)).any(|column| {
                self.is_occupied(column, row)
                    && Rect {
                        center: Point::new((column as f64 + 0.5) * size, (row as f64 + 0.5) * size),
                        width: size,
                        height: size,
                        angle: 0.0,
                    }
                    .touches_polygon(corners)
            })
        })
    }

    /// Whether a disc of `radius` at `center` overlaps an occupied cell.
    pub fn touches_disc(&self, center: Point, radius: f64) -> bool {
        let size = self.resolution;
        let first_column = ((center.x - radius) / size).floor() as i64;
        let last_column = ((center.x + radius) / size).floor() as i64;
        let first_row = ((center.y - radius) / size).floor() as i64;
        let last_row = ((center.y + radius) / size).floor() as i64;
        (first_row..=last_row).any(|row| {
            (first_column..=last_column).any(|column| {
                if !self.is_occupied(column, row) {
                    return false;
                }
                // Closest point of the cell to the center of the disc.
                let x = center
                    .x
                    .clamp(column as f64 * size, (column + 1) as f64 * size);
                let y = center.y.clamp(row as f64 * size, (row + 1) as f64 * size);
                (Point::new(x, y) - center).length() < radius
            })
        })
    }
}

/// Dark, opaque pixels are obstacles.
fn is_obstacle(pixel: &[u8]) -> bool {
    let (gray, alpha) = match pixel {
        [gray] => (u32::from(*gray), 255),
        [gray, alpha] => (u32::from(*gray), *alpha),
        [r, g, b] => ((u32::from(*r) + u32::from(*g) + u32::from(*b)) / 3, 255),
        [r, g, b, alpha, ..] => ((u32::from(*r) + u32::from(*g) + u32::from(*b)) / 3, *alpha),
        [] => (255, 255),
    };
    gray < 128 && alpha >= 128
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};

    use super::*;

    fn parse(yaml: &str) -> Result<World, SimError> {
        World::parse(yaml, Path::new("room.yaml"), Path::new("."))
    }

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    #[test]
    fn parses_a_world_file() {
        let world = parse(
            "size: [8, 6]
start: [1, 2, 0.5]
boxes:
  - { center: [4, 3], size: [1, 0.5], angle: 0.3 }
cylinders:
  - { center: [6, 2], radius: 0.25 }
walls:
  - [[2, 0], [2, 3]]
",
        )
        .unwrap();
        assert_eq!((world.width, world.height), (8.0, 6.0));
        assert_eq!((world.start, world.start_yaw), (Point::new(1.0, 2.0), 0.5));
        assert_eq!(world.boxes.len(), 1);
        assert_eq!(world.cylinders[0].radius, 0.25);
        assert_eq!(world.walls[0].b, Point::new(2.0, 3.0));
    }

    #[test]
    fn start_defaults_to_the_middle() {
        let world = parse("size: [4, 2]").unwrap();
        assert_eq!((world.start, world.start_yaw), (Point::new(2.0, 1.0), 0.0));
    }

    #[test]
    fn errors() {
        assert_eq!(parse("start: [1, 1]").unwrap_err(), SimError::NoSize);
        let err = parse("size: [8, 6]\nboxes: [{ centre: [1, 1], size: [1, 1] }]").unwrap_err();
        assert_eq!(err.code(), "KD0802");
        assert!(err.to_string().contains("centre"), "{err}");
        assert!(err.to_string().contains("room.yaml"), "{err}");
        let err = parse("size: [8, -6]").unwrap_err();
        assert_eq!(err.code(), "KD0807");
        let err = parse("size: [8, 6]\nstart: [1]").unwrap_err();
        assert_eq!(err.code(), "KD0807");
        let err = World::load(Path::new("does/not/exist.yaml")).unwrap_err();
        assert_eq!(err.code(), "KD0801");
        let err = parse("size: [8, 6]\nimage: missing.png").unwrap_err();
        assert_eq!(err.code(), "KD0803");
    }

    #[test]
    fn rays_hit_the_closest_obstacle() {
        let world = parse(
            "size: [10, 4]
cylinders: [{ center: [6, 2], radius: 0.5 }]",
        )
        .unwrap();
        let origin = Point::new(1.0, 2.0);
        // Cylinder in front, border wall behind and to the sides.
        assert!(close(
            world.ray_hit(origin, Point::from_angle(0.0), 10.0).unwrap(),
            4.5
        ));
        assert!(close(
            world.ray_hit(origin, Point::from_angle(PI), 10.0).unwrap(),
            1.0
        ));
        assert!(close(
            world
                .ray_hit(origin, Point::from_angle(FRAC_PI_2), 10.0)
                .unwrap(),
            2.0
        ));
        assert_eq!(world.ray_hit(origin, Point::from_angle(0.0), 3.0), None);
    }

    #[test]
    fn disc_touches_walls_and_obstacles() {
        let world = parse("size: [4, 4]\nboxes: [{ center: [3, 3], size: [1, 1] }]").unwrap();
        assert!(!world.touches_disc(Point::new(1.0, 1.0), 0.2));
        assert!(world.touches_disc(Point::new(0.1, 1.0), 0.2)); // border wall
        assert!(world.touches_disc(Point::new(2.4, 3.0), 0.2)); // box side at x = 2.5
    }

    fn grid() -> Grid {
        // Top row first, as in an image: one obstacle cell at the bottom right.
        Grid::from_rows(
            &[
                vec![false, false, false, false],
                vec![false, false, false, false],
                vec![false, false, false, true],
            ],
            0.5,
        )
    }

    #[test]
    fn worlds_survive_json() {
        let mut world = parse(
            "size: [4, 4]\nstart: [1, 2, 0.5]\nboxes: [{ center: [3, 3], size: [1, 1] }]\n\
             cylinders: [{ center: [1, 3], radius: 0.2 }]\nwalls: [[[2, 0], [2, 1]]]",
        )
        .unwrap();
        world.grid = Some(grid());
        let json = serde_json::to_string(&world).unwrap();
        // Map cells are written as text, top row first: compact and readable.
        assert!(
            json.contains(r##""rows":["....","....","...#"]"##),
            "{json}"
        );
        let back: World = serde_json::from_str(&json).unwrap();
        assert_eq!(back, world);
    }

    #[test]
    fn grid_rows_start_at_the_bottom() {
        let grid = grid();
        assert_eq!((grid.width(), grid.height()), (2.0, 1.5));
        assert!(grid.is_occupied(3, 0));
        assert!(!grid.is_occupied(3, 2));
        assert!(!grid.is_occupied(-1, 0));
        assert!(!grid.is_occupied(4, 0));
    }

    #[test]
    fn rays_stop_at_occupied_cells() {
        let grid = grid();
        // From (0.25, 0.25) to the right: the occupied cell starts at x = 1.5.
        let hit = grid.ray_hit(Point::new(0.25, 0.25), Point::from_angle(0.0), 10.0);
        assert!(close(hit.unwrap(), 1.25));
        // Upward: no obstacle.
        assert_eq!(
            grid.ray_hit(Point::new(0.25, 0.25), Point::from_angle(FRAC_PI_2), 10.0),
            None
        );
        // Diagonal towards the cell: enters it at x = 1.5.
        let dir = Point::new(1.0, 0.1) * (1.0 / Point::new(1.0, 0.1).length());
        let hit = grid.ray_hit(Point::new(0.2, 0.1), dir, 10.0).unwrap();
        assert!(close(0.2 + hit * dir.x, 1.5), "hit at {hit}");
    }

    #[test]
    fn disc_touches_occupied_cells() {
        let grid = grid();
        assert!(grid.touches_disc(Point::new(1.3, 0.25), 0.25));
        assert!(!grid.touches_disc(Point::new(1.2, 0.25), 0.25));
    }

    /// A robot 0.4 m long and 0.2 m wide, its turning point 0.1 m behind
    /// its middle.
    fn long_robot() -> Footprint {
        Footprint::Polygon {
            corners: vec![
                Point::new(-0.1, -0.1),
                Point::new(0.3, -0.1),
                Point::new(0.3, 0.1),
                Point::new(-0.1, 0.1),
            ],
        }
    }

    #[test]
    fn a_polygon_touches_what_its_outline_reaches() {
        let mut world = parse(
            "size: [4, 4]
boxes: [{ center: [3, 3], size: [1, 1] }]",
        )
        .unwrap();
        let robot = long_robot();
        // Its nose reaches the box at x = 2.5; its tail does not.
        assert!(world.touches(&robot, Point::new(2.25, 3.0), 0.0));
        assert!(!world.touches(&robot, Point::new(2.25, 3.0), std::f64::consts::PI));
        // A disc of the same reach would touch both ways.
        let disc = Footprint::Disc {
            radius: robot.radius(),
        };
        assert!(world.touches(&disc, Point::new(2.25, 3.0), std::f64::consts::PI));
        assert!(world.touches(&robot, Point::new(0.05, 1.0), 0.0), "border");
        assert!(!world.touches(&robot, Point::new(1.0, 1.0), 0.0));

        world.grid = Some(grid());
        // The occupied cell is x 1.5 to 2, y 0 to 0.5.
        assert!(world.touches(&robot, Point::new(1.25, 0.3), 0.0));
        assert!(!world.touches(&robot, Point::new(1.1, 0.3), 0.0));
    }

    #[test]
    fn loads_a_png_map() {
        let dir = tempfile::tempdir().unwrap();
        let image = dir.path().join("map.png");
        // 4 × 2 gray image: top row white, bottom row black then white.
        let file = std::fs::File::create(&image).unwrap();
        let mut encoder = png::Encoder::new(std::io::BufWriter::new(file), 4, 2);
        encoder.set_color(png::ColorType::Grayscale);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder.write_header().unwrap();
        writer
            .write_image_data(&[255, 255, 255, 255, 0, 0, 255, 255])
            .unwrap();
        writer.finish().unwrap();

        std::fs::write(
            dir.path().join("world.yaml"),
            "image: map.png\nresolution: 0.5\n",
        )
        .unwrap();
        let world = World::load(&dir.path().join("world.yaml")).unwrap();
        assert_eq!((world.width, world.height), (2.0, 1.0));
        let grid = world.grid.unwrap();
        assert!(grid.is_occupied(0, 0) && grid.is_occupied(1, 0));
        assert!(!grid.is_occupied(2, 0) && !grid.is_occupied(0, 1));
    }
}

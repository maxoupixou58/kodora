//! 2D geometry: points, segments, circles and rotated rectangles, with the
//! two questions the simulator asks: "where does this ray hit?" and "does
//! this disc touch the shape?".

use std::ops::{Add, Mul, Sub};

use serde::{Deserialize, Serialize};

/// A point or a vector in the plane, in meters.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Point {
    pub x: f64,
    pub y: f64,
}

impl Point {
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    /// The unit vector pointing at `angle` radians.
    pub fn from_angle(angle: f64) -> Self {
        Self::new(angle.cos(), angle.sin())
    }

    pub fn dot(self, other: Self) -> f64 {
        self.x * other.x + self.y * other.y
    }

    /// The z component of the 3D cross product: positive when `other` is
    /// to the left of `self`.
    pub fn cross(self, other: Self) -> f64 {
        self.x * other.y - self.y * other.x
    }

    pub fn length(self) -> f64 {
        self.dot(self).sqrt()
    }

    /// This vector turned by `angle` radians, counter-clockwise.
    pub fn rotated(self, angle: f64) -> Self {
        let (sin, cos) = angle.sin_cos();
        Self::new(self.x * cos - self.y * sin, self.x * sin + self.y * cos)
    }
}

// Operator overloading: these `impl`s let us write `a + b`, `a - b` and
// `a * 2.0` with points, like with numbers.
impl Add for Point {
    type Output = Point;
    fn add(self, other: Point) -> Point {
        Point::new(self.x + other.x, self.y + other.y)
    }
}

impl Sub for Point {
    type Output = Point;
    fn sub(self, other: Point) -> Point {
        Point::new(self.x - other.x, self.y - other.y)
    }
}

impl Mul<f64> for Point {
    type Output = Point;
    fn mul(self, factor: f64) -> Point {
        Point::new(self.x * factor, self.y * factor)
    }
}

/// A straight wall between two points.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Segment {
    pub a: Point,
    pub b: Point,
}

impl Segment {
    pub const fn new(a: Point, b: Point) -> Self {
        Self { a, b }
    }

    /// Distance along the ray (`origin`, unit vector `dir`) to this segment,
    /// if the ray hits it.
    pub fn ray_hit(&self, origin: Point, dir: Point) -> Option<f64> {
        // Solve origin + t * dir = a + u * (b - a) for t >= 0 and 0 <= u <= 1.
        let edge = self.b - self.a;
        let denominator = dir.cross(edge);
        if denominator.abs() < 1e-12 {
            return None; // parallel
        }
        let w = self.a - origin;
        let t = w.cross(edge) / denominator;
        let u = w.cross(dir) / denominator;
        (t >= 0.0 && (0.0..=1.0).contains(&u)).then_some(t)
    }

    /// The shortest distance from `p` to this segment.
    pub fn distance_to(&self, p: Point) -> f64 {
        let edge = self.b - self.a;
        let length_squared = edge.dot(edge);
        if length_squared == 0.0 {
            return (p - self.a).length();
        }
        let u = ((p - self.a).dot(edge) / length_squared).clamp(0.0, 1.0);
        (p - (self.a + edge * u)).length()
    }
}

/// A round obstacle (a cylinder seen from above).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Circle {
    pub center: Point,
    pub radius: f64,
}

impl Circle {
    /// Distance along the ray to the circle, if the ray hits it (0 when the
    /// ray starts inside).
    pub fn ray_hit(&self, origin: Point, dir: Point) -> Option<f64> {
        // Solve |origin + t * dir - center|² = radius² (a quadratic in t).
        let f = origin - self.center;
        let b = f.dot(dir);
        let c = f.dot(f) - self.radius * self.radius;
        let discriminant = b * b - c;
        if discriminant < 0.0 {
            return None;
        }
        let root = discriminant.sqrt();
        let (near, far) = (-b - root, -b + root);
        if far < 0.0 {
            None // behind the ray
        } else {
            Some(near.max(0.0))
        }
    }

    /// Whether a disc of `radius` at `center` overlaps this circle.
    pub fn touches_disc(&self, center: Point, radius: f64) -> bool {
        (center - self.center).length() < self.radius + radius
    }
}

/// A rectangular obstacle (a box seen from above), turned by `angle`
/// radians around its center.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Rect {
    pub center: Point,
    pub width: f64,
    pub height: f64,
    pub angle: f64,
}

impl Rect {
    /// The four corners, counter-clockwise.
    pub fn corners(&self) -> [Point; 4] {
        let (w, h) = (self.width / 2.0, self.height / 2.0);
        [
            Point::new(-w, -h),
            Point::new(w, -h),
            Point::new(w, h),
            Point::new(-w, h),
        ]
        .map(|corner| self.center + corner.rotated(self.angle))
    }

    /// The four sides.
    pub fn edges(&self) -> [Segment; 4] {
        let [a, b, c, d] = self.corners();
        [
            Segment::new(a, b),
            Segment::new(b, c),
            Segment::new(c, d),
            Segment::new(d, a),
        ]
    }

    pub fn contains(&self, p: Point) -> bool {
        let local = (p - self.center).rotated(-self.angle);
        local.x.abs() <= self.width / 2.0 && local.y.abs() <= self.height / 2.0
    }

    pub fn ray_hit(&self, origin: Point, dir: Point) -> Option<f64> {
        if self.contains(origin) {
            return Some(0.0);
        }
        self.edges()
            .iter()
            .filter_map(|edge| edge.ray_hit(origin, dir))
            .reduce(f64::min)
    }

    /// Whether a disc of `radius` at `center` overlaps this rectangle.
    pub fn touches_disc(&self, center: Point, radius: f64) -> bool {
        self.contains(center)
            || self
                .edges()
                .iter()
                .any(|edge| edge.distance_to(center) < radius)
    }
}

/// An angle brought back between -π and π.
pub fn wrap_angle(angle: f64) -> f64 {
    let wrapped = (angle + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU);
    wrapped - std::f64::consts::PI
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};

    use super::*;

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    #[test]
    fn ray_hits_a_wall_in_front_and_misses_it_behind() {
        let wall = Segment::new(Point::new(2.0, -1.0), Point::new(2.0, 1.0));
        let origin = Point::new(0.0, 0.0);
        assert!(close(
            wall.ray_hit(origin, Point::from_angle(0.0)).unwrap(),
            2.0
        ));
        assert_eq!(wall.ray_hit(origin, Point::from_angle(PI)), None);
        // 45° up: hits at y = 2, beyond the wall's end.
        assert_eq!(wall.ray_hit(origin, Point::from_angle(PI / 4.0)), None);
    }

    #[test]
    fn ray_hits_the_near_side_of_a_circle() {
        let circle = Circle {
            center: Point::new(3.0, 0.0),
            radius: 0.5,
        };
        let hit = circle.ray_hit(Point::default(), Point::from_angle(0.0));
        assert!(close(hit.unwrap(), 2.5));
        assert_eq!(
            circle.ray_hit(Point::default(), Point::from_angle(FRAC_PI_2)),
            None
        );
    }

    #[test]
    fn rotated_rectangle() {
        let rect = Rect {
            center: Point::new(2.0, 0.0),
            width: 1.0,
            height: 1.0,
            angle: PI / 4.0,
        };
        // A diamond: its left corner is at x = 2 - √2/2.
        let hit = rect
            .ray_hit(Point::default(), Point::from_angle(0.0))
            .unwrap();
        assert!(close(hit, 2.0 - 2f64.sqrt() / 2.0));
        assert!(rect.contains(Point::new(2.0, 0.6)));
        assert!(!rect.contains(Point::new(2.6, 0.6)));
        assert!(rect.touches_disc(Point::new(1.0, 0.0), 0.35));
        assert!(!rect.touches_disc(Point::new(1.0, 0.0), 0.25));
    }

    #[test]
    fn distance_to_segment_ends() {
        let wall = Segment::new(Point::new(0.0, 0.0), Point::new(1.0, 0.0));
        assert!(close(wall.distance_to(Point::new(0.5, 2.0)), 2.0));
        assert!(close(wall.distance_to(Point::new(4.0, 4.0)), 5.0));
    }

    #[test]
    fn angles_wrap_between_minus_pi_and_pi() {
        assert!(close(wrap_angle(3.0 * PI / 2.0), -PI / 2.0));
        assert!(close(wrap_angle(-3.0 * PI / 2.0), PI / 2.0));
        assert!(close(wrap_angle(0.5), 0.5));
    }
}

//! A small 3D renderer for scenes of coloured blocks, drawn with egui's
//! painter: the first step of the robot builder (ROADMAP v0.5), a prototype
//! that the Robot tab uses to show the simulated world and robot.
//!
//! Boxes and cylinders (standing, or lying along an axle) become flat
//! faces, lit by a fixed light (flat shading). The faces that turn their
//! back to the camera are dropped, and the others are drawn from the
//! farthest to the nearest (the painter's algorithm), each as a polygon
//! with a thin darker edge. There
//! is no depth buffer: blocks that cut through each other may be drawn in
//! the wrong order, which blocks standing on a floor rarely do. No game
//! engine and no GPU code: [`paint`] measures what a frame costs.

use std::f32::consts::{FRAC_PI_2, PI, TAU};
use std::ops::{Add, Mul, Neg, Sub};
use std::time::{Duration, Instant};

use eframe::egui::{
    self, Color32, Mesh, Painter, PointerButton, Pos2, Rect, Shape, Stroke, Vec2, pos2,
};

/// Faces around a cylinder, a cone, a ball or a ring.
const SEGMENTS: usize = 24;
/// Faces from the bottom to the top of a ball, and around a ring's tube.
const RINGS: usize = 12;
/// Nothing closer to the camera than this is drawn, in meters.
const NEAR: f32 = 0.01;
/// Vertical field of view of the camera, in radians (about 46°).
const FOV: f32 = 0.8;
/// The camera stays above the floor, and never looks straight down (its
/// axes would be undefined).
const MIN_PITCH: f32 = 0.05;
const MAX_PITCH: f32 = 1.55;
/// Where the light comes from: above, a little from the south-east.
const LIGHT: Vec3 = Vec3::new(0.3, -0.5, 0.8);
/// Width of the edges of the faces, in points.
const EDGE: f32 = 0.8;
/// The edges of the blocks selected: wider, in this colour.
const SELECTED_EDGE: Stroke = Stroke {
    width: 2.0,
    color: Color32::from_rgb(255, 160, 40),
};

/// A point or a direction, in meters: x and y on the floor, as in the
/// simulator, and z up.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Vec3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Vec3 {
    pub const UP: Self = Self::new(0.0, 0.0, 1.0);

    pub const fn new(x: f32, y: f32, z: f32) -> Self {
        Self { x, y, z }
    }

    pub fn dot(self, other: Self) -> f32 {
        self.x * other.x + self.y * other.y + self.z * other.z
    }

    /// The direction square to both, of length |a| |b| sin(angle).
    pub fn cross(self, other: Self) -> Self {
        Self::new(
            self.y * other.z - self.z * other.y,
            self.z * other.x - self.x * other.z,
            self.x * other.y - self.y * other.x,
        )
    }

    pub fn length(self) -> f32 {
        self.dot(self).sqrt()
    }

    /// The same direction, of length 1 (or zero, if it was).
    pub fn normalized(self) -> Self {
        let length = self.length();
        if length > 0.0 {
            self * (1.0 / length)
        } else {
            self
        }
    }

    /// The same, on the floor (z = 0) and of length 1.
    fn flat(self) -> Self {
        Self::new(self.x, self.y, 0.0).normalized()
    }
}

// The usual operators, so that the math reads as on paper: `a + b * 2.0`.
impl Add for Vec3 {
    type Output = Self;
    fn add(self, other: Self) -> Self {
        Self::new(self.x + other.x, self.y + other.y, self.z + other.z)
    }
}

impl Sub for Vec3 {
    type Output = Self;
    fn sub(self, other: Self) -> Self {
        Self::new(self.x - other.x, self.y - other.y, self.z - other.z)
    }
}

impl Mul<f32> for Vec3 {
    type Output = Self;
    fn mul(self, factor: f32) -> Self {
        Self::new(self.x * factor, self.y * factor, self.z * factor)
    }
}

impl Neg for Vec3 {
    type Output = Self;
    fn neg(self) -> Self {
        self * -1.0
    }
}

/// A camera that turns around the point it looks at, as in Blender's 3D
/// view (an orbit camera).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Camera {
    /// The point looked at.
    pub target: Vec3,
    /// Where the camera is, seen from the target: around the vertical, in
    /// radians from +x. -π/2 puts it south of the target, so that x goes
    /// right on the screen, as in the 2D view.
    pub yaw: f32,
    /// How high the camera is above the horizon, in radians.
    pub pitch: f32,
    /// From the target, in meters.
    pub distance: f32,
}

impl Camera {
    /// A camera that shows the whole floor of `width` × `height` meters,
    /// from the south and above it.
    pub fn fit(width: f32, height: f32) -> Self {
        let size = width.max(height).max(0.5);
        Self {
            target: Vec3::new(width / 2.0, height / 2.0, 0.0),
            yaw: -FRAC_PI_2,
            pitch: 0.9,
            distance: size * 0.7 / (FOV / 2.0).tan(),
        }
    }

    /// A camera that shows what is `size` meters wide around `target`, from
    /// the south-east and a little above: a robot that stays where it is
    /// (an arm), up close.
    pub fn around(target: Vec3, size: f32) -> Self {
        Self {
            target,
            yaw: -FRAC_PI_2 + 0.6,
            pitch: 0.55,
            distance: size.max(0.05) * 0.7 / (FOV / 2.0).tan(),
        }
    }

    /// Where the camera is.
    pub fn eye(&self) -> Vec3 {
        let (sin_yaw, cos_yaw) = self.yaw.sin_cos();
        let (sin_pitch, cos_pitch) = self.pitch.sin_cos();
        let toward = Vec3::new(cos_pitch * cos_yaw, cos_pitch * sin_yaw, sin_pitch);
        self.target + toward * self.distance
    }

    /// Where `point` is on `screen`, and how far in front of the camera;
    /// nothing when it is behind.
    #[cfg(test)]
    pub fn project(&self, point: Vec3, screen: Rect) -> Option<(Pos2, f32)> {
        Lens::new(self, screen).project(point)
    }

    /// Turns around the target, after a drag of `delta` points: right
    /// turns the scene as a turntable, down shows it more from above.
    pub fn orbit(&mut self, delta: Vec2) {
        self.yaw -= delta.x * 0.01;
        self.pitch = (self.pitch + delta.y * 0.01).clamp(MIN_PITCH, MAX_PITCH);
    }

    /// Moves along the floor, after a drag of `delta` points on `screen`:
    /// the floor follows the pointer.
    pub fn pan(&mut self, delta: Vec2, screen: Rect) {
        let lens = Lens::new(self, screen);
        let meters = self.distance / lens.focal;
        // Up and down the screen covers more floor when it is seen from
        // the side.
        let along = meters / self.pitch.sin().max(0.2);
        self.target = self.target - lens.right.flat() * (delta.x * meters)
            + lens.forward.flat() * (delta.y * along);
    }

    /// Follows the mouse on `response`, a view of the scene: a drag turns
    /// around the target, a right or middle drag (or Shift and a drag)
    /// moves along the floor, the wheel zooms.
    pub fn steer(&mut self, ui: &egui::Ui, response: &egui::Response) {
        let shift = ui.input(|input| input.modifiers.shift);
        let delta = response.drag_delta();
        if response.dragged_by(PointerButton::Secondary)
            || response.dragged_by(PointerButton::Middle)
            || (shift && response.dragged_by(PointerButton::Primary))
        {
            self.pan(delta, response.rect);
        } else if response.dragged_by(PointerButton::Primary) {
            self.orbit(delta);
        }
        if response.hovered() {
            let (zoom, scroll) =
                ui.input(|input| (input.zoom_delta(), input.smooth_scroll_delta().y));
            self.zoom(zoom * (scroll / 200.0).exp());
        }
    }

    /// Comes closer by `factor` (more than 1), or goes away (less than 1).
    pub fn zoom(&mut self, factor: f32) {
        self.distance = (self.distance / factor).clamp(0.05, 200.0);
    }
}

/// The camera, ready to put points on a screen.
struct Lens {
    eye: Vec3,
    right: Vec3,
    up: Vec3,
    forward: Vec3,
    center: Pos2,
    /// Screen points per meter, one meter in front of the camera.
    focal: f32,
}

impl Lens {
    fn new(camera: &Camera, screen: Rect) -> Self {
        let eye = camera.eye();
        let forward = (camera.target - eye).normalized();
        let right = forward.cross(Vec3::UP).normalized();
        let up = right.cross(forward);
        Self {
            eye,
            right,
            up,
            forward,
            center: screen.center(),
            focal: screen.height() / 2.0 / (FOV / 2.0).tan(),
        }
    }

    /// How far in front of the camera `point` is.
    fn depth(&self, point: Vec3) -> f32 {
        (point - self.eye).dot(self.forward)
    }

    /// `point` on the screen, and its depth; nothing too close or behind.
    fn project(&self, point: Vec3) -> Option<(Pos2, f32)> {
        let depth = self.depth(point);
        (depth >= NEAR).then(|| (self.on_screen(point, depth), depth))
    }

    fn on_screen(&self, point: Vec3, depth: f32) -> Pos2 {
        let seen = point - self.eye;
        pos2(
            self.center.x + seen.dot(self.right) / depth * self.focal,
            self.center.y - seen.dot(self.up) / depth * self.focal,
        )
    }

    /// The polygon `corners` on the screen, cut where it passes behind the
    /// camera, and its mean depth; nothing when it is all behind.
    fn polygon(&self, corners: &[Vec3]) -> Option<(Vec<Pos2>, f32)> {
        let depths: Vec<f32> = corners.iter().map(|&corner| self.depth(corner)).collect();
        let mean = depths.iter().sum::<f32>() / depths.len().max(1) as f32;
        if depths.iter().all(|&depth| depth >= NEAR) {
            let points = corners
                .iter()
                .zip(&depths)
                .map(|(&corner, &depth)| self.on_screen(corner, depth))
                .collect();
            return Some((points, mean));
        }
        // Keeps the part in front of the near plane (one step of the
        // Sutherland–Hodgman algorithm); a convex polygon stays convex.
        let mut points = Vec::with_capacity(corners.len() + 1);
        for index in 0..corners.len() {
            let next = (index + 1) % corners.len();
            let (a, b) = (corners[index], corners[next]);
            let (depth_a, depth_b) = (depths[index], depths[next]);
            if depth_a >= NEAR {
                points.push(self.on_screen(a, depth_a));
            }
            if (depth_a >= NEAR) != (depth_b >= NEAR) {
                let t = (NEAR - depth_a) / (depth_b - depth_a);
                points.push(self.on_screen(a + (b - a) * t, NEAR));
            }
        }
        (points.len() >= 3).then_some((points, mean.max(NEAR)))
    }

    /// The segment from `a` to `b` on the screen, cut where it passes
    /// behind the camera, and the depth of its middle.
    fn segment(&self, a: Vec3, b: Vec3) -> Option<([Pos2; 2], f32)> {
        let (depth_a, depth_b) = (self.depth(a), self.depth(b));
        if depth_a < NEAR && depth_b < NEAR {
            return None;
        }
        let cut = |from: Vec3, depth_from: f32, to: Vec3, depth_to: f32| {
            if depth_from >= NEAR {
                (from, depth_from)
            } else {
                let t = (NEAR - depth_from) / (depth_to - depth_from);
                (from + (to - from) * t, NEAR)
            }
        };
        let (a, depth_a) = cut(a, depth_a, b, depth_b);
        let (b, depth_b) = cut(b, depth_b, a, depth_a);
        let points = [self.on_screen(a, depth_a), self.on_screen(b, depth_b)];
        Some((points, (depth_a + depth_b) / 2.0))
    }

    /// The direction from the camera through `at`, a point of the screen.
    fn ray(&self, at: Pos2) -> Vec3 {
        let x = (at.x - self.center.x) / self.focal;
        let y = (self.center.y - at.y) / self.focal;
        (self.forward + self.right * x + self.up * y).normalized()
    }
}

/// Where a solid is and how it is turned: the middle of its base, and its
/// own axes (of length 1, square to each other, x then y then z turning as
/// on the floor). A solid stands on its base, along its own z.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Place {
    pub origin: Vec3,
    pub x: Vec3,
    pub y: Vec3,
    pub z: Vec3,
}

impl Place {
    /// Standing at `origin`, turned by `yaw` radians around the vertical.
    pub fn standing(origin: Vec3, yaw: f32) -> Self {
        let (sin, cos) = yaw.sin_cos();
        Self {
            origin,
            x: Vec3::new(cos, sin, 0.0),
            y: Vec3::new(-sin, cos, 0.0),
            z: Vec3::UP,
        }
    }

    /// At `origin`, its own z along `axis` (of length 1): a cylinder
    /// lying along an axle.
    pub fn along(origin: Vec3, axis: Vec3) -> Self {
        let (x, y) = across(axis);
        Self {
            origin,
            x,
            y,
            z: axis,
        }
    }

    /// The point `local`, given along the solid's own axes.
    pub fn point(&self, local: Vec3) -> Vec3 {
        self.origin + self.x * local.x + self.y * local.y + self.z * local.z
    }

    /// The direction `local`, given along the solid's own axes.
    fn direction(&self, local: Vec3) -> Vec3 {
        self.x * local.x + self.y * local.y + self.z * local.z
    }

    /// The direction `world`, along the solid's own axes.
    fn direction_in(&self, world: Vec3) -> Vec3 {
        Vec3::new(world.dot(self.x), world.dot(self.y), world.dot(self.z))
    }
}

/// Two directions across `axis` (of length 1), so that they and `axis`
/// make a right-handed frame: a circle around `axis` drawn from the first
/// to the second turns counterclockwise, seen from the end of `axis`.
fn across(axis: Vec3) -> (Vec3, Vec3) {
    let other = if axis.z.abs() < 0.9 {
        Vec3::UP
    } else {
        Vec3::new(1.0, 0.0, 0.0)
    };
    let u = other.cross(axis).normalized();
    (u, axis.cross(u))
}

/// The shape of a solid along its own axes, standing on its base: the
/// middle of its base at the origin, its height along z.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Form {
    /// A box of `size` along x, y and z.
    Box {
        size: Vec3,
    },
    Cylinder {
        radius: f32,
        height: f32,
    },
    /// A ball: its middle is `radius` above its base.
    Sphere {
        radius: f32,
    },
    /// A ring lying flat: `radius` from its middle to the middle of its
    /// tube, whose radius is `tube`.
    Torus {
        radius: f32,
        tube: f32,
    },
    /// A pyramid on a rectangle of `size.x` × `size.y`, `size.z` high.
    Pyramid {
        size: Vec3,
    },
    Cone {
        radius: f32,
        height: f32,
    },
}

impl Form {
    /// Calls `face` with the corners of each face along the solid's own
    /// axes, counterclockwise seen from outside, and whether it is part
    /// of a round surface (its edges are not drawn).
    fn faces(&self, mut face: impl FnMut(&[Vec3], bool)) {
        let around = |k: usize| {
            let angle = k as f32 * TAU / SEGMENTS as f32;
            (angle.cos(), angle.sin())
        };
        match *self {
            Form::Box { size } => {
                // Corner `i`: bit 1 is +x, bit 2 is +y, bit 4 is the top.
                let corners: [Vec3; 8] = std::array::from_fn(|i| {
                    let x = if i & 1 == 0 { -0.5 } else { 0.5 } * size.x;
                    let y = if i & 2 == 0 { -0.5 } else { 0.5 } * size.y;
                    let z = if i & 4 == 0 { 0.0 } else { size.z };
                    Vec3::new(x, y, z)
                });
                // Bottom, top, -y, +y, -x, +x.
                let sides = [
                    [0, 2, 3, 1],
                    [4, 5, 7, 6],
                    [0, 1, 5, 4],
                    [2, 6, 7, 3],
                    [0, 4, 6, 2],
                    [1, 3, 7, 5],
                ];
                for side in sides {
                    face(&side.map(|i| corners[i]), false);
                }
            }
            Form::Cylinder { radius, height } => {
                let ring = |k: usize, z: f32| {
                    let (cos, sin) = around(k);
                    Vec3::new(cos * radius, sin * radius, z)
                };
                for k in 0..SEGMENTS {
                    let side = [
                        ring(k, 0.0),
                        ring(k + 1, 0.0),
                        ring(k + 1, height),
                        ring(k, height),
                    ];
                    face(&side, true);
                }
                let top: [Vec3; SEGMENTS] = std::array::from_fn(|k| ring(k, height));
                face(&top, false);
                let bottom: [Vec3; SEGMENTS] = std::array::from_fn(|k| ring(SEGMENTS - k, 0.0));
                face(&bottom, false);
            }
            Form::Sphere { radius } => {
                // Meridians and parallels, from the bottom up.
                let point = |k: usize, ring: usize| {
                    let (cos, sin) = around(k);
                    let latitude = -FRAC_PI_2 + ring as f32 * PI / RINGS as f32;
                    let flat = radius * latitude.cos();
                    Vec3::new(flat * cos, flat * sin, radius + radius * latitude.sin())
                };
                for ring in 0..RINGS {
                    for k in 0..SEGMENTS {
                        let corners = [
                            point(k, ring),
                            point(k + 1, ring),
                            point(k + 1, ring + 1),
                            point(k, ring + 1),
                        ];
                        // At the poles, two corners are one: a triangle.
                        if ring == 0 {
                            face(&[corners[0], corners[2], corners[3]], true);
                        } else if ring == RINGS - 1 {
                            face(&corners[..3], true);
                        } else {
                            face(&corners, true);
                        }
                    }
                }
            }
            Form::Torus { radius, tube } => {
                // Around the ring (k), and around the tube (j).
                let point = |k: usize, j: usize| {
                    let (cos, sin) = around(k);
                    let angle = j as f32 * TAU / RINGS as f32;
                    let flat = radius + tube * angle.cos();
                    Vec3::new(flat * cos, flat * sin, tube + tube * angle.sin())
                };
                for j in 0..RINGS {
                    for k in 0..SEGMENTS {
                        let corners = [
                            point(k, j),
                            point(k + 1, j),
                            point(k + 1, j + 1),
                            point(k, j + 1),
                        ];
                        face(&corners, true);
                    }
                }
            }
            Form::Pyramid { size } => {
                let (x, y) = (size.x / 2.0, size.y / 2.0);
                let base = [
                    Vec3::new(-x, -y, 0.0),
                    Vec3::new(x, -y, 0.0),
                    Vec3::new(x, y, 0.0),
                    Vec3::new(-x, y, 0.0),
                ];
                let apex = Vec3::new(0.0, 0.0, size.z);
                for k in 0..4 {
                    face(&[base[k], base[(k + 1) % 4], apex], false);
                }
                face(&[base[0], base[3], base[2], base[1]], false);
            }
            Form::Cone { radius, height } => {
                let ring = |k: usize| {
                    let (cos, sin) = around(k);
                    Vec3::new(cos * radius, sin * radius, 0.0)
                };
                let apex = Vec3::new(0.0, 0.0, height);
                for k in 0..SEGMENTS {
                    face(&[ring(k), ring(k + 1), apex], true);
                }
                let bottom: [Vec3; SEGMENTS] = std::array::from_fn(|k| ring(SEGMENTS - k));
                face(&bottom, false);
            }
        }
    }

    /// How far the ray from `from` in the direction `dir` (of length 1),
    /// both along the solid's own axes, goes before it meets the solid.
    fn hit(&self, from: Vec3, dir: Vec3) -> Option<f32> {
        match *self {
            Form::Box { size } => {
                let from = from - Vec3::UP * (size.z / 2.0);
                let half = size * 0.5;
                // The slabs between the faces of each axis: the ray is in
                // the box where it is in all three.
                let (mut enter, mut leave) = (0.0_f32, f32::INFINITY);
                for (from, dir, half) in [
                    (from.x, dir.x, half.x),
                    (from.y, dir.y, half.y),
                    (from.z, dir.z, half.z),
                ] {
                    if dir.abs() < 1e-9 {
                        if from.abs() > half {
                            return None;
                        }
                        continue;
                    }
                    let (t1, t2) = ((-half - from) / dir, (half - from) / dir);
                    enter = enter.max(t1.min(t2));
                    leave = leave.min(t1.max(t2));
                }
                (enter <= leave).then_some(enter)
            }
            Form::Cylinder { radius, height } => {
                let mut nearest: Option<f32> = None;
                let mut keep = |t: f32| {
                    if t >= 0.0 && nearest.is_none_or(|best| t < best) {
                        nearest = Some(t);
                    }
                };
                // The side: where (from + t dir), seen along the axis, is
                // at `radius` from it.
                let a = dir.x * dir.x + dir.y * dir.y;
                let b = 2.0 * (from.x * dir.x + from.y * dir.y);
                let c = from.x * from.x + from.y * from.y - radius * radius;
                let discriminant = b * b - 4.0 * a * c;
                if a > 1e-9 && discriminant >= 0.0 {
                    for t in [
                        (-b - discriminant.sqrt()) / (2.0 * a),
                        (-b + discriminant.sqrt()) / (2.0 * a),
                    ] {
                        if (0.0..=height).contains(&(from.z + t * dir.z)) {
                            keep(t);
                        }
                    }
                }
                // The two ends.
                if dir.z.abs() > 1e-9 {
                    for z in [0.0, height] {
                        let t = (z - from.z) / dir.z;
                        let at = from + dir * t;
                        if at.x * at.x + at.y * at.y <= radius * radius {
                            keep(t);
                        }
                    }
                }
                nearest
            }
            Form::Sphere { radius } => {
                // |from + t dir - middle| = radius, with |dir| = 1.
                let offset = from - Vec3::UP * radius;
                let b = offset.dot(dir);
                let c = offset.dot(offset) - radius * radius;
                let discriminant = b * b - c;
                if discriminant < 0.0 {
                    return None;
                }
                let root = discriminant.sqrt();
                [-b - root, -b + root].into_iter().find(|t| *t >= 0.0)
            }
            // The others by their faces, each cut into triangles.
            Form::Torus { .. } | Form::Pyramid { .. } | Form::Cone { .. } => {
                let mut nearest: Option<f32> = None;
                self.faces(|corners, _| {
                    for k in 1..corners.len() - 1 {
                        let triangle = [corners[0], corners[k], corners[k + 1]];
                        if let Some(t) = triangle_hit(triangle, from, dir)
                            && nearest.is_none_or(|best| t < best)
                        {
                            nearest = Some(t);
                        }
                    }
                });
                nearest
            }
        }
    }
}

impl Form {
    /// How far the ray from `from` in the direction `dir` (along its own
    /// axes) goes before it meets the form, and the direction out of the
    /// face it meets there, of length 1.
    fn hit_normal(&self, from: Vec3, dir: Vec3) -> Option<(f32, Vec3)> {
        match *self {
            Form::Box { .. } | Form::Cylinder { .. } | Form::Sphere { .. } => {
                let t = self.hit(from, dir)?;
                Some((t, self.normal(from + dir * t)))
            }
            // The others by the triangle met.
            Form::Torus { .. } | Form::Pyramid { .. } | Form::Cone { .. } => {
                let mut nearest: Option<(f32, Vec3)> = None;
                self.faces(|corners, _| {
                    for k in 1..corners.len() - 1 {
                        let [a, b, c] = [corners[0], corners[k], corners[k + 1]];
                        if let Some(t) = triangle_hit([a, b, c], from, dir)
                            && nearest.is_none_or(|(best, _)| t < best)
                        {
                            nearest = Some((t, (b - a).cross(c - a).normalized()));
                        }
                    }
                });
                nearest
            }
        }
    }

    /// The direction out of a box, a cylinder or a ball at `point`, a
    /// point of its surface: out of the face it is the closest to.
    fn normal(&self, point: Vec3) -> Vec3 {
        match *self {
            Form::Box { size } => {
                let middle = point - Vec3::UP * (size.z / 2.0);
                let half = size * 0.5;
                let away = [
                    (
                        half.x - middle.x.abs(),
                        Vec3::new(middle.x.signum(), 0.0, 0.0),
                    ),
                    (
                        half.y - middle.y.abs(),
                        Vec3::new(0.0, middle.y.signum(), 0.0),
                    ),
                    (
                        half.z - middle.z.abs(),
                        Vec3::new(0.0, 0.0, middle.z.signum()),
                    ),
                ];
                away.into_iter()
                    .min_by(|a, b| a.0.total_cmp(&b.0))
                    .map_or(Vec3::UP, |(_, normal)| normal)
            }
            Form::Cylinder { radius, height } => {
                let side = radius - point.x.hypot(point.y);
                if point.z.min(height - point.z) < side.abs() {
                    Vec3::new(0.0, 0.0, if point.z < height / 2.0 { -1.0 } else { 1.0 })
                } else {
                    Vec3::new(point.x, point.y, 0.0).normalized()
                }
            }
            Form::Sphere { radius } => (point - Vec3::UP * radius).normalized(),
            _ => Vec3::UP,
        }
    }
}

/// How far the ray from `from` in the direction `dir` goes before it
/// meets `triangle`, if it does (the Möller–Trumbore test).
fn triangle_hit([a, b, c]: [Vec3; 3], from: Vec3, dir: Vec3) -> Option<f32> {
    let (ab, ac) = (b - a, c - a);
    let p = dir.cross(ac);
    let det = ab.dot(p);
    if det.abs() < 1e-12 {
        return None; // the ray runs along the triangle
    }
    let to = from - a;
    let u = to.dot(p) / det;
    let q = to.cross(ab);
    let v = dir.dot(q) / det;
    if u < 0.0 || v < 0.0 || u + v > 1.0 {
        return None;
    }
    let t = ac.dot(q) / det;
    (t >= 0.0).then_some(t)
}

/// A solid: its form, and where it is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Solid {
    pub form: Form,
    pub place: Place,
}

impl Solid {
    /// A box standing on the center of its base `base`, of `size` along
    /// its own axes, turned by `yaw` radians around the vertical.
    pub fn cuboid(base: Vec3, size: Vec3, yaw: f32) -> Self {
        Self {
            form: Form::Box { size },
            place: Place::standing(base, yaw),
        }
    }

    /// A cylinder from the center of its base `base`, along `axis` (of
    /// length 1: [`Vec3::UP`] stands up, a wheel lies along y).
    pub fn cylinder(base: Vec3, radius: f32, height: f32, axis: Vec3) -> Self {
        Self {
            form: Form::Cylinder { radius, height },
            place: Place::along(base, axis),
        }
    }

    /// Calls `face` with the corners of each face, counterclockwise seen
    /// from outside, and whether it is part of a round surface (its edges
    /// are not drawn).
    fn faces(&self, mut face: impl FnMut(&[Vec3], bool)) {
        // The most corners a face has: the end of a cylinder or a cone.
        let mut placed = [Vec3::default(); SEGMENTS];
        self.form.faces(|corners, round| {
            for (to, corner) in placed.iter_mut().zip(corners) {
                *to = self.place.point(*corner);
            }
            face(&placed[..corners.len()], round);
        });
    }

    /// How far the ray from `origin` in the direction `dir` (of length 1)
    /// goes before it meets the solid, if it does.
    fn hit(&self, origin: Vec3, dir: Vec3) -> Option<f32> {
        // Along the solid's own axes, distances stay the same.
        let from = self.place.direction_in(origin - self.place.origin);
        self.form.hit(from, self.place.direction_in(dir))
    }

    /// The same, with the direction out of the face met.
    fn hit_normal(&self, origin: Vec3, dir: Vec3) -> Option<(f32, Vec3)> {
        let from = self.place.direction_in(origin - self.place.origin);
        let (t, normal) = self.form.hit_normal(from, self.place.direction_in(dir))?;
        Some((t, self.place.direction(normal)))
    }
}

/// A block of a scene: a solid of one colour, and what it is.
#[derive(Debug, Clone, PartialEq)]
pub struct Block {
    pub solid: Solid,
    pub color: Color32,
    /// Shown when the pointer is on it.
    pub name: String,
}

/// A floor, from (0, 0) to (`width`, `height`), with a line every `step`
/// meters.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Floor {
    pub width: f32,
    pub height: f32,
    pub color: Color32,
    pub step: f32,
}

/// What a scene shows: a floor, blocks standing on it, lines and dots.
#[derive(Debug, Clone, Default)]
pub struct Scene {
    pub floor: Option<Floor>,
    /// Lines on the floor (where the robot went): drawn under the blocks.
    pub floor_lines: Vec<(Vec3, Vec3, Stroke)>,
    pub blocks: Vec<Block>,
    /// Lines above the floor (the rays of a lidar). Each is drawn before
    /// every face nearer than its farther end: a block that stands over the
    /// near end of a line, such as the robot over the rays of its lidar,
    /// covers it.
    pub lines: Vec<(Vec3, Vec3, Stroke)>,
    /// Dots: where, their radius in points, their colour.
    pub dots: Vec<(Vec3, f32, Color32)>,
    /// The blocks selected (by their index in `blocks`): drawn lighter,
    /// with orange edges.
    pub selected: Vec<usize>,
}

/// What drawing a scene cost, measured by [`paint`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cost {
    /// The faces drawn, once those turned away from the camera are dropped.
    pub faces: usize,
    /// The time spent in [`paint`] (egui then turns the shapes into
    /// triangles for the graphics card, which is not counted).
    pub time: Duration,
}

/// Draws `scene` as `camera` sees it, in the clip rectangle of `painter`.
/// The block `lit` (the one under the pointer) is drawn lighter.
pub fn paint(painter: &Painter, camera: &Camera, scene: &Scene, lit: Option<usize>) -> Cost {
    let started = Instant::now();
    let lens = Lens::new(camera, painter.clip_rect());
    let (shapes, faces) = shapes(&lens, scene, lit);
    painter.extend(shapes);
    Cost {
        faces,
        time: started.elapsed(),
    }
}

/// The shapes that draw `scene`, in their order, and the number of faces.
fn shapes(lens: &Lens, scene: &Scene, lit: Option<usize>) -> (Vec<Shape>, usize) {
    let mut under = Vec::new();
    // The floor first: the camera stays above it, so it is behind all.
    if let Some(Floor {
        width,
        height,
        color,
        step,
    }) = scene.floor
    {
        let corners = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(width, 0.0, 0.0),
            Vec3::new(width, height, 0.0),
            Vec3::new(0.0, height, 0.0),
        ];
        if let Some((points, _)) = lens.polygon(&corners) {
            under.push(Shape::convex_polygon(points, color, Stroke::NONE));
        }
        let grid = Stroke::new(1.0, scale(color, 1.3));
        let mut line = |a: Vec3, b: Vec3| {
            if let Some((points, _)) = lens.segment(a, b) {
                under.push(Shape::line_segment(points, grid));
            }
        };
        let step = step.max(0.001);
        for k in 1..(width / step).ceil() as i32 {
            let x = k as f32 * step;
            line(Vec3::new(x, 0.0, 0.0), Vec3::new(x, height, 0.0));
        }
        for k in 1..(height / step).ceil() as i32 {
            let y = k as f32 * step;
            line(Vec3::new(0.0, y, 0.0), Vec3::new(width, y, 0.0));
        }
    }
    for &(a, b, stroke) in &scene.floor_lines {
        if let Some((points, _)) = lens.segment(a, b) {
            under.push(Shape::line_segment(points, stroke));
        }
    }

    // Then the rest, from the farthest to the nearest.
    let light = LIGHT.normalized();
    let mut sorted: Vec<(f32, Shape)> = Vec::new();
    let mut faces = 0;
    for (index, block) in scene.blocks.iter().enumerate() {
        block.solid.faces(|corners, round| {
            let normal = (corners[1] - corners[0])
                .cross(corners[2] - corners[0])
                .normalized();
            if normal.dot(lens.eye - corners[0]) <= 0.0 {
                return; // turned away from the camera
            }
            let Some((points, depth)) = lens.polygon(corners) else {
                return;
            };
            let selected = scene.selected.contains(&index);
            let fill = shade(
                block.color,
                normal.dot(light),
                lit == Some(index) || selected,
            );
            // The edges of a round surface take its colour: they only hide
            // the seams between its faces.
            let edge = match (round, selected) {
                (true, _) => Stroke::new(EDGE, fill),
                (false, true) => SELECTED_EDGE,
                (false, false) => Stroke::new(EDGE, scale(fill, 0.6)),
            };
            let shape = if has_sharp_corner(&points) {
                plain_polygon(&points, fill)
            } else {
                Shape::convex_polygon(points, fill, edge)
            };
            sorted.push((depth, shape));
            faces += 1;
        });
    }
    for &(a, b, stroke) in &scene.lines {
        if let Some((points, _)) = lens.segment(a, b) {
            let farther = lens.depth(a).max(lens.depth(b));
            sorted.push((farther, Shape::line_segment(points, stroke)));
        }
    }
    for &(at, radius, color) in &scene.dots {
        if let Some((point, depth)) = lens.project(at) {
            sorted.push((depth, Shape::circle_filled(point, radius, color)));
        }
    }
    sorted.sort_by(|a, b| b.0.total_cmp(&a.0));
    under.extend(sorted.into_iter().map(|(_, shape)| shape));
    (under, faces)
}

/// Whether a corner of the polygon `points` is sharper than 40°.
///
/// egui smooths the edges of a filled polygon by widening each corner
/// along its miter, which grows without limit as the corner gets sharp
/// (egui issue 1226): a face seen almost edge-on, a sliver, would be drawn
/// as a long spike. Under 40°, a corner grows by less than 3 pixels.
fn has_sharp_corner(points: &[Pos2]) -> bool {
    // cos(40°): a corner sharper than that has a larger cosine.
    const SHARP: f32 = 0.766;
    let count = points.len();
    (0..count).any(|i| {
        let corner = points[i];
        let before = points[(i + count - 1) % count] - corner;
        let after = points[(i + 1) % count] - corner;
        let lengths = before.length() * after.length();
        lengths > 0.0 && before.dot(after) / lengths > SHARP
    })
}

/// The convex polygon `points`, filled with `color`, without edges and not
/// smoothed: for the slivers of [`has_sharp_corner`], a few pixels wide at
/// most.
fn plain_polygon(points: &[Pos2], color: Color32) -> Shape {
    let mut mesh = Mesh::default();
    for &point in points {
        mesh.colored_vertex(point, color);
    }
    for k in 1..points.len().saturating_sub(1) as u32 {
        mesh.add_triangle(0, k, k + 1);
    }
    Shape::mesh(mesh)
}

/// The colour of a face, by how much it faces the light: `facing` is 1
/// when it faces it, 0 or less when it turns away. A lit block is lighter.
fn shade(color: Color32, facing: f32, lit: bool) -> Color32 {
    let light = 0.45 + 0.55 * facing.max(0.0);
    let channel = |value: u8| {
        let value = f32::from(value) * light;
        let value = if lit {
            value + (255.0 - value) * 0.35
        } else {
            value
        };
        value.round().clamp(0.0, 255.0) as u8
    };
    Color32::from_rgb(channel(color.r()), channel(color.g()), channel(color.b()))
}

/// `color`, darker (`factor` below 1) or lighter.
fn scale(color: Color32, factor: f32) -> Color32 {
    let channel = |value: u8| (f32::from(value) * factor).round().clamp(0.0, 255.0) as u8;
    Color32::from_rgb(channel(color.r()), channel(color.g()), channel(color.b()))
}

/// The face of a block under the pointer: which block, where, and the
/// direction out of the face.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hit {
    /// The block, by its index in the scene's blocks.
    pub index: usize,
    pub point: Vec3,
    /// Out of the face, of length 1.
    pub normal: Vec3,
}

/// The face under `at`, a point of `screen`: on the nearest block.
pub fn pick_hit(camera: &Camera, scene: &Scene, screen: Rect, at: Pos2) -> Option<Hit> {
    let lens = Lens::new(camera, screen);
    let dir = lens.ray(at);
    scene
        .blocks
        .iter()
        .enumerate()
        .filter_map(|(index, block)| {
            let (t, normal) = block.solid.hit_normal(lens.eye, dir)?;
            Some((
                t,
                Hit {
                    index,
                    point: lens.eye + dir * t,
                    normal,
                },
            ))
        })
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, hit)| hit)
}

/// The ray from the camera through `at`, a point of `screen`: where it
/// starts, and its direction (of length 1).
pub fn ray(camera: &Camera, screen: Rect, at: Pos2) -> (Vec3, Vec3) {
    let lens = Lens::new(camera, screen);
    (lens.eye, lens.ray(at))
}

/// The block under `at`, a point of `screen`: the nearest one.
pub fn pick(camera: &Camera, scene: &Scene, screen: Rect, at: Pos2) -> Option<usize> {
    let lens = Lens::new(camera, screen);
    let dir = lens.ray(at);
    scene
        .blocks
        .iter()
        .enumerate()
        .filter_map(|(index, block)| Some((index, block.solid.hit(lens.eye, dir)?)))
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(index, _)| index)
}

#[cfg(test)]
mod tests {
    use super::*;
    use eframe::egui::epaint::{TessellationOptions, Tessellator};
    use eframe::egui::vec2;

    fn screen() -> Rect {
        Rect::from_min_size(Pos2::ZERO, vec2(800.0, 600.0))
    }

    fn cube(x: f32, y: f32, side: f32) -> Block {
        Block {
            solid: Solid::cuboid(Vec3::new(x, y, 0.0), Vec3::new(side, side, side), 0.0),
            color: Color32::GRAY,
            name: format!("cube at {x}, {y}"),
        }
    }

    #[test]
    fn the_target_is_in_the_middle_of_the_screen() {
        let camera = Camera::fit(8.0, 6.0);
        let (at, depth) = camera.project(camera.target, screen()).unwrap();
        assert!((at - screen().center()).length() < 1e-3, "{at:?}");
        assert!((depth - camera.distance).abs() < 1e-3);
        // x goes right and y goes up the screen, as in the 2D view.
        let right = camera
            .project(Vec3::new(5.0, 3.0, 0.0), screen())
            .unwrap()
            .0;
        let ahead = camera
            .project(Vec3::new(4.0, 4.0, 0.0), screen())
            .unwrap()
            .0;
        assert!(right.x > at.x && (right.y - at.y).abs() < 1e-3);
        assert!(ahead.y < at.y);
        // Behind the camera: nowhere.
        let behind = camera.eye() + (camera.eye() - camera.target);
        assert_eq!(camera.project(behind, screen()), None);
    }

    #[test]
    fn the_whole_floor_fits_on_the_screen() {
        let camera = Camera::fit(8.0, 6.0);
        for corner in [(0.0, 0.0), (8.0, 0.0), (8.0, 6.0), (0.0, 6.0)] {
            let at = camera
                .project(Vec3::new(corner.0, corner.1, 0.0), screen())
                .unwrap()
                .0;
            assert!(screen().contains(at), "{corner:?} at {at:?}");
        }
    }

    #[test]
    fn faces_seen_edge_on_make_no_spikes() {
        // Thin cylinders standing, lying and leaning, seen from all around:
        // many of their faces are seen almost edge-on.
        let cylinder = |x: f32, radius: f32, axis: Vec3| Block {
            solid: Solid::cylinder(Vec3::new(x, 2.0, 0.1), radius, 0.3, axis.normalized()),
            color: Color32::DARK_GRAY,
            name: "cylinder".to_owned(),
        };
        let scene = Scene {
            blocks: vec![
                cylinder(1.0, 0.002, Vec3::UP),
                cylinder(1.5, 0.03, Vec3::UP),
                cylinder(2.0, 0.03, Vec3::new(0.0, 1.0, 0.0)),
                cylinder(2.5, 0.01, Vec3::new(1.0, 1.0, 0.5)),
            ]
            .into_iter()
            // And every other form, small and turned.
            .chain(every_form().into_iter().map(|(solid, _)| Block {
                solid,
                color: Color32::DARK_GRAY,
                name: "form".to_owned(),
            }))
            .collect(),
            ..Scene::default()
        };
        let mut camera = Camera::fit(4.0, 4.0);
        let mut tessellator = Tessellator::new(1.0, TessellationOptions::default(), [1, 1], vec![]);
        for _ in 0..90 {
            camera.orbit(vec2(7.0, 1.0));
            let lens = Lens::new(&camera, screen());
            // Where the cylinders are on the screen, with a margin for the
            // edges and the smoothing of the faces.
            let mut around = Rect::NOTHING;
            for block in &scene.blocks {
                block.solid.faces(|corners, _| {
                    for &corner in corners {
                        around.extend_with(lens.project(corner).unwrap().0);
                    }
                });
            }
            let around = around.expand(4.0);
            let (shapes, _) = shapes(&lens, &scene, None);
            for shape in shapes {
                let mut mesh = Mesh::default();
                tessellator.tessellate_shape(shape, &mut mesh);
                for vertex in &mesh.vertices {
                    assert!(
                        around.contains(vertex.pos),
                        "{:?} out of {around:?}, camera {camera:?}",
                        vertex.pos
                    );
                }
            }
        }
    }

    /// Every form, turned in 3D, and a point inside it.
    fn every_form() -> Vec<(Solid, Vec3)> {
        let tilted = |origin: Vec3| Place::along(origin, Vec3::new(0.3, -0.5, 0.8).normalized());
        let forms = [
            Form::Box {
                size: Vec3::new(0.4, 0.2, 0.1),
            },
            Form::Cylinder {
                radius: 0.1,
                height: 0.3,
            },
            Form::Sphere { radius: 0.2 },
            Form::Torus {
                radius: 0.2,
                tube: 0.05,
            },
            Form::Pyramid {
                size: Vec3::new(0.3, 0.2, 0.25),
            },
            Form::Cone {
                radius: 0.1,
                height: 0.3,
            },
        ];
        forms
            .into_iter()
            .map(|form| {
                let place = tilted(Vec3::new(1.0, 2.0, 0.5));
                // Inside, along its own axes: a little above the middle of
                // its base; for the ring, in its tube.
                let inside = match form {
                    Form::Torus { radius, tube } => Vec3::new(radius, 0.0, tube),
                    _ => Vec3::new(0.0, 0.0, 0.02),
                };
                (Solid { form, place }, place.point(inside))
            })
            .collect()
    }

    #[test]
    fn every_face_is_turned_outward() {
        for (solid, inside) in every_form() {
            let mut faces = 0;
            solid.faces(|corners, _| {
                faces += 1;
                let normal = (corners[1] - corners[0]).cross(corners[2] - corners[0]);
                assert!(normal.length() > 1e-9, "{solid:?}: a flat face");
                // For a ring, outward is away from the middle of its tube.
                let from = match solid.form {
                    Form::Torus { radius, tube } => {
                        let local = solid.place.direction_in(corners[0] - solid.place.origin);
                        let around = Vec3::new(local.x, local.y, 0.0).normalized() * radius;
                        solid.place.point(Vec3::new(around.x, around.y, tube))
                    }
                    _ => inside,
                };
                assert!(
                    normal.dot(corners[0] - from) > 0.0,
                    "{solid:?}: a face turned inward"
                );
            });
            assert!(faces >= 5, "{solid:?}");
        }
    }

    #[test]
    fn the_pointer_finds_every_form() {
        for (solid, inside) in every_form() {
            // From far away, toward a point inside: it is met before it.
            let origin = inside + Vec3::new(3.0, 1.0, 2.0);
            let toward = (inside - origin).normalized();
            let hit = solid.hit(origin, toward).expect("met");
            assert!(hit > 0.0 && hit < (inside - origin).length(), "{solid:?}");
            // The other way: nothing.
            assert_eq!(solid.hit(origin, -toward), None, "{solid:?}");
        }
        // Through the hole of a ring, nothing.
        let ring = Solid {
            form: Form::Torus {
                radius: 0.2,
                tube: 0.05,
            },
            place: Place::standing(Vec3::default(), 0.0),
        };
        assert_eq!(ring.hit(Vec3::new(0.0, 0.0, 2.0), -Vec3::UP), None);
        let hit = ring.hit(Vec3::new(0.2, 0.0, 2.0), -Vec3::UP).unwrap();
        assert!((hit - 1.9).abs() < 0.01, "{hit}");
        // A ball, from above: its top, at twice its radius.
        let ball = Solid {
            form: Form::Sphere { radius: 0.2 },
            place: Place::standing(Vec3::default(), 0.0),
        };
        let hit = ball.hit(Vec3::new(0.0, 0.0, 2.0), -Vec3::UP).unwrap();
        assert!((hit - 1.6).abs() < 1e-5, "{hit}");
    }

    #[test]
    fn a_box_shows_the_faces_turned_to_the_camera() {
        let mut camera = Camera::fit(4.0, 4.0);
        let scene = Scene {
            blocks: vec![cube(2.0, 2.0, 0.5)],
            ..Scene::default()
        };
        // From the south and above: its top and its south side.
        let (_, faces) = shapes(&Lens::new(&camera, screen()), &scene, None);
        assert_eq!(faces, 2);
        // Turned a little: one more side.
        camera.orbit(vec2(30.0, 0.0));
        let (_, faces) = shapes(&Lens::new(&camera, screen()), &scene, None);
        assert_eq!(faces, 3);
    }

    #[test]
    fn faces_are_drawn_from_the_farthest_to_the_nearest() {
        let camera = Camera::fit(4.0, 4.0);
        let far = Block {
            color: Color32::RED,
            ..cube(2.0, 3.0, 0.5)
        };
        let scene = Scene {
            blocks: vec![cube(2.0, 1.0, 0.5), far],
            ..Scene::default()
        };
        let (shapes, _) = shapes(&Lens::new(&camera, screen()), &scene, None);
        let red: Vec<bool> = shapes
            .iter()
            .filter_map(|shape| match shape {
                Shape::Path(path) => Some(path.fill.r() > path.fill.g()),
                _ => None,
            })
            .collect();
        assert_eq!(red, [true, true, false, false]);
    }

    #[test]
    fn the_blocks_selected_have_orange_edges() {
        let camera = Camera::fit(4.0, 4.0);
        let mut scene = Scene {
            blocks: vec![cube(2.0, 1.0, 0.5), cube(2.0, 3.0, 0.5)],
            ..Scene::default()
        };
        let orange = |scene: &Scene| {
            let (shapes, _) = shapes(&Lens::new(&camera, screen()), scene, None);
            shapes
                .iter()
                .filter(|shape| match shape {
                    Shape::Path(path) => {
                        path.stroke.color == egui::epaint::ColorMode::Solid(SELECTED_EDGE.color)
                    }
                    _ => false,
                })
                .count()
        };
        assert_eq!(orange(&scene), 0);
        scene.selected.push(1);
        // The faces of one cube seen from the camera: its top and a side.
        assert_eq!(orange(&scene), 2);
    }

    #[test]
    fn the_face_under_the_pointer_says_which_way_it_faces() {
        let camera = Camera::fit(4.0, 4.0);
        let lens = Lens::new(&camera, screen());
        let toward = |point: Vec3| lens.project(point).unwrap().0;
        let plate = Block {
            solid: Solid::cuboid(Vec3::new(2.0, 2.0, 0.0), Vec3::new(1.0, 1.0, 0.2), 0.3),
            color: Color32::GRAY,
            name: "plate".to_owned(),
        };
        let rod = Block {
            solid: Solid::cylinder(Vec3::new(2.0, 1.0, 0.0), 0.1, 0.6, Vec3::UP),
            color: Color32::GRAY,
            name: "rod".to_owned(),
        };
        let scene = Scene {
            blocks: vec![plate, rod],
            ..Scene::default()
        };
        let close = |a: Vec3, b: Vec3| (a - b).length() < 1e-3;
        // The plate's top: up, at the height of its top.
        let top = pick_hit(&camera, &scene, screen(), toward(Vec3::new(2.1, 2.2, 0.2))).unwrap();
        assert_eq!(top.index, 0);
        assert!(close(top.normal, Vec3::UP), "{top:?}");
        assert!((top.point.z - 0.2).abs() < 1e-3, "{top:?}");
        // The rod's side, seen from the south: toward the camera, level.
        let side = pick_hit(&camera, &scene, screen(), toward(Vec3::new(2.0, 0.9, 0.3))).unwrap();
        assert_eq!(side.index, 1);
        assert!(
            side.normal.z.abs() < 1e-3 && side.normal.y < -0.9,
            "{side:?}"
        );
        // Its top.
        let end = pick_hit(&camera, &scene, screen(), toward(Vec3::new(2.0, 1.0, 0.6))).unwrap();
        assert!(close(end.normal, Vec3::UP), "{end:?}");
        // A pyramid's face, by its triangles: out of it, toward the camera.
        let pyramid = Scene {
            blocks: vec![Block {
                solid: Solid {
                    form: Form::Pyramid {
                        size: Vec3::new(1.0, 1.0, 1.0),
                    },
                    place: Place::standing(Vec3::new(2.0, 2.0, 0.0), 0.0),
                },
                color: Color32::GRAY,
                name: "pyramid".to_owned(),
            }],
            ..Scene::default()
        };
        let face = pick_hit(
            &camera,
            &pyramid,
            screen(),
            toward(Vec3::new(2.0, 1.75, 0.5)),
        )
        .unwrap();
        assert!(face.normal.y < -0.5 && face.normal.z > 0.3, "{face:?}");
        assert!(face.normal.dot(camera.eye() - face.point) > 0.0);
    }

    #[test]
    fn the_nearest_block_under_the_pointer_is_picked() {
        let camera = Camera::fit(4.0, 4.0);
        let scene = Scene {
            blocks: vec![
                cube(2.0, 2.5, 0.4),
                cube(2.0, 1.5, 0.4),
                Block {
                    solid: Solid::cylinder(Vec3::new(0.5, 3.5, 0.0), 0.2, 0.3, Vec3::UP),
                    color: Color32::GRAY,
                    name: "cylinder".into(),
                },
            ],
            ..Scene::default()
        };
        let at = |x: f32, y: f32, z: f32| camera.project(Vec3::new(x, y, z), screen()).unwrap().0;
        // Both cubes are on the line of sight of the far one's top: the
        // near one hides it, or not.
        assert_eq!(pick(&camera, &scene, screen(), at(2.0, 2.5, 0.4)), Some(0));
        assert_eq!(pick(&camera, &scene, screen(), at(2.0, 1.5, 0.2)), Some(1));
        assert_eq!(pick(&camera, &scene, screen(), at(0.5, 3.5, 0.3)), Some(2));
        assert_eq!(pick(&camera, &scene, screen(), at(3.5, 0.5, 0.0)), None);
    }

    #[test]
    fn a_wheel_lies_along_its_axle() {
        // A wheel of radius 0.1 and width 0.05, its axle along y.
        let wheel = Solid::cylinder(
            Vec3::new(0.0, -0.025, 0.1),
            0.1,
            0.05,
            Vec3::new(0.0, 1.0, 0.0),
        );
        // From the front, at the height of the axle: its tread.
        let hit = wheel.hit(Vec3::new(1.0, 0.0, 0.1), Vec3::new(-1.0, 0.0, 0.0));
        assert!((hit.unwrap() - 0.9).abs() < 1e-5, "{hit:?}");
        // From the side: its face, 0.025 from the middle.
        let hit = wheel.hit(Vec3::new(0.0, 1.0, 0.1), Vec3::new(0.0, -1.0, 0.0));
        assert!((hit.unwrap() - 0.975).abs() < 1e-5, "{hit:?}");
        // Above it: nothing.
        assert_eq!(
            wheel.hit(Vec3::new(1.0, 0.0, 0.25), Vec3::new(-1.0, 0.0, 0.0)),
            None
        );
        // Its faces all point outward: from any side, half of them at most
        // face a viewer far away.
        let mut normals = Vec::new();
        wheel.faces(|corners, _| {
            let normal = (corners[1] - corners[0]).cross(corners[2] - corners[0]);
            let center = corners
                .iter()
                .fold(Vec3::new(0.0, 0.0, 0.0), |sum, c| sum + *c)
                * (1.0 / corners.len() as f32);
            normals.push((normal, center));
        });
        let middle = Vec3::new(0.0, 0.0, 0.1);
        assert!(
            normals
                .iter()
                .all(|(normal, center)| normal.dot(*center - middle) > 0.0)
        );
    }

    #[test]
    fn the_camera_stays_above_the_floor() {
        let mut camera = Camera::fit(4.0, 4.0);
        camera.orbit(vec2(0.0, -1000.0));
        assert_eq!(camera.pitch, MIN_PITCH);
        assert!(camera.eye().z > 0.0);
        camera.orbit(vec2(0.0, 1000.0));
        assert_eq!(camera.pitch, MAX_PITCH);
        camera.zoom(1e6);
        assert_eq!(camera.distance, 0.05);
    }

    #[test]
    fn the_floor_follows_the_pointer() {
        let mut camera = Camera::fit(4.0, 4.0);
        let point = Vec3::new(2.5, 2.5, 0.0);
        let before = camera.project(point, screen()).unwrap().0;
        camera.pan(vec2(40.0, 0.0), screen());
        let after = camera.project(point, screen()).unwrap().0;
        assert!(
            (after.x - before.x - 40.0).abs() < 2.0,
            "{before:?} → {after:?}"
        );
        camera.pan(vec2(0.0, 30.0), screen());
        let below = camera.project(point, screen()).unwrap().0;
        assert!(below.y > after.y + 15.0, "{after:?} → {below:?}");
    }

    #[test]
    fn what_passes_behind_the_camera_is_cut() {
        let mut camera = Camera::fit(4.0, 4.0);
        // Close to the floor, in the middle of it: half of it is behind.
        camera.distance = 0.5;
        camera.pitch = 0.3;
        let lens = Lens::new(&camera, screen());
        let floor = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(4.0, 0.0, 0.0),
            Vec3::new(4.0, 4.0, 0.0),
            Vec3::new(0.0, 4.0, 0.0),
        ];
        let (points, _) = lens.polygon(&floor).unwrap();
        assert!(points.len() >= 3);
        assert!(points.iter().all(|p| p.x.is_finite() && p.y.is_finite()));
        let behind = camera.eye() + (camera.eye() - camera.target) * 3.0;
        let (line, _) = lens.segment(behind, camera.target).unwrap();
        assert!((line[1] - screen().center()).length() < 1e-3);
        assert!(lens.segment(behind, behind + Vec3::UP).is_none());
    }
}

//! From world coordinates (meters, y up) to screen coordinates (points,
//! y down), with zoom and pan.

use eframe::egui::{Pos2, Rect, Vec2, pos2};
use kodora_sim::geometry::Point;

/// Empty space kept around the world when it is fitted in the window.
const MARGIN: f32 = 0.05;

/// How the world is placed on the screen.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct View {
    /// Screen points per meter.
    pub scale: f32,
    /// Screen position of the world origin (0, 0).
    pub origin: Pos2,
}

impl View {
    /// The view that shows the whole `width` × `height` world in `screen`,
    /// centered.
    pub fn fit(width: f64, height: f64, screen: Rect) -> Self {
        let (width, height) = (width as f32, height as f32);
        let usable = screen.size() * (1.0 - 2.0 * MARGIN);
        let scale = (usable.x / width).min(usable.y / height).max(1e-3);
        let center = screen.center();
        Self {
            scale,
            origin: pos2(
                center.x - width * scale / 2.0,
                center.y + height * scale / 2.0,
            ),
        }
    }

    /// The view that shows `size` meters around `center` in `screen`,
    /// centered on it: a robot that stays where it is, up close.
    pub fn around(center: Point, size: f64, screen: Rect) -> Self {
        let usable = screen.size() * (1.0 - 2.0 * MARGIN);
        let scale = (usable.x.min(usable.y) / size.max(0.01) as f32).max(1e-3);
        let middle = screen.center();
        Self {
            scale,
            origin: pos2(
                middle.x - center.x as f32 * scale,
                middle.y + center.y as f32 * scale,
            ),
        }
    }

    pub fn to_screen(self, p: Point) -> Pos2 {
        pos2(
            self.origin.x + p.x as f32 * self.scale,
            self.origin.y - p.y as f32 * self.scale,
        )
    }

    pub fn to_world(self, pos: Pos2) -> Point {
        Point::new(
            f64::from((pos.x - self.origin.x) / self.scale),
            f64::from((self.origin.y - pos.y) / self.scale),
        )
    }

    /// A length in meters, in screen points.
    pub fn length(&self, meters: f64) -> f32 {
        meters as f32 * self.scale
    }

    /// Zooms by `factor`, keeping the world point under `around` in place.
    pub fn zoom(&mut self, factor: f32, around: Pos2) {
        let fixed = self.to_world(around);
        self.scale = (self.scale * factor).clamp(1.0, 5000.0);
        let moved = self.to_screen(fixed);
        self.origin += around - moved;
    }

    pub fn pan(&mut self, delta: Vec2) {
        self.origin += delta;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f32, b: f32) -> bool {
        (a - b).abs() < 1e-3
    }

    #[test]
    fn fit_centers_the_world_with_y_up() {
        let screen = Rect::from_min_size(pos2(0.0, 0.0), Vec2::new(1000.0, 500.0));
        let view = View::fit(8.0, 4.0, screen);
        // The height limits the scale: 4 m on 450 points.
        assert!(close(view.scale, 112.5));
        let bottom_left = view.to_screen(Point::new(0.0, 0.0));
        let top_right = view.to_screen(Point::new(8.0, 4.0));
        assert!(close(bottom_left.y, 475.0) && close(top_right.y, 25.0));
        assert!(close((bottom_left.x + top_right.x) / 2.0, 500.0));
    }

    #[test]
    fn around_centers_a_point() {
        let screen = Rect::from_min_size(pos2(0.0, 0.0), Vec2::new(1000.0, 500.0));
        let view = View::around(Point::new(1.0, 1.0), 0.5, screen);
        // 0.5 m on the 450 points of the height.
        assert!(close(view.scale, 900.0));
        let middle = view.to_screen(Point::new(1.0, 1.0));
        assert!(close(middle.x, 500.0) && close(middle.y, 250.0));
    }

    #[test]
    fn screen_and_world_round_trip() {
        let view = View {
            scale: 50.0,
            origin: pos2(10.0, 300.0),
        };
        let p = Point::new(1.5, 2.0);
        let back = view.to_world(view.to_screen(p));
        assert!((back.x - p.x).abs() < 1e-6 && (back.y - p.y).abs() < 1e-6);
    }

    #[test]
    fn zoom_keeps_the_point_under_the_mouse() {
        let mut view = View {
            scale: 50.0,
            origin: pos2(10.0, 300.0),
        };
        let mouse = pos2(200.0, 150.0);
        let before = view.to_world(mouse);
        view.zoom(2.0, mouse);
        assert!(close(view.scale, 100.0));
        let after = view.to_world(mouse);
        assert!((before.x - after.x).abs() < 1e-4 && (before.y - after.y).abs() < 1e-4);
    }
}

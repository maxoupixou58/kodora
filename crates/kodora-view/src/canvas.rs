//! The space of the Graph tab, as in Blender's node editor: a grid that
//! can be moved and zoomed without limits of size.
//!
//! - The mouse wheel zooms towards the pointer; so does pinching a
//!   trackpad (or Ctrl + wheel).
//! - Scrolling with two fingers on a trackpad moves the view, and so does
//!   dragging the background (left or middle button).
//! - Home (or a double click on the background) shows everything.
//!
//! The graph is drawn at the size the zoom gives (see [`Camera::font`]),
//! so text stays sharp at every zoom, unlike [`egui::Scene`], which
//! enlarges a picture.

use std::ops::RangeInclusive;

use eframe::egui::{
    self, Color32, FontId, MouseWheelSource, MouseWheelUnit, Painter, Pos2, Rect, Stroke, Vec2,
    pos2,
};

/// How far one can zoom out and in.
pub const ZOOM: RangeInclusive<f32> = 0.2..=3.0;
/// One notch of a mouse wheel zooms this much.
const WHEEL_STEP: f32 = 1.15;
/// The space left around everything when it is all shown.
const MARGIN: f32 = 40.0;
/// Small and big squares of the grid, in units of the graph.
const GRID: (f32, f32) = (20.0, 100.0);

pub const BACKGROUND: Color32 = Color32::from_rgb(29, 29, 29);
const GRID_SMALL: Color32 = Color32::from_rgb(36, 36, 36);
const GRID_BIG: Color32 = Color32::from_rgb(44, 44, 44);

/// Where the graph is looked at, and how close.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Camera {
    /// Where the origin of the graph is, from the top left corner of the
    /// area, in points of the screen.
    pub offset: Vec2,
    /// Points of the screen per unit of the graph.
    pub zoom: f32,
}

impl Default for Camera {
    fn default() -> Self {
        Self {
            offset: Vec2::ZERO,
            zoom: 1.0,
        }
    }
}

impl Camera {
    /// Where the point `at` of the graph is on the screen.
    pub fn to_screen(self, area: Rect, at: Pos2) -> Pos2 {
        area.min + self.offset + at.to_vec2() * self.zoom
    }

    /// The point of the graph under the point `at` of the screen.
    pub fn to_graph(self, area: Rect, at: Pos2) -> Pos2 {
        ((at - area.min - self.offset) / self.zoom).to_pos2()
    }

    /// Where the rectangle `rect` of the graph is on the screen.
    pub fn rect_to_screen(&self, area: Rect, rect: Rect) -> Rect {
        Rect::from_min_max(
            self.to_screen(area, rect.min),
            self.to_screen(area, rect.max),
        )
    }

    /// Zooms by `factor` around the point `at` of the screen, which stays
    /// where it is.
    pub fn zoom_at(&mut self, area: Rect, at: Pos2, factor: f32) {
        let under = self.to_graph(area, at);
        self.zoom = (self.zoom * factor).clamp(*ZOOM.start(), *ZOOM.end());
        self.offset = at - area.min - under.to_vec2() * self.zoom;
    }

    /// Shows all of `content` (a rectangle of the graph) in `area`, no
    /// bigger than its real size.
    pub fn fit(&mut self, area: Rect, content: Rect) {
        let room = (area.size() - Vec2::splat(2.0 * MARGIN)).max(Vec2::splat(1.0));
        let size = content.size().max(Vec2::splat(1.0));
        self.zoom = (room.x / size.x)
            .min(room.y / size.y)
            .clamp(*ZOOM.start(), 1.0);
        self.offset = area.size() / 2.0 - content.center().to_vec2() * self.zoom;
    }

    /// A size of the graph (a width, a radius) on the screen.
    pub fn size(&self, size: f32) -> f32 {
        size * self.zoom
    }

    /// The font of text of `size` points in the graph, at this zoom.
    /// Sizes are rounded to half points: each size takes room in the
    /// fonts' texture.
    pub fn font(&self, size: f32) -> FontId {
        let size = ((size * self.zoom * 2.0).round() / 2.0).max(1.0);
        FontId::proportional(size)
    }

    /// Moves and zooms with the wheel, the trackpad and dragging the
    /// `background`. Returns whether the view changed.
    pub fn navigate(&mut self, ui: &egui::Ui, area: Rect, background: &egui::Response) -> bool {
        let before = *self;
        if background.dragged_by(egui::PointerButton::Primary)
            || background.dragged_by(egui::PointerButton::Middle)
        {
            self.offset += background.drag_delta();
        }
        let pointer = ui.input(|input| input.pointer.latest_pos());
        let Some(pointer) = pointer.filter(|at| area.contains(*at)) else {
            return *self != before;
        };
        // Pinching, or Ctrl + wheel (egui makes them a zoom).
        let pinch = ui.input(|input| input.zoom_delta());
        if pinch != 1.0 {
            self.zoom_at(area, pointer, pinch);
        }
        let zoom_keys = ui
            .ctx()
            .options(|options| options.input_options.zoom_modifier);
        let wheel = ui.input(|input| {
            input
                .events
                .iter()
                .filter_map(|event| match event {
                    egui::Event::MouseWheel {
                        unit,
                        delta,
                        source,
                        modifiers,
                        ..
                    } if !modifiers.matches_any(zoom_keys) => Some((*unit, *delta, *source)),
                    _ => None,
                })
                .collect::<Vec<_>>()
        });
        for (unit, delta, source) in wheel {
            match scroll_means(unit, source) {
                Scroll::Zoom => {
                    // A notch is one line; pages are rare, count them as 3.
                    let notches = match unit {
                        MouseWheelUnit::Page => 3.0 * delta.y,
                        _ => delta.y,
                    };
                    self.zoom_at(area, pointer, WHEEL_STEP.powf(notches));
                }
                Scroll::Move => self.offset += delta,
            }
        }
        *self != before
    }

    /// The grid of the background, in `area`.
    pub fn paint_grid(&self, painter: &Painter, area: Rect) {
        painter.rect_filled(area, 0.0, BACKGROUND);
        for (step, color) in [(GRID.0, GRID_SMALL), (GRID.1, GRID_BIG)] {
            let gap = step * self.zoom;
            // Lines closer than this would make a gray blur.
            if gap < 8.0 {
                continue;
            }
            let first = self.to_graph(area, area.min);
            let stroke = Stroke::new(1.0, color);
            let mut x = (first.x / step).ceil() * step;
            loop {
                let at = self.to_screen(area, pos2(x, 0.0)).x;
                if at > area.max.x {
                    break;
                }
                painter.vline(at, area.y_range(), stroke);
                x += step;
            }
            let mut y = (first.y / step).ceil() * step;
            loop {
                let at = self.to_screen(area, pos2(0.0, y)).y;
                if at > area.max.y {
                    break;
                }
                painter.hline(area.x_range(), at, stroke);
                y += step;
            }
        }
    }
}

/// What scrolling does.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Scroll {
    Zoom,
    Move,
}

/// A mouse wheel zooms, as in Blender; fingers on a trackpad move the
/// view. When the system does not say what scrolls, wheels count in lines
/// and trackpads in points.
fn scroll_means(unit: MouseWheelUnit, source: MouseWheelSource) -> Scroll {
    match source {
        MouseWheelSource::Wheel => Scroll::Zoom,
        MouseWheelSource::Trackpad | MouseWheelSource::Momentum => Scroll::Move,
        _ => match unit {
            MouseWheelUnit::Point => Scroll::Move,
            MouseWheelUnit::Line | MouseWheelUnit::Page => Scroll::Zoom,
        },
    }
}

/// The smallest rectangle holding all of `rects`.
pub fn bounds(rects: impl IntoIterator<Item = Rect>) -> Option<Rect> {
    rects.into_iter().reduce(|all, rect| all.union(rect))
}

#[cfg(test)]
mod tests {
    use super::*;
    use eframe::egui::vec2;

    fn area() -> Rect {
        Rect::from_min_size(pos2(100.0, 50.0), vec2(800.0, 600.0))
    }

    #[test]
    fn screen_and_graph_points_match() {
        let camera = Camera {
            offset: vec2(30.0, -20.0),
            zoom: 2.0,
        };
        let at = pos2(12.0, 7.5);
        let screen = camera.to_screen(area(), at);
        assert_eq!(screen, pos2(100.0 + 30.0 + 24.0, 50.0 - 20.0 + 15.0));
        assert_eq!(camera.to_graph(area(), screen), at);
    }

    #[test]
    fn zooming_keeps_the_point_under_the_pointer() {
        let mut camera = Camera::default();
        let pointer = pos2(400.0, 300.0);
        let under = camera.to_graph(area(), pointer);
        camera.zoom_at(area(), pointer, 1.5);
        assert_eq!(camera.zoom, 1.5);
        let moved = camera.to_screen(area(), under) - pointer;
        assert!(moved.length() < 1e-3, "{moved:?}");
        // Not past the limits.
        camera.zoom_at(area(), pointer, 100.0);
        assert_eq!(camera.zoom, *ZOOM.end());
        camera.zoom_at(area(), pointer, 0.0001);
        assert_eq!(camera.zoom, *ZOOM.start());
    }

    #[test]
    fn everything_fits_and_is_centered() {
        let mut camera = Camera::default();
        // Small: shown at its real size.
        let small = Rect::from_min_size(pos2(-50.0, 0.0), vec2(200.0, 100.0));
        camera.fit(area(), small);
        assert_eq!(camera.zoom, 1.0);
        assert_eq!(camera.to_screen(area(), small.center()), area().center());
        // Big: zoomed out to fit, within the margins.
        let big = Rect::from_min_size(pos2(0.0, 0.0), vec2(3000.0, 500.0));
        camera.fit(area(), big);
        let shown = camera.rect_to_screen(area(), big);
        assert!(area().contains_rect(shown), "{shown:?}");
        assert!((shown.width() - (800.0 - 2.0 * MARGIN)).abs() < 1e-2);
    }

    #[test]
    fn wheels_zoom_and_trackpads_move() {
        use MouseWheelSource::{Trackpad, Unknown, Wheel};
        assert_eq!(scroll_means(MouseWheelUnit::Line, Wheel), Scroll::Zoom);
        assert_eq!(scroll_means(MouseWheelUnit::Point, Trackpad), Scroll::Move);
        assert_eq!(scroll_means(MouseWheelUnit::Line, Unknown), Scroll::Zoom);
        assert_eq!(scroll_means(MouseWheelUnit::Point, Unknown), Scroll::Move);
    }

    #[test]
    fn fonts_follow_the_zoom_in_half_points() {
        let camera = Camera {
            zoom: 1.37,
            ..Camera::default()
        };
        assert_eq!(camera.font(12.0).size, 16.5);
        assert_eq!(camera.size(10.0), 13.7);
    }
}

//! The Robot tab: the simulated world, the robot and what its lidar sees.

use eframe::egui::{
    self, Color32, ColorImage, Painter, Pos2, Rect, Sense, Shape, Stroke, TextureHandle,
    TextureOptions, Vec2,
};
use kodora_core::msgs::{LaserScan, Pose};
use kodora_sim::geometry::Point;
use kodora_sim::{Grid, SimInfo, World};
use std::time::Duration;

use crate::link::Latest;
use crate::style::{GOOD, MUTED};
use crate::transform::View;

const BACKGROUND: Color32 = Color32::from_rgb(24, 26, 30);
const FLOOR: Color32 = Color32::from_rgb(40, 43, 50);
const WALL: Color32 = Color32::from_rgb(195, 200, 210);
const OBSTACLE: Color32 = Color32::from_rgb(110, 116, 128);
const ROBOT: Color32 = Color32::from_rgb(64, 156, 255);
const LIDAR: Color32 = Color32::from_rgb(255, 84, 84);
const LIDAR_RAY: Color32 = Color32::from_rgba_premultiplied(60, 20, 20, 40);
const ODOMETRY: Color32 = Color32::from_rgb(255, 170, 60);
const TRAIL: Color32 = Color32::from_rgba_premultiplied(32, 78, 128, 128);

/// Without data for this long, the robot is shown as disconnected.
const STALE_AFTER: Duration = Duration::from_secs(1);

#[derive(Default)]
pub struct RobotTab {
    view: Option<View>,
    /// The user zoomed or moved the view: do not fit it again on resize.
    moved_by_user: bool,
    last_screen: Option<Rect>,
    map: Option<TextureHandle>,
}

impl RobotTab {
    /// Shows the world of `sim`, and the robot as `latest` says. `running`:
    /// the robot runs (else, the world of robot.yaml is shown).
    pub fn show(&mut self, ui: &mut egui::Ui, sim: &SimInfo, latest: &Latest, running: bool) {
        egui::Panel::top("robot_status").show(ui, |ui| status_bar(ui, latest, running));
        // Below the world, so that it never hides any of it.
        egui::Panel::bottom("robot_legend").show(ui, |ui| self.footer(ui));
        egui::CentralPanel::no_frame().show(ui, |ui| self.scene(ui, sim, latest));
    }

    fn scene(&mut self, ui: &mut egui::Ui, sim: &SimInfo, latest: &Latest) {
        let (response, painter) = ui.allocate_painter(ui.available_size(), Sense::click_and_drag());
        let screen = response.rect;
        let world = &sim.world;

        // Fit the world in the window, unless the user moved the view.
        let refit = self.view.is_none()
            || response.double_clicked()
            || (!self.moved_by_user && Some(screen) != self.last_screen);
        if refit {
            self.view = Some(View::fit(world.width, world.height, screen));
            self.moved_by_user = false;
        }
        self.last_screen = Some(screen);
        let Some(view) = self.view.as_mut() else {
            return;
        };
        if response.dragged() {
            view.pan(response.drag_delta());
            self.moved_by_user = true;
        }
        if response.hovered() {
            let (zoom, scroll) =
                ui.input(|input| (input.zoom_delta(), input.smooth_scroll_delta().y));
            let factor = zoom * (scroll / 200.0).exp();
            if let Some(mouse) = response.hover_pos()
                && (factor - 1.0).abs() > 1e-4
            {
                view.zoom(factor, mouse);
                self.moved_by_user = true;
            }
        }
        let view = *view;

        painter.rect_filled(screen, 0.0, BACKGROUND);
        let floor = Rect::from_two_pos(
            view.to_screen(Point::new(0.0, 0.0)),
            view.to_screen(Point::new(world.width, world.height)),
        );
        painter.rect_filled(floor, 0.0, FLOOR);
        if let Some(grid) = &world.grid {
            let texture = self.map.get_or_insert_with(|| {
                ui.ctx()
                    .load_texture("map", map_image(grid), TextureOptions::NEAREST)
            });
            let corner = view.to_screen(Point::new(0.0, grid.height()));
            let size = Vec2::new(view.length(grid.width()), view.length(grid.height()));
            let uv = Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0));
            painter.image(
                texture.id(),
                Rect::from_min_size(corner, size),
                uv,
                Color32::WHITE,
            );
        }
        draw_world(&painter, &view, world);

        if latest.trail.len() > 1 {
            let points = latest.trail.iter().map(|p| view.to_screen(*p)).collect();
            painter.add(Shape::line(points, Stroke::new(1.5, TRAIL)));
        }
        let radius = sim.robot_radius;
        if let Some(odometry) = &latest.odometry {
            draw_robot(&painter, &view, &odometry.pose, radius, None, ODOMETRY);
        }
        match &latest.pose {
            Some(pose) => {
                if let Some((scan_pose, scan)) = &latest.scan {
                    draw_scan(&painter, &view, scan_pose, scan);
                }
                draw_robot(&painter, &view, pose, radius, Some(ROBOT), Color32::WHITE);
            }
            None => {
                let start = Pose::planar(world.start.x, world.start.y, world.start_yaw);
                draw_robot(&painter, &view, &start, radius, Some(OBSTACLE), MUTED);
            }
        }
    }

    /// The scale bar and the legend.
    fn footer(&self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            // The view of the previous frame: the next frame follows at once
            // when it changes.
            if let Some(view) = &self.view {
                scale_bar(ui, view);
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                // Right to left: the last entry comes first.
                for (color, label) in [
                    (LIDAR, "lidar"),
                    (ODOMETRY, "odometry (where the wheels say it is)"),
                    (ROBOT, "robot"),
                ] {
                    ui.colored_label(MUTED, label);
                    ui.colored_label(color, "●");
                    ui.add_space(8.0);
                }
            });
        });
    }
}

fn status_bar(ui: &mut egui::Ui, latest: &Latest, running: bool) {
    ui.horizontal(|ui| {
        let connected = latest
            .last_message
            .is_some_and(|time| time.elapsed() < STALE_AFTER);
        if connected {
            ui.colored_label(GOOD, "● connected");
        } else if !running {
            ui.colored_label(MUTED, "○ the robot is not running");
        } else {
            ui.colored_label(MUTED, "○ waiting for the simulator…");
        }
        if let Some(pose) = &latest.pose {
            ui.separator();
            ui.label(format!(
                "x {:.2} m   y {:.2} m   heading {:.0}°",
                pose.position.x,
                pose.position.y,
                pose.yaw().to_degrees()
            ));
        }
        if let Some(odometry) = &latest.odometry {
            ui.separator();
            ui.label(format!(
                "speed {:.2} m/s   turn {:.2} rad/s",
                odometry.twist.linear.x, odometry.twist.angular.z
            ));
        }
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let view = "zoom: wheel   move: drag   reset: double-click";
            if running {
                ui.colored_label(MUTED, format!("drive: arrows / WASD / ZQSD   {view}"));
            } else {
                ui.colored_label(MUTED, view);
            }
        });
    });
}

fn draw_world(painter: &Painter, view: &View, world: &World) {
    let wall = Stroke::new(view.length(0.04).max(2.0), WALL);
    for segment in world.border().iter().chain(&world.walls) {
        painter.line_segment([view.to_screen(segment.a), view.to_screen(segment.b)], wall);
    }
    for rect in &world.boxes {
        let corners = rect.corners().map(|corner| view.to_screen(corner)).to_vec();
        painter.add(Shape::convex_polygon(
            corners,
            OBSTACLE,
            Stroke::new(1.0, WALL),
        ));
    }
    for cylinder in &world.cylinders {
        let center = view.to_screen(cylinder.center);
        let radius = view.length(cylinder.radius);
        painter.circle(center, radius, OBSTACLE, Stroke::new(1.0, WALL));
    }
}

/// The robot: a disc with a line showing where it heads. Without `fill`,
/// only its outline (used for the odometry estimate).
fn draw_robot(
    painter: &Painter,
    view: &View,
    pose: &Pose,
    radius: f64,
    fill: Option<Color32>,
    line: Color32,
) {
    let center = Point::new(pose.position.x, pose.position.y);
    let nose = center + Point::from_angle(pose.yaw()) * radius;
    let (center, nose) = (view.to_screen(center), view.to_screen(nose));
    let screen_radius = view.length(radius);
    match fill {
        Some(fill) => painter.circle(center, screen_radius, fill, Stroke::new(1.5, line)),
        None => painter.circle_stroke(center, screen_radius, Stroke::new(1.5, line)),
    };
    painter.line_segment([center, nose], Stroke::new(2.0, line));
}

fn draw_scan(painter: &Painter, view: &View, pose: &Pose, scan: &LaserScan) {
    let origin = Point::new(pose.position.x, pose.position.y);
    let start = view.to_screen(origin);
    for (index, range) in scan.ranges.iter().enumerate() {
        if !range.is_finite() {
            continue;
        }
        let hit = origin + Point::from_angle(pose.yaw() + scan.angle(index)) * *range;
        let hit = view.to_screen(hit);
        painter.line_segment([start, hit], Stroke::new(1.0, LIDAR_RAY));
        painter.circle_filled(hit, 2.5, LIDAR);
    }
}

/// A bar of a round length (0.1 m, 0.2 m, 0.5 m, 1 m...), at least 60
/// pixels long, and its length.
fn scale_bar(ui: &mut egui::Ui, view: &View) {
    let meters = [0.1, 0.2, 0.5, 1.0, 2.0, 5.0, 10.0]
        .into_iter()
        .find(|m| view.length(*m) >= 60.0)
        .unwrap_or(10.0);
    let length = view.length(meters);
    let (response, painter) = ui.allocate_painter(Vec2::new(length, 12.0), Sense::hover());
    let rect = response.rect;
    let stroke = Stroke::new(2.0, MUTED);
    painter.line_segment([rect.left_bottom(), rect.right_bottom()], stroke);
    painter.line_segment([rect.left_bottom(), rect.left_top()], stroke);
    painter.line_segment([rect.right_bottom(), rect.right_top()], stroke);
    ui.colored_label(MUTED, format!("{meters} m"));
}

/// The map image as a texture: obstacles opaque, free space transparent.
fn map_image(grid: &Grid) -> ColorImage {
    let (columns, rows) = (grid.columns(), grid.rows());
    let mut pixels = Vec::with_capacity(columns * rows);
    // Images start with the top row; the grid starts with the bottom one.
    for row in (0..rows).rev() {
        for column in 0..columns {
            let occupied = grid.is_occupied(column as i64, row as i64);
            pixels.push(if occupied {
                OBSTACLE
            } else {
                Color32::TRANSPARENT
            });
        }
    }
    ColorImage::new([columns, rows], pixels)
}

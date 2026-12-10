//! What the window draws, and how it reacts to the mouse and keyboard.

use std::path::Path;
use std::sync::Arc;
use std::time::{Duration, Instant};

use eframe::egui::{
    self, Align2, Color32, ColorImage, FontId, Key, Painter, Pos2, Rect, Sense, Shape, Stroke,
    TextureHandle, TextureOptions, Vec2,
};
use kodora_core::msgs::{Pose, Twist};
use kodora_sim::geometry::Point;
use kodora_sim::{Grid, World};

use crate::ViewOptions;
use crate::link::{Latest, Link};
use crate::teleop::Keys;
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
const MUTED: Color32 = Color32::from_rgb(150, 155, 165);

/// Keyboard commands are sent this often while a key is held.
const SEND_EVERY: Duration = Duration::from_millis(50);
/// Without data for this long, the robot is shown as disconnected.
const STALE_AFTER: Duration = Duration::from_secs(1);
/// When a screenshot is asked for without `exit_after`.
const DEFAULT_SCREENSHOT_DELAY: Duration = Duration::from_secs(3);

pub struct ViewerApp {
    options: ViewOptions,
    link: Link,
    view: Option<View>,
    /// The user zoomed or moved the view: do not fit it again on resize.
    moved_by_user: bool,
    last_screen: Rect,
    map: Option<TextureHandle>,
    /// A driving key was held at the last frame.
    driving: bool,
    last_sent: Option<Instant>,
    started: Instant,
    screenshot_requested: bool,
}

impl ViewerApp {
    pub fn new(options: ViewOptions, link: Link) -> Self {
        Self {
            options,
            link,
            view: None,
            moved_by_user: false,
            last_screen: Rect::NOTHING,
            map: None,
            driving: false,
            last_sent: None,
            started: Instant::now(),
            screenshot_requested: false,
        }
    }

    fn drive_with_keyboard(&mut self, ctx: &egui::Context) {
        let keys = ctx.input(|input| {
            let down = |keys: &[Key]| keys.iter().any(|key| input.key_down(*key));
            Keys {
                forward: down(&[Key::ArrowUp, Key::W, Key::Z]),
                backward: down(&[Key::ArrowDown, Key::S]),
                left: down(&[Key::ArrowLeft, Key::A, Key::Q]),
                right: down(&[Key::ArrowRight, Key::D]),
            }
        });
        match keys.command() {
            Some(command) => {
                if self
                    .last_sent
                    .is_none_or(|sent| sent.elapsed() >= SEND_EVERY)
                {
                    self.link.drive(command);
                    self.last_sent = Some(Instant::now());
                }
                self.driving = true;
                // Keep sending while the key is held, even without events.
                ctx.request_repaint_after(SEND_EVERY);
            }
            None if self.driving => {
                // Key released: stop now, then the nodes get control back.
                self.link.drive(Twist::default());
                self.driving = false;
                self.last_sent = None;
            }
            None => {}
        }
    }

    /// `exit_after` and `screenshot`, used by tests.
    fn automation(&mut self, ctx: &egui::Context) {
        let elapsed = self.started.elapsed();
        if let Some(path) = &self.options.screenshot {
            let delay = self.options.exit_after.unwrap_or(DEFAULT_SCREENSHOT_DELAY);
            if elapsed >= delay && !self.screenshot_requested {
                self.screenshot_requested = true;
                let path = path.clone();
                let window = ctx.clone();
                ctx.request_screenshot(move |image| {
                    if let Err(err) = save_png(&path, &image) {
                        eprintln!("cannot save the screenshot {}: {err}", path.display());
                    }
                    window.send_viewport_cmd(egui::ViewportCommand::Close);
                    window.request_repaint();
                });
            }
        } else if self
            .options
            .exit_after
            .is_some_and(|limit| elapsed >= limit)
        {
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        }
        if self.options.exit_after.is_some() || self.options.screenshot.is_some() {
            ctx.request_repaint_after(Duration::from_millis(100));
        }
    }

    fn status_bar(&self, ui: &mut egui::Ui, latest: &Latest) {
        ui.horizontal(|ui| {
            let connected = latest
                .last_message
                .is_some_and(|time| time.elapsed() < STALE_AFTER);
            if connected {
                ui.colored_label(Color32::from_rgb(90, 200, 120), "● connected");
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
                ui.colored_label(
                    MUTED,
                    "drive: arrows / WASD / ZQSD   zoom: wheel   move: drag   reset: double-click",
                );
            });
        });
    }

    fn scene(&mut self, ui: &mut egui::Ui, latest: &Latest) {
        let (response, painter) = ui.allocate_painter(ui.available_size(), Sense::click_and_drag());
        let screen = response.rect;
        let world = &self.options.world;

        // Fit the world in the window, unless the user moved the view.
        let refit = self.view.is_none()
            || response.double_clicked()
            || (!self.moved_by_user && screen != self.last_screen);
        if refit {
            self.view = Some(View::fit(world.width, world.height, screen));
            self.moved_by_user = false;
        }
        self.last_screen = screen;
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
        let radius = self.options.robot_radius;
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
        draw_scale(&painter, &view, screen);
        draw_legend(&painter, screen);
    }
}

impl eframe::App for ViewerApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        self.drive_with_keyboard(&ctx);
        self.automation(&ctx);
        let latest = self.link.latest();
        egui::Panel::top("status").show(ui, |ui| self.status_bar(ui, &latest));
        egui::CentralPanel::no_frame().show(ui, |ui| self.scene(ui, &latest));
    }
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

fn draw_scan(painter: &Painter, view: &View, pose: &Pose, scan: &kodora_core::msgs::LaserScan) {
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

/// A "1 m" bar in the bottom-left corner.
fn draw_scale(painter: &Painter, view: &View, screen: Rect) {
    let meters = [0.1, 0.2, 0.5, 1.0, 2.0, 5.0, 10.0]
        .into_iter()
        .find(|m| view.length(*m) >= 60.0)
        .unwrap_or(10.0);
    let left = screen.left_bottom() + Vec2::new(24.0, -20.0);
    let right = left + Vec2::new(view.length(meters), 0.0);
    // Behind the bar and its label, so that the world does not hide them.
    let area = Rect::from_min_max(left - Vec2::new(0.0, 26.0), right);
    draw_overlay_background(painter, area);
    let stroke = Stroke::new(2.0, MUTED);
    painter.line_segment([left, right], stroke);
    painter.line_segment([left, left - Vec2::new(0.0, 6.0)], stroke);
    painter.line_segment([right, right - Vec2::new(0.0, 6.0)], stroke);
    painter.text(
        left - Vec2::new(0.0, 10.0),
        Align2::LEFT_BOTTOM,
        format!("{meters} m"),
        FontId::proportional(13.0),
        MUTED,
    );
}

fn draw_legend(painter: &Painter, screen: Rect) {
    const ROW: f32 = 20.0;
    const DOT_SPACE: f32 = 16.0;
    let font = FontId::proportional(13.0);
    let entries = [
        (ROBOT, "robot"),
        (ODOMETRY, "odometry (where the wheels say it is)"),
        (LIDAR, "lidar"),
    ];
    // Measure the labels first: the background goes behind them.
    let labels: Vec<_> = entries
        .iter()
        .map(|(_, label)| painter.layout_no_wrap((*label).to_owned(), font.clone(), MUTED))
        .collect();
    let width = labels
        .iter()
        .map(|label| label.size().x)
        .fold(0.0, f32::max)
        + DOT_SPACE;
    let size = Vec2::new(width, ROW * entries.len() as f32);
    let area = Rect::from_min_size(screen.right_bottom() - Vec2::splat(20.0) - size, size);
    draw_overlay_background(painter, area);
    for (i, ((color, _), label)) in entries.iter().zip(labels).enumerate() {
        let middle = area.top() + ROW * (i as f32 + 0.5);
        painter.circle_filled(Pos2::new(area.left() + 4.0, middle), 4.0, *color);
        let corner = Pos2::new(area.left() + DOT_SPACE, middle - label.size().y / 2.0);
        painter.galley(corner, label, MUTED);
    }
}

/// A dark, slightly transparent box behind text drawn over the world.
fn draw_overlay_background(painter: &Painter, area: Rect) {
    painter.rect_filled(area.expand(8.0), 6.0, BACKGROUND.gamma_multiply(0.85));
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

fn save_png(path: &Path, image: &Arc<ColorImage>) -> Result<(), String> {
    let file = std::fs::File::create(path).map_err(|err| err.to_string())?;
    let [width, height] = image.resolution();
    let mut encoder = png::Encoder::new(std::io::BufWriter::new(file), width as u32, height as u32);
    encoder.set_color(png::ColorType::Rgba);
    encoder.set_depth(png::BitDepth::Eight);
    let mut writer = encoder.write_header().map_err(|err| err.to_string())?;
    let bytes: Vec<u8> = image
        .pixels()
        .iter()
        .flat_map(|pixel| pixel.to_array())
        .collect();
    writer
        .write_image_data(&bytes)
        .map_err(|err| err.to_string())?;
    writer.finish().map_err(|err| err.to_string())
}

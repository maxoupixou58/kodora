//! The Robot tab: the simulated world, the robot and what its lidars see,
//! from above (2D) or in 3D ([`crate::scene3d`]). A robot made of parts is
//! drawn with the blocks of its parts; the robot of a project without parts
//! is a disc. The simulation stays 2D: in 3D, the obstacles get a height,
//! and a lidar sees in a plane.

use eframe::egui::{
    self, Color32, ColorImage, Painter, Pos2, Rect, Sense, Shape, Stroke, TextureHandle,
    TextureOptions, Vec2,
};
use kodora_core::msgs::{LaserScan, Pose, Range};
use kodora_sim::geometry::{Point, Segment};
use kodora_sim::{Block3, Form3, Grid, RobotLook, SimInfo, World};
use std::time::Duration;

use crate::link::Latest;
use crate::scene3d::{self, Block, Camera, Cost, Floor, Form, Place, Scene, Solid, Vec3};
use crate::style::{GOOD, MUTED};
use crate::transform::View;

pub(crate) const BACKGROUND: Color32 = Color32::from_rgb(24, 26, 30);
pub(crate) const FLOOR: Color32 = Color32::from_rgb(40, 43, 50);
const WALL: Color32 = Color32::from_rgb(195, 200, 210);
const OBSTACLE: Color32 = Color32::from_rgb(110, 116, 128);
const ROBOT: Color32 = Color32::from_rgb(64, 156, 255);
const LIDAR: Color32 = Color32::from_rgb(255, 84, 84);
const LIDAR_RAY: Color32 = Color32::from_rgba_premultiplied(60, 20, 20, 40);
/// A distance sensor's cone: what it sees, and its range when it sees
/// nothing.
const RANGE_SEEN: Color32 = Color32::from_rgba_premultiplied(90, 70, 20, 90);
const RANGE_EMPTY: Color32 = Color32::from_rgba_premultiplied(90, 80, 50, 90);
const ODOMETRY: Color32 = Color32::from_rgb(255, 170, 60);
const RANGE: Color32 = Color32::from_rgb(230, 190, 70);
const TRAIL: Color32 = Color32::from_rgba_premultiplied(32, 78, 128, 128);

const WHEEL: Color32 = Color32::from_rgb(52, 55, 62);
const LIDAR_BODY: Color32 = Color32::from_rgb(70, 40, 44);

/// Without data for this long, the robot is shown as disconnected.
const STALE_AFTER: Duration = Duration::from_secs(1);

/// In 3D, the height of the walls and obstacles, in meters (the simulator
/// is 2D: they have none), and the thickness of the walls.
const OBSTACLE_HEIGHT: f32 = 0.3;
const WALL_THICKNESS: f32 = 0.05;

#[derive(Default)]
pub struct RobotTab {
    view: Option<View>,
    /// The user zoomed or moved the view: do not fit it again on resize.
    moved_by_user: bool,
    last_screen: Option<Rect>,
    map: Option<TextureHandle>,
    /// Shown in 3D, rather than from above.
    three_d: bool,
    /// The 3D camera, once the 3D view was shown.
    camera: Option<Camera>,
    /// The blocks of the world, made again only when the world changes (a
    /// map image makes many of them).
    blocks: Option<(World, Vec<Block>)>,
    /// What the last 3D frame cost.
    cost: Option<Cost>,
}

impl RobotTab {
    /// Shows the robot in 3D, as the 3D button does.
    pub fn show_3d(&mut self) {
        self.three_d = true;
    }

    /// Shows the world of `sim`, and the robot as `latest` says. `running`:
    /// the robot runs (else, the world of robot.yaml is shown).
    pub fn show(&mut self, ui: &mut egui::Ui, sim: &SimInfo, latest: &Latest, running: bool) {
        let three_d = self.three_d;
        egui::Panel::top("robot_status")
            .show(ui, |ui| status_bar(ui, sim, latest, running, three_d));
        // Below the world, so that it never hides any of it.
        egui::Panel::bottom("robot_legend").show(ui, |ui| self.footer(ui, sim));
        egui::CentralPanel::no_frame().show(ui, |ui| {
            if self.three_d {
                self.scene_3d(ui, sim, latest);
            } else {
                self.scene(ui, sim, latest);
            }
        });
    }

    /// The world and the robot in 3D. A drag turns around the scene, a
    /// right or middle drag (or Shift and a drag) moves along the floor,
    /// the wheel zooms, a double-click shows everything again.
    fn scene_3d(&mut self, ui: &mut egui::Ui, sim: &SimInfo, latest: &Latest) {
        let (response, painter) = ui.allocate_painter(ui.available_size(), Sense::click_and_drag());
        let screen = response.rect;
        let world = &sim.world;
        // The whole world, or a robot that stays where it is, up close.
        let fit = || match close_up(sim) {
            Some((center, radius)) => Camera::around(
                Vec3::new(center.x as f32, center.y as f32, (radius / 3.0) as f32),
                (radius * 1.4) as f32,
            ),
            None => Camera::fit(world.width as f32, world.height as f32),
        };
        let camera = self.camera.get_or_insert_with(fit);
        if response.double_clicked() {
            *camera = fit();
        }
        camera.steer(ui, &response);
        let camera = *camera;

        if self.blocks.as_ref().is_none_or(|(built, _)| built != world) {
            self.blocks = Some((world.clone(), world_blocks(world)));
        }
        let mut scene = Scene {
            floor: Some(Floor {
                width: world.width as f32,
                height: world.height as f32,
                color: FLOOR,
                step: 1.0,
            }),
            blocks: self
                .blocks
                .as_ref()
                .map(|(_, blocks)| blocks.clone())
                .unwrap_or_default(),
            ..Scene::default()
        };
        robot_3d(&mut scene, sim, latest);

        painter.rect_filled(screen, 0.0, BACKGROUND);
        let pointed = response
            .hover_pos()
            .and_then(|at| scene3d::pick(&camera, &scene, screen, at));
        self.cost = Some(scene3d::paint(&painter, &camera, &scene, pointed));
        painter.text(
            screen.left_bottom() + Vec2::new(8.0, -8.0),
            egui::Align2::LEFT_BOTTOM,
            "drag: turn · right drag or Shift+drag: move · wheel: zoom · double-click: see all",
            egui::FontId::proportional(11.0),
            MUTED,
        );
        if let Some(index) = pointed {
            response.on_hover_text_at_pointer(&scene.blocks[index].name);
        }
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
            self.view = Some(match close_up(sim) {
                Some((center, radius)) => View::around(center, radius * 2.6, screen),
                None => View::fit(world.width, world.height, screen),
            });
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
            match &sim.robot {
                Some(look) => draw_outline(&painter, &view, &odometry.pose, look, ODOMETRY),
                None => draw_robot(&painter, &view, &odometry.pose, radius, None, ODOMETRY),
            }
        }
        let (pose, running) = match &latest.pose {
            Some(pose) => (*pose, true),
            None => (
                Pose::planar(world.start.x, world.start.y, world.start_yaw),
                false,
            ),
        };
        let angles = sim.servo_angles(latest.joints.as_ref());
        if running {
            for (index, scan) in latest.scans.iter().enumerate() {
                if let Some((scan_pose, scan)) = scan {
                    let (origin, yaw) = scan_origin(sim, index, scan_pose, &angles);
                    draw_scan(&painter, &view, origin, yaw, scan);
                }
            }
            for (index, range) in latest.ranges.iter().enumerate() {
                if let Some((range, (at, yaw))) =
                    range.as_ref().zip(sim.range_place(index, &angles))
                {
                    let (origin, yaw) = (on_robot(&pose, at), pose.yaw() + yaw);
                    draw_range(&painter, &view, origin, yaw, range);
                }
            }
        }
        match (&sim.robot, running) {
            (Some(look), _) => {
                draw_parts(&painter, &view, &pose, &posed(look, &angles));
                // Where it bumps and where it heads: nothing to show for
                // a robot that stays where it is.
                if !sim.topics.still {
                    draw_outline(&painter, &view, &pose, look, Color32::WHITE);
                }
            }
            (None, true) => draw_robot(&painter, &view, &pose, radius, Some(ROBOT), Color32::WHITE),
            (None, false) => draw_robot(&painter, &view, &pose, radius, Some(OBSTACLE), MUTED),
        }
    }

    /// 2D or 3D, the scale bar (in 3D, what a frame costs), and the
    /// legend.
    fn footer(&mut self, ui: &mut egui::Ui, sim: &SimInfo) {
        ui.horizontal(|ui| {
            ui.selectable_value(&mut self.three_d, false, "2D")
                .on_hover_text("the world seen from above");
            ui.selectable_value(&mut self.three_d, true, "3D")
                .on_hover_text("the world in 3D");
            ui.separator();
            // The view of the previous frame: the next frame follows at once
            // when it changes.
            if self.three_d {
                if let Some(cost) = &self.cost {
                    let ms = cost.time.as_secs_f64() * 1000.0;
                    ui.colored_label(MUTED, format!("{} faces · {ms:.1} ms", cost.faces));
                }
            } else if let Some(view) = &self.view {
                scale_bar(ui, view);
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                // Right to left: the last entry comes first. Only what the
                // robot has.
                let legend = [
                    (RANGE, "distance sensor", !sim.topics.ranges.is_empty()),
                    (LIDAR, "lidar", !sim.topics.scans.is_empty()),
                    (
                        ODOMETRY,
                        "odometry (where the wheels say it is)",
                        sim.topics.odom.is_some(),
                    ),
                    (ROBOT, "robot", true),
                ];
                for (color, label, _) in legend.into_iter().filter(|entry| entry.2) {
                    ui.colored_label(MUTED, label);
                    ui.colored_label(color, "●");
                    ui.add_space(8.0);
                }
            });
        });
    }
}

fn status_bar(ui: &mut egui::Ui, sim: &SimInfo, latest: &Latest, running: bool, three_d: bool) {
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
        if let Some(pose) = latest.pose.as_ref().filter(|_| !sim.topics.still) {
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
        if let (Some(look), Some(joints)) = (&sim.robot, &latest.joints) {
            ui.separator();
            ui.label(servo_line(look, &sim.servo_angles(Some(joints))));
        }
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            // In 3D, the keys of the view are written in it: they would
            // not fit here.
            let view = if three_d {
                ""
            } else {
                "   zoom: wheel   move: drag   reset: double-click"
            };
            if running && !sim.topics.still {
                ui.colored_label(MUTED, format!("drive: arrows / WASD / ZQSD{view}"));
            } else {
                ui.colored_label(MUTED, view.trim_start());
            }
        });
    });
}

/// Where each servo is, in degrees: `shoulder 12°   elbow -30°`.
fn servo_line(look: &RobotLook, angles: &[f64]) -> String {
    look.servos
        .servos
        .iter()
        .zip(angles)
        .map(|(servo, angle)| format!("{} {:.0}°", servo.name, angle.to_degrees()))
        .collect::<Vec<_>>()
        .join("   ")
}

/// For a robot that stays where it is (an arm on a table), the point to
/// look at and the robot's radius (meters); `None` for a robot that
/// drives: the whole world is shown.
fn close_up(sim: &SimInfo) -> Option<(Point, f64)> {
    sim.robot.as_ref().filter(|_| sim.topics.still)?;
    Some((sim.world.start, sim.robot_radius.max(0.08)))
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

/// A robot made of parts seen from above: its blocks, the highest drawn
/// last, and its outline.
fn draw_parts(painter: &Painter, view: &View, pose: &Pose, look: &RobotLook) {
    let mut blocks: Vec<&Block3> = look.blocks.iter().collect();
    blocks.sort_by(|a, b| a.top().total_cmp(&b.top()));
    for block in blocks {
        let points: Vec<Pos2> = block
            .outline()
            .into_iter()
            .map(|point| view.to_screen(on_robot(pose, point)))
            .collect();
        let [r, g, b] = block.color;
        painter.add(Shape::convex_polygon(
            points,
            Color32::from_rgb(r, g, b),
            Stroke::new(0.5, BACKGROUND),
        ));
    }
}

/// The outline of a robot made of parts, and a line to where it heads.
fn draw_outline(painter: &Painter, view: &View, pose: &Pose, look: &RobotLook, color: Color32) {
    let points: Vec<Pos2> = look
        .footprint
        .iter()
        .map(|point| view.to_screen(on_robot(pose, *point)))
        .collect();
    painter.add(Shape::closed_line(points, Stroke::new(1.5, color)));
    let front = look
        .footprint
        .iter()
        .map(|point| point.x)
        .fold(0.0, f64::max);
    let line = [Point::default(), Point::new(front, 0.0)]
        .map(|point| view.to_screen(on_robot(pose, point)));
    painter.line_segment(line, Stroke::new(2.0, color));
}

/// The point `point` of the robot's frame, for a robot at `pose`.
fn on_robot(pose: &Pose, point: Point) -> Point {
    Point::new(pose.position.x, pose.position.y) + point.rotated(pose.yaw())
}

/// Where the lidar number `index` was, and where its angle 0 pointed, when
/// the robot was at `pose`, its servos at `angles` (a lidar on a turret).
fn scan_origin(sim: &SimInfo, index: usize, pose: &Pose, angles: &[f64]) -> (Point, f64) {
    match sim.lidar_place(index, angles) {
        Some((at, yaw)) => (on_robot(pose, at), pose.yaw() + yaw),
        None => (Point::new(pose.position.x, pose.position.y), pose.yaw()),
    }
}

/// The robot's look with its servos at `angles`: the parts on them
/// turned.
fn posed(look: &RobotLook, angles: &[f64]) -> RobotLook {
    if look.servos.is_empty() {
        return look.clone();
    }
    RobotLook {
        blocks: look.posed(angles),
        ..look.clone()
    }
}

fn draw_scan(painter: &Painter, view: &View, origin: Point, yaw: f64, scan: &LaserScan) {
    let start = view.to_screen(origin);
    for (index, range) in scan.ranges.iter().enumerate() {
        if !range.is_finite() {
            continue;
        }
        let hit = origin + Point::from_angle(yaw + scan.angle(index)) * *range;
        let hit = view.to_screen(hit);
        painter.line_segment([start, hit], Stroke::new(1.0, LIDAR_RAY));
        painter.circle_filled(hit, 2.5, LIDAR);
    }
}

/// A distance sensor's cone, to what it sees (filled) or to the end of its
/// range (an outline, when it sees nothing).
fn draw_range(painter: &Painter, view: &View, origin: Point, yaw: f64, range: &Range) {
    let seen = range.range.is_finite();
    let length = if seen { range.range } else { range.max_range };
    let half = range.field_of_view / 2.0;
    // The arc in a few segments.
    let mut points = vec![view.to_screen(origin)];
    for step in 0..=8 {
        let angle = yaw - half + range.field_of_view * f64::from(step) / 8.0;
        points.push(view.to_screen(origin + Point::from_angle(angle) * length));
    }
    if seen {
        painter.add(Shape::convex_polygon(points, RANGE_SEEN, Stroke::NONE));
    } else {
        painter.add(Shape::closed_line(points, Stroke::new(1.0, RANGE_EMPTY)));
    }
}

/// The obstacles of `world` as blocks: walls, boxes and cylinders of the
/// same height, and the cells of a map image joined into rows.
fn world_blocks(world: &World) -> Vec<Block> {
    let mut blocks = Vec::new();
    for segment in world.border().iter().chain(&world.walls) {
        blocks.push(wall(segment));
    }
    for rect in &world.boxes {
        blocks.push(Block {
            solid: Solid::cuboid(
                on_floor(rect.center),
                Vec3::new(rect.width as f32, rect.height as f32, OBSTACLE_HEIGHT),
                rect.angle as f32,
            ),
            color: OBSTACLE,
            name: format!("box, {:.2} × {:.2} m", rect.width, rect.height),
        });
    }
    for cylinder in &world.cylinders {
        blocks.push(Block {
            solid: Solid::cylinder(
                on_floor(cylinder.center),
                cylinder.radius as f32,
                OBSTACLE_HEIGHT,
                Vec3::UP,
            ),
            color: OBSTACLE,
            name: format!("cylinder, radius {:.2} m", cylinder.radius),
        });
    }
    if let Some(grid) = &world.grid {
        let cell = grid.resolution() as f32;
        for area in grid_areas(grid) {
            let x = (area.column as f32 + area.columns as f32 / 2.0) * cell;
            let y = (area.row as f32 + area.rows as f32 / 2.0) * cell;
            blocks.push(Block {
                solid: Solid::cuboid(
                    Vec3::new(x, y, 0.0),
                    Vec3::new(
                        area.columns as f32 * cell,
                        area.rows as f32 * cell,
                        OBSTACLE_HEIGHT,
                    ),
                    0.0,
                ),
                color: OBSTACLE,
                name: "an obstacle of the map image".to_owned(),
            });
        }
    }
    blocks
}

/// A wall along `segment`, its ends covered so that walls meet.
fn wall(segment: &Segment) -> Block {
    let (a, b) = (segment.a, segment.b);
    let length = (b - a).length() as f32;
    Block {
        solid: Solid::cuboid(
            on_floor((a + b) * 0.5),
            Vec3::new(length + WALL_THICKNESS, WALL_THICKNESS, OBSTACLE_HEIGHT),
            (b.y - a.y).atan2(b.x - a.x) as f32,
        ),
        color: WALL,
        name: format!("wall, {length:.2} m"),
    }
}

/// A rectangle of cells of a grid: its bottom-left cell and its size.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct Area {
    column: usize,
    row: usize,
    columns: usize,
    rows: usize,
}

/// The occupied cells of `grid` as few rectangles: the cells of a row are
/// joined into runs, and a run joins the same run of the rows above it.
fn grid_areas(grid: &Grid) -> Vec<Area> {
    let occupied = |column: usize, row: usize| grid.is_occupied(column as i64, row as i64);
    // The runs of each row: first column and number of columns.
    let mut runs: Vec<Vec<(usize, usize)>> = Vec::with_capacity(grid.rows());
    for row in 0..grid.rows() {
        let mut row_runs = Vec::new();
        let mut column = 0;
        while column < grid.columns() {
            if !occupied(column, row) {
                column += 1;
                continue;
            }
            let first = column;
            while column < grid.columns() && occupied(column, row) {
                column += 1;
            }
            row_runs.push((first, column - first));
        }
        runs.push(row_runs);
    }
    let mut areas = Vec::new();
    for row in 0..runs.len() {
        while let Some((column, columns)) = runs[row].pop() {
            let mut rows = 1;
            while let Some(above) = runs.get_mut(row + rows)
                && let Some(index) = above.iter().position(|&run| run == (column, columns))
            {
                above.remove(index);
                rows += 1;
            }
            areas.push(Area {
                column,
                row,
                columns,
                rows,
            });
        }
    }
    areas
}

fn on_floor(point: Point) -> Vec3 {
    Vec3::new(point.x as f32, point.y as f32, 0.0)
}

/// The robot in 3D, where the simulator says it is (or at its start when
/// it does not run; the robot without parts in gray), what its lidars see,
/// where it went, and where its wheels say it is.
fn robot_3d(scene: &mut Scene, sim: &SimInfo, latest: &Latest) {
    let radius = sim.robot_radius as f32;
    let body_height = radius * 0.6;
    let lidar = (radius * 0.35, radius * 0.3);

    let floor = |p: Point| Vec3::new(p.x as f32, p.y as f32, 0.003);
    for (a, b) in latest.trail.iter().zip(latest.trail.iter().skip(1)) {
        scene
            .floor_lines
            .push((floor(*a), floor(*b), Stroke::new(1.5, TRAIL)));
    }
    if let Some(odometry) = &latest.odometry {
        // Its outline on the floor.
        let outline: Vec<Point> = match &sim.robot {
            Some(look) => look
                .footprint
                .iter()
                .map(|point| on_robot(&odometry.pose, *point))
                .collect(),
            None => (0..32)
                .map(|k| {
                    let angle = k as f64 * std::f64::consts::TAU / 32.0;
                    on_robot(&odometry.pose, Point::from_angle(angle) * f64::from(radius))
                })
                .collect(),
        };
        for (a, b) in outline.iter().zip(outline.iter().cycle().skip(1)) {
            scene
                .floor_lines
                .push((floor(*a), floor(*b), Stroke::new(1.5, ODOMETRY)));
        }
    }

    let world = &sim.world;
    let (pose, color) = match &latest.pose {
        Some(pose) => (*pose, ROBOT),
        None => (
            Pose::planar(world.start.x, world.start.y, world.start_yaw),
            OBSTACLE,
        ),
    };
    let angles = sim.servo_angles(latest.joints.as_ref());
    match &sim.robot {
        Some(look) => parts_3d(scene, &pose, &posed(look, &angles)),
        None => disc_3d(scene, &pose, radius, color),
    }

    // What the lidars see, each in its plane.
    if latest.pose.is_none() {
        return;
    }
    for (index, scan) in latest.scans.iter().enumerate() {
        let Some((scan_pose, scan)) = scan else {
            continue;
        };
        let height = match (&sim.robot, sim.topics.scans.get(index)) {
            (Some(_), Some(topic)) => topic.height as f32,
            _ => body_height + 0.01 + lidar.1 / 2.0,
        };
        let (origin, yaw) = scan_origin(sim, index, scan_pose, &angles);
        let start = Vec3::new(origin.x as f32, origin.y as f32, height);
        for (ray, range) in scan.ranges.iter().enumerate() {
            if !range.is_finite() {
                continue;
            }
            let hit = origin + Point::from_angle(yaw + scan.angle(ray)) * *range;
            let hit = Vec3::new(hit.x as f32, hit.y as f32, height);
            scene.lines.push((start, hit, Stroke::new(1.0, LIDAR_RAY)));
            scene.dots.push((hit, 2.5, LIDAR));
        }
    }
}

/// The blocks of a robot made of parts, for a robot at `pose`.
pub(crate) fn parts_3d(scene: &mut Scene, pose: &Pose, look: &RobotLook) {
    for block in &look.blocks {
        let solid = solid(block, pose);
        let [r, g, b] = block.color;
        scene.blocks.push(Block {
            solid,
            color: Color32::from_rgb(r, g, b),
            name: block.name.clone(),
        });
    }
}

/// A block of a robot made of parts, for a robot at `pose`.
fn solid(block: &Block3, pose: &Pose) -> Solid {
    let vec3 = |[x, y, z]: [f64; 3]| Vec3::new(x as f32, y as f32, z as f32);
    // Turned with the robot, then moved where it is.
    let turn = |[x, y, z]: [f64; 3]| {
        let turned = Point::new(x, y).rotated(pose.yaw());
        vec3([turned.x, turned.y, z])
    };
    let frame = &block.frame;
    let origin = on_robot(pose, Point::new(frame.origin[0], frame.origin[1]));
    let place = Place {
        origin: vec3([origin.x, origin.y, frame.origin[2]]),
        x: turn(frame.x),
        y: turn(frame.y),
        z: turn(frame.z),
    };
    let form = match block.form {
        Form3::Box { size } => Form::Box { size: vec3(size) },
        Form3::Cylinder { radius, height } => Form::Cylinder {
            radius: radius as f32,
            height: height as f32,
        },
        Form3::Sphere { radius } => Form::Sphere {
            radius: radius as f32,
        },
        Form3::Torus { radius, tube } => Form::Torus {
            radius: radius as f32,
            tube: tube as f32,
        },
        Form3::Pyramid { size } => Form::Pyramid { size: vec3(size) },
        Form3::Cone { radius, height } => Form::Cone {
            radius: radius as f32,
            height: height as f32,
        },
    };
    Solid { form, place }
}

/// The robot of a project without parts: a disc with two wheels, a mark at
/// its front, and its lidar on top.
fn disc_3d(scene: &mut Scene, pose: &Pose, radius: f32, color: Color32) {
    let body_height = radius * 0.6;
    let lidar = (radius * 0.35, radius * 0.3);
    let center = Point::new(pose.position.x, pose.position.y);
    let yaw = pose.yaw() as f32;
    let (sin, cos) = yaw.sin_cos();
    let at = |forward: f32, left: f32, z: f32| {
        Vec3::new(
            center.x as f32 + forward * cos - left * sin,
            center.y as f32 + forward * sin + left * cos,
            z,
        )
    };
    let part = |solid, color, name: &str| Block {
        solid,
        color,
        name: name.to_owned(),
    };
    let wheel = radius * 0.45;
    for side in [1.0, -1.0] {
        scene.blocks.push(part(
            Solid::cuboid(
                at(0.0, side * (radius + 0.012), 0.0),
                Vec3::new(wheel, 0.022, wheel),
                yaw,
            ),
            WHEEL,
            "a wheel",
        ));
    }
    scene.blocks.push(part(
        Solid::cylinder(at(0.0, 0.0, 0.01), radius, body_height - 0.01, Vec3::UP),
        color,
        "the robot",
    ));
    // Shows where it heads.
    scene.blocks.push(part(
        Solid::cuboid(
            at(radius * 0.62, 0.0, body_height),
            Vec3::new(radius * 0.5, radius * 0.22, 0.008),
            yaw,
        ),
        Color32::WHITE,
        "the front of the robot",
    ));
    scene.blocks.push(part(
        Solid::cylinder(at(0.0, 0.0, body_height + 0.01), lidar.0, lidar.1, Vec3::UP),
        LIDAR_BODY,
        "the lidar",
    ));
    scene.blocks.push(part(
        Solid::cuboid(
            at(0.0, 0.0, body_height),
            Vec3::new(lidar.0, lidar.0, 0.01),
            yaw,
        ),
        LIDAR_BODY,
        "the lidar",
    ));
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_map_image_becomes_few_blocks() {
        let rows = [
            "#.....", // top row
            "#.##..", "#.##..", "#...##",
        ];
        let rows: Vec<Vec<bool>> = rows
            .iter()
            .map(|row| row.chars().map(|c| c == '#').collect())
            .collect();
        let grid = Grid::from_rows(&rows, 0.5);
        let mut areas = grid_areas(&grid);
        areas.sort_by_key(|area| (area.row, area.column));
        let area = |column, row, columns, rows| Area {
            column,
            row,
            columns,
            rows,
        };
        // Rows count from the bottom: the left wall is one block, the
        // square another, the bottom right run a third.
        assert_eq!(
            areas,
            [area(0, 0, 1, 4), area(4, 0, 2, 1), area(2, 1, 2, 2)]
        );
    }

    #[test]
    fn the_world_and_the_robot_become_blocks() {
        let world = World::parse(
            "size: [8, 6]\nboxes: [{ center: [3, 2], size: [1, 0.5], angle: 0.5 }]\n\
             cylinders: [{ center: [5, 4], radius: 0.4 }]\nwalls: [[[2, 6], [2, 5]]]\n",
            std::path::Path::new("room.yaml"),
            std::path::Path::new("."),
        )
        .unwrap();
        let blocks = world_blocks(&world);
        let names: Vec<&str> = blocks.iter().map(|block| block.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "wall, 8.00 m",
                "wall, 6.00 m",
                "wall, 8.00 m",
                "wall, 6.00 m",
                "wall, 1.00 m",
                "box, 1.00 × 0.50 m",
                "cylinder, radius 0.40 m"
            ]
        );
        assert_eq!(
            blocks[5].solid,
            Solid::cuboid(
                Vec3::new(3.0, 2.0, 0.0),
                Vec3::new(1.0, 0.5, OBSTACLE_HEIGHT),
                0.5
            )
        );

        // Not running: the robot waits at the start, in gray, and its lidar
        // shows nothing.
        let sim = SimInfo {
            world,
            robot_radius: 0.15,
            robot: None,
            topics: kodora_sim::RobotTopics::default(),
        };
        let mut scene = Scene::default();
        robot_3d(&mut scene, &sim, &Latest::default());
        let robot = scene
            .blocks
            .iter()
            .find(|block| block.name == "the robot")
            .unwrap();
        assert_eq!(robot.color, OBSTACLE);
        assert!(scene.lines.is_empty() && scene.dots.is_empty());
    }

    #[test]
    fn a_robot_made_of_parts_is_drawn_from_its_blocks() {
        use kodora_sim::{RobotTopics, ScanTopic};
        let world = World::parse(
            "size: [4, 4]\n",
            std::path::Path::new("room.yaml"),
            std::path::Path::new("."),
        )
        .unwrap();
        use kodora_sim::Frame3;
        let block = |name: &str, form, frame| Block3 {
            name: name.to_owned(),
            form,
            frame,
            color: [10, 20, 30],
        };
        let sim = SimInfo {
            world,
            robot_radius: 0.15,
            robot: Some(RobotLook {
                footprint: vec![
                    Point::new(-0.1, -0.1),
                    Point::new(0.15, -0.1),
                    Point::new(0.15, 0.1),
                    Point::new(-0.1, 0.1),
                ],
                blocks: vec![
                    block(
                        "plate",
                        Form3::Box {
                            size: [0.2, 0.1, 0.02],
                        },
                        Frame3::standing([0.1, 0.0, 0.04], 0.0),
                    ),
                    block(
                        "wheel",
                        Form3::Cylinder {
                            radius: 0.03,
                            height: 0.02,
                        },
                        Frame3::along([0.0, 0.09, 0.03], [0.0, 1.0, 0.0]),
                    ),
                ],
                ..RobotLook::default()
            }),
            topics: RobotTopics {
                scans: vec![ScanTopic {
                    topic: "/front".to_owned(),
                    at: Point::new(0.05, 0.0),
                    yaw: 0.0,
                    height: 0.12,
                    moved_by: Vec::new(),
                    frame: Frame3::default(),
                }],
                ranges: Vec::new(),
                odom: None,
                joints: None,
                still: false,
            },
        };
        // The robot at (2, 3), facing +y: its front is +y, its left -x.
        let pose = Pose::planar(2.0, 3.0, std::f64::consts::FRAC_PI_2);
        let scan = LaserScan {
            angle_min: -1.0,
            angle_max: 1.0,
            range_min: 0.1,
            range_max: 5.0,
            ranges: vec![1.0, 1.0, f64::INFINITY],
        };
        let latest = Latest {
            pose: Some(pose),
            scans: vec![Some((pose, scan))],
            ..Latest::default()
        };
        let mut scene = Scene::default();
        robot_3d(&mut scene, &sim, &latest);
        let close = |a: Vec3, b: Vec3| (a - b).length() < 1e-5;

        let names: Vec<&str> = scene.blocks.iter().map(|b| b.name.as_str()).collect();
        assert_eq!(names, ["plate", "wheel"]);
        let plate = scene.blocks[0].solid;
        assert_eq!(
            plate.form,
            Form::Box {
                size: Vec3::new(0.2, 0.1, 0.02)
            }
        );
        assert!(
            close(plate.place.origin, Vec3::new(2.0, 3.1, 0.04)),
            "{plate:?}"
        );
        // Its front points where the robot heads.
        assert!(close(plate.place.x, Vec3::new(0.0, 1.0, 0.0)), "{plate:?}");
        // The wheel's axle turns with the robot: along -x, its base on the
        // inner side.
        let wheel = scene.blocks[1].solid;
        assert!(close(wheel.place.z, Vec3::new(-1.0, 0.0, 0.0)), "{wheel:?}");
        assert!(
            close(wheel.place.origin, Vec3::new(1.91, 3.0, 0.03)),
            "{wheel:?}"
        );

        // The rays start at the lidar, in its plane; a ray that saw nothing
        // is not drawn.
        assert_eq!(scene.lines.len(), 2);
        for &(start, end, _) in &scene.lines {
            assert!(close(start, Vec3::new(2.0, 3.05, 0.12)), "{start:?}");
            assert!((end.z - 0.12).abs() < 1e-6);
        }
        // The first ray, 1 rad to the right of the front.
        let first = scene.lines[0].1;
        let expected = Point::new(2.0, 3.05) + Point::from_angle(std::f64::consts::FRAC_PI_2 - 1.0);
        assert!(
            close(first, Vec3::new(expected.x as f32, expected.y as f32, 0.12)),
            "{first:?}"
        );
    }
}

//! The Graph tab: the nodes, and the topics they publish and listen to.

use std::collections::{BTreeMap, HashMap};
use std::sync::Arc;

use eframe::egui::{
    self, Align2, Color32, CornerRadius, FontId, Galley, Painter, Pos2, Rect, Sense, Shape, Stroke,
    StrokeKind, Vec2, epaint::CubicBezierShape, pos2, vec2,
};
use kodora_core::graph::{NodeInfo, TopicSummary};

use crate::layout::{self, Item, Layout};
use crate::style::MUTED;
use crate::watch::TopicWatch;

const NODE_FILL: Color32 = Color32::from_rgb(44, 66, 102);
const NODE_STROKE: Color32 = Color32::from_rgb(92, 136, 200);
const TOPIC_FILL: Color32 = Color32::from_rgb(42, 45, 52);
const TOPIC_STROKE: Color32 = Color32::from_rgb(100, 106, 118);
const ARROW: Color32 = Color32::from_rgb(120, 126, 138);
const SELECTED: Color32 = Color32::from_rgb(255, 255, 255);

/// Width of a column of the graph, in points.
const COLUMN_WIDTH: (f32, f32) = (150.0, 240.0);
/// Height of a row, in points.
const ROW_HEIGHT: (f32, f32) = (48.0, 72.0);
const PADDING: Vec2 = vec2(10.0, 5.0);

/// What the user asked for by clicking in the graph.
#[derive(Debug, Clone, PartialEq)]
pub enum GraphAction {
    /// Show the messages of this topic.
    OpenTopic(String),
}

#[derive(Default)]
pub struct GraphTab {
    shape: layout::Shape,
    layout: Layout,
    /// How far the user dragged each box from its place.
    moved: HashMap<Item, Vec2>,
}

/// A box, ready to be drawn.
struct Drawn {
    rect: Rect,
    title: Arc<Galley>,
    subtitle: Arc<Galley>,
    fill: Color32,
    stroke: Stroke,
    corner: CornerRadius,
    hover: String,
}

impl GraphTab {
    pub fn show(
        &mut self,
        ui: &mut egui::Ui,
        nodes: &[NodeInfo],
        summaries: &[TopicSummary],
        watch: &TopicWatch,
    ) -> Option<GraphAction> {
        let shape = layout::shape(nodes);
        if shape != self.shape {
            self.layout = layout::layout(&shape);
            self.shape = shape;
            // Boxes that are still there stay where the user put them.
            let places = &self.layout.places;
            self.moved.retain(|item, _| places.contains_key(item));
        }

        let area = ui.available_rect_before_wrap();
        let background = ui.allocate_rect(area, Sense::click());
        if background.double_clicked() {
            self.moved.clear();
        }
        let painter = ui.painter_at(area);
        if nodes.is_empty() {
            painter.text(
                area.center(),
                Align2::CENTER_CENTER,
                "No node is running yet.",
                FontId::proportional(16.0),
                MUTED,
            );
            return None;
        }

        let text = ui.visuals().strong_text_color();
        let infos: BTreeMap<&str, &NodeInfo> = nodes
            .iter()
            .map(|node| (node.name.as_str(), node))
            .collect();
        let topics: BTreeMap<&str, &TopicSummary> = summaries
            .iter()
            .map(|summary| (summary.topic.as_str(), summary))
            .collect();
        let centers = self.centers(area);
        let mut boxes: BTreeMap<&Item, Drawn> = BTreeMap::new();
        for (item, center) in &centers {
            let drawn = match item {
                Item::Node(name) => {
                    let program = infos.get(name.as_str()).map_or("", |info| &info.program);
                    Drawn::new(
                        &painter,
                        *center,
                        (name, text),
                        program,
                        (NODE_FILL, NODE_STROKE, CornerRadius::same(4)),
                        node_hover(name, infos.get(name.as_str()).copied()),
                    )
                }
                Item::Topic(topic) => {
                    let summary = topics.get(topic.as_str()).copied();
                    let types = summary.map(TopicSummary::type_names).unwrap_or_default();
                    let types: Vec<&str> = types.into_iter().collect();
                    let rate = watch.rate(topic).text();
                    Drawn::new(
                        &painter,
                        *center,
                        (topic, text),
                        &format!("{} · {rate}", types.join(" ≠ ")),
                        (TOPIC_FILL, TOPIC_STROKE, CornerRadius::same(12)),
                        topic_hover(topic, summary),
                    )
                }
            };
            boxes.insert(item, drawn);
        }

        for edge in &self.layout.edges {
            if let (Some(from), Some(to)) = (boxes.get(&edge.from), boxes.get(&edge.to)) {
                draw_arrow(&painter, from.rect, to.rect, self.layout.goes_back(edge));
            }
        }

        let mut action = None;
        let mut dragged: Vec<(Item, Vec2)> = Vec::new();
        for (item, drawn) in &boxes {
            let id = ui.scope_id().with(("graph", *item));
            let response = ui
                .interact(drawn.rect, id, Sense::click_and_drag())
                .on_hover_text(&drawn.hover);
            if response.dragged() {
                dragged.push(((*item).clone(), response.drag_delta()));
            }
            if response.clicked()
                && let Item::Topic(topic) = item
            {
                action = Some(GraphAction::OpenTopic(topic.clone()));
            }
            let stroke = if response.hovered() {
                Stroke::new(drawn.stroke.width, SELECTED)
            } else {
                drawn.stroke
            };
            drawn.paint(&painter, stroke);
        }
        for (item, delta) in dragged {
            *self.moved.entry(item).or_default() += delta;
        }

        painter.text(
            area.left_bottom() + vec2(8.0, -8.0),
            Align2::LEFT_BOTTOM,
            "drag a box to move it · double-click to tidy up · click a topic to see its messages",
            FontId::proportional(12.0),
            MUTED,
        );
        action
    }

    /// The center of each box on the screen.
    fn centers(&self, area: Rect) -> BTreeMap<Item, Pos2> {
        let layout = &self.layout;
        let columns = layout.columns.max(1) as f32;
        let tallest = layout
            .places
            .values()
            .map(|place| place.row.abs())
            .fold(0.0, f32::max);
        let column_width = (area.width() / columns).clamp(COLUMN_WIDTH.0, COLUMN_WIDTH.1);
        let row_height = (area.height() / (2.0 * tallest + 2.0)).clamp(ROW_HEIGHT.0, ROW_HEIGHT.1);
        let left = area.center().x - column_width * columns / 2.0;
        layout
            .places
            .iter()
            .map(|(item, place)| {
                let center = pos2(
                    left + (place.column as f32 + 0.5) * column_width,
                    area.center().y + place.row * row_height,
                );
                let moved = self.moved.get(item).copied().unwrap_or_default();
                (item.clone(), center + moved)
            })
            .collect()
    }
}

impl Drawn {
    fn new(
        painter: &Painter,
        center: Pos2,
        (title, color): (&str, Color32),
        subtitle: &str,
        (fill, stroke, corner): (Color32, Color32, CornerRadius),
        hover: String,
    ) -> Self {
        let title = painter.layout_no_wrap(title.to_owned(), FontId::proportional(14.0), color);
        let subtitle =
            painter.layout_no_wrap(subtitle.to_owned(), FontId::proportional(11.0), MUTED);
        let size = vec2(
            title.size().x.max(subtitle.size().x),
            title.size().y + subtitle.size().y,
        ) + 2.0 * PADDING;
        Self {
            rect: Rect::from_center_size(center, size),
            title,
            subtitle,
            fill,
            stroke: Stroke::new(1.5, stroke),
            corner,
            hover,
        }
    }

    fn paint(&self, painter: &Painter, stroke: Stroke) {
        painter.rect_filled(self.rect, self.corner, self.fill);
        painter.rect_stroke(self.rect, self.corner, stroke, StrokeKind::Inside);
        let top = self.rect.center_top() + vec2(0.0, PADDING.y);
        let title_at = top - vec2(self.title.size().x / 2.0, 0.0);
        painter.galley(title_at, Arc::clone(&self.title), MUTED);
        let subtitle_at = top + vec2(-self.subtitle.size().x / 2.0, self.title.size().y);
        painter.galley(subtitle_at, Arc::clone(&self.subtitle), MUTED);
    }
}

/// An arrow from one box to another: from right to left, or, when it goes
/// back (closing a loop), a curve below the boxes.
fn draw_arrow(painter: &Painter, from: Rect, to: Rect, goes_back: bool) {
    let stroke = Stroke::new(1.5, ARROW);
    let (start, end, control_start, control_end, direction) = if goes_back {
        let (start, end) = (from.center_bottom(), to.center_bottom());
        let depth = vec2(0.0, 40.0 + 0.15 * (start.x - end.x).abs());
        (start, end, start + depth, end + depth, vec2(0.0, -1.0))
    } else {
        let (start, end) = (from.right_center(), to.left_center());
        let pull = vec2(((end.x - start.x) / 2.0).max(30.0), 0.0);
        (start, end, start + pull, end - pull, vec2(1.0, 0.0))
    };
    painter.add(CubicBezierShape::from_points_stroke(
        [start, control_start, control_end, end],
        false,
        Color32::TRANSPARENT,
        stroke,
    ));
    // The head of the arrow.
    let back = end - direction * 8.0;
    let side = vec2(-direction.y, direction.x) * 4.5;
    painter.add(Shape::convex_polygon(
        vec![end, back + side, back - side],
        ARROW,
        Stroke::NONE,
    ));
}

fn node_hover(name: &str, info: Option<&NodeInfo>) -> String {
    let Some(info) = info else {
        return format!("node `{name}`");
    };
    let mut text = format!("node `{name}`: {} (pid {})", info.program, info.pid);
    if !info.services.is_empty() {
        let services: Vec<&str> = info.services.iter().map(|s| s.name.as_str()).collect();
        text.push_str(&format!("\nservices: {}", services.join(", ")));
    }
    if !info.params.is_empty() {
        let params: Vec<&str> = info.params.keys().map(String::as_str).collect();
        text.push_str(&format!("\nparameters: {}", params.join(", ")));
    }
    text
}

fn topic_hover(topic: &str, summary: Option<&TopicSummary>) -> String {
    let Some(summary) = summary else {
        return topic.to_owned();
    };
    let names = |entries: &[(String, kodora_core::graph::TopicInfo)]| {
        if entries.is_empty() {
            return String::from("nobody");
        }
        let names: Vec<String> = entries
            .iter()
            .map(|(node, info)| format!("{node} ({})", info.type_name))
            .collect();
        names.join(", ")
    };
    format!(
        "{topic}\npublished by: {}\nlistened to by: {}",
        names(&summary.publishers),
        names(&summary.subscribers)
    )
}

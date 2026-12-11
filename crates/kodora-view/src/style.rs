//! Colors shared by the tabs.

use eframe::egui::Color32;

/// Secondary text: hints, legends, units.
pub const MUTED: Color32 = Color32::from_rgb(150, 155, 165);
/// Something works: connected, data flowing.
pub const GOOD: Color32 = Color32::from_rgb(90, 200, 120);
/// A warning of `kd run`, or a topic that nobody publishes.
pub const WARNING: Color32 = Color32::from_rgb(255, 180, 70);
/// An error: a crash, a type mismatch.
pub const ERROR: Color32 = Color32::from_rgb(255, 110, 110);
/// The fill of the main button of a screen.
pub const ACCENT: Color32 = Color32::from_rgb(40, 100, 170);

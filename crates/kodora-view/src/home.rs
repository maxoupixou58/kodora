//! The home screen of the app: create a project from a template, open
//! one, or pick a recent one. No terminal needed.

use std::path::{Path, PathBuf};

use eframe::egui::{self, RichText};
use kodora_project::config::FILE_NAME;
use kodora_project::new::{self, Template};
use kodora_project::places;
use kodora_project::recent::Recent;

use crate::style::{ACCENT, ERROR, MUTED};

/// The size of the main buttons, easy to hit.
const BUTTON: egui::Vec2 = egui::vec2(160.0, 28.0);

/// What the home screen asks of the app.
pub enum HomeAction {
    /// Open the project in this folder.
    Open(PathBuf),
}

pub struct Home {
    template: Template,
    /// Name of the new project (its folder).
    name: String,
    /// Where the new project goes.
    location: String,
    problem: Option<String>,
}

impl Default for Home {
    fn default() -> Self {
        let location = places::default_projects_dir();
        Self {
            template: Template::MobileRobot,
            name: free_name(&location),
            location: location.display().to_string(),
            problem: None,
        }
    }
}

impl Home {
    pub fn show(&mut self, ui: &mut egui::Ui, recent: &mut Recent) -> Option<HomeAction> {
        let mut action = None;
        egui::CentralPanel::default().show(ui, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                ui.add_space(8.0);
                ui.label(RichText::new("Kodora").size(32.0).strong());
                ui.colored_label(
                    MUTED,
                    format!("Robots, simply · version {}", kodora_core::VERSION),
                );
                ui.add_space(16.0);
                ui.columns(2, |columns| {
                    action = action.take().or(self.new_project(&mut columns[0]));
                    action = action.take().or(self.open_project(&mut columns[1], recent));
                });
            });
        });
        action
    }

    /// Create a project: a template, a name, a place.
    fn new_project(&mut self, ui: &mut egui::Ui) -> Option<HomeAction> {
        ui.heading("New project");
        ui.add_space(4.0);
        for template in Template::ALL {
            let title = RichText::new(template.title()).strong();
            ui.radio_value(&mut self.template, template, title);
            ui.indent(template.title(), |ui| {
                ui.colored_label(MUTED, template.description());
            });
            ui.add_space(4.0);
        }
        ui.add_space(8.0);
        egui::Grid::new("new_project")
            .num_columns(2)
            .show(ui, |ui| {
                ui.label("Name");
                ui.text_edit_singleline(&mut self.name);
                ui.end_row();
                ui.label("In");
                ui.horizontal(|ui| {
                    // The rest of the column, but the button.
                    let width = (ui.available_width() - 90.0).max(160.0);
                    ui.add(egui::TextEdit::singleline(&mut self.location).desired_width(width));
                    if ui.button("Browse…").clicked()
                        && let Some(folder) = rfd::FileDialog::new()
                            .set_title("Where to create the project")
                            .set_directory(&self.location)
                            .pick_folder()
                    {
                        self.location = folder.display().to_string();
                    }
                });
                ui.end_row();
            });
        ui.add_space(8.0);
        let mut action = None;
        // In a row, so that the button is not as wide as the column.
        let create = ui.horizontal(|ui| {
            let text = RichText::new("Create the project").strong();
            ui.add(egui::Button::new(text).fill(ACCENT).min_size(BUTTON))
        });
        if create.inner.clicked() {
            let folder = Path::new(self.location.trim()).join(self.name.trim());
            let source = new::kodora_source_from_env();
            match new::create(&folder, self.template, source.as_deref()) {
                Ok(_) => {
                    self.problem = None;
                    action = Some(HomeAction::Open(folder));
                }
                Err(err) => self.problem = Some(err.to_string()),
            }
        }
        if let Some(problem) = &self.problem {
            ui.colored_label(ERROR, problem);
        }
        action
    }

    /// Open a project: from its folder, or from the recent ones.
    fn open_project(&mut self, ui: &mut egui::Ui, recent: &mut Recent) -> Option<HomeAction> {
        ui.heading("Open");
        ui.add_space(4.0);
        let mut action = None;
        let open =
            ui.horizontal(|ui| ui.add(egui::Button::new("Open a project…").min_size(BUTTON)));
        if open.inner.clicked()
            && let Some(folder) = rfd::FileDialog::new()
                .set_title("Open a robot project (the folder of its robot.yaml)")
                .set_directory(&self.location)
                .pick_folder()
        {
            if folder.join(FILE_NAME).is_file() {
                action = Some(HomeAction::Open(folder));
            } else {
                self.problem = Some(format!(
                    "{} has no {FILE_NAME}: choose the folder of a robot project",
                    folder.display()
                ));
            }
        }
        ui.add_space(12.0);
        let projects = recent.projects();
        if projects.is_empty() {
            ui.colored_label(MUTED, "The projects you open will be listed here.");
        } else {
            ui.label(RichText::new("Recent projects").strong());
        }
        for project in projects {
            ui.horizontal(|ui| {
                let name = project
                    .file_name()
                    .map(|name| name.to_string_lossy().into_owned())
                    .unwrap_or_default();
                if ui.button(RichText::new(name).strong()).clicked() {
                    action = Some(HomeAction::Open(project.clone()));
                }
                ui.colored_label(MUTED, project.display().to_string());
                if ui
                    .small_button("✕")
                    .on_hover_text("remove from the list (the project stays)")
                    .clicked()
                {
                    recent.remove(&project);
                }
            });
        }
        action
    }
}

/// `my_robot`, or `my_robot_2`… if that folder is already taken in
/// `location`.
fn free_name(location: &Path) -> String {
    (1..)
        .map(|n| match n {
            1 => "my_robot".to_owned(),
            n => format!("my_robot_{n}"),
        })
        .find(|name| !location.join(name).exists())
        .unwrap_or_else(|| "my_robot".to_owned())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_proposed_name_is_free() {
        let tmp = tempfile::tempdir().unwrap();
        assert_eq!(free_name(tmp.path()), "my_robot");
        std::fs::create_dir(tmp.path().join("my_robot")).unwrap();
        std::fs::create_dir(tmp.path().join("my_robot_2")).unwrap();
        assert_eq!(free_name(tmp.path()), "my_robot_3");
    }
}

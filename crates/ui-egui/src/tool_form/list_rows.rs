//! A form's list of named rows ([`Control::List`](super::Control::List)): picked by a click, taken
//! away by a cross, and dragged onto one another where they form a tree.
use solidcraft_ui_intent::form::{ListAct, ListRow};

use crate::ui_kit;

/// A row on its way to another of the same list.
#[derive(Clone)]
struct Carried {
    list: String,
    row: usize,
}

pub(super) fn show(ui: &mut egui::Ui, id: &str, rows: &[ListRow], remove: &str, loose: Option<&str>) -> Option<ListAct> {
    let t = solidcraft_theme::Tokens::get();
    let mut act = None;
    let carried = egui::DragAndDrop::payload::<Carried>(ui.ctx()).filter(|c| c.list == id && loose.is_some());
    let key = ui.scope_id().with(id);
    for (i, row) in rows.iter().enumerate() {
        let target = format!("dialog:list:{id}:{i}:remove");
        let action = ui_kit::TreeAction { icon: "close", hover_only: false, label: remove, reason: None, target: &target };
        let shown = ui_kit::Row {
            depth: row.depth,
            compact: true,
            label: &row.label,
            name: true,
            secondary: &row.detail,
            selected: row.selected,
            dim: row.faint,
            actions: std::slice::from_ref(&action),
            ..Default::default()
        };
        let out = ui_kit::tree_row(ui, key.with(i), &shown);
        if let Some(r) = out.rect {
            crate::scenario::publish_target(&format!("dialog:list:{id}:{i}"), r.with_max_x(r.center().x));
        }
        if out.actions.iter().any(egui::Response::clicked) {
            act = Some(ListAct::Remove(i));
        } else if out.clicked {
            act = Some(ListAct::Pick(i));
        } else if let Some(at) = out.secondary {
            act = Some(ListAct::Menu(i, at.into()));
        }
        let Some(resp) = out.resp.filter(|_| loose.is_some()) else { continue };
        if resp.drag_started() {
            egui::DragAndDrop::set_payload(ui.ctx(), Carried { list: id.to_owned(), row: i });
        }
        if carried.as_ref().is_some_and(|c| c.row != i) && out.hovered {
            ui.painter().rect_stroke(resp.rect, t.radius_sm, egui::Stroke::new(1.5, t.accent), egui::StrokeKind::Inside);
        }
        if let Some(c) = resp.dnd_release_payload::<Carried>().filter(|c| c.list == id && c.row != i) {
            act = Some(ListAct::Under(c.row, Some(i)));
        }
    }
    if let (Some(_), Some(text)) = (carried, loose) {
        let (rect, resp) = ui.allocate_exact_size(egui::vec2(ui.available_width(), t.control_height), egui::Sense::hover());
        let over = ui.rect_contains_pointer(rect);
        ui.painter().rect_stroke(rect, t.radius_sm, egui::Stroke::new(1.0, if over { t.accent } else { t.border }), egui::StrokeKind::Inside);
        ui.painter().text(rect.center(), egui::Align2::CENTER_CENTER, text, egui::FontId::proportional(t.font_label), t.text_dim);
        crate::scenario::publish_handle(&format!("dialog:list:{id}:loose"), rect.center());
        if let Some(c) = resp.dnd_release_payload::<Carried>().filter(|c| c.list == id) {
            act = Some(ListAct::Under(c.row, None));
        }
    }
    act
}

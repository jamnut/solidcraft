//! Copy and paste of Curve/Lattice Deform's guide curves and pivots: the menu a right-click on
//! one opens, in the dialog's lists or in the view, and the question before a curve's pivots are
//! replaced. What was copied lasts as long as the dialog.
//!
//! A pivot's direction is measured from the sketch's plane and to the left of the curve, and its
//! twist round the curve away from the pivot. So on a second wing the same values bend up or down
//! alike, but sideways and round the curve the other way: [`How::Mirrored`] makes the mirror image.
use egui::Pos2;
use solidcraft_engine::doc::LatticePivot;

use crate::SolveApp;
use crate::context_menu::{RenameWhat, Target, act};
use crate::dialogs::Kind;
use crate::dialogs_lattice::{LatticeBody, grid};
use crate::lattice_curves::{Curve, shape};
use crate::ui_kit::{Action, Confirm, Item, Tone};

/// Pivots nearer than this along the curve are at the same position, as the dialog shows it.
const SAME: f64 = 0.005;

#[derive(Clone, Debug)]
pub(crate) struct Copied {
    from: Curve,
    pivots: Vec<LatticePivot>,
    /// A curve was copied, not one pivot of it.
    whole: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum How {
    /// The same values.
    Same,
    /// The mirror image, as on the other of two wings.
    Mirrored,
    /// The mirror image with every turn the other way: one wing up, the other down.
    Inverse,
}

/// The curve pasted on, as the one copied from sees it.
#[derive(Clone, Copy, Debug, Default)]
struct Onto {
    /// The one copied from, or this one, is attached to a curve: its parts always move to the end.
    from_attached: bool,
    attached: bool,
    /// It is drawn the other way round: out from the middle, say, where the other one is drawn in.
    reversed: bool,
}

fn pasted(p: &LatticePivot, how: How, onto: Onto) -> LatticePivot {
    let mut q = p.clone();
    if how == How::Same {
        return q;
    }
    let was = p.to_start && !onto.from_attached;
    let now = !onto.attached && was != onto.reversed;
    if was != now {
        q.at = ((1.0 - p.at) * 1000.0).round() / 1000.0;
    }
    q.to_start = now;
    // Left of the curve is left seen outwards only while the part moves to the end. (No minus zero.)
    q.direction = if was == now { 0.0 - p.direction } else { p.direction };
    if how == How::Inverse {
        q.amount = 0.0 - p.amount;
    } else {
        q.twist = 0.0 - p.twist;
    }
    q
}

fn lattice(app: &SolveApp) -> Option<&LatticeBody> {
    app.dialog.as_ref().and_then(|d| if let Kind::LatticeBody(k) = &d.kind { Some(&**k) } else { None })
}

/// The curve and the pivot a menu is about, while they are there.
fn place(k: &LatticeBody, target: &Target) -> Option<(usize, Option<usize>)> {
    let (i, j) = match *target {
        Target::LatticeCurve { curve } => (curve, None),
        Target::LatticePivot { curve, pivot } => (curve, Some(pivot)),
        _ => return None,
    };
    let c = k.curves.get(i)?;
    j.is_none_or(|j| j < c.pivots.len()).then_some((i, j))
}

pub(crate) fn menu_valid(app: &SolveApp, target: &Target) -> bool {
    lattice(app).is_some_and(|k| place(k, target).is_some())
}

/// A curve goes on another curve, a pivot on a curve or a pivot.
fn can_paste(k: &LatticeBody, i: usize, j: Option<usize>) -> bool {
    k.copied.as_ref().is_some_and(|c| !c.whole || (j.is_none() && !c.from.same(&k.curves[i])))
}

pub(crate) fn menu_items(app: &SolveApp, target: &Target) -> Vec<Item> {
    let Some(k) = lattice(app) else { return Vec::new() };
    let Some((i, j)) = place(k, target) else { return Vec::new() };
    let can = can_paste(k, i, j);
    let paste = |id: &str, label: &str, icon: &str| act(id, label, icon).on(can);
    let mut items = Vec::new();
    if j.is_none() {
        items.extend([act("ui.latticeRename", tr!(app, "ui.lattice.rename"), "rename"), Item::sep()]);
    }
    items.extend([
        act("ui.latticeCopy", tr!(app, "ui.lattice.copy"), "copy"),
        Item::sep(),
        paste("ui.latticePaste", tr!(app, "ui.lattice.paste"), "paste"),
        paste("ui.latticePasteMirrored", tr!(app, "ui.lattice.paste_mirrored"), ""),
        paste("ui.latticePasteInverse", tr!(app, "ui.lattice.paste_inverse"), ""),
    ]);
    items
}

pub(crate) fn curve_name(app: &SolveApp, i: usize) -> String {
    lattice(app).and_then(|k| k.curves.get(i)).map(|c| c.name.clone()).unwrap_or_default()
}

/// Names a curve; a name another one has takes the next free number.
pub(crate) fn rename(app: &mut SolveApp, i: usize, name: &str) {
    let Some(d) = app.dialog.as_mut() else { return };
    let Kind::LatticeBody(k) = &mut d.kind else { return };
    let taken = |n: &str| k.curves.iter().enumerate().any(|(j, c)| j != i && crate::lattice_pose::same_name(&c.name, n));
    let name = if taken(name) { solidcraft_engine::doc::copy_name(name, taken) } else { name.to_string() };
    if i < k.curves.len() {
        k.record(&d.inputs);
        k.curves[i].name = name;
        k.record(&d.inputs);
    }
}

/// Runs an item of the menu.
pub(crate) fn run(app: &mut SolveApp, id: &str, at: Pos2) {
    let target = app.menu.target.clone();
    if id == "ui.latticeRename" {
        if let Some((i, _)) = lattice(app).and_then(|k| place(k, &target)) {
            crate::context_menu::start_rename(app, RenameWhat::LatticeCurve(i), at);
        }
        return;
    }
    let how = match id {
        "ui.latticePaste" => Some(How::Same),
        "ui.latticePasteMirrored" => Some(How::Mirrored),
        "ui.latticePasteInverse" => Some(How::Inverse),
        _ => None,
    };
    if app.applying.is_some() {
        return;
    }
    let Some((i, j)) = lattice(app).and_then(|k| place(k, &target)) else { return };
    match how {
        None => {
            if let Some(Kind::LatticeBody(k)) = app.dialog.as_mut().map(|d| &mut d.kind) {
                let from = k.curves[i].clone();
                let pivots = j.map_or_else(|| from.pivots.clone(), |j| vec![from.pivots[j].clone()]);
                k.copied = Some(Copied { from, pivots, whole: j.is_none() });
            }
        }
        Some(how) => {
            let Some(Kind::LatticeBody(k)) = app.dialog.as_mut().map(|d| &mut d.kind) else { return };
            // Nothing is lost on a curve that was not worked on yet.
            if can_paste(k, i, j) && k.copied.as_ref().is_some_and(|c| c.whole) && !k.curves[i].plain() {
                k.replacing = Some((i, how));
            } else {
                paste(app, i, j, how);
            }
        }
    }
}

fn onto(app: &SolveApp, k: &LatticeBody, from: &Curve, i: usize) -> Onto {
    let to = &k.curves[i];
    let mut out = Onto { from_attached: from.parent.is_some(), attached: to.parent.is_some(), reversed: false };
    if from.same(to) {
        // Onto the same curve: the mirror image is at its other end.
        out.reversed = true;
        return out;
    }
    let Some(d) = app.dialog.as_ref() else { return out };
    let guides = grid(app, k, &d.inputs).map(|g| shape(app, k, &g));
    let (Some(s), Some(j)) = (guides, k.curves.iter().position(|c| c.same(from))) else { return out };
    if let Some(g) = &s.guides {
        // Two mirrored curves are nearest to each other at the same end of both.
        let far = |a: f64, b: f64| g.at(j, a).iter().zip(g.at(i, b)).map(|(p, q)| (p - q) * (p - q)).sum::<f64>();
        out.reversed = far(0.0, 1.0).min(far(1.0, 0.0)) < far(0.0, 0.0).min(far(1.0, 1.0)) * (1.0 - 1e-6);
    }
    out
}

fn paste(app: &mut SolveApp, i: usize, j: Option<usize>, how: How) {
    let Some(k) = lattice(app).filter(|k| i < k.curves.len() && can_paste(k, i, j)) else { return };
    let Some(copied) = k.copied.clone() else { return };
    let onto = onto(app, k, &copied.from, i);
    let new: Vec<LatticePivot> = copied.pivots.iter().map(|p| pasted(p, how, onto)).collect();
    let Some(d) = app.dialog.as_mut() else { return };
    let Kind::LatticeBody(k) = &mut d.kind else { return };
    k.record(&d.inputs);
    let shown = put(&mut k.curves[i].pivots, new, j, copied.whole);
    k.show_curve(Some(i));
    k.pivot = shown;
    k.record(&d.inputs);
}

/// Puts pivots on a curve: in place of all of its own, over the values of pivot `j`, or as another
/// one, unless there is one at the same position. Returns the one to show.
fn put(pivots: &mut Vec<LatticePivot>, mut new: Vec<LatticePivot>, j: Option<usize>, whole: bool) -> usize {
    if whole {
        *pivots = new;
        return 0;
    }
    let Some(mut p) = new.pop() else { return 0 };
    if let Some(old) = j.and_then(|j| pivots.get(j)) {
        p.at = old.at;
    }
    let at = j.or_else(|| pivots.iter().position(|q| (q.at - p.at).abs() < SAME)).filter(|at| *at < pivots.len());
    if let Some(at) = at {
        pivots[at] = p;
        return at;
    }
    pivots.push(p);
    pivots.len() - 1
}

/// Opens the menu asked for in the dialog or the view, and asks before a curve's pivots are
/// replaced. Before the dialog, so Enter and Esc answer the question and not the dialog.
pub(crate) fn show(app: &mut SolveApp, ctx: &egui::Context) {
    // Esc closes the menu alone: the dialog under it would take it too.
    if app.viewport.context_menu.is_some()
        && menu_valid(app, &app.menu.target)
        && ctx.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Escape))
    {
        crate::context_menu::close(app);
        app.esc_handled = true;
    }
    // And the box a curve is renamed in.
    if app.menu.rename.as_ref().is_some_and(|r| matches!(r.what, RenameWhat::LatticeCurve(_))) {
        let gone = lattice(app).is_none();
        if gone || ctx.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Escape)) {
            app.menu.rename = None;
            app.esc_handled |= !gone;
        }
    }
    if let Some(Kind::LatticeBody(k)) = app.dialog.as_mut().map(|d| &mut d.kind)
        && let Some(ask) = k.ask.take()
    {
        crate::lattice_pose::ask(app, ask);
    }
    let Some(Kind::LatticeBody(k)) = app.dialog.as_mut().map(|d| &mut d.kind) else { return };
    if let Some((at, target)) = k.menu.take()
        && let Some((i, j)) = place(k, &target)
    {
        if k.curve != Some(i) {
            k.show_curve(Some(i));
        }
        k.pivot = j.unwrap_or(k.pivot);
        crate::context_menu::open_for(app, at, target);
        return;
    }
    let Some((i, how)) = k.replacing else { return };
    let title = tr!("ui.lattice.replace_title", name = &curve_name(app, i));
    let escape = ctx.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Escape));
    let (closed, action) = Confirm::new(egui::Id::unique("sc_lattice_replace"), "status_warning", &title)
        .tone(Tone::Warning)
        .actions(tr!(app, "ui.lattice.replace"), tr!(app, "ui.cancel"), None)
        .show(ctx, true, |ui| {
            crate::ui_kit::text(ui, tr!("ui.lattice.replace_note"), crate::ui_kit::Text::Report("note", false));
        });
    if !(closed || escape || action != Action::None) {
        return;
    }
    if let Some(Kind::LatticeBody(k)) = app.dialog.as_mut().map(|d| &mut d.kind) {
        k.replacing = None;
    }
    if action == Action::Ok && !escape && !closed {
        paste(app, i, None, how);
    }
}

/// A right-click in the view on a guide curve: its menu. A pivot's own grip takes the click itself.
pub(crate) fn open_menu(app: &mut SolveApp, proj: &crate::viewport::Proj, at: Pos2) -> bool {
    if app.preferences.right_click_confirms {
        return false;
    }
    let Some(d) = app.dialog.as_ref() else { return false };
    let Some(i) = lattice(app).and_then(|k| crate::lattice_curves::hit(app, proj, k, &grid(app, k, &d.inputs)?, at)) else { return false };
    if let Some(Kind::LatticeBody(k)) = app.dialog.as_mut().map(|d| &mut d.kind) {
        k.menu = Some((at, Target::LatticeCurve { curve: i }));
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bent(at: f64, amount: f64, direction: f64, twist: f64) -> LatticePivot {
        LatticePivot { amount, direction, twist, ..LatticePivot::new(at) }
    }

    fn values(p: &LatticePivot) -> (f64, f64, f64, f64, bool) {
        (p.at, p.amount, p.direction, p.twist, p.to_start)
    }

    #[test]
    fn a_pivot_is_mirrored_and_inverted() {
        let p = bent(0.2, 60.0, 30.0, 15.0);
        let plain = Onto::default();
        assert_eq!(pasted(&p, How::Same, Onto { reversed: true, ..plain }), p);
        assert_eq!(values(&pasted(&p, How::Mirrored, plain)), (0.2, 60.0, -30.0, -15.0, false));
        assert_eq!(values(&pasted(&p, How::Inverse, plain)), (0.2, -60.0, -30.0, 15.0, false));
        // Drawn the other way round the part lies towards the start, and left is right.
        let back = Onto { reversed: true, ..plain };
        let q = pasted(&p, How::Mirrored, back);
        assert_eq!(values(&q), (0.8, 60.0, 30.0, -15.0, true));
        assert_eq!(pasted(&q, How::Mirrored, back), p, "and back again");
        // An attached curve starts where it is attached, however it is drawn.
        assert_eq!(values(&pasted(&p, How::Mirrored, Onto { attached: true, reversed: true, ..plain })), (0.2, 60.0, -30.0, -15.0, false));
    }

    /// Wings on either side, drawn out from the middle or both from left to right: the mirrored
    /// pivot takes every point to the mirror image of where the other one takes its own.
    #[test]
    fn a_mirrored_wing_is_the_mirror_image() {
        use solidcraft_kernel::services::lattice::{Guide, LatticeOptions, Pivot, lattice_guides};
        let made = |p: &LatticePivot| Pivot {
            at: p.at,
            amount: p.amount.to_radians(),
            twist: p.twist.to_radians(),
            scale: p.scales(),
            direction: p.direction.to_radians(),
            hinge: p.hinge,
            to_start: p.to_start,
        };
        let guides = |points: [[f64; 3]; 2], p: &LatticePivot| {
            let g = Guide { points: points.to_vec(), up: [0.0, 0.0, 1.0], parent: None, pivots: vec![made(p)] };
            lattice_guides(&LatticeOptions {
                min: [-50.0, -10.0, -5.0],
                max: [50.0, 10.0, 5.0],
                counts: [5; 3],
                moves: Vec::new(),
                guides: vec![g],
                tolerance: 0.01,
            })
            .unwrap()
        };
        let p = LatticePivot { scale: 0.7, ..bent(0.25, 70.0, 35.0, 40.0) };
        let right = guides([[10.0, 0.0, 0.0], [50.0, 0.0, 0.0]], &p);
        for (points, reversed) in [([[-10.0, 0.0, 0.0], [-50.0, 0.0, 0.0]], false), ([[-50.0, 0.0, 0.0], [-10.0, 0.0, 0.0]], true)] {
            let onto = Onto { reversed, ..Onto::default() };
            let left = guides(points, &pasted(&p, How::Mirrored, onto));
            let over = guides(points, &pasted(&p, How::Inverse, onto));
            for at in [[45.0, 3.0, 2.0], [30.0, -4.0, 1.0], [12.0, 5.0, -2.0]] {
                let (a, b) = (right.carry(at), left.carry([-at[0], at[1], at[2]]));
                assert!((a[0] + b[0]).abs() < 1e-6 && (a[1] - b[1]).abs() < 1e-6 && (a[2] - b[2]).abs() < 1e-6, "{at:?}: {a:?} {b:?}");
            }
            // On the curve itself the inverse goes the other way, up for down and back for forth.
            let (a, b) = (right.carry([50.0, 0.0, 0.0]), over.carry([-50.0, 0.0, 0.0]));
            assert!(a[2] > 5.0 && b[2] < -5.0 && a[1] * b[1] < 0.0 && (a[0] + b[0]).abs() < 1.0, "{a:?} {b:?}");
        }
    }

    #[test]
    fn a_pivot_goes_where_it_is_pasted() {
        let new = bent(0.3, 50.0, 0.0, 0.0);
        let mut to = vec![bent(0.5, 10.0, 0.0, 0.0)];
        assert_eq!(put(&mut to, vec![new.clone()], None, false), 1, "another one");
        to[1].amount = 5.0;
        assert_eq!((put(&mut to, vec![new.clone()], None, false), to.len()), (1, 2), "over the one at its position");
        assert_eq!(to[1], new);
        assert_eq!(put(&mut to, vec![new.clone()], Some(0), false), 0);
        assert_eq!((to[0].at, to[0].amount, to.len()), (0.5, 50.0, 2), "all but the position");
        put(&mut to, vec![new.clone()], None, true);
        assert_eq!(to, [new]);
    }
}

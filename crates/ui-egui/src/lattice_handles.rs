//! Curve/Lattice Deform in the view: the lattice's points and lines, picked by a click
//! (Shift adds, Ctrl or Cmd toggles) or by the view's own box or lasso, and one gizmo on the picked
//! points that does all three: arrows, squares and the ball move, rings turn, and the small squares
//! past the arrows scale, one direction each, with a larger one that scales all three. One point
//! alone has nothing to turn or scale, so only the arrows show.
use cad_geom::dimension::{screen_along, screen_distance, screen_unit};
use cad_values::Vec3;
use egui::{Pos2, Rect, Sense, Stroke, StrokeKind, Vec2, vec2};
use solidcraft_kernel::services::deform_place::{components, scaled_about};
use solidcraft_theme::Tokens;

use crate::SolveApp;
use crate::dialogs::{Dialog, Kind};
use crate::dialogs_lattice::{Drag, Grid, LatticeBody, grid};
use crate::gizmo::{self, Change, Triad};
use crate::lattice_curves::{self, screen, shape};
use crate::selection::SelInput;
use crate::ui_kit::BackingTooltipExt as _;
use crate::viewport::{Hit, Proj};

/// How near a point a press takes it, on screen.
pub(crate) const REACH: f32 = 9.0;
/// Hits from here on are guide curves, those below the lattice's points.
const CURVE: usize = 1 << 20;
/// How far out the scale squares sit, in lengths of an arrow.
const OUT: f64 = 1.22;
/// Where the square for all three directions sits from the middle, on screen.
const ALL_AT: Vec2 = vec2(112.0, 112.0);
/// Half the scale squares' size.
const HALF: f32 = 5.0;

fn lattice(d: &Dialog) -> Option<&LatticeBody> {
    match &d.kind {
        Kind::LatticeBody(k) => Some(k),
        _ => None,
    }
}

/// The clicks and boxes in the view go to the lattice's points.
pub(crate) fn active(app: &SolveApp) -> bool {
    app.applying.is_none() && app.dialog.as_ref().is_some_and(|d| lattice(d).is_some_and(|k| k.click == 0 && grid(app, k, &d.inputs).is_some()))
}

fn positions(k: &LatticeBody, base: &[Vec3]) -> Vec<Vec3> {
    base.iter().zip(&k.moves).map(|(r, m)| *r + Vec3::new(m[0], m[1], m[2])).collect()
}

/// Which points lie on a side of the lattice that faces the eye. The others are drawn small and
/// faint, or hundreds of points would hide the shape.
fn facing(proj: &Proj, g: &Grid) -> Vec<bool> {
    (0..g.rest.len())
        .map(|i| {
            let Some(at) = proj.to_screen(g.rest[i]) else { return false };
            let view = proj.ray(at).1;
            let v = [view.x, view.y, view.z];
            let place = g.place(i);
            (0..3).any(|a| (place[a] == 0 && v[a] > 1e-6) || (place[a] + 1 == g.counts[a] && v[a] < -1e-6))
        })
        .collect()
}

/// The point under `pos`: of those within reach the nearest to the pointer, and of points that lie
/// on one another there the nearest to the eye. A faint one has to be met more closely.
pub(crate) fn hit(app: &SolveApp, proj: &Proj, pos: Pos2) -> Option<usize> {
    if !proj.rect.contains(pos) || crate::shell::covered(app, pos) {
        return None;
    }
    let d = app.dialog.as_ref()?;
    let k = lattice(d)?;
    let g = grid(app, k, &d.inputs)?;
    let point = if k.hide { None } else { at(proj, k, &g, &shape(app, k, &g).base, pos) };
    point.or_else(|| lattice_curves::hit(app, proj, k, &g, pos).map(|i| CURVE + i))
}

fn at(proj: &Proj, k: &LatticeBody, g: &Grid, base: &[Vec3], pos: Pos2) -> Option<usize> {
    let (_, view) = proj.ray(pos);
    let front = facing(proj, g);
    let near: Vec<(usize, f32, f64)> = positions(k, base)
        .iter()
        .enumerate()
        .filter_map(|(i, p)| Some((i, screen_distance(screen(proj.to_screen(*p)?), screen(pos)) as f32, depth(*p, view))))
        .filter(|(i, d, _)| *d <= if front[*i] || k.picked.contains(i) { REACH } else { REACH * 0.5 })
        .collect();
    let least = near.iter().map(|n| n.1).fold(f32::MAX, f32::min);
    near.iter().filter(|n| n.1 <= least + 2.0).min_by(|a, b| a.2.total_cmp(&b.2)).map(|n| n.0)
}

/// The points a box or lasso takes.
pub(crate) fn boxed(app: &SolveApp, proj: &Proj, takes: impl Fn(Pos2) -> bool) -> Vec<usize> {
    let Some(d) = app.dialog.as_ref() else { return Vec::new() };
    let Some((k, g)) = lattice(d).and_then(|k| Some((k, grid(app, k, &d.inputs)?))).filter(|(k, _)| !k.hide) else { return Vec::new() };
    positions(k, &shape(app, k, &g).base).iter().enumerate().filter(|(_, p)| proj.to_screen(**p).is_some_and(&takes)).map(|(i, _)| i).collect()
}

/// A click while guide curves are picked, on one where it is drawn, bent off its sketch: shows it.
pub(crate) fn curve_click(app: &mut SolveApp, proj: &Proj, pos: Pos2) -> bool {
    let Some(d) = app.dialog.as_ref().filter(|_| app.applying.is_none()) else { return false };
    let Some((k, g)) = lattice(d).filter(|k| k.click == 2).and_then(|k| Some((k, grid(app, k, &d.inputs)?))) else { return false };
    let Some(i) = lattice_curves::hit(app, proj, k, &g, pos) else { return false };
    if let Some(Kind::LatticeBody(k)) = app.dialog.as_mut().map(|d| &mut d.kind)
        && k.curve != Some(i)
    {
        k.show_curve(Some(i));
    }
    true
}

/// Pick the points: replace the picks, add them, or toggle each one.
pub(crate) fn apply_picks(app: &mut SolveApp, points: Vec<usize>, add: bool, toggle: bool) {
    let Some(Kind::LatticeBody(k)) = app.dialog.as_mut().map(|d| &mut d.kind) else { return };
    if let [i] = points[..]
        && i >= CURVE
    {
        k.show_curve(Some(i - CURVE));
        return;
    }
    k.show_curve(None);
    if !add {
        k.picked.clear();
    }
    for i in points {
        if !k.picked.insert(i) && toggle {
            k.picked.remove(&i);
        }
    }
}

fn triad(k: &LatticeBody, base: &[Vec3]) -> Option<Triad> {
    if k.hide {
        return None;
    }
    let all = positions(k, base);
    let picked: Vec<Vec3> = k.picked.iter().filter_map(|i| all.get(*i).copied()).collect();
    let n = picked.len();
    let sum = picked.into_iter().reduce(|a, b| a + b)?;
    // One point alone has nothing to turn or scale, unless others follow it.
    Some(Triad::world(sum * (1.0 / n as f64), true, n > 1 || k.soft.on))
}

/// How far from the eye `p` lies among others, looking along `view`.
fn depth(p: Vec3, view: Vec3) -> f64 {
    let [far] = components(p, [view]);
    far
}

/// The unit direction of `v` on screen.
fn way(v: Vec2) -> Option<Vec2> {
    screen_unit([v.x.into(), v.y.into()]).map(|[x, y]| vec2(x as f32, y as f32))
}

/// The scale squares: which direction (3: all), its place, the way out from the middle and how far
/// that is, on screen.
fn squares(proj: &Proj, t: &Triad) -> Vec<(usize, Pos2, Vec2, f32)> {
    if !t.rotate {
        return Vec::new();
    }
    let (Some(c), Some(l)) = (proj.to_screen(t.center), gizmo::mm_per_px(proj, t.center).map(|m| m * gizmo::LEN_PX)) else { return Vec::new() };
    let mut out: Vec<_> = (0..3)
        .filter_map(|a| {
            let at = proj.to_screen(t.center + t.frame[a] * (OUT * l))?;
            let v = at - c;
            // Pointing at the eye there is no way out to drag along.
            (v.length() > 30.0).then_some((a, at, way(v)?, v.length()))
        })
        .collect();
    out.extend(way(ALL_AT).map(|way| (3, c + ALL_AT, way, ALL_AT.length())));
    out
}

pub(crate) fn owns_pointer(app: &SolveApp, proj: &Proj, d: &Dialog, p: Pos2) -> bool {
    let Some(k) = lattice(d) else { return false };
    if k.drag.is_some() || k.held.is_some() {
        return true;
    }
    let Some(g) = grid(app, k, &d.inputs) else { return false };
    if lattice_curves::owns_pointer(app, proj, k, &g, p) {
        return true;
    }
    let s = shape(app, k, &g);
    let Some(t) = triad(k, &s.base) else { return false };
    if app.viewport.lattice_adds && at(proj, k, &g, &s.base, p).is_some() {
        return false;
    }
    gizmo::contains_pointer(proj, &t, p) || squares(proj, &t).iter().any(|s| grab(s.1).contains(p))
}

fn grab(at: Pos2) -> Rect {
    Rect::from_center_size(at, Vec2::splat(2.0 * HALF + 6.0))
}

pub(crate) fn show(app: &mut SolveApp, ui: &mut egui::Ui, painter: &egui::Painter, proj: &Proj, d: &mut Dialog) {
    let hover = match &app.viewport.hover {
        Some(Hit::TsplineMarker { handle }) => Some(*handle),
        _ => None,
    };
    let Kind::LatticeBody(k) = &mut d.kind else { return };
    let Some(g) = grid(app, k, &d.inputs).filter(|g| g.counts == k.counts) else { return };
    let base = shape(app, k, &g);
    let base = &base.base[..];
    if !k.hide {
        draw(painter, proj, k, &g, base, hover);
    }
    let inputs = &d.inputs;
    lattice_curves::show(app, ui, painter, proj, k, inputs, &g, hover.and_then(|h| h.checked_sub(CURVE)));
    if k.click != 0 {
        return;
    }
    let Some(t) = triad(k, base) else {
        k.drag = None;
        return;
    };
    // While a drag scales or turns the points their middle stays; the gizmo is drawn there.
    // With Shift, Ctrl or Cmd held a press on a point the gizmo covers picks it.
    let adds = ui.input(|i| i.modifiers.shift || i.modifiers.command || i.modifiers.ctrl);
    app.viewport.lattice_adds = adds;
    let pointer = ui.input(|i| i.pointer.hover_pos());
    let picks = adds && k.drag.is_none() && pointer.is_some_and(|p| at(proj, k, &g, base, p).is_some());
    let scaled = !picks && scale(ui, painter, proj, k, inputs, &g, base, &t);
    gizmo::give_way(picks || scaled || pointer.is_some_and(|p| squares(proj, &t).iter().any(|s| grab(s.1).contains(p))));
    let step = crate::canvas::snap_step(app.cam.half_height(), crate::canvas::grid_draw_context(app, proj));
    if let Some(g_drag) = gizmo::show(ui, painter, proj, egui::Id::unique("sc_lattice_triad").with(d.opened), &t, step) {
        if g_drag.started || k.drag.is_none() {
            k.record(inputs);
            k.drag = Some(begin(k, &g, base, &t));
        }
        let centre = k.drag.as_ref().map_or(t.center, |d| d.centre);
        match g_drag.change {
            Change::Translate(by) => k.drag_to(base, |p, w| p + by * w),
            Change::Rotate { axis, angle } => {
                k.drag_to(base, |p, w| centre + gizmo::apply(&gizmo::rotation(t.frame[axis.min(2)], angle * w), p - centre));
            }
        }
        if g_drag.done {
            k.drag = None;
        }
    } else if !scaled {
        k.drag = None;
    }
}

fn begin(k: &LatticeBody, g: &Grid, base: &[Vec3], t: &Triad) -> Drag {
    let all = positions(k, base);
    Drag {
        centre: t.center,
        from: all.into_iter().zip(k.weights(g)).enumerate().filter(|(_, (_, w))| *w > 0.0).map(|(i, (p, w))| (i, p, w)).collect(),
    }
}

/// The scale squares and their drag. True while one is dragged.
fn scale(
    ui: &mut egui::Ui,
    painter: &egui::Painter,
    proj: &Proj,
    k: &mut LatticeBody,
    inputs: &[SelInput],
    g: &Grid,
    base: &[Vec3],
    t: &Triad,
) -> bool {
    let tk = Tokens::get();
    let mut dragged = false;
    for (a, at, out, far) in squares(proj, t) {
        let name = ["x", "y", "z", "all"][a.min(3)];
        crate::scenario::publish_handle(&format!("lattice:scale_{name}"), at);
        let r = crate::motion::handle(ui, grab(at), egui::Id::unique("sc_lattice_scale").with(name), Sense::drag());
        let on = r.dragged() || r.drag_stopped();
        let hot = on || r.hovered();
        let colour = if hot {
            tk.accent
        } else if a < 3 {
            tk.axes()[a]
        } else {
            tk.manipulator
        };
        let box_at = Rect::from_center_size(at, Vec2::splat(2.0 * HALF));
        painter.rect(box_at, 1.0, if a < 3 || hot { colour } else { tk.viewport_top }, Stroke::new(1.5, colour), StrokeKind::Middle);
        let from = ui.input(|i| i.pointer.press_origin());
        if on && let (Some(p), Some(from)) = (r.interact_pointer_pos(), from) {
            dragged = true;
            crate::tool_modifiers::set_manipulator_dragging(true);
            if k.drag.is_none() {
                k.record(inputs);
                k.drag = Some(begin(k, g, base, t));
            }
            let mut by = (1.0 + screen_along(screen(from), screen(p), screen(out.to_pos2())) / f64::from(far)).max(0.01);
            if !crate::tool_modifiers::manipulator_free() {
                by = ((by / 0.05).round() * 0.05).max(0.05);
            }
            let f: [f64; 3] = std::array::from_fn(|i| if a == 3 || a == i { by } else { 1.0 });
            let c = k.drag.as_ref().map_or(t.center, |d| d.centre);
            let part = |w: f64, i: usize| 1.0 + w * (f[i] - 1.0);
            k.drag_to(base, |p, w| scaled_about(p, c, [0, 1, 2].map(|i| part(w, i))));
            painter.text(p + vec2(16.0, -16.0), egui::Align2::LEFT_BOTTOM, format!("{by:.2}"), egui::FontId::proportional(13.0), tk.accent);
            if r.drag_stopped() {
                k.drag = None;
            }
        } else if r.hovered() {
            let tip = if a < 3 { tr!("ui.lattice.scale_axis", axis = ["X", "Y", "Z"][a]) } else { tr!("ui.lattice.scale_all").to_string() };
            r.backing_on_hover_text(tip);
        }
    }
    dragged
}

/// The lattice: lines and points, those on the sides facing the eye in full and the rest faint.
fn draw(painter: &egui::Painter, proj: &Proj, k: &LatticeBody, g: &Grid, base: &[Vec3], hover: Option<usize>) {
    let t = Tokens::get();
    let all = positions(k, base);
    // A curve being worked on stands out from the lattice.
    let t = if k.curve.is_some() { Tokens { manipulator: t.manipulator.gamma_multiply(0.45), ..t } } else { t };
    let view = proj.ray(proj.rect.center()).1;
    let depth: Vec<f64> = all.iter().map(|p| depth(*p, view)).collect();
    let front = facing(proj, g);
    // How far each point follows the picked ones, while soft selection is on and there are any.
    let follow = if k.soft.on && !k.picked.is_empty() { k.weights(g) } else { Vec::new() };
    let at: Vec<Option<Pos2>> = all.iter().map(|p| proj.to_screen(*p).filter(|s| s.is_finite())).collect();
    for i in 0..all.len() {
        for j in (0..3).filter_map(|a| g.next(i, a)) {
            if let (Some(a), Some(b)) = (at[i], at[j]) {
                painter.line_segment([a, b], Stroke::new(1.0, t.manipulator.gamma_multiply(if front[i] && front[j] { 0.5 } else { 0.1 })));
            }
        }
    }
    let mut order: Vec<usize> = (0..all.len()).collect();
    order.sort_by(|a, b| k.picked.contains(a).cmp(&k.picked.contains(b)).then(depth[*b].total_cmp(&depth[*a])));
    for i in order {
        let Some(p) = at[i] else { continue };
        let picked = k.picked.contains(&i);
        let lit = hover == Some(i) && k.click == 0;
        let share = follow.get(i).copied().unwrap_or(0.0) as f32;
        if !picked && share > 0.0 {
            // A follower goes from pale to the picked ones' orange.
            let colour = egui::Color32::WHITE.lerp_to_gamma(t.warning, 0.25 + 0.75 * share);
            painter.circle(p, if lit { 5.0 } else { 2.5 + 2.0 * share }, colour, Stroke::new(1.0, t.viewport_top));
        } else if picked || lit || front[i] {
            painter.circle(
                p,
                if picked || lit { 5.0 } else { 3.0 },
                if picked { t.warning } else { t.manipulator },
                Stroke::new(1.0, t.viewport_top),
            );
        } else {
            painter.circle_filled(p, 1.5, t.manipulator.gamma_multiply(0.35));
        }
        crate::scenario::publish_handle(&format!("lattice:{i}"), p);
    }
}

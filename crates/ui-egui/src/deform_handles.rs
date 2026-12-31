//! The view's handles for Twist, Taper and Bend Body.
//!
//! Twist and Taper: the axis through the bodies, a small cross on it where the range starts and one
//! where it ends, each dragged along the axis by a dot on one arm, and at the end a ring with a dot for the twist's angle (dragged
//! round) or the taper's end size (dragged out from the axis, the end ring shows it). Interactive,
//! a click on the axis shows the move gizmo's arrows and rings where it passes the bodies' middle:
//! they move the axis off the middle and tilt it ([`Placed`]). Twist's ring is at the end that turns
//! further, and a dot on the axis is where it turns by nothing: it slides along the range, unless that
//! place is picked, which a smaller mark then shows.
//!
//! Bend, Interactive: the neutral plane, faint, with its middle line bent as the bodies are. The dot
//! on the line's end sets the bend: it runs along the arc that end takes, straight out of the plane
//! to begin with, and the other way below it. A small cross on the line, square to it, shows where the
//! bend starts and one where it ends, each dragged along the line by a dot on one arm, the two to
//! opposite sides. The plane is drawn round
//! its point, the one that stays put, with a small cross there. A click on the plane shows the
//! gizmo, which moves and turns it about that point. Set by radius, the circle the plane is
//! bent round shows too, with a dot on its centre. Explicit: the picked axis and plane with that
//! circle, with only the dots of the start and the end. Each drag writes the dialog's field, as
//! typing there does.
//!
//! The dots on the rings lie at a slant to the axis and to each other ([`DOT_TURN`]), so
//! that looking straight along X, Y or Z does not put one on top of another. Resting on a handle
//! names its field for a moment ([`brief_tip`]).
use crate::SolveApp;
use crate::dialogs::{Dialog, Kind};
use crate::dialogs_deform_body::{BendView, DeformBody, Op, Placed, Range, bend_view, degrees, range, scale_name, scale_text};
use crate::ui_kit::BackingTooltipExt as _;
use crate::viewport::Proj;
use cad_geom::axis_geom::{is_square_to, span_along_axis};
use cad_geom::det::{self, DetMath};
use cad_geom::dimension::{in_convex_outline, screen_distance, screen_unit};
use cad_values::{Plane, Vec3};
use egui::{Pos2, Shape, Stroke, vec2};
use solidcraft_engine::geom::prelude::*;
use solidcraft_kernel::services::deform_place::{across_from, components, plane_turned, ring_across, turn_near};
use solidcraft_theme::Tokens;

use crate::lattice_curves::screen;

pub(crate) fn applies(d: &Dialog) -> bool {
    matches!(d.kind, Kind::DeformBody(_))
}

/// Where each handle is in the model, by name.
enum Shown {
    Range(Range, Vec<(&'static str, Vec3)>),
    Bend(BendView, Vec<(&'static str, Vec3)>),
}

/// How far out from the axis the twist's angle dot sits, as a share of the bodies' reach.
const TWIST_RING: f64 = 1.3;

/// How far round from the first direction across the axis Twist's angle starts and Taper's size dot
/// sits: with the common angles the dot then lies clear of X, Y and Z.
const DOT_TURN: f64 = 25.0 * std::f64::consts::PI / 180.0;

/// Drawn under Bend's line and arrows, which else are lost on the highlight of the picked body.
const HALO: egui::Color32 = egui::Color32::from_rgba_premultiplied(170, 170, 170, 170);

/// How long each arm of the crosses at the start and end is, as a share of the bodies' length.
const LIMIT_ARM: f64 = 0.05;

/// The most a bend can turn (radians): the kernel refuses bodies that close on themselves.
const FULL_TURN: f64 = 359.0 * std::f64::consts::PI / 180.0;

/// The dots for Taper's scale: linked the first alone, else one for each way across the axis.
const SCALE_DOTS: [&str; 2] = ["deform:scale", "deform:scale_2"];

/// Where the dot of Taper's scale `way` is dragged from, the direction it moves out in, and by how
/// much per unit of scale. It lies on the end's ring, an ellipse with a scale each way: there it
/// moves by its own scale alone and keeps its place the other way.
fn scale_way(g: &Range, end: Vec3, way: usize) -> (Vec3, Vec3, f64) {
    let (e1, e2) = across(g);
    let [s1, s2] = g.scales.unwrap_or([1.0; 2]);
    let (sin, cos) = (g.reach * DOT_TURN.det_sin(), g.reach * DOT_TURN.det_cos());
    match (g.across, way) {
        (None, _) => (end, e1, g.reach),
        (Some(_), 0) => (end + e2 * (sin * s2), e1, cos),
        (Some(_), _) => (end + e1 * (sin * s1), e2, cos),
    }
}

/// Where the dots of Taper's scales are, each with whether its scale is picked, and so not dragged.
fn scale_dots(k: &DeformBody, g: &Range, end: Vec3) -> impl Iterator<Item = (&'static str, Vec3, bool)> {
    let count = if g.across.is_some() { 2 } else { 1 };
    let scales = g.scales.unwrap_or([1.0; 2]);
    let dots: [_; 2] = std::array::from_fn(|way| {
        let (from, dir, per) = scale_way(g, end, way);
        (SCALE_DOTS[way], from + dir * (per * scales[way]), k.fits[way])
    });
    dots.into_iter().take(count)
}

fn shown(app: &SolveApp, proj: &Proj, d: &Dialog) -> Option<Shown> {
    let Kind::DeformBody(k) = &d.kind else { return None };
    if k.op == Op::Bend {
        let v = bend_view(app, k, &d.inputs, &d.extra)?;
        let mut grips = vec![("deform:start", limit_dot(&v, true)), ("deform:end", limit_dot(&v, false))];
        if !k.picked {
            if let Some((towards, radius)) = v.at.axis_at().filter(|_| k.by_radius) {
                grips.push(("deform:radius", v.at.origin + towards * radius));
            }
            grips.push(("deform:bend", v.bent(v.grip())));
        }
        drop_picked(k, &mut grips);
        return Some(Shown::Bend(v, grips));
    }
    let g = range(app, k, &d.inputs, &d.extra)?;
    let (e1, e2) = across(&g);
    let (s, e) = (g.origin + g.dir * g.start, g.origin + g.dir * (g.start + g.length));
    let arm = cross_ways(proj, &g)[0] * range_arm(&g);
    let mut grips = vec![("deform:start", s + arm), ("deform:end", e - arm)];
    match k.op {
        Op::Twist => {
            if let Some(t) = g.twist.filter(|_| !k.align) {
                let (at, a) = t.ring;
                let name = if t.rate.is_some() { "deform:rate" } else { "deform:angle" };
                grips.push((name, g.origin + g.dir * at + (e1 * det::cos(a) + e2 * det::sin(a)) * twist_ring(&g)));
            }
            if let Some((_, zero)) = g.twist.and_then(|t| t.rate).filter(|_| !k.zero) {
                grips.push(("deform:zero", g.origin + g.dir * zero));
            }
        }
        _ => {
            grips.extend(scale_dots(k, &g, e).filter(|(.., picked)| !picked).map(|(name, at, _)| (name, at)));
        }
    }
    drop_picked(k, &mut grips);
    Some(Shown::Range(g, grips))
}

/// Leaves out the dots of a picked start and end, which are not dragged.
fn drop_picked(k: &DeformBody, grips: &mut Vec<(&'static str, Vec3)>) {
    let [start, end] = k.limits;
    grips.retain(|(name, _)| !(start && *name == "deform:start" || end && *name == "deform:end"));
}

/// The mark of a picked place, which is not dragged.
fn picked_mark(painter: &egui::Painter, proj: &Proj, at: Vec3) {
    if let Some(p) = proj.to_screen(at) {
        painter.circle(p, 3.5, egui::Color32::WHITE, Stroke::new(1.5, Tokens::get().accent));
    }
}

/// How long each arm of the crosses is that show where a twist or taper starts and ends: as Bend's.
fn range_arm(g: &Range) -> f64 {
    LIMIT_ARM * (g.bodies.1 - g.bodies.0).abs().max(2.0 * g.reach)
}

/// The radius of Twist's ring: round the bodies, and clear of the dots on the axis where they are slim.
fn twist_ring(g: &Range) -> f64 {
    (g.reach * TWIST_RING).max(1.5 * range_arm(g))
}

/// The ways of those crosses' arms, square to the axis: the one with the dots first, which is the first
/// unless the view looks nearly along it.
fn cross_ways(proj: &Proj, g: &Range) -> [Vec3; 2] {
    let (a, b) = if g.across.is_some() { across(g) } else { ring_across(g.dir) };
    let at = g.origin + g.dir * (g.start + 0.5 * g.length);
    let seen = |way: Vec3| Some((proj.to_screen(at + way * range_arm(g))? - proj.to_screen(at)?).length());
    if seen(a).zip(seen(b)).is_some_and(|(a, b)| a < 0.5 * b) { [b, a] } else { [a, b] }
}

/// A small cross at `at` with its arms, `arm` long, along `ways`.
fn cross_at(painter: &egui::Painter, proj: &Proj, at: Vec3, ways: [Vec3; 2], arm: f64, (halo, stroke): (f32, Stroke)) {
    for way in ways {
        let line = polyline(proj, [at - way * arm, at + way * arm].into_iter());
        painter.add(Shape::line(line.clone(), Stroke::new(halo, HALO)));
        painter.add(Shape::line(line, stroke));
    }
}

/// The two directions across the axis the handles use: Taper's two ways, where each has its own scale,
/// else turned by [`DOT_TURN`].
fn across(g: &Range) -> (Vec3, Vec3) {
    across_from(g.dir, g.across, DOT_TURN)
}

/// How far (px) the pointer at `p` is from where `at` shows.
fn px_from(proj: &Proj, at: Vec3, p: Pos2) -> Option<f64> {
    Some(screen_distance(screen(proj.to_screen(at)?), screen(p)))
}

/// Where the pointer's ray meets the plane through `origin` along `x` and `y`.
fn on_plane(proj: &Proj, p: Pos2, origin: Vec3, (x, y): (Vec3, Vec3)) -> Option<Vec3> {
    let (o, r) = proj.ray(p);
    Plane { origin, x, y }.intersect_ray(o, r)
}

/// How far the neutral plane is drawn past the bodies' box.
fn plane_pad(v: &BendView) -> f64 {
    0.12 * v.length().min(3.0 * (v.across.1 - v.across.0).max(1e-3))
}

/// The neutral plane as drawn: as large as the bodies' box and a little more, round its own point.
fn plane_corners(v: &BendView) -> [Vec3; 4] {
    let pad = plane_pad(v);
    let (l, w) = (0.5 * v.length() + pad, 0.5 * (v.across.1 - v.across.0) + pad);
    let middle = v.at.origin + v.at.along * v.still();
    [(-l, -w), (l, -w), (l, w), (-l, w)].map(|(s, w)| middle + v.at.along * s + v.at.axis * w)
}

/// The small cross on the bent line where the bend starts (`first`) or ends, square to the line there:
/// the arm across the bodies, from its plain end to the one with the dot, the two dots to opposite
/// sides, and the arm the way the plane faces.
fn limit_cross(v: &BendView, first: bool) -> [[Vec3; 2]; 2] {
    let arm = LIMIT_ARM * v.length();
    let s = if first { v.at.run.0 } else { v.at.run.1 };
    let way = if first == v.swapped { arm } else { -arm };
    let (sin, cos) = (v.at.curvature * s).det_sin_cos();
    let (at, up) = (v.bent(s), v.at.normal * cos - v.at.along * sin);
    [[at - v.at.axis * way, at + v.at.axis * way], [at - up * arm, at + up * arm]]
}

/// The dot on it.
fn limit_dot(v: &BendView, first: bool) -> Vec3 {
    let [[_, dot], _] = limit_cross(v, first);
    dot
}

/// Where a drag to `p` puts the start (`first`) or the end of the bend, between `from` and `to` along
/// the plane: where its dot then comes nearest the pointer. `None` where every place looks the same.
fn limit_at(proj: &Proj, v: &BendView, (first, by_radius): (bool, bool), (from, to): (f64, f64), p: Pos2) -> Option<f64> {
    let off = |s: f64| {
        let run = if first { (s, v.at.run.1) } else { (v.at.run.0, s) };
        px_from(proj, limit_dot(&v.with_run(run, by_radius), first), p)
    };
    let step = (to - from) / 80.0;
    let tries: Vec<(f64, f64)> = (0..=80).map(|i| from + step * f64::from(i)).filter_map(|s| off(s).map(|d| (s, d))).collect();
    let best = tries.iter().min_by(|a, b| a.1.total_cmp(&b.1))?;
    let worst = tries.iter().map(|t| t.1).fold(0.0, f64::max);
    if worst - best.1 < 3.0 {
        return None;
    }
    // Closer in, between its neighbours.
    let (mut low, mut high) = ((best.0 - step).max(from), (best.0 + step).min(to));
    for _ in 0..30 {
        let third = (high - low) / 3.0;
        if off(low + third)? < off(high - third)? { high -= third } else { low += third }
    }
    Some(0.5 * (low + high))
}

/// Whether `p` is on the neutral plane as drawn.
fn on_neutral(proj: &Proj, v: &BendView, p: Pos2) -> bool {
    let corners = plane_corners(v).map(|c| proj.to_screen(c));
    let [Some(a), Some(b), Some(c), Some(d)] = corners else { return false };
    in_convex_outline(&[a, b, c, d].map(screen), screen(p))
}

/// Whether a click on the plane is for its gizmo: not while a box takes the picks, whose geometry may lie
/// behind it.
fn plane_takes_clicks(d: &Dialog) -> bool {
    d.active == 0 || d.inputs.get(d.active).is_none_or(|i| !i.items.is_empty())
}

/// Whether a press at `p` takes one of the handles (so it does not turn the view).
pub(crate) fn owns_pointer(app: &SolveApp, proj: &Proj, d: &Dialog, p: Pos2) -> bool {
    let (on_dot, on_gizmo) = under(app, proj, d, p);
    on_dot || on_gizmo
}

fn is_bend(d: &Dialog) -> bool {
    matches!(&d.kind, Kind::DeformBody(k) if k.op == Op::Bend)
}

/// Whether `p` is on one of the dots, and whether it is on the gizmo.
fn under(app: &SolveApp, proj: &Proj, d: &Dialog, p: Pos2) -> (bool, bool) {
    let placing = matches!(&d.kind, Kind::DeformBody(k) if k.placing);
    let (placed, mut grips) = match shown(app, proj, d) {
        Some(Shown::Range(g, grips)) => (g.placed, grips),
        Some(Shown::Bend(v, grips)) => (v.placed, grips),
        None => return (false, false),
    };
    let mut on_gizmo = false;
    if let Some(at) = placed.filter(|_| placing) {
        clear_of_gizmo(proj, &at, &mut grips);
        on_gizmo = place_triads(&at, at.tilt, is_bend(d)).iter().any(|t| crate::gizmo::contains_pointer(proj, t, p));
    }
    (grips.iter().any(|(_, w)| px_from(proj, *w, p).is_some_and(|d| d < 11.0)), on_gizmo)
}

/// Bend's plane where the gizmo can move it.
fn shown_plane(app: &SolveApp, proj: &Proj, d: &Dialog) -> Option<BendView> {
    match shown(app, proj, d)? {
        Shown::Bend(v, _) if v.placed.is_some() => Some(v),
        _ => None,
    }
}

/// A click at `p` in the view: on Bend's plane it shows the gizmo, and beside the gizmo it puts that
/// away. True where the click does
/// nothing else, so it does not take the body out of the picks: while the gizmo is shown, and on a
/// handle's dot.
pub(crate) fn dismiss(app: &mut SolveApp, proj: &Proj, p: Pos2) -> bool {
    let Some(d) = app.dialog.as_ref().filter(|d| applies(d)) else { return false };
    let shown = matches!(&d.kind, Kind::DeformBody(k) if k.placing && !k.picked);
    let (on_dot, on_gizmo) = under(app, proj, d, p);
    // Align to takes the click: beside the gizmo it goes on to the line under it.
    let aligning = is_bend(d) && d.active == 1 && !on_dot && !on_gizmo;
    let open = !shown && !on_dot && !aligning && plane_takes_clicks(d) && matches!(shown_plane(app, proj, d), Some(v) if on_neutral(proj, &v, p));
    if let Some(Kind::DeformBody(k)) = app.dialog.as_mut().map(|d| &mut d.kind) {
        k.placing = open || (shown && on_gizmo && !on_dot);
    }
    (shown && !aligning) || on_dot || open
}

/// Which of the placement's directions (the two across and its own) each arrow and ring of the gizmo
/// is, so that along X, Y or Z the red one is X, the green one Y and the blue one Z.
fn gizmo_order(at: &Placed) -> [usize; 3] {
    let u = at.across[2];
    if u.x.abs() > 0.9 {
        [2, 0, 1]
    } else if u.y.abs() > 0.9 {
        [1, 2, 0]
    } else {
        [0, 1, 2]
    }
}

/// The two gizmos on a placed axis or plane: the arrows that move the point it tilts about, along the
/// bodies, and the rings that tilt it from `tilt`. An axis has two, the second turned with the first's
/// angle so that each adds to its own tilt. A plane has three, which turn with it ([`turned_by`]).
fn place_triads(at: &Placed, tilt: [f64; 3], plane: bool) -> [crate::gizmo::Triad; 2] {
    let ([a, b, u], [x, y, z]) = (at.across, at.offset);
    let center = at.middle + a * x + b * y + u * z;
    let order = gizmo_order(at);
    let triad = |translate: bool, frame: [Vec3; 3]| {
        // A turn about the axis itself changes nothing, so it has no ring.
        let rings = order.map(|i| i < 2 || plane);
        let frame = order.map(|i| frame.get(i).copied().unwrap_or(u));
        crate::gizmo::Triad { center, translate, rotate: !translate, frame, axes: [true; 3], rings }
    };
    let [first, ..] = tilt;
    let turned = plane_turned(u, if plane { tilt } else { [first, 0.0, 0.0] });
    [triad(true, [a, b, u]), triad(false, turned)]
}

/// The tilts of a plane tilted by `from` and then turned by `angle` (radians) about its own
/// direction `axis`. Two sets of tilts give the same plane: the nearer to `now` of them.
pub(crate) fn turned_by(from: [f64; 3], axis: usize, angle: f64, now: [f64; 3]) -> [f64; 3] {
    use crate::gizmo::{mul, rotation};
    use std::f64::consts::{PI, TAU};
    let [x, y, z] = [Vec3::X, Vec3::Y, Vec3::Z];
    let about = |i: usize, a: f64| rotation([x, y, z].get(i).copied().unwrap_or(z), a);
    let [t1, t2, t3] = from;
    let [r0, r1, r2] = mul(&mul(&mul(&about(0, t1), &about(1, t2)), &about(2, t3)), &about(axis, angle));
    // `r = X(t1) Y(t2) Z(t3)`.
    let s2 = r0[2].clamp(-1.0, 1.0);
    let c2 = det::hypot(r0[0], r0[1]);
    let first = if c2 > 1e-9 {
        [det::atan2(-r1[2], r2[2]), det::atan2(s2, c2), det::atan2(-r0[1], r0[0])]
    } else {
        // Tilted a quarter about the second, the first and the third turn about one line: the first stays.
        let sum = det::atan2(r1[0], r1[1]);
        [now[0], det::atan2(s2, c2), if s2 > 0.0 { sum - now[0] } else { sum + now[0] }]
    };
    let second = [first[0] + PI, PI - first[1], first[2] + PI];
    let near = |t: [f64; 3]| -> [f64; 3] { std::array::from_fn(|i| t[i] + ((now[i] - t[i]) / TAU).round() * TAU) };
    let far = |t: &[f64; 3]| -> f64 { t.iter().zip(now).map(|(a, b)| (a - b).abs()).sum() };
    let (first, second) = (near(first), near(second));
    if far(&second) < far(&first) - 1e-9 { second } else { first }
}

/// Leaves out the dots under the gizmo's centre ball, which would take its drags: with the axis's
/// point at an end of the bodies, the range's dot there lies exactly on it. They are back once the
/// gizmo goes. Taper's scale dots stay: seen along the axis one may pass there at any size.
fn clear_of_gizmo(proj: &Proj, at: &Placed, grips: &mut Vec<(&'static str, Vec3)>) {
    let Some(ball) = proj.to_screen(place_triads(at, [0.0; 3], false)[0].center) else { return };
    grips.retain(|(name, w)| SCALE_DOTS.contains(name) || px_from(proj, *w, ball).is_none_or(|d| d > 14.0));
}

/// The size of the spots a click on the axis is taken by, and how far apart they lie at most (px).
const AXIS_SPOT: f32 = 12.0;

/// Takes a click on the axis's drawn range: whether the pointer is over it, and whether it was
/// clicked. Spots all along the line, there before the click, so a pen or finger that never
/// hovers hits it too. A drag there turns the view as beside it.
fn axis_click(ui: &egui::Ui, proj: &Proj, g: &Range) -> (bool, bool) {
    let at = |s: f64| proj.to_screen(g.origin + g.dir * s);
    let (Some(a), Some(b)) = (at(g.start), at(g.start + g.length)) else { return (false, false) };
    let n = (screen_distance(screen(a), screen(b)) / f64::from(AXIS_SPOT * 0.75)).ceil().clamp(1.0, 300.0) as usize;
    let (mut over, mut clicked) = (false, false);
    for i in 0..=n {
        let rect = egui::Rect::from_center_size(a + (b - a) * (i as f32 / n as f32), vec2(AXIS_SPOT, AXIS_SPOT));
        if !rect.intersects(proj.rect) {
            continue;
        }
        let r = crate::motion::handle(ui, rect, egui::Id::unique(("sc_deform_axis", i)), egui::Sense::click());
        over |= r.hovered();
        clicked |= r.clicked();
    }
    (over, clicked)
}

/// The gizmo that moves and tilts the axis or plane; its drag writes the offsets and tilts. A press on one
/// of `grips` goes to that dot.
#[allow(clippy::too_many_arguments)]
fn place_handles(
    app: &SolveApp,
    ui: &mut egui::Ui,
    painter: &egui::Painter,
    proj: &Proj,
    k: &mut DeformBody,
    at: &Placed,
    grips: &[(&'static str, Vec3)],
    step: f64,
    len: &dyn Fn(f64) -> String,
) {
    let [move_id, tilt_id, from_id] = ["move", "tilt", "from"].map(|n| egui::Id::unique(("sc_deform_place", n)));
    // The values the drag set out from.
    let from: Option<Placed> = ui.data(|d| d.get_temp(from_id));
    let bend = k.op == Op::Bend;
    let [arrows, rings] = place_triads(at, from.unwrap_or(*at).tilt, bend);
    let press = ui.input(|i| if i.pointer.primary_down() { i.pointer.press_origin() } else { i.pointer.hover_pos() });
    let on_grip = press.is_some_and(|p| grips.iter().any(|(_, w)| px_from(proj, *w, p).is_some_and(|d| d < 9.0)));
    let on_arrows = press.is_some_and(|p| crate::gizmo::contains_pointer(proj, &arrows, p));
    crate::gizmo::give_way(on_grip || on_arrows);
    let tilt = crate::gizmo::show_sticky_rings(ui, painter, proj, tilt_id, &rings, step);
    crate::gizmo::give_way(on_grip);
    let moved = crate::gizmo::show(ui, painter, proj, move_id, &arrows, step);
    // The arrows' and the centre's names go before a ring's under them, as their presses do.
    for (id, triad, key) in [(move_id, &arrows, "move"), (tilt_id, &rings, "tilt")] {
        let r = ui.ctx().read_response(id.with("hit"));
        let on = ui
            .input(|i| i.pointer.hover_pos().filter(|_| !i.pointer.any_down()))
            .filter(|_| r.as_ref().is_some_and(|r| r.hovered()) && !on_grip && (key == "move" || !on_arrows));
        let text = on.and_then(|p| crate::gizmo::handle_at(proj, triad, p)).and_then(|h| gizmo_label(app, at, h, bend));
        brief_tip(ui, r.as_ref(), key, text);
    }
    let Some(drag) = moved.or(tilt) else {
        ui.data_mut(|d| d.remove::<Placed>(from_id));
        return;
    };
    let from = if drag.started { *at } else { from.unwrap_or(*at) };
    ui.data_mut(|d| {
        if drag.done {
            d.remove::<Placed>(from_id);
        } else {
            d.insert_temp(from_id, from);
        }
    });
    let [o1, o2, o3, t1, t2, t3] = &mut k.place;
    let order = gizmo_order(at);
    let own = |axis: usize| order.get(axis).copied().unwrap_or(axis);
    match drag.change {
        crate::gizmo::Change::Translate(by) => {
            // Within a few pixels of the middle or a side of the bodies, exactly there.
            let near =
                if crate::tool_modifiers::manipulator_free() { 0.0 } else { crate::gizmo::mm_per_px(proj, arrows.center).unwrap_or(0.0) * 7.0 };
            for (i, (text, along)) in [o1, o2, o3].into_iter().zip(components(by, at.across)).enumerate() {
                if along.abs() < 1e-9 && from.offset[i] == at.offset[i] {
                    continue;
                }
                let v = from.offset[i] + along;
                let stop = [0.0, at.half[i], -at.half[i]].into_iter().find(|s| (v - s).abs() < near);
                *text = match stop {
                    Some(s) => format!("{} mm", crate::dialogs_deform_body::round(s)),
                    None => len(v),
                };
            }
        }
        crate::gizmo::Change::Rotate { axis, angle } if bend => {
            // In steps of the turn itself: the tilts it comes to need not be round.
            let step = 5f64.to_radians();
            let angle = if crate::tool_modifiers::manipulator_free() { angle } else { (angle / step).round() * step };
            let to = turned_by(from.tilt, own(axis), angle, at.tilt);
            for ((text, to), now) in [t1, t2, t3].into_iter().zip(to).zip(at.tilt) {
                if (to - now).abs() > 1e-7 {
                    *text = degrees(to);
                }
            }
        }
        crate::gizmo::Change::Rotate { axis, angle } => {
            let (text, start) = if own(axis) == 0 { (t1, from.tilt[0]) } else { (t2, from.tilt[1]) };
            *text = deg_text(start + angle);
        }
    }
}

fn polyline(proj: &Proj, pts: impl Iterator<Item = Vec3>) -> Vec<Pos2> {
    pts.filter_map(|p| proj.to_screen(p)).collect()
}

fn circle(proj: &Proj, c: Vec3, e1: Vec3, e2: Vec3, r: f64) -> Vec<Pos2> {
    polyline(
        proj,
        (0..=72).map(|i| {
            let a = i as f64 * std::f64::consts::TAU / 72.0;
            c + (e1 * det::cos(a) + e2 * det::sin(a)) * r
        }),
    )
}

fn dashed(painter: &egui::Painter, pts: &[Pos2], stroke: Stroke) {
    painter.extend(crate::ui_kit::dashed_line(pts, painter.clip_rect(), stroke, 6.0, 4.0));
}

/// How long a handle's name stays up while the pointer rests on it (s).
const TIP_TIME: f64 = 2.0;

/// Names the handle `r` under a resting pointer for [`TIP_TIME`]; `None` where the pointer is not on
/// one, so the next time starts afresh. `key` keeps the time.
fn brief_tip(ui: &egui::Ui, r: Option<&egui::Response>, key: &'static str, text: Option<String>) {
    let id = egui::Id::unique(("sc_deform_tip", key));
    let (Some(r), Some(text)) = (r, text) else {
        ui.data_mut(|d| d.remove::<(String, f64)>(id));
        return;
    };
    let now = ui.input(|i| i.time);
    let since = ui.data(|d| d.get_temp::<(String, f64)>(id)).filter(|(was, _)| *was == text).map_or(now, |(_, t)| t);
    ui.data_mut(|d| d.insert_temp(id, (text.clone(), since)));
    let left = since + TIP_TIME + f64::from(ui.style().interaction.tooltip_delay) - now;
    if left > 0.0 {
        ui.ctx().request_repaint_after(std::time::Duration::from_secs_f64(left));
        let _ = r.clone().backing_on_hover_text(text);
    }
}

/// The dialog's name for what the dot `name` sets.
fn dot_label(app: &SolveApp, name: &str) -> &'static str {
    match name {
        "deform:start" => tr!(app, "ui.deform_body.start"),
        "deform:end" => tr!(app, "ui.deform_body.end"),
        "deform:angle" => tr!(app, "ui.deform_body.angle"),
        "deform:rate" => tr!(app, "ui.deform_body.rate"),
        "deform:zero" => tr!(app, "ui.deform_body.zero_at"),
        "deform:radius" => tr!(app, "ui.deform_body.radius"),
        _ => tr!(app, "ui.deform_body.bend"),
    }
}

/// The dialog's name for what a handle of the gizmo sets; the squares have none, nor has a ring that
/// has turned with the plane, which sets more than one tilt.
fn gizmo_label(app: &SolveApp, at: &Placed, h: crate::gizmo::Handle, bend: bool) -> Option<String> {
    use crate::dialogs_deform_body::{offset_name, place_names, tilt_name};
    use crate::gizmo::Handle;
    let all = place_names(at.across[2]);
    let names = gizmo_order(at).map(|i| all.get(i).copied().unwrap_or_default());
    match h {
        Handle::Axis(i) => names.get(i).map(|n| offset_name(app, bend, n)),
        Handle::Ring(_) if bend && at.tilt != [0.0; 3] => None,
        Handle::Ring(i) => names.get(i).map(|n| tilt_name(app, bend, n)),
        Handle::Ball if bend => Some(tr!(app, "ui.deform_body.plane_origin").to_string()),
        Handle::Ball => Some(tr!(app, "ui.deform_body.axis_origin").to_string()),
        Handle::Plane(_) => None,
    }
}

/// The dot handle `name` at `at`, its field `label`: drawn, published for scenarios, and while pressed `Some`, with the pointer
/// once that has moved.
fn grip(ui: &mut egui::Ui, painter: &egui::Painter, proj: &Proj, (name, label): (&'static str, String), at: Vec3) -> Option<Option<Pos2>> {
    let t = Tokens::get();
    let s = proj.to_screen(at)?;
    crate::scenario::publish_handle(name, s);
    let r = crate::motion::handle(ui, egui::Rect::from_center_size(s, vec2(18.0, 18.0)), egui::Id::unique(("sc_deform", name)), egui::Sense::DRAG);
    let hot = r.hovered() || r.dragged();
    let resting = r.hovered() && !ui.input(|i| i.pointer.any_down());
    brief_tip(ui, Some(&r), name, resting.then_some(label));
    let col = if hot { t.accent } else { t.manipulator };
    let size = if hot { 6.5 } else { 5.0 };
    painter.circle(s, size, col, Stroke::new(1.5, egui::Color32::WHITE));
    if hot {
        ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
    }
    if !r.dragged() {
        return None;
    }
    // A press that has not moved yet leaves the value as it was typed.
    let at = r.interact_pointer_pos().filter(|_| ui.input(|i| i.pointer.is_decidedly_dragging()));
    if at.is_some() {
        // As every other handle: Cmd then frees the drag instead of hiding the preview, and Undo
        // takes the drag back.
        crate::tool_modifiers::set_manipulator_dragging(true);
    }
    Some(at)
}

/// `rad` in steps of 5 degrees, or as it is while a drag is freed.
fn stepped(rad: f64) -> f64 {
    if crate::tool_modifiers::manipulator_free() { rad } else { ((rad.to_degrees() / 5.0).round() * 5.0).to_radians() }
}

fn deg_text(rad: f64) -> String {
    let deg = stepped(rad).to_degrees();
    let text = format!("{deg:.1}");
    format!("{} deg", text.trim_end_matches('0').trim_end_matches('.'))
}

pub(crate) fn show(app: &SolveApp, ui: &mut egui::Ui, painter: &egui::Painter, proj: &Proj, d: &mut Dialog) {
    let Some(shown) = shown(app, proj, d) else { return };
    let t = Tokens::get();
    let thin = Stroke::new(1.2, t.manipulator);
    let step = crate::canvas::snap_step(app.cam.half_height(), crate::canvas::grid_draw_context(app, proj));
    let len = |v: f64| crate::canvas::format_len_drag(&app.session.doc, v, step, 2);
    let (clicks, bodies) = (plane_takes_clicks(d), crate::dialogs_deform_body::picked_bodies(&d.inputs));
    let Kind::DeformBody(k) = &mut d.kind else { return };
    match shown {
        Shown::Range(g, mut grips) => {
            if let Some(at) = g.placed.as_ref().filter(|_| k.placing) {
                clear_of_gizmo(proj, at, &mut grips);
            }
            range_handles(app, ui, painter, proj, k, &g, &grips, thin, step, &len);
        }
        Shown::Bend(v, mut grips) => {
            if let Some(at) = v.placed.as_ref().filter(|_| k.placing) {
                clear_of_gizmo(proj, at, &mut grips);
            }
            bend_handles(app, ui, painter, proj, k, &v, &grips, (thin, clicks, &bodies), step, &len);
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn range_handles(
    app: &SolveApp,
    ui: &mut egui::Ui,
    painter: &egui::Painter,
    proj: &Proj,
    k: &mut DeformBody,
    g: &Range,
    grips: &[(&'static str, Vec3)],
    thin: Stroke,
    step: f64,
    len: &dyn Fn(f64) -> String,
) {
    let t = Tokens::get();
    let (e1, e2) = across(g);
    let at = |s: f64| g.origin + g.dir * s;
    let pad = 0.15 * (g.bodies.1 - g.bodies.0).abs().max(g.reach);
    let (lo, hi) = (g.bodies.0.min(g.start) - pad, g.bodies.1.max(g.start + g.length) + pad);
    dashed(painter, &polyline(proj, [at(lo), at(hi)].into_iter()), thin);
    // The range itself, solid; a click on it shows the gizmo that moves the axis.
    let (over, clicked) = if g.placed.is_some() && !k.placing { axis_click(ui, proj, g) } else { (false, false) };
    let line = if over { Stroke::new(3.5, t.accent) } else { Stroke::new(2.0, t.manipulator) };
    painter.add(Shape::line(polyline(proj, [at(g.start), at(g.start + g.length)].into_iter()), line));
    if over {
        ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
    }
    k.placing |= clicked;
    if let Some(from) = g.placed.as_ref().filter(|_| k.placing) {
        place_handles(app, ui, painter, proj, k, from, grips, step, len);
    }
    let end = at(g.twist.map_or(g.start + g.length, |t| t.ring.0));
    let span = (g.bodies.1 - g.bodies.0).abs();
    match k.op {
        Op::Twist => {
            let r = twist_ring(g);
            let a = g.twist.map_or(0.0, |t| t.ring.1);
            // Lined up with a line: the turn from the side that is.
            let side = g.twist.and_then(|t| t.aligned).map(|(ways, _)| ways);
            let (e1, e2) = side.map_or((e1, e2), |[side, quarter]| (side, quarter));
            painter.add(Shape::line(circle(proj, end, e1, e2, r), Stroke::new(1.0, t.manipulator.gamma_multiply(0.5))));
            // Where the turn starts, and the arc it goes through; a side lined up, right across.
            let from = if side.is_some() { end - e1 * r } else { end };
            painter.add(Shape::line(polyline(proj, [from, end + e1 * r].into_iter()), thin));
            if side.is_some() {
                let to = (e1 * det::cos(a) + e2 * det::sin(a)) * r;
                painter.add(Shape::line(polyline(proj, [end - to, end + to].into_iter()), Stroke::new(2.0, t.accent)));
            }
            let arc = polyline(
                proj,
                (0..=48).map(|i| {
                    let s = a * f64::from(i) / 48.0;
                    end + (e1 * det::cos(s) + e2 * det::sin(s)) * r
                }),
            );
            painter.add(Shape::line(arc, Stroke::new(2.0, t.manipulator)));
        }
        _ => {
            let [s1, s2] = g.scales.unwrap_or([1.0; 2]);
            let start = at(g.start);
            painter.add(Shape::line(circle(proj, start, e1, e2, g.reach), Stroke::new(1.0, t.manipulator.gamma_multiply(0.5))));
            painter.add(Shape::line(circle(proj, end, e1 * s1, e2 * s2, g.reach), Stroke::new(1.5, t.manipulator)));
        }
    }
    let ways = cross_ways(proj, g);
    for s in [g.start, g.start + g.length] {
        cross_at(painter, proj, at(s), ways, range_arm(g), (3.5, Stroke::new(1.5, t.manipulator)));
    }
    let ends = [g.start, g.start + g.length].into_iter().zip(k.limits).map(|(s, picked)| (at(s), picked));
    for (at, _) in ends.filter(|(_, picked)| *picked) {
        picked_mark(painter, proj, at);
    }
    if k.op == Op::Taper {
        for (_, at, _) in scale_dots(k, g, end).filter(|(.., picked)| *picked) {
            picked_mark(painter, proj, at);
        }
    }
    if let Some((_, zero)) = g.twist.and_then(|t| t.rate).filter(|_| k.zero) {
        picked_mark(painter, proj, at(zero));
    }
    for (name, w) in grips {
        let label = match SCALE_DOTS.iter().position(|dot| dot == name) {
            Some(way) => scale_name(app, g.across.and_then(|_| g.ways.get(way).copied())),
            None => dot_label(app, name).to_string(),
        };
        let Some(p) = grip(ui, painter, proj, (name, label), *w) else { continue };
        // On to another handle: done with the axis.
        k.placing = false;
        let Some(p) = p else { continue };
        match *name {
            "deform:start" => {
                if let Some(s) = crate::canvas::along(proj, p, g.origin + ways[0] * range_arm(g), g.dir) {
                    let s = s.min(g.start + g.length - 0.01 * span);
                    k.start = len(settled(s - g.ends.0, 0.01 * span));
                }
            }
            "deform:end" => {
                if let Some(s) = crate::canvas::along(proj, p, g.origin - ways[0] * range_arm(g), g.dir) {
                    let s = s.max(g.start + 0.01 * span);
                    k.end = len(settled(g.ends.1 - s, 0.01 * span));
                }
            }
            "deform:angle" | "deform:rate" => {
                if let Some(q) = on_plane(proj, p, end, (e1, e2)) {
                    k.angle = deg_text(turn_near(q, end, (e1, e2), g.twist.map_or(0.0, |t| t.ring.1)));
                }
            }
            "deform:zero" => {
                if let Some(s) = crate::canvas::along(proj, p, g.origin, g.dir)
                    && let Some(rate) = &mut k.rate
                {
                    let share = ((s - g.start) / g.length).clamp(0.0, 1.0);
                    let free = crate::tool_modifiers::manipulator_free();
                    let stop = [0.0, 0.5, 1.0].into_iter().find(|to| !free && (share - to).abs() < 0.03);
                    let percent = stop.map_or(if free { (share * 1000.0).round() / 10.0 } else { (share * 100.0).round() }, |to| to * 100.0);
                    rate.zero_at = format!("{percent}");
                }
            }
            "deform:scale" | "deform:scale_2" => {
                let way = usize::from(*name != SCALE_DOTS[0]);
                let (from, dir, per) = scale_way(g, end, way);
                if let Some(s) = crate::canvas::along(proj, p, from, dir) {
                    let mut sc = (s / per).max(0.01);
                    if !crate::tool_modifiers::manipulator_free() {
                        sc = ((sc / 0.05).round() * 0.05).max(0.05);
                    }
                    let text = scale_text(sc);
                    if way == 0 {
                        k.scale = text;
                    } else {
                        k.scale_2 = text;
                    }
                }
            }
            _ => {}
        }
    }
}

/// `v`, or 0 within `near` of it, so a drag comes back to the bodies' middle or end.
fn settled(v: f64, near: f64) -> f64 {
    if v.abs() < near { 0.0 } else { v }
}

/// How far the picked bodies reach from the point `o` in the direction `way`, as they are shown.
fn reach_to(app: &SolveApp, bodies: &[String], o: Vec3, way: Vec3) -> f64 {
    let state = app.session.model.state();
    let mut far = 0.0_f64;
    for body in bodies.iter().filter_map(|name| state.body(name)) {
        far = span_along_axis(&body.mesh().positions, o, way).map_or(far, |[_, most]| far.max(most));
    }
    far
}

/// The most the bodies can be turned the way of `sign`: short of closing on themselves, and of the
/// axis meeting the material on its side of the plane.
fn most_turn(app: &SolveApp, bodies: &[String], v: &BendView, sign: f64) -> f64 {
    let inside = reach_to(app, bodies, v.at.origin, v.at.normal * sign);
    if inside > 1e-9 { FULL_TURN.min(0.98 * v.bent_length() / inside) } else { FULL_TURN }
}

/// The way from the plane's point to where the bend puts the end of a part that turns by `turn`
/// (radians) over `run` mm and goes straight on for `on` mm, as an angle from the plane. It grows
/// with the turn: half of it for the part that turns, all of it for the straight one.
fn way_to_end(turn: f64, run: f64, on: f64) -> f64 {
    let half = 0.5 * turn;
    let (sin, cos) = half.det_sin_cos();
    let chord = if half.abs() < 1e-6 { run } else { run * sin / half };
    half + det::atan2(on * sin, chord + on * cos)
}

/// The turn a drag to `q` asks for: the one that puts the bent line's end on the line from the plane's
/// point to `q`.
fn turn_at(v: &BendView, q: Vec3) -> f64 {
    let end = v.grip();
    let (run, on) = v.turning(end);
    let (run, on, share) = (run.abs().max(1e-9), on.abs(), (run.abs() / v.bent_length()).max(1e-6));
    let now = way_to_end(v.at.angle() * share, run, on);
    let way = turn_near(q, v.at.origin, (v.at.along * end.signum(), v.at.normal), now);
    // The turn grows with the way, so halving finds it.
    let (mut low, mut high) = (0.0, std::f64::consts::TAU);
    for _ in 0..50 {
        let mid = 0.5 * (low + high);
        if way_to_end(mid, run, on) < way.abs() { low = mid } else { high = mid }
    }
    low * way.signum() / share
}

/// The bend circle: the plane lies along it, `radius` from the axis.
fn bend_circle(painter: &egui::Painter, proj: &Proj, v: &BendView, towards: Vec3, radius: f64, stroke: Stroke) {
    let centre = v.at.origin + towards * radius;
    // Closer together near the plane, where a large circle is seen.
    let at = |i: i32| {
        let f = f64::from(i) / 64.0;
        let (sin, cos) = (std::f64::consts::PI * f * f * f).det_sin_cos();
        proj.to_screen(centre + (v.at.along * sin - towards * cos) * radius)
    };
    for i in -64..64 {
        if let (Some(a), Some(b)) = (at(i), at(i + 1)) {
            painter.line_segment([a, b], stroke);
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn bend_handles(
    app: &SolveApp,
    ui: &mut egui::Ui,
    painter: &egui::Painter,
    proj: &Proj,
    k: &mut DeformBody,
    v: &BendView,
    grips: &[(&'static str, Vec3)],
    (thin, clicks, bodies): (Stroke, bool, &[String]),
    step: f64,
    len: &dyn Fn(f64) -> String,
) {
    let t = Tokens::get();
    let on_dot = |p: Pos2| grips.iter().any(|(_, w)| px_from(proj, *w, p).is_some_and(|d| d < 11.0));
    let over = clicks
        && v.placed.is_some()
        && !k.placing
        && ui
            .input(|i| i.pointer.hover_pos().filter(|_| !i.pointer.any_down()))
            .is_some_and(|p| ui.rect_contains_pointer(proj.rect) && on_neutral(proj, v, p) && !on_dot(p));
    // The neutral plane, the layer that keeps its length, as it lies before the bend: faint, so the
    // bodies show through it.
    let quad = polyline(proj, plane_corners(v).into_iter());
    if quad.len() == 4 {
        let fill = egui::Color32::from_rgba_unmultiplied(t.accent.r(), t.accent.g(), t.accent.b(), if over || k.placing { 70 } else { 35 });
        painter.add(Shape::convex_polygon(quad.clone(), fill, Stroke::NONE));
        let mut edge = quad;
        edge.push(edge[0]);
        dashed(painter, &edge, Stroke::new(1.0, t.accent));
    }
    if over {
        ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
    }
    // The circle it is bent round, with the axis through its centre.
    if let Some((towards, radius)) = v.at.axis_at().filter(|_| k.by_radius || v.round) {
        let centre = v.at.origin + towards * radius;
        bend_circle(painter, proj, v, towards, radius, Stroke::new(1.5, t.manipulator));
        dashed(painter, &polyline(proj, [v.at.origin, centre].into_iter()), thin);
        let pad = plane_pad(v);
        let axis = [centre + v.at.axis * (v.across.0 - pad), centre + v.at.axis * (v.across.1 + pad)];
        painter.add(Shape::line(polyline(proj, axis.into_iter()), Stroke::new(2.5, t.accent)));
    }
    // The plane's middle line where the bend puts it: heavy where it turns, light where it runs straight.
    let ((lo, hi), run) = (v.at.ends, v.at.run);
    let bent = |from: f64, to: f64| polyline(proj, (0..=96).map(|i| v.bent(from + (to - from) * f64::from(i) / 96.0)));
    for (line, width) in [(bent(lo.min(run.0), run.0), 1.2), (bent(run.1, hi.max(run.1)), 1.2), (bent(run.0, run.1), 2.5)] {
        painter.add(Shape::line(line.clone(), Stroke::new(width + 2.0, HALO)));
        painter.add(Shape::line(line, Stroke::new(width, t.manipulator)));
    }
    if !k.picked {
        painter.add(Shape::line(bent(v.far_end(), v.grip()), Stroke::new(1.2, t.manipulator)));
    }
    for arm in [true, false].into_iter().flat_map(|first| limit_cross(v, first)) {
        let line = polyline(proj, arm.into_iter());
        painter.add(Shape::line(line.clone(), Stroke::new(3.5, HALO)));
        painter.add(Shape::line(line, Stroke::new(1.5, t.manipulator)));
    }
    for (s, _) in [v.at.run.0, v.at.run.1].into_iter().zip(k.limits).filter(|(_, picked)| *picked) {
        picked_mark(painter, proj, v.bent(s));
    }
    // The gizmo has its own mark there.
    if v.placed.is_some() && !k.placing {
        plane_cross(painter, proj, v);
    }
    if let Some(from) = v.placed.as_ref().filter(|_| k.placing) {
        place_handles(app, ui, painter, proj, k, from, grips, step, len);
    }
    for (name, w) in grips {
        if *name == "deform:bend" {
            bend_arrows(painter, proj, v, *w);
        }
        let Some(p) = grip(ui, painter, proj, (name, dot_label(app, name).to_string()), *w) else { continue };
        // On to another handle: done with the plane.
        k.placing = false;
        let Some(p) = p else { continue };
        match *name {
            "deform:start" | "deform:end" => {
                let (first, (lo, hi), least) = (*name == "deform:start", v.at.ends, 0.01 * v.length());
                // The two stay apart, and a picked axis between them.
                let most = if v.round { 0.0 } else { f64::INFINITY };
                let (from, to) = if first { (lo, most.min(v.at.run.1 - least)) } else { ((-most).max(v.at.run.0 + least), hi) };
                if from >= to {
                    continue;
                }
                let Some(s) = limit_at(proj, v, (first, k.by_radius), (from, to), p) else { continue };
                if first {
                    k.start = len(settled(s - lo, least));
                } else {
                    k.end = len(settled(hi - s, least));
                }
            }
            "deform:bend" => {
                // Seen edge-on the arc is a line, on which no turn can be read.
                if is_square_to(proj.ray(p).1, v.at.axis, 0.03) {
                    continue;
                }
                let Some(q) = on_plane(proj, p, v.at.origin, (v.at.along, v.at.normal)) else { continue };
                let turn = turn_at(v, q);
                let most = most_turn(app, bodies, v, turn.signum());
                let turn = stepped_turn(turn, most);
                if !k.by_radius {
                    k.bend = degrees(turn);
                } else if turn.abs() > 1e-9 {
                    k.radius = len(v.bent_length() / turn);
                }
            }
            "deform:radius" => {
                if let Some(s) = crate::canvas::along(proj, p, v.at.origin, v.at.normal) {
                    let least = v.bent_length() / most_turn(app, bodies, v, s.signum());
                    k.radius = len(s.signum() * s.abs().max(least));
                }
            }
            _ => {}
        }
    }
}

/// `turn` (radians) in steps of 5 degrees, or as it is while a drag is freed, and no more than `most`
/// either way.
fn stepped_turn(turn: f64, most: f64) -> f64 {
    let step = if crate::tool_modifiers::manipulator_free() { 0.1f64 } else { 5.0 }.to_radians();
    let n = (turn.abs() / step).round().min((most / step + 1e-9).floor());
    n * step * turn.signum()
}

/// A small cross on the neutral plane at its own point, the one that stays put.
fn plane_cross(painter: &egui::Painter, proj: &Proj, v: &BendView) {
    let t = Tokens::get();
    let at = v.at.origin + v.at.along * v.still();
    cross_at(painter, proj, at, [v.at.along, v.at.axis], 0.025 * v.length(), (4.0, Stroke::new(2.0, t.accent)));
}

/// Two small arrows on the bend's dot, the two ways it can go: square to the bent line's end.
fn bend_arrows(painter: &egui::Painter, proj: &Proj, v: &BendView, at: Vec3) {
    let t = Tokens::get();
    let (sin, cos) = (v.at.curvature * v.turning(v.far_end()).0).det_sin_cos();
    let way = v.at.normal * cos - v.at.along * sin;
    let tip = 0.1 * v.length();
    let (Some(p), Some(q)) = (proj.to_screen(at), proj.to_screen(at + way * tip)) else { return };
    // Seen from straight above the plane they would point at the viewer.
    let dir = q - p;
    if dir.length() < 4.0 {
        return;
    }
    let Some([x, y]) = screen_unit([dir.x.into(), dir.y.into()]) else { return };
    let (u, stroke) = (vec2(x as f32, y as f32), Stroke::new(2.0, t.manipulator));
    let n = vec2(-u.y, u.x);
    for u in [u, -u] {
        let (from, to) = (p + u * 9.0, p + u * 24.0);
        painter.line_segment([from, to], Stroke::new(4.0, HALO));
        painter.add(Shape::convex_polygon(vec![to + u * 6.0, to + n * 4.5, to - n * 4.5], t.manipulator, Stroke::new(1.0, HALO)));
        painter.line_segment([from, to], stroke);
    }
}

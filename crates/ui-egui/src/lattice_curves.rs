//! Curve/Lattice Deform's guide curves: sketch curves that bend the lattice at their pivots
//! before its points are moved. The list with its tree, the pivots' values, and in the view the
//! curves as they are bent, their pivots to drag along them, and on the picked pivot a ring for the
//! direction and a dial for the amount.
use std::cell::RefCell;
use std::sync::Arc;

use cad_geom::dimension::{screen_distance, screen_line_share};
use cad_values::Vec3;
use egui::{Pos2, Rect, Sense, Stroke, Vec2, vec2};
use solidcraft_engine::Sel;
use solidcraft_engine::doc::{LatticeCurve, LatticePivot, SketchId};
use solidcraft_kernel::services::lattice::{Guides, lattice_guides};
use solidcraft_theme::Tokens;

use crate::SolveApp;
use crate::context_menu::Target;
use crate::dialogs::tool_body::ToolBody;
use crate::dialogs_lattice::{Grid, LatticeBody, options};
use crate::gizmo;
use crate::lattice_pose::Ask;
use crate::selection::{CURVES, SelInput};
use crate::tool_form::{Content, Control, Field};
use crate::ui_kit::BackingTooltipExt as _;
use crate::viewport::Proj;
use solidcraft_ui_intent::form::{ListAct, ListRow};

pub(crate) const INPUT: &str = "Guide curves";
/// A hinge's width when it is first made one, as a share of the curve.
const WIDTH: f64 = 0.1;
/// How finely a curve is drawn.
const PIECES: usize = 128;
/// The ring's and the dial's radius on screen.
const RING: f64 = 42.0;
const DIAL: f64 = 72.0;
const HALF: f32 = 7.0;

/// A guide curve in the dialog: what is saved, with the pick it came from.
#[derive(Clone, Debug, PartialEq)]
pub struct Curve {
    pub sketch: u64,
    pub id: String,
    /// Unlike the others'.
    pub name: String,
    pub parent: Option<usize>,
    pub pivots: Vec<LatticePivot>,
}

pub(crate) fn pivot(at: f64) -> LatticePivot {
    LatticePivot::new(at)
}

impl Curve {
    fn is(&self, s: &Sel) -> bool {
        matches!(s, Sel::SketchCurve { id, sketch: Some(k) } if *id == self.id && *k == self.sketch)
    }

    pub fn pick(&self) -> Sel {
        Sel::SketchCurve { id: self.id.clone(), sketch: Some(self.sketch) }
    }

    /// The same sketch curve, whatever is done with it.
    pub fn same(&self, other: &Curve) -> bool {
        self.id == other.id && self.sketch == other.sketch
    }

    /// As it was picked: one flat pivot in the middle.
    pub fn plain(&self) -> bool {
        self.pivots == [pivot(0.5)]
    }
}

/// The field the curves are picked into. It shows in its own section, not with the bodies.
pub(crate) fn input() -> SelInput {
    SelInput::new(INPUT, CURVES, true).follows_control()
}

pub(crate) fn from_doc(curves: &[LatticeCurve]) -> Vec<Curve> {
    let mut out: Vec<Curve> = curves
        .iter()
        .map(|c| Curve {
            sketch: c.sketch.0,
            id: c.curve.clone(),
            name: c.name.clone(),
            parent: c.parent.map(|p| p as usize),
            pivots: c.pivots.clone(),
        })
        .collect();
    for i in 0..out.len() {
        if out[i].name.is_empty() {
            out[i].name = free_name(&out);
        }
    }
    out
}

/// "Curve 1", or the next number no curve has.
fn free_name(curves: &[Curve]) -> String {
    let taken = |n: &String| curves.iter().any(|c| crate::lattice_pose::same_name(&c.name, n));
    (1..).map(|n| tr!("ui.lattice.curve", number = &n.to_string())).find(|n| !taken(n)).unwrap_or_default()
}

pub(crate) fn to_doc(curves: &[Curve]) -> Vec<LatticeCurve> {
    curves
        .iter()
        .map(|c| LatticeCurve {
            sketch: SketchId(c.sketch),
            curve: c.id.clone(),
            name: c.name.clone(),
            parent: c.parent.map(|p| p as u32),
            pivots: c.pivots.clone(),
        })
        .collect()
}

/// Takes curve `i` out; those attached to it go to what it was attached to.
fn remove(curves: &mut Vec<Curve>, i: usize) {
    let up = curves.remove(i).parent;
    let past = |p: usize| if p > i { p - 1 } else { p };
    for c in curves {
        c.parent = if c.parent == Some(i) { up } else { c.parent }.map(past);
    }
}

/// Whether curve `i` is `of` or hangs on it, however far down.
fn under(curves: &[Curve], i: usize, of: usize) -> bool {
    let mut at = Some(i);
    for _ in 0..=curves.len() {
        match at {
            Some(j) if j == of => return true,
            Some(j) => at = curves.get(j).and_then(|c| c.parent),
            None => return false,
        }
    }
    true
}

/// Brings the curves in line with the picks. A curve picked just now becomes the one shown.
pub(crate) fn sync(k: &mut LatticeBody, inputs: &[SelInput]) {
    let picks = crate::selection::items(inputs, 1);
    while let Some(i) = k.curves.iter().position(|c| !picks.iter().any(|s| c.is(s))) {
        remove(&mut k.curves, i);
        k.curve = None;
    }
    for s in picks {
        if let Sel::SketchCurve { id, sketch: Some(sketch) } = s
            && !k.curves.iter().any(|c| c.is(s))
        {
            let name = free_name(&k.curves);
            k.curves.push(Curve { sketch: *sketch, id: id.clone(), name, parent: None, pivots: vec![pivot(0.5)] });
            k.show_curve(Some(k.curves.len() - 1));
        }
    }
}

/// A click on a curve that is in already shows it: taking it out, with its pivots, is for the list.
pub(crate) fn picked_again(k: &mut LatticeBody, s: &Sel) -> bool {
    let i = k.curves.iter().position(|c| c.is(s));
    if i.is_some() && k.curve != i {
        k.show_curve(i);
    }
    i.is_some()
}

/// The lattice as the curves bend it.
pub(crate) struct Shape {
    /// `None` without curves, or when one cannot guide: `error` says why.
    pub guides: Option<Guides>,
    pub error: Option<String>,
    /// The lattice's points before their own moves.
    pub base: Vec<Vec3>,
}

fn vec3(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

fn xyz(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

type Kept = (Arc<Grid>, u64, Vec<Curve>, Arc<Shape>);

thread_local! {
    /// The last shape asked for: it is wanted several times a frame.
    static SHAPE: RefCell<Option<Kept>> = const { RefCell::new(None) };
}

pub(crate) fn shape(app: &SolveApp, k: &LatticeBody, g: &Arc<Grid>) -> Arc<Shape> {
    let rev = app.session.revision;
    let kept = SHAPE.with(|s| s.borrow().as_ref().filter(|(at, r, c, _)| Arc::ptr_eq(at, g) && *r == rev && *c == k.curves).map(|(.., s)| s.clone()));
    if let Some(s) = kept {
        return s;
    }
    let mut made = Shape { guides: None, error: None, base: g.rest.clone() };
    if !k.curves.is_empty() {
        let s = &app.session;
        match solidcraft_engine::doc::lattice_guides(&s.doc, &s.model.state(), s.active_component, &to_doc(&k.curves)) {
            Ok(guides) => {
                made.guides = lattice_guides(&options(g.around, g.counts, &[], guides)).ok();
                if let Some(guides) = made.guides.as_ref().filter(|g| g.bends()) {
                    made.base = g.rest.iter().map(|p| vec3(guides.carry(xyz(*p)))).collect();
                }
            }
            Err(e) => made.error = Some(e.to_string()),
        }
    }
    let made = Arc::new(made);
    SHAPE.with(|s| *s.borrow_mut() = Some((g.clone(), rev, k.curves.clone(), made.clone())));
    made
}

/// How far each of the lattice's points is from where it rests, by the curves and its own move.
pub(crate) fn displacements(k: &LatticeBody, g: &Grid, s: &Shape) -> Vec<[f64; 3]> {
    s.base.iter().zip(&g.rest).zip(&k.moves).map(|((b, r), m)| xyz(*b - *r + vec3(*m))).collect()
}

/// Where a place at rest goes: with the lattice, as the bodies do, or beyond it with the curves.
fn moved(g: &Grid, s: &Shape, by: &[[f64; 3]], p: Vec3) -> Vec3 {
    let (lo, hi) = (g.rest[0], g.rest[g.rest.len() - 1]);
    let (a, b, c) = (xyz(p), xyz(lo), xyz(hi));
    if (0..3).any(|i| a[i] < b[i] || a[i] > c[i]) {
        return s.guides.as_ref().map_or(p, |g| vec3(g.carry(a)));
    }
    let basis: [_; 3] = std::array::from_fn(|i| g.map.basis(i, a[i]));
    let mut out = p;
    for (i, x) in basis[0].1.iter().enumerate() {
        for (j, y) in basis[1].1.iter().enumerate() {
            for (l, z) in basis[2].1.iter().enumerate() {
                let at = ((basis[0].0 + i) * g.counts[1] + basis[1].0 + j) * g.counts[2] + basis[2].0 + l;
                if let Some(m) = by.get(at) {
                    out += vec3(*m) * (x[0] * y[0] * z[0]);
                }
            }
        }
    }
    out
}

// ---- the dialog ----

/// The rows in the order of the tree: each curve with how deep it hangs.
fn tree(curves: &[Curve]) -> Vec<(usize, usize)> {
    fn below(curves: &[Curve], of: Option<usize>, depth: usize, out: &mut Vec<(usize, usize)>) {
        for (i, _) in curves.iter().enumerate().filter(|(_, c)| c.parent == of) {
            if depth <= curves.len() {
                out.push((i, depth));
                below(curves, Some(i), depth + 1, out);
            }
        }
    }
    let mut out = Vec::new();
    below(curves, None, 0, &mut out);
    out
}

fn degrees(v: f64) -> String {
    format!("{}\u{b0}", (v * 10.0).round() / 10.0)
}

/// What a pivot does, in short: its bend, its twist and its scale, those that are used.
fn short(p: &LatticePivot) -> String {
    let mut out = Vec::new();
    if p.amount != 0.0 || p.idle() {
        out.push(degrees(p.amount));
    }
    if p.twist != 0.0 {
        out.push(format!("\u{21bb} {}", degrees(p.twist)));
    }
    if p.scales() != [1.0; 3] {
        out.push(format!("\u{d7} {}", p.scale));
    }
    out.join(" ")
}

pub(crate) fn rows(app: &SolveApp, host: &mut impl ToolBody, k: &mut LatticeBody, inputs: &mut [SelInput]) {
    host.show([Field::toggle("lattice_hide", tr!(app, "ui.lattice.hide"), &mut k.hide).reveals(&[INPUT])]);
    if k.curves.is_empty() {
        host.show([Field::content("lattice_no_curves", Content::Note(tr!(app, "ui.lattice.no_curves")))]);
        return;
    }
    let shape = crate::dialogs_lattice::grid(app, k, inputs).map(|g| shape(app, k, &g));
    if let Some(e) = shape.as_ref().and_then(|s| s.error.as_ref()) {
        host.show([Field::content("lattice_curve_error", Content::Error(e))]);
    }
    let ignored = |i: usize, j: usize| shape.as_ref().and_then(|s| s.guides.as_ref()).is_some_and(|g| g.ignored(i, j));
    let order = tree(&k.curves);
    let list = order
        .iter()
        .map(|(i, depth)| ListRow {
            label: k.curves[*i].name.clone(),
            detail: k.curves[*i].pivots.iter().filter(|p| !p.idle()).map(short).collect::<Vec<_>>().join(", "),
            depth: *depth,
            selected: k.curve == Some(*i),
            faint: false,
        })
        .collect();
    let mut act = None;
    let loose = tr!(app, "ui.lattice.curve_loose");
    host.show([Field::control(
        "lattice_curves",
        Control::List { id: "lattice_curves", rows: list, remove: tr!(app, "ui.lattice.delete"), loose: Some(loose), act: &mut act },
    )]);
    let at = |row: usize| order.get(row).map(|r| r.0);
    match act {
        Some(ListAct::Pick(row)) => k.show_curve(at(row).filter(|i| k.curve != Some(*i))),
        Some(ListAct::Remove(row)) => {
            if let Some(i) = at(row) {
                k.record(inputs);
                if let Some(input) = inputs.get_mut(1) {
                    input.items.retain(|s| !k.curves[i].is(s));
                }
                sync(k, inputs);
            }
        }
        Some(ListAct::Under(row, to)) => {
            if let Some(i) = at(row) {
                let to = to.and_then(at);
                if !to.is_some_and(|to| under(&k.curves, to, i)) && k.curves[i].parent != to {
                    k.record(inputs);
                    k.curves[i].parent = to;
                }
                k.show_curve(Some(i));
            }
        }
        Some(ListAct::Menu(row, p)) => {
            k.menu = at(row).map(|curve| (p.into(), Target::LatticeCurve { curve }));
            host.request_repaint();
        }
        None => {}
    }
    if order.len() > 1 {
        host.show([Field::hint("lattice_curve_hint", tr!(app, "ui.lattice.curve_hint"))]);
    }
    pose_rows(app, host, k, shape.as_ref().is_some_and(|s| s.guides.is_some()));
    let Some(i) = k.curve.filter(|i| *i < k.curves.len()) else { return reset_rows(app, host, k, inputs, None) };

    let list = k.curves[i]
        .pivots
        .iter()
        .enumerate()
        .map(|(j, p)| ListRow {
            label: tr!(app, "ui.lattice.pivot", number = &(j + 1).to_string()),
            detail: format!("{}% \u{b7} {}", (p.at * 100.0).round(), short(p)),
            depth: 0,
            selected: k.pivot == j,
            faint: ignored(i, j),
        })
        .collect();
    let (mut act, mut add) = (None, false);
    host.show([
        Field::content("lattice_pivots_title", Content::Caption(tr!(app, "ui.lattice.pivots"))),
        Field::control(
            "lattice_pivots",
            Control::List { id: "lattice_pivots", rows: list, remove: tr!(app, "ui.lattice.delete"), loose: None, act: &mut act },
        ),
        Field::action("lattice_pivot_add", tr!(app, "ui.lattice.pivot_add"), true, &mut add),
    ]);
    match act {
        Some(ListAct::Pick(j)) => k.pivot = j,
        Some(ListAct::Menu(pivot, p)) => {
            k.menu = Some((p.into(), Target::LatticePivot { curve: i, pivot }));
            host.request_repaint();
        }
        Some(ListAct::Remove(j)) if j < k.curves[i].pivots.len() => {
            k.record(inputs);
            k.curves[i].pivots.remove(j);
            k.pivot = k.pivot.min(k.curves[i].pivots.len().saturating_sub(1));
        }
        _ => {}
    }
    if add {
        k.record(inputs);
        let pivots = &mut k.curves[i].pivots;
        // Like the one shown but still flat, a little further on.
        let new = pivots.get(k.pivot).map_or_else(
            || pivot(0.5),
            |p| LatticePivot { at: if p.at < 0.85 { p.at + 0.15 } else { p.at - 0.15 }, amount: 0.0, twist: 0.0, scale: 1.0, ..p.clone() },
        );
        pivots.push(new);
        k.pivot = pivots.len() - 1;
    }
    if k.pivot < k.curves[i].pivots.len() {
        pivot_rows(app, host, k, i, shape.as_ref().and_then(|s| s.guides.as_ref()).map(|g| g.length(i)), ignored(i, k.pivot));
    }
    reset_rows(app, host, k, inputs, Some(i));
}

/// Save and Load Curve Deform, and what came of the last one.
fn pose_rows(app: &SolveApp, host: &mut impl ToolBody, k: &mut LatticeBody, can: bool) {
    let (mut save, mut load) = (false, false);
    host.show([
        Field::action("lattice_pose_save", tr!(app, "ui.lattice.pose_save"), can, &mut save),
        Field::action("lattice_pose_load", tr!(app, "ui.lattice.pose_load"), can, &mut load),
    ]);
    match &k.said {
        Some(Ok(text)) => _ = host.show([Field::content("lattice_pose_said", Content::Note(text))]),
        Some(Err(text)) => _ = host.show([Field::content("lattice_pose_said", Content::Error(text))]),
        None => {}
    }
    if save || load {
        k.said = None;
        k.ask = Some(if save { Ask::Save } else { Ask::Load });
        host.request_repaint();
    }
}

fn pivot_rows(app: &SolveApp, host: &mut impl ToolBody, k: &mut LatticeBody, i: usize, length: Option<f64>, ignored: bool) {
    let root = k.curves[i].parent.is_none();
    let length = length.unwrap_or(100.0).max(1e-3);
    let Some(p) = k.curves[i].pivots.get_mut(k.pivot) else { return };
    let modes = [tr!(app, "ui.lattice.curl"), tr!(app, "ui.lattice.hinge")];
    let mut mode = usize::from(p.hinge.is_some());
    let (mut percent, mut width) = (p.at * 100.0, p.hinge.unwrap_or(length * WIDTH));
    let mut changed = [false; 6];
    let [a, b, c, d, e, f] = &mut changed;
    let turn = |v: f64| format!("{v:.0}\u{b0}");
    let slider = |label, value, range, format, changed| Control::Slider { label, value, range, logarithmic: false, format, changed };
    host.show([Field::segments("lattice_pivot_mode", tr!(app, "ui.lattice.mode"), &mut mode, &modes, &["lattice_curl", "lattice_hinge"])]);
    host.show([
        Field::control("lattice_amount", slider(tr!(app, "ui.lattice.amount"), &mut p.amount, -180.0..=180.0, turn, a)),
        Field::control("lattice_position", slider(tr!(app, "ui.lattice.position"), &mut percent, 0.0..=100.0, |v| format!("{v:.0} %"), b)),
        Field::control("lattice_direction", slider(tr!(app, "ui.lattice.direction"), &mut p.direction, -180.0..=180.0, turn, c))
            .with_help(tr!(app, "ui.lattice.direction_help")),
    ]);
    if mode == 1 {
        host.show([Field::control(
            "lattice_width",
            slider(tr!(app, "ui.lattice.width"), &mut width, 0.0..=length * 0.5, |v| format!("{v:.1} mm"), d),
        )]);
    }
    let mut size = p.scale * 100.0;
    host.show([
        Field::control("lattice_twist", slider(tr!(app, "ui.lattice.twist"), &mut p.twist, -360.0..=360.0, turn, e))
            .with_help(tr!(app, "ui.lattice.twist_help")),
        Field::control("lattice_scale", slider(tr!(app, "ui.lattice.taper"), &mut size, 10.0..=200.0, |v| format!("{v:.0} %"), f))
            .with_help(tr!(app, "ui.lattice.taper_help")),
    ]);
    let [long, wide, high] = &mut p.scaled;
    host.show([
        Field::toggle("lattice_scale_width", tr!(app, "ui.lattice.taper_width"), wide),
        Field::toggle("lattice_scale_height", tr!(app, "ui.lattice.taper_height"), high),
        Field::toggle("lattice_scale_length", tr!(app, "ui.lattice.taper_length"), long),
    ]);
    let round = |v: f64, by: f64| (v * by).round() / by;
    p.twist = round(p.twist, 10.0);
    if changed[5] {
        p.scale = round(size / 100.0, 100.0).max(0.05);
    }
    p.amount = round(p.amount, 10.0);
    p.direction = round(p.direction, 10.0);
    if changed[1] {
        p.at = round(percent / 100.0, 1000.0).clamp(0.0, 1.0);
    }
    if mode == 0 {
        p.hinge = None;
    } else if changed[3] || p.hinge.is_none() {
        p.hinge = Some(round(width, 100.0).max(0.01));
    }
    if root {
        let mut to = usize::from(p.to_start);
        let ways = [tr!(app, "ui.lattice.to_end"), tr!(app, "ui.lattice.to_start")];
        host.show([Field::segments("lattice_moves", tr!(app, "ui.lattice.moves"), &mut to, &ways, &["lattice_to_end", "lattice_to_start"])]);
        p.to_start = to == 1;
    }
    if ignored {
        host.show([Field::content("lattice_ignored", Content::Note(tr!(app, "ui.lattice.ignored")))]);
    }
    if changed.contains(&true) {
        k.slid = host.time_seconds();
    }
}

fn reset_rows(app: &SolveApp, host: &mut impl ToolBody, k: &mut LatticeBody, inputs: &[SelInput], i: Option<usize>) {
    let (mut this, mut all) = (false, false);
    let can = i.is_some_and(|i| !k.curves[i].plain());
    let any = k.curves.iter().any(|c| !c.plain());
    host.show([Field::control(
        "lattice_curve_reset",
        Control::Actions {
            buttons: vec![
                ("lattice_curve_reset_this", tr!(app, "ui.lattice.curve_reset"), can, &mut this),
                ("lattice_curve_reset_all", tr!(app, "ui.lattice.curves_reset"), any, &mut all),
            ],
        },
    )]);
    if this || all {
        k.record(inputs);
        for (_, c) in k.curves.iter_mut().enumerate().filter(|(j, _)| all || i == Some(*j)) {
            c.pivots = vec![pivot(0.5)];
        }
        k.pivot = 0;
    }
}

// ---- the view ----

/// A curve as it is bent, on screen at even steps.
fn line(proj: &Proj, g: &Grid, s: &Shape, by: &[[f64; 3]], i: usize) -> Vec<Pos2> {
    let Some(guides) = &s.guides else { return Vec::new() };
    (0..=PIECES).filter_map(|n| proj.to_screen(moved(g, s, by, vec3(guides.at(i, n as f64 / PIECES as f64))))).filter(|p| p.is_finite()).collect()
}

/// A place on the screen, as the maths on it takes it.
pub(crate) fn screen(p: Pos2) -> [f64; 2] {
    [p.x.into(), p.y.into()]
}

/// How far along the line, 0 to 1, the place nearest to `p` is, and its distance.
fn along(line: &[Pos2], p: Pos2) -> (f64, f32) {
    let line: Vec<[f64; 2]> = line.iter().map(|p| screen(*p)).collect();
    let (share, far) = screen_line_share(&line, screen(p));
    (share, far as f32)
}

/// The curve under the pointer.
pub(crate) fn hit(app: &SolveApp, proj: &Proj, k: &LatticeBody, g: &Arc<Grid>, pos: Pos2) -> Option<usize> {
    if k.curves.is_empty() {
        return None;
    }
    let s = shape(app, k, g);
    let by = displacements(k, g, &s);
    (0..k.curves.len())
        .map(|i| (i, along(&line(proj, g, &s, &by, i), pos).1))
        .filter(|(_, d)| *d <= 7.0)
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(i, _)| i)
}

#[derive(Clone, Copy, PartialEq)]
enum Grip {
    Pivot(usize),
    Direction,
    Amount,
}

/// The picked pivot's ring or dial: where it is on screen at an angle in degrees.
struct Round {
    at: Vec<(f64, Pos2)>,
}

impl Round {
    fn new(proj: &Proj, c: Vec3, zero: Vec3, quarter: Vec3, px: f64) -> Option<Self> {
        let r = gizmo::mm_per_px(proj, c)? * px;
        let at = (-180..=180).filter_map(|a| {
            let (s, co) = cad_geom::det::sin_cos(f64::from(a).to_radians());
            Some((f64::from(a), proj.to_screen(c + zero * (co * r) + quarter * (s * r))?))
        });
        Some(Self { at: at.collect() })
    }

    fn place(&self, angle: f64) -> Option<Pos2> {
        self.at.iter().min_by(|a, b| (a.0 - angle).abs().total_cmp(&(b.0 - angle).abs())).map(|a| a.1)
    }

    /// The angle nearest to the pointer; `last` settles which of two that look alike.
    fn angle(&self, p: Pos2, last: f64) -> f64 {
        let near = |a: &(f64, Pos2)| screen_distance(screen(a.1), screen(p)) + (a.0 - last).abs() * 0.02;
        let a = self.at.iter().min_by(|a, b| near(a).total_cmp(&near(b))).map_or(last, |a| a.0);
        // Past half a turn it stops rather than jump to the other side.
        if (a - last).abs() > 180.0 { 180.0_f64.copysign(last) } else { a }
    }
}

struct Grips {
    pivots: Vec<Pos2>,
    ring: Option<Round>,
    dial: Option<Round>,
}

fn grips(proj: &Proj, k: &LatticeBody, g: &Grid, s: &Shape, by: &[[f64; 3]]) -> Option<Grips> {
    let guides = s.guides.as_ref()?;
    let i = k.curve.filter(|i| *i < k.curves.len())?;
    let place = |at: f64| moved(g, s, by, vec3(guides.at(i, at)));
    let pivots: Vec<Pos2> = k.curves[i].pivots.iter().filter_map(|p| proj.to_screen(place(p.at))).collect();
    let mut out = Grips { pivots, ring: None, dial: None };
    if let Some(p) = k.curves[i].pivots.get(k.pivot) {
        let c = place(p.at);
        let [t, left, up] = guides.frame(i, p.at).map(vec3);
        let (sin, cos) = cad_geom::det::sin_cos(p.direction.to_radians());
        let back = p.to_start && k.curves[i].parent.is_none();
        out.ring = Round::new(proj, c, up, left, RING);
        out.dial = Round::new(proj, c, if back { t * -1.0 } else { t }, up * cos + left * sin, DIAL);
    }
    Some(out)
}

impl Grips {
    fn all(&self, k: &LatticeBody) -> Vec<(Grip, Pos2)> {
        let mut out = Vec::new();
        if let Some(p) = k.curve.and_then(|i| k.curves.get(i)).and_then(|c| c.pivots.get(k.pivot)) {
            out.extend(self.dial.as_ref().and_then(|r| r.place(p.amount)).map(|at| (Grip::Amount, at)));
            out.extend(self.ring.as_ref().and_then(|r| r.place(p.direction)).map(|at| (Grip::Direction, at)));
        }
        out.extend(self.pivots.iter().enumerate().map(|(j, at)| (Grip::Pivot(j), *at)));
        out
    }
}

fn grab(at: Pos2) -> Rect {
    Rect::from_center_size(at, Vec2::splat(2.0 * HALF + 4.0))
}

pub(crate) fn owns_pointer(app: &SolveApp, proj: &Proj, k: &LatticeBody, g: &Arc<Grid>, p: Pos2) -> bool {
    if k.click == 1 || k.curve.is_none() {
        return false;
    }
    let s = shape(app, k, g);
    let by = displacements(k, g, &s);
    grips(proj, k, g, &s, &by).is_some_and(|h| h.all(k).iter().any(|(_, at)| grab(*at).contains(p)))
}

/// Draws the curves and the shown one's grips, and drags them.
pub(crate) fn show(
    app: &SolveApp,
    ui: &mut egui::Ui,
    painter: &egui::Painter,
    proj: &Proj,
    k: &mut LatticeBody,
    inputs: &[SelInput],
    g: &Arc<Grid>,
    hover: Option<usize>,
) {
    let t = Tokens::get();
    let s = shape(app, k, g);
    let by = displacements(k, g, &s);
    for i in 0..k.curves.len() {
        let on = k.curve == Some(i);
        let points = line(proj, g, &s, &by, i);
        if let Some(p) = points.get(PIECES / 3) {
            crate::scenario::publish_handle(&format!("lattice:curve_{i}"), *p);
        }
        let ink = if on || hover == Some(i) { t.warning } else { t.accent };
        painter.line(points.clone(), Stroke::new(5.0, t.viewport_top.gamma_multiply(0.6)));
        painter.line(points, Stroke::new(if on { 3.0 } else { 2.0 }, ink));
    }
    if k.click == 1 {
        k.held = None;
        return;
    }
    let Some(h) = grips(proj, k, g, &s, &by) else {
        k.held = None;
        return;
    };
    let Some(i) = k.curve else { return };
    if let Some(p) = k.curves[i].pivots.get(k.pivot).cloned() {
        let ring = |r: &Round| r.at.iter().map(|a| a.1).collect::<Vec<_>>();
        if let Some(r) = &h.dial {
            painter.line(ring(r), Stroke::new(1.0, t.warning.gamma_multiply(0.35)));
            let turned = r.at.iter().filter(|a| a.0 * p.amount >= 0.0 && a.0.abs() <= p.amount.abs()).map(|a| a.1).collect();
            painter.line(turned, Stroke::new(3.0, t.warning));
        }
        if let Some(r) = &h.ring {
            painter.line(ring(r), Stroke::new(1.5, t.manipulator));
            if let (Some(at), Some(to)) = (h.pivots.get(k.pivot), r.place(p.direction)) {
                painter.line_segment([*at, to], Stroke::new(1.5, t.manipulator));
            }
        }
    }
    let mut dragged = false;
    // From some sides two grips lie on each other: the one nearest to the pointer goes on top.
    let mut all = h.all(k);
    if let Some(p) = ui.input(|i| i.pointer.hover_pos()) {
        all.sort_by(|a, b| b.1.distance_sq(p).total_cmp(&a.1.distance_sq(p)));
    }
    for (grip, at) in all {
        let (name, tip) = match grip {
            Grip::Pivot(j) => (format!("lattice:pivot_{j}"), tr!("ui.lattice.pivot_tip")),
            Grip::Direction => ("lattice:pivot_direction".into(), tr!("ui.lattice.direction_tip")),
            Grip::Amount => ("lattice:pivot_amount".into(), tr!("ui.lattice.amount_tip")),
        };
        crate::scenario::publish_handle(&name, at);
        let r = crate::motion::handle(ui, grab(at), egui::Id::unique("sc_lattice_curve").with(&name), Sense::click_and_drag());
        let on = r.dragged() || r.drag_stopped();
        let hot = on || r.hovered();
        let edge = Stroke::new(1.5, if hot { t.text } else { t.viewport_top });
        match grip {
            Grip::Pivot(j) => {
                let faint = s.guides.as_ref().is_some_and(|g| g.ignored(i, j));
                let half = if j == k.pivot { HALF } else { HALF - 2.0 };
                let ink = if j == k.pivot { t.warning } else { t.manipulator };
                let ends = [vec2(0.0, -half), vec2(half, 0.0), vec2(0.0, half), vec2(-half, 0.0)].map(|v| at + v);
                painter.add(egui::Shape::convex_polygon(ends.to_vec(), if faint { ink.gamma_multiply(0.4) } else { ink }, edge));
            }
            Grip::Direction => _ = painter.circle(at, HALF - 2.0, t.manipulator, edge),
            Grip::Amount => _ = painter.circle(at, HALF - 1.0, t.warning, edge),
        }
        if let Grip::Pivot(j) = grip
            && (r.clicked() || r.drag_started())
        {
            k.pivot = j;
        }
        if let (Grip::Pivot(pivot), true, Some(p)) = (grip, r.secondary_clicked(), r.interact_pointer_pos()) {
            k.menu = Some((p, Target::LatticePivot { curve: i, pivot }));
            ui.ctx().request_repaint();
        }
        if on && let Some(p) = r.interact_pointer_pos() {
            dragged = true;
            crate::tool_modifiers::set_manipulator_dragging(true);
            if k.held.is_none() {
                k.record(inputs);
                // Along the curve as it was: it bends anew under the drag.
                k.held = Some(line(proj, g, &s, &by, i));
            }
            let free = crate::tool_modifiers::manipulator_free();
            let snap = |v: f64, step: f64| (v / step).round() * step;
            let held = k.held.clone().unwrap_or_default();
            let active = if let Grip::Pivot(j) = grip { j } else { k.pivot };
            let Some(v) = k.curves[i].pivots.get_mut(active) else { continue };
            let label = match grip {
                Grip::Pivot(_) => {
                    v.at = snap(along(&held, p).0, if free { 0.001 } else { 0.01 }).clamp(0.0, 1.0);
                    format!("{:.0} %", v.at * 100.0)
                }
                Grip::Direction => {
                    v.direction = h.ring.as_ref().map_or(v.direction, |r| snap(r.angle(p, v.direction), if free { 1.0 } else { 5.0 }));
                    degrees(v.direction)
                }
                Grip::Amount => {
                    v.amount = h.dial.as_ref().map_or(v.amount, |r| snap(r.angle(p, v.amount), if free { 1.0 } else { 5.0 }));
                    degrees(v.amount)
                }
            };
            painter.text(p + vec2(16.0, -16.0), egui::Align2::LEFT_BOTTOM, label, egui::FontId::proportional(13.0), t.accent);
            if r.drag_stopped() {
                k.held = None;
            }
        } else if r.hovered() {
            r.backing_on_hover_text(tip);
        }
    }
    if !dragged {
        k.held = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn curves(parents: &[Option<usize>]) -> Vec<Curve> {
        parents
            .iter()
            .enumerate()
            .map(|(i, p)| Curve { sketch: 1, id: format!("c{i}"), name: format!("c{i}"), parent: *p, pivots: vec![pivot(0.5)] })
            .collect()
    }

    #[test]
    fn a_curve_taken_out_hands_on_its_children() {
        let mut c = curves(&[None, Some(0), Some(1), Some(0)]);
        assert_eq!(tree(&c), [(0, 0), (1, 1), (2, 2), (3, 1)]);
        assert!(under(&c, 2, 0) && !under(&c, 3, 1) && under(&c, 1, 1));
        remove(&mut c, 1);
        assert_eq!(c.iter().map(|c| c.parent).collect::<Vec<_>>(), [None, Some(0), Some(0)]);
        remove(&mut c, 0);
        assert_eq!(c.iter().map(|c| c.parent).collect::<Vec<_>>(), [None, None]);
    }
}

//! Curve/Lattice Deform (`body.lattice`): a lattice of points round the picked bodies, whose
//! points are picked and moved, turned and scaled in the view ([`crate::lattice_handles`]). The
//! bodies' display mesh follows at once ([`crate::lattice_preview`]). The kernel's solid can take many
//! seconds, so it is made only on OK or when asked for with Update Exact Shape.
//!
//! The lattice's points per direction follow the bodies' proportions until they are set by hand;
//! another number keeps the shape as near as the new lattice can. Undo and Redo are buttons and step
//! through every change of the dialog, one drag or typed value at a time.
use std::cell::RefCell;
use std::collections::BTreeSet;
use std::hash::{Hash as _, Hasher as _};
use std::sync::Arc;

use cad_values::Vec3;
use serde_json::{Map, Value, json};
use solidcraft_engine::Sel;
use solidcraft_engine::doc::{Feature, FeatureKind, LatticeMove, LatticeSelection, expr::Kind as ValueKind};
use solidcraft_kernel::services::lattice::{COUNTS, Guide, LatticeMap, LatticeOptions, lattice_map};

use crate::SolveApp;
use crate::dialogs::{Kind, shown_expr, tool_body::ToolBody};
use crate::dialogs_deform_body::{bend_box, picked_bodies, round};
use crate::lattice_curves::{self, Curve};
use crate::lattice_soft::{DISTANCE, MOST_STEPS, STEPS, Soft, carried};
use crate::selection::{BODIES, SelInput};
use crate::tool_form::{Content, Control, Field};

pub(crate) const COMMAND: &str = "body.lattice";

/// How long a slider rests before its drag counts as done, in seconds.
const SETTLE: f64 = 0.4;
/// Changes that Undo keeps.
const KEPT: usize = 200;

/// What Undo and Redo bring back.
#[derive(Clone, Debug, PartialEq)]
struct State {
    bodies: Vec<Sel>,
    curves: Vec<Curve>,
    counts: [usize; 3],
    moves: Vec<[f64; 3]>,
    saved: Vec<Saved>,
    tolerance: String,
}

/// Points kept under a name.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Saved {
    pub name: String,
    pub points: BTreeSet<usize>,
}

/// The points a drag moves, as they were when it began.
#[derive(Clone, Debug)]
pub(crate) struct Drag {
    pub centre: Vec3,
    /// Each point with how far it follows ([`Soft::weights`]).
    pub from: Vec<(usize, Vec3, f64)>,
}

#[derive(Clone, Debug)]
pub struct LatticeBody {
    pub counts: [usize; 3],
    /// The counts as typed.
    count_text: [String; 3],
    /// The guide curves, in the order they were picked.
    pub curves: Vec<Curve>,
    /// The curve and the pivot of it that the dialog and the view show.
    pub(crate) curve: Option<usize>,
    pub(crate) pivot: usize,
    /// The curve on screen as it was when a drag of its grips began.
    pub(crate) held: Option<Vec<egui::Pos2>>,
    /// When a slider last changed a pivot, in seconds.
    pub(crate) slid: f64,
    /// The lattice is not drawn and its points cannot be picked, to work on the curves.
    pub(crate) hide: bool,
    /// The curve or pivot copied last ([`crate::lattice_clip`]).
    pub(crate) copied: Option<crate::lattice_clip::Copied>,
    /// The menu a right-click asked for, and where.
    pub(crate) menu: Option<(egui::Pos2, crate::context_menu::Target)>,
    /// The curve whose pivots are to be replaced by the copied ones, once that is confirmed.
    pub(crate) replacing: Option<(usize, crate::lattice_clip::How)>,
    /// Save or Load Curve Deform was pressed ([`crate::lattice_pose`]).
    pub(crate) ask: Option<crate::lattice_pose::Ask>,
    /// What came of the last one, an error if it failed.
    pub(crate) said: Option<Result<String, String>>,
    /// The input that was active when the rows were last shown.
    active: usize,
    /// How far each point is moved from where it rests or the curves take it, in the lattice's order ([`Grid::place`]).
    pub moves: Vec<[f64; 3]>,
    /// The counts, moves and saved selections before the counts were last changed: another change
    /// starts from these, so trying a few numbers and coming back loses nothing.
    before_counts: Option<([usize; 3], Vec<[f64; 3]>, Vec<Saved>)>,
    /// The counts follow the bodies: they have not been set by hand and no point is moved.
    auto: bool,
    /// The bodies the counts were last worked out for.
    fitted: Vec<String>,
    /// The picked points.
    pub picked: BTreeSet<usize>,
    pub(crate) soft: Soft,
    pub(crate) saved: Vec<Saved>,
    /// The name the picked points are saved under next.
    pub(crate) save_as: String,
    /// A click in the view picks points of the lattice (0), bodies (1) or guide curves (2).
    pub click: usize,
    pub tolerance: String,
    pub(crate) drag: Option<Drag>,
    undo: Vec<(State, BTreeSet<usize>)>,
    redo: Vec<(State, BTreeSet<usize>)>,
    settled: Option<(State, BTreeSet<usize>)>,
    /// The values Update Exact Shape was last pressed for.
    exact: Option<u64>,
}

impl Default for LatticeBody {
    fn default() -> Self {
        let counts = [5; 3];
        Self {
            counts,
            count_text: counts.map(|n| n.to_string()),
            curves: Vec::new(),
            curve: None,
            pivot: 0,
            held: None,
            slid: f64::NEG_INFINITY,
            hide: false,
            copied: None,
            menu: None,
            replacing: None,
            ask: None,
            said: None,
            active: 0,
            moves: vec![[0.0; 3]; 125],
            before_counts: None,
            auto: true,
            fitted: Vec::new(),
            picked: BTreeSet::new(),
            soft: Soft::default(),
            saved: Vec::new(),
            save_as: String::new(),
            click: 1,
            tolerance: "0.01 mm".into(),
            drag: None,
            undo: Vec::new(),
            redo: Vec::new(),
            settled: None,
            exact: None,
        }
    }
}

impl LatticeBody {
    fn set_counts(&mut self, counts: [usize; 3], moves: Vec<[f64; 3]>) {
        if counts != self.counts {
            self.picked.clear();
        }
        self.counts = counts;
        self.count_text = counts.map(|n| n.to_string());
        self.moves = moves;
    }

    /// Tests: the counts as if typed.
    #[cfg(test)]
    pub(crate) fn type_counts(&mut self, counts: [usize; 3]) {
        self.count_text = counts.map(|n| n.to_string());
    }

    pub(crate) fn moved(&self) -> bool {
        self.moves.iter().flatten().any(|v| v.abs() > 1e-9)
    }

    /// Whether anything changes the bodies: a moved point or a bent curve.
    pub(crate) fn shapes(&self) -> bool {
        self.moved() || self.curves.iter().flat_map(|c| &c.pivots).any(|p| !p.idle())
    }

    /// Shows a curve with its grips in place of the picked points' gizmo, or none.
    pub(crate) fn show_curve(&mut self, i: Option<usize>) {
        self.curve = i;
        self.pivot = 0;
        self.held = None;
        if i.is_some() {
            self.picked.clear();
        }
    }

    fn state(&self, inputs: &[SelInput]) -> (State, BTreeSet<usize>) {
        let bodies = crate::selection::items(inputs, 0).to_vec();
        let state = State {
            bodies,
            curves: self.curves.clone(),
            counts: self.counts,
            moves: self.moves.clone(),
            saved: self.saved.clone(),
            tolerance: self.tolerance.clone(),
        };
        (state, self.picked.clone())
    }

    /// The counts or the tolerance differ from the last noted change.
    fn typed(&self) -> bool {
        self.settled.as_ref().is_some_and(|(s, _)| s.counts != self.counts || s.tolerance != self.tolerance)
    }

    /// Notes a finished change, so that Undo can take it back. Picking points is none.
    pub(crate) fn record(&mut self, inputs: &[SelInput]) {
        let now = self.state(inputs);
        match &mut self.settled {
            Some(last) if last.0 == now.0 => last.1 = now.1,
            // Nothing to go back to before the first body.
            Some(last) if last.0.bodies.is_empty() && last.0.curves.is_empty() => self.settled = Some(now),
            Some(_) => {
                if let Some(last) = self.settled.replace(now) {
                    self.undo.push(last);
                }
                if self.undo.len() > KEPT {
                    self.undo.remove(0);
                }
                self.redo.clear();
            }
            None => self.settled = Some(now),
        }
    }

    /// Goes one change back, or forward again.
    pub(crate) fn step(&mut self, inputs: &mut [SelInput], back: bool) {
        self.record(inputs);
        let Some((state, picked)) = (if back { &mut self.undo } else { &mut self.redo }).pop() else { return };
        if let Some(now) = self.settled.take() {
            if back { &mut self.redo } else { &mut self.undo }.push(now);
        }
        if let Some(i) = inputs.first_mut() {
            i.items = state.bodies;
        }
        if let Some(i) = inputs.get_mut(1) {
            i.items = state.curves.iter().map(Curve::pick).collect();
        }
        self.curves = state.curves;
        self.curve = self.curve.filter(|i| *i < self.curves.len());
        self.pivot = self.pivot.min(self.curve.map_or(0, |i| self.curves[i].pivots.len().saturating_sub(1)));
        self.fitted = picked_bodies(inputs);
        self.set_counts(state.counts, state.moves);
        self.saved = state.saved;
        self.before_counts = None;
        self.tolerance = state.tolerance;
        self.picked = picked;
        self.settled = Some(self.state(inputs));
    }

    /// Puts the picked points, or all of them, back to where they rest.
    pub(crate) fn reset(&mut self, all: bool) {
        for (i, m) in self.moves.iter_mut().enumerate() {
            if all || self.picked.contains(&i) {
                *m = [0.0; 3];
            }
        }
        self.before_counts = None;
    }

    /// How far each point follows a drag of the picked ones.
    pub(crate) fn weights(&self, grid: &Grid) -> Vec<f64> {
        self.soft.weights(&self.picked, &grid.rest, grid.counts, |i| grid.place(i))
    }

    /// Keeps the picked points under the name typed, or the next free one; under a name in use they
    /// take the place of the ones kept there.
    pub(crate) fn save_picked(&mut self) {
        if self.picked.is_empty() {
            return;
        }
        let name = match self.save_as.trim() {
            "" => self.next_name(),
            name => name.to_string(),
        };
        let points = self.picked.clone();
        match self.saved.iter_mut().find(|s| s.name == name) {
            Some(s) => s.points = points,
            None => self.saved.push(Saved { name, points }),
        }
        self.save_as.clear();
        self.before_counts = None;
    }

    fn next_name(&self) -> String {
        (1..).map(|n| tr!("ui.lattice.saved_name", number = &n.to_string())).find(|n| !self.saved.iter().any(|s| s.name == *n)).unwrap_or_default()
    }

    /// Writes the points a drag moves: each to `to` of where it began and how far it follows.
    pub(crate) fn drag_to(&mut self, base: &[Vec3], to: impl Fn(Vec3, f64) -> Vec3) {
        let Some(drag) = &self.drag else { return };
        for (i, from, share) in &drag.from {
            if let (Some(m), Some(rest)) = (self.moves.get_mut(*i), base.get(*i)) {
                let by = to(*from, *share) - *rest;
                *m = [round(by.x), round(by.y), round(by.z)];
            }
        }
        self.auto = false;
        self.before_counts = None;
    }
}

/// The lattice at rest round the bodies.
pub(crate) struct Grid {
    pub counts: [usize; 3],
    pub rest: Vec<Vec3>,
    pub map: LatticeMap,
    pub around: (Vec3, Vec3),
}

impl Grid {
    /// A point's place along X, Y and Z.
    pub fn place(&self, i: usize) -> [usize; 3] {
        let [_, ny, nz] = self.counts;
        [i / (ny * nz), i / nz % ny, i % nz]
    }

    /// The next point along direction `a`, if there is one.
    pub fn next(&self, i: usize, a: usize) -> Option<usize> {
        let [_, ny, nz] = self.counts;
        (self.place(i)[a] + 1 < self.counts[a]).then(|| i + [ny * nz, nz, 1][a])
    }
}

pub(crate) fn options(around: (Vec3, Vec3), counts: [usize; 3], moves: &[[f64; 3]], guides: Vec<Guide>) -> LatticeOptions {
    let xyz = |v: Vec3| [v.x, v.y, v.z];
    let [_, ny, nz] = counts;
    let moves =
        moves.iter().enumerate().filter(|(_, m)| m.iter().any(|v| *v != 0.0)).map(|(i, m)| ([i / (ny * nz), i / nz % ny, i % nz], *m)).collect();
    LatticeOptions { min: xyz(around.0), max: xyz(around.1), counts, moves, guides, tolerance: 0.01 }
}

type GridKey = (u64, u64, Vec<String>, [usize; 3]);

thread_local! {
    /// The last lattice asked for: it is wanted several times a frame and changes seldom.
    static GRID: RefCell<Option<(GridKey, Arc<Grid>)>> = const { RefCell::new(None) };
}

/// The lattice round the dialog's bodies, at rest. `None` without a body, or in a component placed
/// away from the origin, whose bodies the view draws elsewhere than the model holds them.
pub(crate) fn grid(app: &SolveApp, k: &LatticeBody, inputs: &[SelInput]) -> Option<Arc<Grid>> {
    if let Some(path) = app.session.active_occurrence_path.as_ref()
        && app.session.occurrence_placement(path).ok()?.world != solidcraft_engine::doc::IDENTITY
    {
        return None;
    }
    let bodies = picked_bodies(inputs);
    let key: GridKey = (app.session.revision, app.session.active_component, bodies, k.counts);
    if let Some(g) = GRID.with(|g| g.borrow().as_ref().filter(|(at, _)| *at == key).map(|(_, g)| g.clone())) {
        return Some(g);
    }
    let around = bend_box(app, &key.2)?;
    let map = lattice_map(&options(around, k.counts, &[], Vec::new())).ok()?;
    let [nx, ny, nz] = k.counts;
    let rest = (0..nx * ny * nz).map(|i| map.rest_point(i / (ny * nz), i / nz % ny, i % nz)).map(|p| Vec3::new(p[0], p[1], p[2])).collect();
    let made = Arc::new(Grid { counts: k.counts, rest, map, around });
    GRID.with(|g| *g.borrow_mut() = Some((key, made.clone())));
    Some(made)
}

/// Points per direction for bodies of this size: the longest side gets 11, the others in
/// proportion, never fewer than 4.
fn counts_for(size: Vec3) -> [usize; 3] {
    let long = size.x.max(size.y).max(size.z).max(1e-9);
    [size.x, size.y, size.z].map(|v| ((4.0 + 7.0 * v / long).round() as usize).clamp(4, 11))
}

/// Takes up picked bodies and typed counts.
pub(crate) fn refresh(app: &SolveApp, k: &mut LatticeBody, inputs: &[SelInput]) {
    lattice_curves::sync(k, inputs);
    let bodies = picked_bodies(inputs);
    if bodies != k.fitted {
        // The first body picked, the clicks go to the lattice.
        if bodies.is_empty() {
            k.click = 1;
        } else if k.fitted.is_empty() {
            k.click = 0;
        }
        k.fitted = bodies.clone();
        if k.auto
            && let Some(b) = bend_box(app, &bodies)
        {
            let counts = counts_for(b.1 - b.0);
            k.set_counts(counts, vec![[0.0; 3]; counts.iter().product()]);
        }
    }
    let typed: [Option<usize>; 3] = std::array::from_fn(|a| k.count_text[a].trim().parse().ok().filter(|n| COUNTS.contains(n)));
    if let [Some(x), Some(y), Some(z)] = typed
        && [x, y, z] != k.counts
    {
        k.auto = false;
        let (counts, moves, saved) = k.before_counts.clone().unwrap_or_else(|| (k.counts, k.moves.clone(), k.saved.clone()));
        let picked = carried(&k.picked, k.counts, [x, y, z]);
        k.saved = saved.iter().map(|s| Saved { name: s.name.clone(), points: carried(&s.points, counts, [x, y, z]) }).collect();
        let made = bend_box(app, &bodies)
            .and_then(|around| lattice_map(&options(around, counts, &moves, Vec::new())).ok())
            .and_then(|map| map.resampled([x, y, z]).ok());
        let made = match made {
            _ if [x, y, z] == counts => moves.clone(),
            Some(map) => (0..x * y * z).map(|i| map.displacement(i / (y * z), i / z % y, i % z).map(round)).collect(),
            None => vec![[0.0; 3]; x * y * z],
        };
        k.set_counts([x, y, z], made);
        k.picked = picked;
        k.before_counts = Some((counts, moves, saved));
    }
}

pub fn start(_: &SolveApp, id: &str) -> Option<(Kind, Vec<SelInput>)> {
    (id == COMMAND).then(|| (Kind::LatticeBody(Box::default()), vec![SelInput::new("Bodies", BODIES, true), lattice_curves::input()]))
}

pub fn rows(app: &SolveApp, host: &mut impl ToolBody, k: &mut LatticeBody, inputs: &mut [SelInput], active: &mut usize) -> bool {
    // A pick row clicked in the dialog takes the clicks in the view.
    if *active != k.active {
        k.click = *active + 1;
    }
    refresh(app, k, inputs);
    // A number being typed is one change, noted once its field is left or a drag begins. The first
    // field has the focus all the time, so other changes do not wait for that.
    // A slider's drag is one change too, noted once it has rested a moment.
    let slides = host.time_seconds() - k.slid < SETTLE;
    if slides {
        host.request_frame_after(std::time::Duration::from_secs_f64(SETTLE));
    }
    if k.drag.is_none() && k.held.is_none() && !slides && !(host.value_has_focus() && k.typed()) {
        k.record(inputs);
    }
    let (mut undo, mut redo, mut reset, mut reset_all, mut exact) = (false, false, false, false, false);
    let typing = k.settled.as_ref().is_some_and(|s| s.0 != k.state(inputs).0);
    let (can_undo, can_redo) = (!k.undo.is_empty() || typing, !k.redo.is_empty());
    let mut enter = false;
    // First, to be in view however long the rest is.
    host.show([Field::control(
        "lattice_undo",
        Control::Actions {
            buttons: vec![
                ("lattice_undo_back", tr!(app, "ui.lattice.undo"), can_undo, &mut undo),
                ("lattice_undo_again", tr!(app, "ui.lattice.redo"), can_redo, &mut redo),
            ],
        },
    )]);
    if k.shapes() && crate::lattice_preview::folds() {
        host.show([Field::content("lattice_folds", Content::Error(tr!(app, "ui.lattice.folds")))]);
    }
    if host.expanded("lattice_curves_section", tr!(app, "ui.lattice.curves"), true) {
        lattice_curves::rows(app, host, k, inputs);
    } else if k.click != 2 {
        // While the clicks pick curves the field stays in reach.
        host.hide_picks(&[lattice_curves::INPUT]);
    }
    if host.expanded("lattice_section", tr!(app, "ui.lattice.section"), true) {
        let whole = |text: &str| text.trim().parse::<usize>().ok().map(|n| n as f64);
        let range = *COUNTS.start() as i64..=*COUNTS.end() as i64;
        for (a, text) in k.count_text.iter_mut().enumerate() {
            let label = tr!(app, "ui.lattice.points", axis = ["X", "Y", "Z"][a]);
            let id = ["lattice_x", "lattice_y", "lattice_z"][a];
            enter |= host.show([Field::control(id, Control::Count { label: &label, value: text, range: range.clone(), evaluate: &whole })]);
        }
        let clicks = [tr!(app, "ui.lattice.click_points"), tr!(app, "ui.lattice.click_bodies"), tr!(app, "ui.lattice.click_curves")];
        host.show([Field::segments(
            "lattice_click",
            tr!(app, "ui.lattice.click"),
            &mut k.click,
            &clicks,
            &["lattice_click_points", "lattice_click_bodies", "lattice_click_curves"],
        )]);
        let count = tr!(app, "ui.lattice.selected", count = &k.picked.len().to_string(), all = &k.moves.len().to_string());
        host.show([Field::hint("lattice_selected", &count)]);
        let some = k.picked.iter().filter_map(|i| k.moves.get(*i)).flatten().any(|v| *v != 0.0);
        host.show([Field::control(
            "lattice_reset",
            Control::Actions {
                buttons: vec![
                    ("lattice_reset_picked", tr!(app, "ui.lattice.reset_selected"), some, &mut reset),
                    ("lattice_reset_all", tr!(app, "ui.lattice.reset_all"), k.moved(), &mut reset_all),
                ],
            },
        )]);
        soft_rows(app, host, k, inputs);
    }
    if host.expanded("lattice_saved_section", tr!(app, "ui.lattice.saved"), !k.saved.is_empty()) {
        enter |= saved_rows(app, host, k, inputs);
    }
    if host.expanded("lattice_advanced", tr!(app, "ui.deform_body.advanced"), false) {
        enter |= host.show([Field::expr("lattice_tolerance", tr!(app, "ui.deform_body.tolerance"), &mut k.tolerance, "")]);
    }
    let key = key(app, k, inputs);
    host.show([Field::action("lattice_exact", tr!(app, "ui.lattice.exact"), key.is_some() && key != k.exact, &mut exact)]);
    if undo || redo {
        k.step(inputs, undo);
    } else if reset || reset_all {
        k.record(inputs);
        k.reset(reset_all);
    } else if exact {
        k.exact = key;
    }
    if k.click > 0 {
        *active = k.click - 1;
    }
    k.active = *active;
    enter
}

/// The soft selection's switch and, while it is on, its settings.
fn soft_rows(app: &SolveApp, host: &mut impl ToolBody, k: &mut LatticeBody, inputs: &[SelInput]) {
    use solidcraft_engine::geom::Vec3Geom as _;
    host.show([Field::toggle("lattice_soft", tr!(app, "ui.lattice.soft"), &mut k.soft.on)]);
    if !k.soft.on {
        return;
    }
    // The longest influence worth having, and the mean distance between points.
    let around = grid(app, k, inputs).map(|g| g.around.1 - g.around.0).unwrap_or(Vec3::new(1.0, 1.0, 1.0));
    let half = (around.dot(around).sqrt() * 0.5).max(1e-3);
    let step = [around.x, around.y, around.z].iter().zip(k.counts).map(|(l, n)| l / (n - 1) as f64).sum::<f64>() / 3.0;
    let mut measure = k.soft.measure;
    let measures = [tr!(app, "ui.lattice.by_steps"), tr!(app, "ui.lattice.by_distance")];
    host.show([Field::segments(
        "lattice_measure",
        tr!(app, "ui.lattice.measure"),
        &mut measure,
        &measures,
        &["lattice_by_steps", "lattice_by_distance"],
    )]);
    if measure != k.soft.measure {
        k.soft.measure_by(measure, step.max(1e-6));
    }
    let mut changed = false;
    let label = tr!(app, "ui.lattice.influence");
    let slider = if k.soft.measure == DISTANCE {
        k.soft.reach = k.soft.reach.min(half);
        Control::Slider {
            label,
            value: &mut k.soft.reach,
            range: 0.0..=half,
            logarithmic: false,
            format: |v| format!("{v:.1} mm"),
            changed: &mut changed,
        }
    } else {
        Control::Slider {
            label,
            value: &mut k.soft.steps,
            range: 0.0..=MOST_STEPS,
            logarithmic: false,
            format: |v| format!("{v:.0}"),
            changed: &mut changed,
        }
    };
    host.show([Field::control("lattice_influence", slider)]);
    if k.soft.measure == STEPS {
        k.soft.steps = k.soft.steps.round();
    }
    let falloffs = [tr!(app, "ui.lattice.smooth"), tr!(app, "ui.lattice.linear"), tr!(app, "ui.lattice.even")];
    let limits = [
        tr!(app, "ui.lattice.everywhere"),
        tr!(app, "ui.lattice.same_side"),
        tr!(app, "ui.lattice.layer_x"),
        tr!(app, "ui.lattice.layer_y"),
        tr!(app, "ui.lattice.layer_z"),
    ];
    host.show([
        Field::choice("lattice_falloff", tr!(app, "ui.lattice.falloff"), &mut k.soft.falloff, &falloffs),
        Field::choice("lattice_limit", tr!(app, "ui.lattice.limit"), &mut k.soft.limit, &limits),
    ]);
}

/// The saved selections, each a button that picks its points, and the row that saves another.
fn saved_rows(app: &SolveApp, host: &mut impl ToolBody, k: &mut LatticeBody, inputs: &[SelInput]) -> bool {
    let (mut pick, mut delete) = (None, None);
    for (i, s) in k.saved.iter().enumerate() {
        let (mut picks, mut deletes) = (false, false);
        let ids = [format!("lattice_pick_{i}"), format!("lattice_delete_{i}")];
        host.show([Field::control(
            &format!("lattice_saved_{i}"),
            Control::Actions { buttons: vec![(&ids[0], &s.name, true, &mut picks), (&ids[1], tr!(app, "ui.lattice.delete"), true, &mut deletes)] },
        )]);
        if picks {
            pick = Some(s.points.clone());
        }
        if deletes {
            delete = Some(i);
        }
    }
    let next = k.next_name();
    let mut save = false;
    let any = !k.picked.is_empty();
    let enter = host.show([Field::text("lattice_save_as", tr!(app, "ui.lattice.save_as"), &mut k.save_as, &next)]);
    host.show([Field::action("lattice_save", tr!(app, "ui.lattice.save"), any, &mut save)]);
    if let Some(points) = pick {
        k.picked = points;
        k.click = 0;
    }
    if let Some(i) = delete {
        k.record(inputs);
        k.saved.remove(i);
        k.before_counts = None;
    } else if save || (enter && any && !k.save_as.trim().is_empty()) {
        k.record(inputs);
        k.save_picked();
        return false;
    }
    enter
}

/// The values as one number, `None` while they make no lattice.
fn key(app: &SolveApp, k: &LatticeBody, inputs: &[SelInput]) -> Option<u64> {
    let cmds = commands(app, k, inputs).ok()?;
    let mut h = std::collections::hash_map::DefaultHasher::new();
    app.session.revision.hash(&mut h);
    // A saved selection does not change the shape, nor what a curve is called.
    let mut p = cmds.into_iter().next()?.1;
    p.as_object_mut()?.remove("selections");
    for c in p.get_mut("curves").and_then(Value::as_array_mut).into_iter().flatten() {
        c.as_object_mut()?.remove("name");
    }
    p.to_string().hash(&mut h);
    Some(h.finish())
}

/// Whether the open dialog keeps the kernel from working on its values: a lattice whose exact
/// shape has not been asked for.
pub(crate) fn holds_kernel(app: &SolveApp) -> bool {
    app.dialog.as_ref().is_some_and(|d| match &d.kind {
        Kind::LatticeBody(k) => k.exact.is_none() || k.exact != key(app, k, &d.inputs),
        _ => false,
    })
}

pub fn commands(app: &SolveApp, k: &LatticeBody, inputs: &[SelInput]) -> Result<Vec<(String, Value)>, String> {
    let bodies = picked_bodies(inputs);
    if bodies.is_empty() {
        return Err(tr!(app, "ui.deform_body.pick_bodies").into());
    }
    // Nothing moved or bent is fine too, as a zero Move is: a reset lattice leaves the bodies as they
    // are and keeps its place in the timeline.
    let [_, ny, nz] = k.counts;
    let moves: Vec<Value> = k
        .moves
        .iter()
        .enumerate()
        .filter(|(_, m)| m.iter().any(|v| *v != 0.0))
        .map(|(i, m)| json!({"at": [i / (ny * nz), i / nz % ny, i % nz], "by": m}))
        .collect();
    let mut p = json!({"bodies": bodies, "counts": k.counts, "moves": moves, "tolerance": k.tolerance});
    if !k.curves.is_empty() {
        p["curves"] = lattice_curves::to_doc(&k.curves).iter().map(|c| json!(c)).collect();
    }
    if !k.saved.is_empty() {
        let places = |s: &Saved| s.points.iter().map(|i| [i / (ny * nz), i / nz % ny, i % nz]).collect::<Vec<_>>();
        p["selections"] = k.saved.iter().map(|s| json!({"name": s.name, "points": places(s)})).collect();
    }
    Ok(vec![(COMMAND.into(), p)])
}

pub fn for_feature(_: &SolveApp, f: &Feature) -> Option<(Kind, Vec<SelInput>, Map<String, Value>)> {
    let FeatureKind::LatticeBody { bodies, counts, moves, curves, selections, tolerance } = &f.kind else { return None };
    let mut input = SelInput::new("Bodies", BODIES, true);
    input.items = bodies.iter().map(|b| Sel::Body { name: b.0.clone() }).collect();
    let counts = counts.map(|n| n as usize);
    let mut k = LatticeBody { auto: false, click: 0, tolerance: shown_expr(tolerance, ValueKind::Length), ..LatticeBody::default() };
    let mut all = vec![[0.0; 3]; counts.iter().product()];
    for LatticeMove { at, by } in moves {
        let [i, j, l] = at.map(|n| n as usize);
        if let Some(m) = all.get_mut((i * counts[1] + j) * counts[2] + l) {
            *m = *by;
        }
    }
    k.set_counts(counts, all);
    let index = |at: &[u32; 3]| (at[0] as usize * counts[1] + at[1] as usize) * counts[2] + at[2] as usize;
    k.saved =
        selections.iter().map(|LatticeSelection { name, points }| Saved { name: name.clone(), points: points.iter().map(index).collect() }).collect();
    k.curves = lattice_curves::from_doc(curves);
    let mut guides = lattice_curves::input();
    guides.items = k.curves.iter().map(Curve::pick).collect();
    let inputs = vec![input, guides];
    k.fitted = picked_bodies(&inputs);
    Some((Kind::LatticeBody(Box::new(k)), inputs, Map::new()))
}

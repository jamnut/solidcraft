//! Twist, Taper and Bend Body (`body.twist`, `body.taper` and `body.bend`): one dialog
//! for the three, with the bodies and the axis picked in the view and the values of each command
//! as it takes them.
//!
//! Twist and Taper run from `start` along the axis, measured from the axis's own origin, over
//! `length`. Left empty, they cover the picked bodies along the axis: an empty Start begins where
//! the bodies begin, an empty Length runs to where they end. The numbers found go to the command,
//! so the feature keeps them.
//!
//! No modes: every value is placed (by its gizmo, handle or number, following the bodies) or picked,
//! in any mix. Two buttons at the end of each one's row switch it, and it keeps both what was placed
//! and what was picked while the dialog is open. Until something is picked, one set to picking stays
//! as it was placed. That goes for Twist's and Taper's axis and Bend's neutral plane, for where each
//! starts and ends, and for how much it does:
//!
//! Twist turns at a rate ([`Rate`]): by its angle for each length along the axis, or by what turns a
//! side of the bodies into line with a picked line. Where it turns by nothing is a place along its
//! range, in percent, or a picked one. A twist saved with the end's whole angle instead keeps that,
//! and only its axis can be picked.
//!
//! A picked scale of Taper's brings the end to the size of what is picked
//! ([`solidcraft_engine::cmd::taper_fit`]). Unlinked, the two ways across the axis have a scale each.
//!
//! Bend's neutral plane is placed through the bodies' middle, along X, Y, Z or their longest side, and
//! facing the way they are thinnest; moved and turned from there by the gizmo Twist's and Taper's axis
//! has. The bend is the angle from one end of the bodies to the other, 0 for flat, or the plane's
//! radius, or it goes round a picked axis, whose distance from the plane is the radius.
use crate::dialogs::tool_body::ToolBody;
use crate::{
    SolveApp,
    dialogs::{Kind, shown_expr},
    selection::{
        AXES, AXIS_PICKS, BODIES, CONSTRUCTION_POINTS, CURVES, EDGES, PLANAR_FACES, PLANES, POINTS, PROFILES, SNAP_POINTS, SelInput, VERTICES,
    },
    tool_form::Field,
};
use cad_geom::axis_geom::is_square_to;
use cad_geom::det::DetMath;
use cad_values::{Plane, Vec3};
use serde_json::{Map, Value, json};
use solidcraft_engine::doc::unit_direction;
use solidcraft_engine::geom::prelude::*;
use solidcraft_engine::kernel::Continuity;
use solidcraft_engine::{
    Sel,
    doc::{AxisRef, BendAmount, BendNeutral, BendPlaneAt, Feature, FeatureKind, expr::Kind as ValueKind},
};
use solidcraft_kernel::services::deform_place::{
    TurnedPlane, box_along, box_reach, components, faces_round, opposed, place_across, ring_ways, round_axis, seen_alike, square_across,
    thinnest_is_second, tilt_along, tilted_axis, ways_across,
};
use solidcraft_kernel::services::twist::Law;

/// The dialog's `extra` keys for a stored reference the view cannot show as a pick (a line, or an
/// edge or face that is gone): sent to the command as stored until another is picked.
const KEPT_AXIS: &str = "deform_axis";

/// The picks for where a deformation starts and ends, each in its value's row while that is picked, not
/// placed. Each with the command's name for it, and the key its stored reference is kept under in
/// `extra` where the view cannot show it.
pub(crate) const LIMITS: [(&str, &str, &str); 2] =
    [("Start at", "first_limit", "deform_first_limit"), ("End at", "second_limit", "deform_second_limit")];

/// Twist: the pick for where it turns by nothing.
pub(crate) const ZERO: (&str, &str, &str) = ("Zero at", "zero", "deform_zero");

/// Taper: the picks for its scale, or for each way across the axis its own.
pub(crate) const FITS: [(&str, &str, &str); 2] = [("Scale to", "fit", "deform_fit"), ("Scale the other way to", "fit_across", "deform_fit_across")];

/// What those take: geometry with a size.
pub(crate) const FIT_PICKS: crate::selection::Accept = PLANAR_FACES | EDGES | CURVES | PROFILES;

/// What a place takes: a plane or face square to the axis, a line in such a plane, or a point.
pub(crate) const PLACE_PICKS: crate::selection::Accept =
    PLANES | PLANAR_FACES | AXES | EDGES | CURVES | VERTICES | POINTS | CONSTRUCTION_POINTS | SNAP_POINTS;

/// Twist: the line it turns the bodies into line with instead of by an angle, and the side of them that
/// is lined up.
pub(crate) const ALIGN: &str = "Align to";
pub(crate) const SIDE: &str = "Side to align";
pub(crate) const ALIGN_PICKS: crate::selection::Accept = AXES | EDGES | CURVES;
const KEPT_ALIGN: &str = "deform_align";
const KEPT_SIDE: &str = "deform_align_side";

/// Which of the three commands the dialog runs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Op {
    Twist,
    Taper,
    Bend,
}

impl Op {
    fn of(id: &str) -> Option<Self> {
        match id {
            "body.twist" => Some(Self::Twist),
            "body.taper" => Some(Self::Taper),
            "body.bend" => Some(Self::Bend),
            _ => None,
        }
    }

    pub fn command(self) -> &'static str {
        match self {
            Self::Twist => "body.twist",
            Self::Taper => "body.taper",
            Self::Bend => "body.bend",
        }
    }

    pub fn title(self) -> &'static str {
        match self {
            Self::Twist => "ui.deform_body.twist_title",
            Self::Taper => "ui.deform_body.taper_title",
            Self::Bend => "ui.deform_body.bend_title",
        }
    }
}

#[derive(Clone, Debug)]
pub struct DeformBody {
    pub op: Op,
    /// Whether the axis (Bend: its axis and its neutral plane) is picked, not placed.
    pub picked: bool,
    /// How far inside the bodies' first end along the axis (Bend: the plane) it starts.
    pub start: String,
    /// How far inside their last end it ends.
    pub end: String,
    /// Twist: the end's turn.
    pub angle: String,
    /// Taper: the end slice's size as a ratio of the start's; `unlinked`, only the first way across
    /// the axis, with `scale_2` for the other (empty until that is first shown).
    pub scale: String,
    pub scale_2: String,
    pub unlinked: bool,
    /// Whether each of the two is picked, not placed.
    pub fits: [bool; 2],
    /// The other way's pick is to start as the first's ([`crate::dialogs::Dialog::deform_picks`] takes it).
    pub copy_fit: bool,
    /// The first way as Edit Feature found it stored, and where it points; `None` for the first the
    /// axis is placed by.
    first_way: Option<(Value, Vec3)>,
    pub tolerance: String,
    /// How smoothly the range starts and ends: 0 g0 (even), 1 g1, 2 g2.
    pub ends: [usize; 2],
    /// A profile in `u` instead of `ends`; empty for none.
    pub formula: String,
    /// The three offsets of the placed axis (Bend: the plane) from the bodies' middle and its
    /// three tilts, by the directions of `place_across`. An axis has no third tilt.
    pub place: [String; 6],
    /// Bend: the line the plane runs along before it is turned, where a feature stored one.
    pub along: Option<Sel>,
    /// Bend: the turn the pick in Align to gave.
    aligned: Option<Aligned>,
    /// Bend: the plane was turned on from there, so the pick goes ([`crate::dialogs::Dialog::deform_picks`]).
    pub unalign: bool,
    /// The gizmo that moves and tilts the axis or plane is shown, until a click anywhere else.
    pub placing: bool,
    /// Whether the Axis (Neutral plane) foldout was open when last drawn; `None` before the first time.
    pub axis_open: Option<bool>,
    /// Bend: the turn from one end of the bodies to the other.
    pub bend: String,
    /// Bend: the neutral plane's radius, used instead while `by_radius`.
    pub radius: String,
    pub by_radius: bool,
    /// Bend: whether the plane faces the second direction across its own; `None`: the thinnest.
    pub facing: Option<bool>,
    /// The direction's pick and the direction itself when last drawn ([`follow_direction`]).
    direction: Option<(Option<Sel>, Vec3)>,
    /// Whether the start and the end are picked places, not insets.
    pub limits: [bool; 2],
    /// Whether an inset is measured from that picked place too, as the feature was stored.
    pub beside: [bool; 2],
    /// Twist: whether where it turns by nothing is picked.
    pub zero: bool,
    /// Twist: whether a picked line sets its rate.
    pub align: bool,
    /// The way the placed axis or plane is to run from now, by name (`None` along the longest side),
    /// just chosen ([`crate::dialogs::Dialog::deform_picks`] takes it).
    pub new_direction: Option<Option<&'static str>>,
    /// Twist: `angle` is a rate. `None` in Edit Feature of one saved with the end's whole angle.
    pub rate: Option<Rate>,
}

/// A plane turned along a picked line, from the direction `from`.
#[derive(Clone, Debug)]
struct Aligned {
    pick: Sel,
    from: Vec3,
    tilts: [String; 3],
}

/// A twist's rate, and where along its range it turns by nothing.
#[derive(Clone, Debug)]
pub struct Rate {
    /// The length `angle` is turned over.
    pub per: String,
    /// Whether that was typed or stored: until then it is the power of ten nearest the bodies' length
    /// along the axis.
    pub per_set: bool,
    /// Where it turns by nothing, in percent of the range from its start; a picked place goes before it.
    pub zero_at: String,
}

impl Default for Rate {
    fn default() -> Self {
        Self { per: String::new(), per_set: false, zero_at: "0".into() }
    }
}

impl DeformBody {
    fn new(op: Op) -> Self {
        Self {
            op,
            picked: false,
            start: "0 mm".into(),
            end: "0 mm".into(),
            angle: "90 deg".into(),
            scale: "0.5".into(),
            scale_2: String::new(),
            unlinked: false,
            fits: [false; 2],
            copy_fit: false,
            first_way: None,
            tolerance: "0.005 mm".into(),
            ends: [0, 0],
            formula: String::new(),
            place: UNPLACED.map(Into::into),
            placing: false,
            axis_open: None,
            // Enough to see what the dialog and the dot on the line do.
            bend: "10 deg".into(),
            radius: String::new(),
            by_radius: false,
            facing: None,
            direction: None,
            along: None,
            aligned: None,
            unalign: false,
            limits: [false; 2],
            beside: [false; 2],
            zero: false,
            align: false,
            new_direction: None,
            rate: (op == Op::Twist).then(Rate::default),
        }
    }
}

/// An axis or plane straight through the bodies' middle: its offsets and tilts.
pub(crate) const UNPLACED: [&str; 6] = ["0 mm", "0 mm", "0 mm", "0 deg", "0 deg", "0 deg"];

const CONTINUITY: [Continuity; 3] = [Continuity::G0, Continuity::G1, Continuity::G2];

pub(crate) const DIRECTION: &str = "Direction";
pub(crate) const BEND_AXIS: &str = "Axis";
pub(crate) const NEUTRAL: &str = "Neutral plane";
pub(crate) const DIRECTION_PICKS: crate::selection::Accept = AXIS_PICKS | CURVES;
pub(crate) const NEUTRAL_PICKS: crate::selection::Accept = PLANES | PLANAR_FACES | CURVES;

/// The picks a dialog of `op` opens with: the bodies, then the direction or the axis picked. The others
/// come and go with what is picked ([`crate::dialogs::Dialog::deform_picks`]).
fn inputs(op: Op, picked: bool) -> Vec<SelInput> {
    let label = if picked && op != Op::Bend { BEND_AXIS } else { DIRECTION };
    vec![SelInput::new("Bodies", BODIES, true), SelInput::new(label, DIRECTION_PICKS, false).follows_control()]
}

/// The dialog's `extra` key for a centre line direction that is no pick (carried over from a
/// picked axis), used while none is picked.
pub(crate) const RING_DIR: &str = "ring_dir";
/// The neutral plane a bend keeps as numbers while none is picked.
const KEPT_NEUTRAL: &str = "deform_neutral";

/// The bodies picked (a face or edge pick stands for its body).
pub(crate) fn picked_bodies(inputs: &[SelInput]) -> Vec<String> {
    let mut bodies: Vec<String> = Vec::new();
    for s in crate::selection::items(inputs, 0) {
        let name = match s {
            Sel::Body { name } => name.clone(),
            Sel::Face { body, .. } | Sel::Edge { body, .. } => body.clone(),
            _ => continue,
        };
        if !bodies.contains(&name) {
            bodies.push(name);
        }
    }
    bodies
}

/// The box round the bodies, in the model.
pub(crate) fn bounds(app: &SolveApp, bodies: &[String]) -> Option<(Vec3, Vec3)> {
    let st = app.session.model.state();
    let mut out: Option<(Vec3, Vec3)> = None;
    for name in bodies {
        let b = st.body(name)?.mesh().bounds();
        out = Some(match out {
            None => (b.min, b.max),
            Some((lo, hi)) => (
                Vec3::new(lo.x.min(b.min.x), lo.y.min(b.min.y), lo.z.min(b.min.z)),
                Vec3::new(hi.x.max(b.max.x), hi.y.max(b.max.y), hi.z.max(b.max.z)),
            ),
        });
    }
    out
}

fn vec3(v: Option<&Value>) -> Option<Vec3> {
    let a = v?.as_array()?;
    Some(Vec3::new(a.first()?.as_f64()?, a.get(1)?.as_f64()?, a.get(2)?.as_f64()?))
}

/// The line a number in `extra` keeps (`{origin, dir}` of numbers), if it is one.
fn kept_line(extra: &Map<String, Value>, key: &str) -> Option<(Vec3, Vec3)> {
    let v = extra.get(key)?;
    Some((vec3(v.get("origin"))?, vec3(v.get("dir"))?))
}

/// The picked axis (a point and a unit direction), from the pick or the line kept.
fn axis_line(app: &SolveApp, inputs: &[SelInput], extra: &Map<String, Value>) -> Option<(Vec3, Vec3)> {
    let (o, d) = match picked(inputs, BEND_AXIS) {
        Some(sel) => crate::dialogs::axis_of(app, sel)?,
        None => kept_line(extra, KEPT_AXIS)?,
    };
    Some((o, unit_direction(d)?))
}

/// Bend's axis as [`axis_line`] gives it, or from a picked sketch circle or arc: the line through its
/// centre, square to its sketch, as the command takes it (its radius is not used). Only Bend turns
/// round a sketch's circle; Twist and Taper take lines.
fn bend_axis_line(app: &SolveApp, inputs: &[SelInput], extra: &Map<String, Value>) -> Option<(Vec3, Vec3)> {
    match picked(inputs, BEND_AXIS).and_then(|sel| sketch_round_axis(app, sel)) {
        Some(round) => Some(round),
        None => axis_line(app, inputs, extra),
    }
}

/// The axis of a picked sketch circle or arc: its centre and its sketch's unit normal.
fn sketch_round_axis(app: &SolveApp, sel: &Sel) -> Option<(Vec3, Vec3)> {
    let Sel::SketchCurve { id, .. } = sel else { return None };
    let sketch = crate::dialogs::picks_sketch(app, std::slice::from_ref(sel), None)?;
    let st = crate::open_meshing::session_world(&app.session);
    let ss = st.sketch(sketch)?;
    let curve = ss.sketch.curves.get(ss.sketch.curve_index(id)?)?;
    let (solidcraft_engine::sketch::CurveKind::Circle { c, .. } | solidcraft_engine::sketch::CurveKind::Arc { c, .. }) = curve.kind else {
        return None;
    };
    Some((ss.plane.to_world(ss.sketch.point(c)?), unit_direction(ss.plane.normal())?))
}

/// Twist and Taper as the view shows them: the axis `(origin, dir)`, the range's start and length
/// along it, and how far the bodies reach from the axis (at least a little).
pub(crate) struct Range {
    pub origin: Vec3,
    pub dir: Vec3,
    pub start: f64,
    pub length: f64,
    pub reach: f64,
    /// Where the bodies start and end along the axis.
    pub bodies: (f64, f64),
    /// What the insets are measured from: those, or the places picked for them.
    pub ends: (f64, f64),
    /// Twist: how it turns, where its values say.
    pub twist: Option<Twist>,
    /// Taper, unlinked: the first way across the axis, whose scale is its own.
    pub across: Option<Vec3>,
    /// The names of the two ways then: X, Y or Z, else 1 and 2.
    pub ways: [&'static str; 2],
    /// Whether the first way is the one stored ([`DeformBody::first_way`]).
    stored_way: bool,
    /// Taper: the end's scale each way, as placed or as what is picked gives it, where they make one.
    pub scales: Option<[f64; 2]>,
    /// What the axis's placement is measured from, while it is placed.
    pub placed: Option<Placed>,
}

/// How a twist turns over its range (radians).
#[derive(Clone, Copy)]
pub(crate) struct Twist {
    /// The turn its profile gives the shares of.
    pub whole: f64,
    /// The share turned at its zero, taken off all along.
    pub there: f64,
    /// How far the start and the end turn.
    pub at_ends: (f64, f64),
    /// Where along the axis its ring shows a turn, and that turn: a rate's angle at its zero, a whole
    /// angle at the end, and an aligned side's turn at the end lined up.
    pub ring: (f64, f64),
    /// Lined up with a line: the side of the bodies that is and the direction a quarter turn on from it,
    /// and the angle its rate comes to.
    pub aligned: Option<([Vec3; 2], f64)>,
    /// At a rate: the length its angle is turned over, and where along the axis it turns by nothing.
    pub rate: Option<(f64, f64)>,
}

/// Where the gizmo moves and tilts an axis from: the bodies' middle, the two directions square to
/// the axis's own ([`place_across`]) and its own, how far the bodies' box reaches along
/// each, and the values now (mm and radians).
#[derive(Clone, Copy)]
pub(crate) struct Placed {
    pub middle: Vec3,
    pub across: [Vec3; 3],
    pub half: [f64; 3],
    pub offset: [f64; 3],
    pub tilt: [f64; 3],
}

/// The offsets (mm) and tilts (radians) of the axis or plane, an empty one 0.
fn placement(app: &SolveApp, k: &DeformBody) -> Option<([f64; 3], [f64; 3])> {
    let at = |i: usize, kind: ValueKind| {
        let text = k.place.get(i)?;
        if text.trim().is_empty() { Some(0.0) } else { value(app, text, kind).filter(|v| v.is_finite()) }
    };
    let l = ValueKind::Length;
    let a = ValueKind::Angle;
    Some(([at(0, l)?, at(1, l)?, at(2, l)?], [at(3, a)?, at(4, a)?, at(5, a)?]))
}

/// Whether the axis or plane keeps offsets or tilts: any is not plainly 0.
fn is_placed(app: &SolveApp, k: &DeformBody) -> bool {
    k.place.iter().any(|t| !solidcraft_engine::doc::expr::references(t).is_empty())
        || placement(app, k).is_none_or(|(o, t)| o != [0.0; 3] || t != [0.0; 3])
}

/// The names of the directions an axis along `u` is placed by, its own last: X, Y or Z, else 1, 2, 3.
pub(crate) fn place_names(u: Vec3) -> [&'static str; 3] {
    let (a, b) = place_across(u);
    let name =
        |v: Vec3, other: &'static str| [("X", v.x), ("Y", v.y), ("Z", v.z)].into_iter().find(|(_, c)| *c > 1.0 - 1e-9).map_or(other, |(n, _)| n);
    [name(a, "1"), name(b, "2"), name(u, "3")]
}

/// The placement now of an axis or plane along `u` on the box `b`.
fn placed(app: &SolveApp, k: &DeformBody, b: (Vec3, Vec3), u: Vec3) -> Option<Placed> {
    let (offset, tilt) = placement(app, k)?;
    let middle = (b.0 + b.1) * 0.5;
    let (p1, p2) = place_across(u);
    let half = [p1, p2, u].map(|p| box_along(b, middle, p).1);
    Some(Placed { middle, across: [p1, p2, u], half, offset, tilt })
}

/// Starts the placement afresh along a new direction: picked, or found from other bodies. The
/// tilts go, which were about the old one, and the offsets keep the point where it was.
fn follow_direction(app: &SolveApp, k: &mut DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) {
    let Some(u) = bend_box(app, &picked_bodies(inputs)).and_then(|b| ring_dir(app, k, inputs, extra, b)) else { return };
    let now = (direction_pick(k, inputs).cloned(), u);
    let Some((pick, old)) = k.direction.replace(now.clone()) else { return };
    if (pick, old) == now {
        return;
    }
    let ways = |u: Vec3| {
        let (a, b) = place_across(u);
        [a, b, u]
    };
    let was = placement(app, k).map(|(offset, _)| offset);
    let [o1, o2, o3, ..] = &k.place;
    let texts = [o1.clone(), o2.clone(), o3.clone()];
    let from = ways(old);
    for (text, way) in k.place.iter_mut().zip(ways(u)) {
        let parts = components(way, from);
        if let Some((_, same)) = parts.iter().zip(&texts).find(|(f, _)| **f > 1.0 - 1e-9) {
            text.clone_from(same);
        } else if let Some(offset) = was {
            *text = format!("{} mm", round(parts.iter().zip(offset).map(|(f, o)| f * o).sum()));
        }
    }
    for (text, none) in k.place.iter_mut().zip(UNPLACED).skip(3) {
        *text = none.into();
    }
    k.facing = None;
}

/// Bend: turns the plane along what is picked in Align to, by its tilts, and shows the gizmo on it. The
/// pick is over once the plane is turned by hand; taken out before, it takes its turn with it.
fn follow_alignment(app: &SolveApp, k: &mut DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) {
    let Some(pick) = crate::selection::items(inputs, 1).first() else {
        if k.aligned.take().is_some_and(|a| a.tilts == k.place[3..]) {
            for (text, none) in k.place.iter_mut().zip(UNPLACED).skip(3) {
                *text = none.into();
            }
        }
        return;
    };
    // The plane runs along the bodies again, not along another line a feature stored.
    if k.along.as_ref().is_some_and(|along| !matches!(along, Sel::Axis { name, .. } if ["X", "Y", "Z"].contains(&name.as_str()))) {
        k.along = None;
    }
    let Some(u) = bend_box(app, &picked_bodies(inputs)).and_then(|b| ring_dir(app, k, inputs, extra, b)) else { return };
    match &k.aligned {
        Some(a) if a.pick == *pick && a.from == u => k.unalign = a.tilts != k.place[3..],
        _ => {
            let Some(to) = crate::dialogs::axis_of(app, pick).and_then(|(_, dir)| unit_direction(dir)) else { return };
            let tilts = tilt_along(u, to).map(degrees);
            k.place[3..].clone_from_slice(&tilts);
            k.aligned = Some(Aligned { pick: pick.clone(), from: u, tilts });
            k.placing = true;
        }
    }
}

/// The name of the axis along the picked bodies' longest side.
fn longest(s: &solidcraft_engine::Session, inputs: &[SelInput]) -> Option<&'static str> {
    let bodies = picked_bodies(inputs);
    let names: Vec<&str> = bodies.iter().map(String::as_str).collect();
    let (min, max) = solidcraft_engine::doc::bend_ring_box(&s.doc, &s.model.state(), s.active_component, &names).ok()?;
    Some(solidcraft_engine::doc::longest_side(max - min))
}

pub(crate) fn range(app: &SolveApp, k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> Option<Range> {
    let b = bend_box(app, &picked_bodies(inputs))?;
    let waiting = awaits_pick(k, inputs, extra);
    let (origin, dir, placed, u) = if !k.picked || waiting {
        let (middle, u) = ((b.0 + b.1) * 0.5, ring_dir(app, k, inputs, extra, b)?);
        let at = placed(app, k, b, u)?;
        let (by, dir) = tilted_axis(u, at.offset, [at.tilt[0], at.tilt[1]]);
        (middle + by, dir, Some(at), u)
    } else {
        let (o, d) = axis_line(app, inputs, extra)?;
        (o, d, None, d)
    };
    let (mut dir, mut around) = (dir, box_along(b, origin, dir));
    let reach = box_reach(b, origin, dir);
    let (limits, insets) = placed_ends(app, k, inputs, extra, (origin, dir))?;
    let ends = if k.op == Op::Taper {
        let (ends, back) = solidcraft_engine::doc::taper_ends(around, limits);
        if back {
            (dir, around) = (dir * -1.0, (-around.1, -around.0));
        }
        ends
    } else {
        solidcraft_engine::doc::twist_ends(around, limits)
    };
    let (lo, hi) = around;
    let start = ends.0 + insets[0];
    let length = ends.1 - insets[1] - start;
    let aligned = if k.align { aligned(app, inputs, extra, (origin, dir), u, b.1 - b.0) } else { Some(None) };
    let (zero, _, kept) = ZERO;
    let zero = if k.zero { place_station(app, inputs, extra, (zero, kept), (origin, dir))? } else { None };
    let twist = match aligned {
        Some(aligned) if k.op == Op::Twist => twist_at(app, k, zero, aligned, hi - lo, (start, length)),
        _ => None,
    };
    // The first way, square to the axis before its tilt; a tilted one takes it with it, as the feature does.
    let stored = k.first_way.as_ref().map(|(_, way)| *way).filter(|way| is_square_to(*way, u, 1e-6));
    let [first, second] = ways_across(u, stored);
    let across = if k.op != Op::Taper || !k.unlinked {
        None
    } else if placed.is_some_and(|p| p.tilt != [0.0; 3]) {
        Some(square_across(first, dir)?)
    } else {
        Some(first)
    };
    let mut g = Range {
        origin,
        dir,
        start,
        length,
        reach: reach.max(1e-3 * (hi - lo).abs()).max(1e-3),
        bodies: (lo, hi),
        ends,
        twist,
        across,
        ways: [(first, "1"), (second, "2")].map(|(way, other)| axis_name(way, other)),
        stored_way: stored.is_some(),
        scales: None,
        // Nothing moves an axis that is to be picked.
        placed: placed.filter(|_| !waiting),
    };
    if k.op == Op::Taper {
        g.scales = taper_scales(app, k, inputs, extra, &g);
    }
    Some(g)
}

/// The name of the model axis along `way`, either way round, else `other`.
fn axis_name(way: Vec3, other: &'static str) -> &'static str {
    [("X", way.x), ("Y", way.y), ("Z", way.z)].into_iter().find(|(_, c)| c.abs() > 1.0 - 1e-9).map_or(other, |(n, _)| n)
}

/// Whether something is picked in the box `label`, or kept for it.
fn given(inputs: &[SelInput], extra: &Map<String, Value>, label: &str) -> bool {
    picked(inputs, label).is_some() || kept_key(label).is_some_and(|key| extra.contains_key(key))
}

/// Whether the axis (Bend: its axis and its neutral plane) is set to be picked and is not yet: it stays as
/// it was placed.
fn awaits_pick(k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> bool {
    k.picked && !(given(inputs, extra, BEND_AXIS) && (k.op != Op::Bend || given(inputs, extra, NEUTRAL)))
}

/// What OK says while Bend still waits for its axis or its neutral plane.
pub(crate) fn picks_needed(app: &SolveApp, k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> Option<String> {
    let waits = k.op == Op::Bend && !picked_bodies(inputs).is_empty() && awaits_pick(k, inputs, extra);
    waits.then(|| tr!(app, "ui.deform_body.picks_needed").into())
}

/// How far along `axis` each picked end lies, `None` for one that is placed, and the insets (mm) from
/// those or from the bodies' ends.
fn placed_ends(
    app: &SolveApp,
    k: &DeformBody,
    inputs: &[SelInput],
    extra: &Map<String, Value>,
    axis: (Vec3, Vec3),
) -> Option<([Option<f64>; 2], [f64; 2])> {
    let inset = |text: &str| if text.trim().is_empty() { Some(0.0) } else { value(app, text, ValueKind::Length) };
    let mut insets = [inset(&k.start)?, inset(&k.end)?];
    let mut limits = [None; 2];
    for ((((at, (label, _, kept)), on), beside), inset) in limits.iter_mut().zip(LIMITS).zip(k.limits).zip(k.beside).zip(&mut insets) {
        // Until something is picked it stays where it was placed.
        if on && let Some(station) = place_station(app, inputs, extra, (label, kept), axis)? {
            *at = Some(station);
            if !beside {
                *inset = 0.0;
            }
        }
    }
    Some((limits, insets))
}

/// The end's scale each way across a taper's axis: its field's, or what the geometry picked for it
/// comes to.
fn taper_scales(app: &SolveApp, k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>, g: &Range) -> Option<[f64; 2]> {
    let ways = ways_across(g.dir, g.across);
    let one = |way: usize, text: &str| -> Option<f64> {
        match fit_arg(app, k, inputs, extra, way).ok()? {
            Some(to) => fitted(app, &to, &picked_bodies(inputs), ways, k.unlinked.then_some(way)),
            None => value(app, text, ValueKind::Unitless).filter(|v| *v > 0.0),
        }
    };
    let scale = one(0, &k.scale)?;
    Some([scale, if k.unlinked { one(1, &k.scale_2)? } else { scale }])
}

/// What is picked for the scale `way`, as the command takes it; `None` while that is placed or nothing
/// is picked yet.
fn fit_arg(app: &SolveApp, k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>, way: usize) -> Result<Option<Value>, String> {
    match (k.fits.get(way), FITS.get(way)) {
        (Some(true), Some((label, _, kept))) => place_arg(app, inputs, extra, label, kept),
        _ => Ok(None),
    }
}

thread_local! {
    /// The last scales [`fitted`] found, each with all that it depends on.
    static FITTED: std::cell::RefCell<Vec<(String, Option<f64>)>> = const { std::cell::RefCell::new(Vec::new()) };
}

/// The scale that brings `bodies` to the size of `to`, measured again only when something it is found
/// from changes.
fn fitted(app: &SolveApp, to: &Value, bodies: &[String], ways: [Vec3; 2], way: Option<usize>) -> Option<f64> {
    let s = &app.session;
    let design = std::sync::Arc::as_ptr(&s.doc) as usize;
    let key = json!([to, bodies, ways.map(|w| [w.x, w.y, w.z]), way, s.active_component, design, s.revision]).to_string();
    if let Some(found) = FITTED.with_borrow(|kept| kept.iter().find(|(was, _)| *was == key).map(|(_, scale)| *scale)) {
        return found;
    }
    let scale = solidcraft_engine::cmd::taper_fit(s, to, bodies, ways, way).ok();
    FITTED.with_borrow_mut(|kept| {
        kept.insert(0, (key, scale));
        kept.truncate(4);
    });
    scale
}

/// What an aligned twist lines up and by how much, for bodies as large as `size` round an axis that ran
/// along `u` before its tilt; `Some(None)` where nothing
/// is picked to align to, `None` where what is cannot be used.
fn aligned(
    app: &SolveApp,
    inputs: &[SelInput],
    extra: &Map<String, Value>,
    (origin, dir): (Vec3, Vec3),
    u: Vec3,
    size: Vec3,
) -> Option<Option<solidcraft_engine::kernel::services::twist::Aligned>> {
    use solidcraft_engine::kernel::services::twist::{twist_align, widest_across};
    let arr = |v: Vec3| [v.x, v.y, v.z];
    let (at, along) = match picked(inputs, ALIGN) {
        Some(sel) => crate::dialogs::axis_of(app, sel)?,
        None if extra.contains_key(KEPT_ALIGN) => kept_line(extra, KEPT_ALIGN)?,
        None => return Some(None),
    };
    let side = match picked(inputs, SIDE) {
        Some(sel) => arr(crate::dialogs::axis_of(app, sel)?.1),
        None if extra.contains_key(KEPT_SIDE) => arr(vec3(extra.get(KEPT_SIDE)?.get("dir"))?),
        None => widest_across(arr(u), arr(size))?,
    };
    twist_align(arr(origin), arr(dir), side, (arr(at), arr(along))).ok().map(Some)
}

/// The pick in the box `label`.
fn picked<'a>(inputs: &'a [SelInput], label: &str) -> Option<&'a Sel> {
    inputs.iter().find(|i| i.label == label)?.items.first()
}

/// How far along `axis` the place picked in the box `label` lies; `Some(None)` where none is picked.
fn place_station(
    app: &SolveApp,
    inputs: &[SelInput],
    extra: &Map<String, Value>,
    (label, kept): (&str, &str),
    axis: (Vec3, Vec3),
) -> Option<Option<f64>> {
    match picked(inputs, label) {
        Some(sel) => station(app, sel, axis).map(Some),
        // Stored as something the view has no pick for: only the feature knows where it is.
        None if extra.contains_key(kept) => None,
        None => Some(None),
    }
}

/// How far along the axis `(origin, dir)` the plane square to it that `sel` gives lies.
fn station(app: &SolveApp, sel: &Sel, (origin, dir): (Vec3, Vec3)) -> Option<f64> {
    let s = &app.session;
    let at = match sel {
        Sel::Face { body, index, .. } => crate::dialogs::planar_face(s, body, *index)?.0,
        Sel::Plane { name, feature } => crate::dialogs::plane_of_pick(s, name, *feature)?.origin,
        Sel::Vertex { point, .. } | Sel::PointCloudPoint { point, .. } => *point,
        Sel::ConstructionPoint { name, feature } => crate::dialogs::point_of_pick(s, name, *feature)?,
        Sel::SketchPoint { id } => {
            let (sketch, point) = id.split_once(':')?;
            crate::dialogs::sketch_point_of_pick(s, sketch.parse().ok()?, point)?
        }
        sel => crate::dialogs::axis_of(app, sel)?.0,
    };
    use solidcraft_engine::kernel::services::twist::{Limit, twist_station};
    let arr = |v: Vec3| [v.x, v.y, v.z];
    twist_station(arr(origin), arr(dir), &Limit::Point { at: arr(at) }).ok()
}

/// A place as the command takes it: the pick, or the stored reference while that is what is picked.
fn place_arg(app: &SolveApp, inputs: &[SelInput], extra: &Map<String, Value>, label: &str, kept: &str) -> Result<Option<Value>, String> {
    let Some(sel) = picked(inputs, label) else { return Ok(extra.get(kept).cloned()) };
    match (extra.get(&shown_key(kept)), sel) {
        (Some(was), _) if was.get("pick") == Some(&json!(sel)) => Ok(was.get("stored").cloned()),
        (_, Sel::Profile { sketch, index }) => profile_ref(app, *sketch, *index).map(Some),
        _ => crate::dialogs::construct_ref(app, sel).map(Some),
    }
}

/// A sketch's closed profile, as the curve of its outline that stands for it: one that bounds no
/// smaller profile, where it has one.
fn profile_ref(app: &SolveApp, sketch: u64, index: usize) -> Result<Value, String> {
    let state = app.session.model.state();
    let found = state.sketch(sketch).and_then(|solved| {
        let profile = solved.profiles.get(index)?;
        let smaller = |curve: &&String| solved.profiles.iter().any(|p| p.area < profile.area && p.outer_curves.contains(curve));
        profile.outer_curves.iter().find(|c| !smaller(c)).or_else(|| profile.outer_curves.first()).cloned()
    });
    found.map(|curve| json!({"sketch": sketch, "curve": curve})).ok_or_else(|| tr!(app, "dialog.select").to_string())
}

/// The `extra` key of a stored place that is shown as a pick: both, so that it is sent back as it is.
pub(crate) fn shown_key(kept: &str) -> String {
    format!("{kept}:shown")
}

/// The length a twist at a rate turns its angle over, as a field shows it: the power of ten nearest the
/// bodies' `length` along the axis until one is given.
fn per_text(app: &SolveApp, rate: &Rate, length: f64) -> String {
    if rate.per_set { rate.per.clone() } else { crate::length_input::nearest_decade(&app.session.doc, length) }
}

/// How the dialog's twist turns over the range `(start, length)` of bodies `whole` mm long, its zero
/// picked `at` that far along the axis, `aligned` as [`aligned`] says.
fn twist_at(
    app: &SolveApp,
    k: &DeformBody,
    at: Option<f64>,
    aligned: Option<solidcraft_engine::kernel::services::twist::Aligned>,
    whole: f64,
    (start, length): (f64, f64),
) -> Option<Twist> {
    let angle = amount(app, k)?;
    let Some(rate) = &k.rate else {
        return Some(Twist { whole: angle, there: 0.0, at_ends: (0.0, angle), ring: (start + length, angle), aligned: None, rate: None });
    };
    let per = value(app, &per_text(app, rate, whole), ValueKind::Length).filter(|p| *p > 1e-9)?;
    if length <= 1e-9 {
        return None;
    }
    let zero = match at {
        Some(at) => (at - start) / length,
        None if rate.zero_at.trim().is_empty() => 0.0,
        None => value(app, &rate.zero_at, ValueKind::Unitless)? / 100.0,
    };
    let law = law(app, k)?;
    let there = solidcraft_engine::doc::twist_from_zero(|u| law.value(u), zero)?;
    let zero_at = start + zero * length;
    let (turn, ring, aligned) = match aligned {
        Some(by) => {
            let (end, turn) = solidcraft_engine::doc::twist_whole(|u| law.value(u), there, (by.at - start) / length, by.turn)?;
            let ways = [by.side, by.quarter].map(|[x, y, z]| Vec3::new(x, y, z));
            (turn, (start + end * length, by.turn), Some((ways, turn * per / length)))
        }
        None => (angle * length / per, (zero_at, angle), None),
    };
    let at_ends = (turn * (law.value(0.0)? - there), turn * (law.value(1.0)? - there));
    Some(Twist { whole: turn, there, at_ends, ring, aligned, rate: Some((per, zero_at)) })
}

/// The profile of a twist or taper as its command makes it: the formula's, else the eased ends'.
pub(crate) fn law(app: &SolveApp, k: &DeformBody) -> Option<Law> {
    use solidcraft_engine::doc::expr::twist_law::{taper_profile, twist_profile};
    let (vals, _) = app.session.doc.param_values();
    let ends = k.ends.map(|i| CONTINUITY.get(i).copied().unwrap_or(Continuity::G0));
    let formula = Some(k.formula.as_str());
    if k.op == Op::Twist { twist_profile(&vals, &ends, formula) } else { taper_profile(&vals, &ends, formula) }.ok()
}

/// Twist's end angle (radians).
fn amount(app: &SolveApp, k: &DeformBody) -> Option<f64> {
    value(app, &k.angle, ValueKind::Angle)
}

/// A Bend as the view shows it.
pub(crate) struct BendView {
    pub at: BendPlaneAt,
    /// Where the bodies' box starts and ends along the bend axis, from the plane's point.
    pub across: (f64, f64),
    /// Whether the dot for the bend's end stands against the bend axis's direction, not along it, and
    /// the start's the other way ([`BendView::dots_for`]).
    pub swapped: bool,
    /// The plane's own point: the one that stays put, unless it bends round a picked axis.
    own: Vec3,
    /// Whether it does: the bend's foot then stays under that.
    pub round: bool,
    /// What the plane's placement is measured from, while it is placed.
    pub placed: Option<Placed>,
}

impl BendView {
    /// The dots of the start and the end on the sides away from the angle's: in the view as it stands
    /// the bent line, on past its end to that dot, and the bend axis may run much the same way.
    fn dots_for(mut self, app: &SolveApp) -> Self {
        let (sin, cos) = (self.at.curvature * self.turning(self.far_end()).0).det_sin_cos();
        let (line, look) = (self.at.along * cos + self.at.normal * sin, app.cam.basis().2);
        self.swapped = seen_alike(self.at.axis, line, look);
        self
    }

    /// Where the bend puts the plane's point `s` mm along it: the plane's middle line, bent.
    pub fn bent(&self, s: f64) -> Vec3 {
        let (a, k) = (&self.at, self.at.curvature);
        // Past the end of the bend, straight on.
        let (s, on) = self.turning(s);
        let phi = k * s;
        // The rise and run of an arc from the slopes of sine and cosine, sound down to a flat one.
        let (run, rise) = if phi.abs() < 1e-6 { (s, 0.5 * k * s * s) } else { (phi.det_sin() / k, (1.0 - phi.det_cos()) / k) };
        a.origin + a.along * (run + on * phi.det_cos()) + a.normal * (rise + on * phi.det_sin())
    }

    /// The part of the way to `s` along the plane that turns, and the part that runs on straight.
    pub fn turning(&self, s: f64) -> (f64, f64) {
        let turning = s.max(self.at.run.0).min(self.at.run.1);
        (turning, s - turning)
    }

    /// The end of the bodies that turns further, whose place shows the bend best: the last one unless the
    /// first turns clearly further, so that dragging the insets to about the same does not swap them.
    pub fn far_end(&self) -> f64 {
        let (lo, hi) = self.at.ends;
        if self.turning(lo).0.abs() > 1.1 * self.turning(hi).0.abs() { lo } else { hi }
    }

    /// Where the dot for the bend's angle stands: straight on a little past that end, clear of the end's own.
    pub fn grip(&self) -> f64 {
        let end = self.far_end();
        end + 0.05 * self.length() * end.signum()
    }

    /// The bodies' length along the plane.
    pub fn length(&self) -> f64 {
        (self.at.ends.1 - self.at.ends.0).max(1e-3)
    }

    /// Where the plane's own point lies along it: off the bend's foot ([`BendPlaneAt::origin`]) where it
    /// is on a straight part, or the bend is round a picked axis.
    pub fn still(&self) -> f64 {
        let [along] = components(self.own - self.at.origin, [self.at.along]);
        along
    }

    /// The same bend between other ends, `run` measured as the one now is; the angle stays, or by
    /// radius (`by_radius`) or round an axis that.
    pub fn with_run(&self, run: (f64, f64), by_radius: bool) -> Self {
        let mut at = self.at;
        let foot = if self.round { 0.0 } else { self.still() }.max(run.0).min(run.1);
        let from_foot = |(a, b): (f64, f64)| (a - foot, b - foot);
        if !by_radius && !self.round {
            at.curvature = self.at.angle() / (run.1 - run.0).max(1e-6);
        }
        (at.origin, at.ends, at.run) = (at.origin + at.along * foot, from_foot(at.ends), from_foot(run));
        Self { at, ..*self }
    }

    /// The length that bends.
    pub fn bent_length(&self) -> f64 {
        (self.at.run.1 - self.at.run.0).max(1e-6)
    }
}

/// The bend's plane, if its values and picks make one: flat too.
pub(crate) fn bend_view(app: &SolveApp, k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> Option<BendView> {
    let b = bend_box(app, &picked_bodies(inputs))?;
    let u = ring_dir(app, k, inputs, extra, b)?;
    let axis = if bends_round(k, inputs, extra) { Some(bend_axis_line(app, inputs, extra)?) } else { None };
    let faces_second = faces_second(k, b, u, axis.map(|(_, dir)| dir));
    let (plane, placed) = if let Some((_, dir)) = axis {
        let plane = picked_plane(app, inputs, extra, Some(dir))?;
        (solidcraft_engine::doc::picked_neutral(b, u, faces_second, plane).ok()?, None)
    } else {
        let at = placed(app, k, b, u)?;
        // Nothing moves a plane that is to be picked.
        (solidcraft_engine::doc::neutral_plane(b, u, faces_second, at.offset, at.tilt).ok()?, (!k.picked).then_some(at))
    };
    let view = match axis {
        Some(axis) => round_view(app, k, inputs, extra, (axis, &plane, b)),
        None => {
            let (limits, insets) = placed_ends(app, k, inputs, extra, (plane.origin, plane.along))?;
            let at = solidcraft_engine::doc::bend_on(&plane, bend_amount(app, k)?, insets, limits).ok()?;
            Some(BendView { at, across: box_along(b, at.origin, at.axis), swapped: false, own: plane.origin, round: false, placed: None })
        }
    }?;
    Some(BendView { placed, ..view }.dots_for(app))
}

/// The bend of `plane` round the picked `axis`, for bodies in the box `b`.
fn round_view(
    app: &SolveApp,
    k: &DeformBody,
    inputs: &[SelInput],
    extra: &Map<String, Value>,
    (axis, plane, b): ((Vec3, Vec3), &TurnedPlane, (Vec3, Vec3)),
) -> Option<BendView> {
    let (at, dir) = axis;
    let mut f = round_axis(axis, (plane.origin, plane.normal))?;
    // From start to end the way the plane runs, whichever way round the axis was given.
    if opposed(f.along, plane.along) {
        f = round_axis((at, dir * -1.0), (plane.origin, plane.normal))?;
    }
    // At the bodies' middle along the axis, wherever the picked line has its origin.
    let (lo, hi) = box_along(b, f.origin, f.axis);
    let origin = f.origin + f.axis * (0.5 * (lo + hi));
    let ends = box_along(b, origin, f.along);
    let (limits, insets) = placed_ends(app, k, inputs, extra, (origin, f.along))?;
    // The axis has to lie over the part that bends: up to it, where the ends leave it out.
    let run = solidcraft_engine::doc::bend_run(solidcraft_engine::doc::twist_ends(ends, limits), insets).ok()?;
    let run = (run.0.min(0.0), run.1.max(0.0));
    let at = BendPlaneAt { origin, along: f.along, normal: f.towards, axis: f.axis, ends, run, curvature: 1.0 / f.radius };
    // A picked plane has no place of its own along it.
    Some(BendView { at, across: (0.5 * (lo - hi), 0.5 * (hi - lo)), swapped: false, own: origin, round: true, placed: None })
}

/// Whether the bend goes round its picked axis from its picked plane, not by its angle or radius.
fn bends_round(k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> bool {
    k.op == Op::Bend && k.picked && !awaits_pick(k, inputs, extra)
}

/// How far the bend goes: an angle (radians) or a radius (mm).
fn bend_amount(app: &SolveApp, k: &DeformBody) -> Option<(ValueKind, f64)> {
    if k.by_radius {
        value(app, &k.radius, ValueKind::Length).filter(|r| r.abs() > 1e-6).map(|r| (ValueKind::Length, r))
    } else if k.bend.trim().is_empty() {
        Some((ValueKind::Angle, 0.0))
    } else {
        value(app, &k.bend, ValueKind::Angle).map(|a| (ValueKind::Angle, a))
    }
}

/// Whether the plane faces the second direction across `u`; round an axis along `round`, one square to it.
fn faces_second(k: &DeformBody, b: (Vec3, Vec3), u: Vec3, round: Option<Vec3>) -> bool {
    match round {
        Some(axis) => faces_round(b.1 - b.0, u, axis, k.facing),
        None => k.facing.unwrap_or_else(|| thinnest_is_second(b.1 - b.0, u)),
    }
}

/// The box round the bodies, as the feature works it out: from the bodies' exact shapes.
pub(crate) fn bend_box(app: &SolveApp, bodies: &[String]) -> Option<(Vec3, Vec3)> {
    if bodies.is_empty() {
        return None;
    }
    let names: Vec<&str> = bodies.iter().map(String::as_str).collect();
    let s = &app.session;
    solidcraft_engine::doc::bend_ring_box(&s.doc, &s.model.state(), s.active_component, &names).ok().or_else(|| bounds(app, bodies))
}

/// The picked neutral plane, or the one kept, as a point and its unit normal. A sketch's line gives the
/// plane through it along `axis`, else the one square to its sketch.
fn picked_plane(app: &SolveApp, inputs: &[SelInput], extra: &Map<String, Value>, axis: Option<Vec3>) -> Option<(Vec3, Vec3)> {
    let (c, n) = match picked(inputs, NEUTRAL) {
        Some(Sel::Plane { name, feature }) => {
            let p = crate::dialogs::plane_of_pick(&app.session, name, *feature)?;
            (p.origin, p.normal())
        }
        Some(Sel::Face { body, index, .. }) => crate::dialogs::planar_face(&app.session, body, *index)?,
        Some(sel) => {
            let (o, l) = crate::dialogs::axis_of(app, sel)?;
            let across = match axis {
                Some(axis) => axis,
                None => {
                    let sketch = crate::dialogs::picks_sketch(app, std::slice::from_ref(sel), None)?;
                    app.session.model.state().sketch(sketch)?.plane.normal()
                }
            };
            (o, Plane { origin: o, x: across, y: unit_direction(l)? }.normal())
        }
        None => {
            let v = extra.get(KEPT_NEUTRAL)?;
            let origin = vec3(v.get("origin"))?;
            let n = vec3(v.get("normal")).or_else(|| Some(Plane { origin, x: vec3(v.get("x_dir"))?, y: vec3(v.get("y_dir"))? }.normal()))?;
            (origin, n)
        }
    };
    Some((c, unit_direction(n)?))
}

/// The direction of the placed axis, or along Bend's plane: the picked one, else the one carried over, else
/// the bodies' box's longest side.
fn ring_dir(app: &SolveApp, k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>, b: (Vec3, Vec3)) -> Option<Vec3> {
    if let Some(sel) = direction_pick(k, inputs) {
        return unit_direction(crate::dialogs::axis_of(app, sel)?.1);
    }
    if let Some(d) = extra.get(RING_DIR) {
        return unit_direction(vec3(Some(d))?);
    }
    Some(match solidcraft_engine::doc::longest_side(b.1 - b.0) {
        "Z" => Vec3::Z,
        "Y" => Vec3::Y,
        _ => Vec3::X,
    })
}

/// The pick of the placed axis's direction: in its box, or, while an axis is to be picked there
/// instead, as it last was. Bend's box turns its plane instead ([`follow_alignment`]).
fn direction_pick<'a>(k: &'a DeformBody, inputs: &'a [SelInput]) -> Option<&'a Sel> {
    if k.op == Op::Bend {
        return k.along.as_ref();
    }
    match inputs.iter().find(|i| i.label == DIRECTION) {
        Some(input) => input.items.first(),
        None => k.direction.as_ref().and_then(|(pick, _)| pick.as_ref()),
    }
}

/// Whether the dialog makes its feature without a pick in the box `label`: one to be picked stays as it
/// was placed until something is.
pub(crate) fn optional_pick(kind: &Kind, label: &str) -> bool {
    match kind {
        // Bend goes round a picked axis and from a picked plane, or neither.
        Kind::DeformBody(k) if k.op == Op::Bend && k.picked => !["Bodies", BEND_AXIS, NEUTRAL].contains(&label),
        Kind::DeformBody(_) => label != "Bodies",
        _ => false,
    }
}

pub fn start(_: &SolveApp, id: &str) -> Option<(Kind, Vec<SelInput>)> {
    let op = Op::of(id)?;
    Some((Kind::DeformBody(DeformBody::new(op)), inputs(op, false)))
}

/// The `extra` key of what the pick box `label` uses while nothing is picked in it: a line, direction
/// or plane the feature stores as numbers, or whose geometry is gone. The box shows it as Custom Axis
/// or a fixed plane, and its clear button or a pick drops it.
pub(crate) fn kept_key(label: &str) -> Option<&'static str> {
    match label {
        BEND_AXIS => Some(KEPT_AXIS),
        NEUTRAL => Some(KEPT_NEUTRAL),
        DIRECTION => Some(RING_DIR),
        ALIGN => Some(KEPT_ALIGN),
        SIDE => Some(KEPT_SIDE),
        _ => LIMITS.iter().chain(&FITS).chain([&ZERO]).find(|(place, ..)| *place == label).map(|(.., kept)| *kept),
    }
}

pub fn rows(app: &SolveApp, host: &mut impl ToolBody, k: &mut DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> bool {
    if !k.picked || k.op == Op::Bend {
        follow_direction(app, k, inputs, extra);
    }
    if k.op == Op::Bend {
        if !k.picked {
            follow_alignment(app, k, inputs, extra);
        }
        let mut enter = bend_rows(app, host, k, inputs, extra);
        enter |= limit_rows(app, host, k);
        if host.expanded("deform_advanced", tr!(app, "ui.deform_body.advanced"), false) {
            enter |= host.show([Field::expr("deform_tolerance", tr!(app, "ui.deform_body.tolerance"), &mut k.tolerance, "")]);
        }
        return enter;
    }
    let mut enter = run_rows(app, host, k, inputs, extra);
    enter |= limit_rows(app, host, k);
    enter |= match k.op {
        Op::Taper => scale_rows(app, host, k, inputs, extra),
        _ if k.rate.is_some() => rate_rows(app, host, k, inputs, extra),
        _ => host.show([Field::expr("deform_angle", tr!(app, "ui.deform_body.angle"), &mut k.angle, "")]),
    };
    enter | ease_rows(app, host, k)
}

/// The rows of Twist's and Taper's axis, placed or picked, and of where it is placed.
fn run_rows(app: &SolveApp, host: &mut impl ToolBody, k: &mut DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> bool {
    let tips = [tr!(app, "ui.deform_body.axis_place_tip"), tr!(app, "ui.deform_body.axis_pick_tip")];
    let top = host.next_top();
    let (enter, clicked);
    if k.picked {
        (enter, clicked) = host.placed_or_picked("deform_axis_from", true, tips, Some((BEND_AXIS, BEND_AXIS)), []);
    } else {
        // The way it runs: the longest side, X, Y or Z, or one picked before, which stays listed.
        let default = longest(&app.session, inputs)
            .map_or_else(|| tr!("ui.deform_body.longest").to_string(), |axis| tr!("ui.deform_body.longest_axis", axis = axis));
        let mut names = vec![default.as_str(), "X", "Y", "Z"];
        let was = match direction_pick(k, inputs) {
            Some(Sel::Axis { name, .. }) if names[1..].contains(&name.as_str()) => names.iter().position(|n| n == name).unwrap_or(0),
            None if !extra.contains_key(RING_DIR) => 0,
            _ => {
                names.push(tr!(app, "dialog.custom_axis"));
                4
            }
        };
        let mut now = was;
        let field = Field::choice("deform_direction", BEND_AXIS, &mut now, &names);
        (enter, clicked) = host.placed_or_picked("deform_axis_from", false, tips, None, [field]);
        if now != was {
            k.new_direction = Some(["X", "Y", "Z"].get(now.wrapping_sub(1)).copied());
        }
        host.hide_picks(&[DIRECTION]);
    }
    // The gizmo shows when it is set to be placed, again too: it may have been put away.
    if let Some(pick) = clicked {
        k.picked = pick;
        k.placing = !pick;
    }
    enter | place_rows(app, host, k, inputs, extra, top)
}

/// The rows of the start and the end, each placed or picked. A twist by its end's whole angle takes no
/// picks for them.
fn limit_rows(app: &SolveApp, host: &mut impl ToolBody, k: &mut DeformBody) -> bool {
    let start = [tr!(app, "ui.deform_body.start"), tr!(app, "ui.deform_body.start_place_tip"), tr!(app, "ui.deform_body.start_pick_tip")];
    let end = [tr!(app, "ui.deform_body.end"), tr!(app, "ui.deform_body.end_place_tip"), tr!(app, "ui.deform_body.end_pick_tip")];
    let picks = k.op != Op::Twist || k.rate.is_some();
    let mut enter = false;
    let mut chosen = false;
    let flags = k.limits.iter_mut().zip(&mut k.beside);
    for ((((on, beside), text), (place, ..)), (id, [label, place_tip, pick_tip])) in
        flags.zip([&mut k.start, &mut k.end]).zip(LIMITS).zip([("deform_start", start), ("deform_end", end)])
    {
        if !picks {
            enter |= host.show([Field::expr(id, label, text, "")]);
            continue;
        }
        let (from, tips) = (format!("{id}_from"), [place_tip, pick_tip]);
        let (done, clicked) = if *on {
            host.placed_or_picked(&from, true, tips, Some((place, place)), [])
        } else {
            host.placed_or_picked(&from, false, tips, None, [Field::expr(id, label, text, "")])
        };
        enter |= done;
        if *on && *beside {
            enter |= host.show([Field::expr(id, label, text, "")]);
        }
        if let Some(pick) = clicked {
            *on = pick;
            *beside &= pick;
            chosen = true;
        }
    }
    if chosen {
        k.placing = false;
    }
    enter
}

/// Taper's scale, or unlinked the one of each way across the axis, each placed or picked.
fn scale_rows(app: &SolveApp, host: &mut impl ToolBody, k: &mut DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> bool {
    let mut unlinked = k.unlinked;
    let mut enter = host.show([Field::toggle("deform_unlink", tr!(app, "ui.deform_body.unlink"), &mut unlinked)]);
    if unlinked != k.unlinked {
        k.unlinked = unlinked;
        // The other way starts as they both were.
        if unlinked && k.scale_2.is_empty() {
            k.scale_2.clone_from(&k.scale);
            k.fits[1] = k.fits[0];
            k.copy_fit = k.fits[0];
        }
    }
    let now = range(app, k, inputs, extra);
    let found = [0, 1].map(|way| {
        let given = fit_arg(app, k, inputs, extra, way).ok().flatten().is_some();
        now.as_ref().and_then(|g| g.scales?.get(way).copied()).filter(|_| given)
    });
    let names = now.map_or(["1", "2"], |g| g.ways);
    let tips = [tr!(app, "ui.deform_body.scale_place_tip"), tr!(app, "ui.deform_body.scale_pick_tip")];
    let [first, second] = &mut k.fits;
    let rows = [(first, &mut k.scale, "deform_scale"), (second, &mut k.scale_2, "deform_scale_2")];
    for ((((on, text, id), name), (place, ..)), found) in rows.into_iter().zip(names).zip(FITS).zip(found).take(if unlinked { 2 } else { 1 }) {
        let from = format!("{id}_from");
        let (done, clicked) = if *on {
            let label =
                if unlinked { tr!(app, "ui.deform_body.scale_axis_to", axis = name) } else { tr!(app, "ui.deform_body.scale_to").to_string() };
            host.placed_or_picked(&from, true, tips, Some((place, &label)), [])
        } else {
            let label = scale_name(app, unlinked.then_some(name));
            host.placed_or_picked(&from, false, tips, None, [Field::expr(id, &label, text, "")])
        };
        enter |= done;
        if let Some(scale) = found {
            let note = tr!(app, "ui.deform_body.scale_note", scale = &scale_text(scale));
            enter |= host.show([Field::hint(&format!("{id}_note"), &note)]);
        }
        if let Some(pick) = clicked {
            *on = pick;
            k.placing = false;
        }
    }
    enter
}

/// The name of the end's scale, or of the one along the axis `way`.
pub(crate) fn scale_name(app: &SolveApp, way: Option<&str>) -> String {
    way.map_or_else(|| tr!(app, "ui.deform_body.scale").to_string(), |way| tr!(app, "ui.deform_body.scale_axis", axis = way))
}

/// A scale as a field shows it, to a thousandth.
pub(crate) fn scale_text(scale: f64) -> String {
    let text = format!("{scale:.3}");
    text.trim_end_matches('0').trim_end_matches('.').to_string()
}

/// How a twist or taper starts and ends, and the rest under Advanced.
fn ease_rows(app: &SolveApp, host: &mut impl ToolBody, k: &mut DeformBody) -> bool {
    let mut enter = false;
    let ends = [tr!(app, "ui.deform_body.g0"), tr!(app, "ui.deform_body.g1"), tr!(app, "ui.deform_body.g2")];
    let [a, b] = &mut k.ends;
    enter |= host.show([
        Field::choice("deform_start_cont", tr!(app, "ui.deform_body.start_cont"), a, &ends),
        Field::choice("deform_end_cont", tr!(app, "ui.deform_body.end_cont"), b, &ends),
    ]);
    // A formula takes the place of the two Ease menus: the closed foldout says there is one.
    let label = if k.formula.trim().is_empty() { tr!(app, "ui.deform_body.advanced") } else { tr!(app, "ui.deform_body.advanced_formula") };
    if host.expanded("deform_advanced", label, false) {
        enter |= host.show([
            Field::text("deform_formula", tr!(app, "ui.deform_body.formula"), &mut k.formula, tr!(app, "ui.deform_body.formula_hint")),
            Field::expr("deform_tolerance", tr!(app, "ui.deform_body.tolerance"), &mut k.tolerance, ""),
        ]);
    }
    enter
}

/// The rate of a twist, or the line that sets it, how far that turns the bodies, and where it turns by
/// nothing.
fn rate_rows(app: &SolveApp, host: &mut impl ToolBody, k: &mut DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> bool {
    let now = range(app, k, inputs, extra);
    let twist = now.as_ref().and_then(|g| g.twist);
    let turns = twist.map(|t| degrees(t.at_ends.1 - t.at_ends.0));
    let Some(rate) = &mut k.rate else { return false };
    if let Some(g) = now.filter(|_| !rate.per_set) {
        rate.per = per_text(app, rate, g.bodies.1 - g.bodies.0);
    }
    let was = rate.per.clone();
    let mut given = !k.align;
    let sides = [tr!(app, "ui.deform_body.from_reference"), tr!(app, "ui.deform_body.from_view")];
    let mut enter = host.show([
        Field::content("deform_rate_from_heading", crate::tool_form::Content::Heading(tr!(app, "ui.deform_body.rate_from"))),
        Field::binary("deform_rate_from", "", &mut given, sides),
    ]);
    if !k.align {
        enter |= host.show([Field::expr("deform_angle", tr!(app, "ui.deform_body.rate"), &mut k.angle, "")]);
        enter |= host.show([Field::expr("deform_per_length", tr!(app, "ui.deform_body.per_length"), &mut rate.per, "")]);
    } else {
        // How long a length the rate is over changes nothing here, so it is only said.
        enter |= host.pick_row(ALIGN, tr!(app, "ui.deform_body.align_to"));
        enter |= host.pick_row(SIDE, SIDE);
        if let Some((_, angle)) = twist.and_then(|t| t.aligned) {
            enter |= host.show([Field::hint("deform_align_note", &tr!(app, "ui.deform_body.align_note", angle = &degrees(angle), per = &rate.per))]);
        }
    }
    rate.per_set |= rate.per != was;
    if let Some(turns) = turns {
        enter |= host.show([Field::hint("deform_turns_note", &tr!(app, "ui.deform_body.turns_note", angle = &turns))]);
    }
    let tips = [tr!(app, "ui.deform_body.zero_place_tip"), tr!(app, "ui.deform_body.zero_pick_tip")];
    let (done, zero) = if k.zero {
        host.placed_or_picked("deform_zero_from", true, tips, Some((ZERO.0, ZERO.0)), [])
    } else {
        let field = Field::expr("deform_zero", tr!(app, "ui.deform_body.zero_at"), &mut rate.zero_at, "");
        host.placed_or_picked("deform_zero_from", false, tips, None, [field])
    };
    if given == k.align {
        k.align = !given;
        k.placing = false;
    }
    if let Some(pick) = zero {
        k.zero = pick;
        k.placing = false;
    }
    enter | done
}

/// The rows of Bend's axis and neutral plane, which go together: both picked, or both placed by the plane's
/// gizmo and how far it bends.
fn bend_rows(app: &SolveApp, host: &mut impl ToolBody, k: &mut DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> bool {
    let mut placed = !k.picked;
    let sides = [tr!(app, "ui.deform_body.from_reference"), tr!(app, "ui.deform_body.from_view")];
    let mut enter = host.show([
        Field::content("deform_bend_from_heading", crate::tool_form::Content::Heading(tr!(app, "ui.deform_body.bend_from"))),
        Field::binary("deform_bend_from", "", &mut placed, sides),
    ]);
    if k.picked {
        enter |= host.pick_row(BEND_AXIS, tr!(app, "ui.deform_body.bend_axis"));
        enter |= host.pick_row(NEUTRAL, tr!(app, "ui.deform_body.plane_group"));
        host.hide_picks(&[DIRECTION]);
        if bends_round(k, inputs, extra) {
            enter |= radius_note(app, host, k, inputs, extra);
        }
    } else {
        enter |= amount_rows(app, host, k, inputs, extra);
        let top = host.next_top();
        enter |= place_rows(app, host, k, inputs, extra, top);
        enter |= host.pick_row(DIRECTION, tr!(app, "ui.deform_body.align_to"));
    }
    if placed == k.picked {
        k.picked = !placed;
        k.placing = placed;
    }
    enter
}

/// The rows of how far a placed bend goes: its angle or its radius, and the other one.
fn amount_rows(app: &SolveApp, host: &mut impl ToolBody, k: &mut DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> bool {
    let mut by = usize::from(k.by_radius);
    let names = [tr!(app, "ui.deform_body.by_angle"), tr!(app, "ui.deform_body.by_radius")];
    let mut enter = host.show([Field::choice("deform_bend_by", tr!(app, "ui.deform_body.bend_by"), &mut by, &names)]);
    if (by == 1) != k.by_radius {
        // The bend stays as it is, given the other way. A flat one has no radius: a gentle one then.
        if let Some(at) = bend_view(app, k, inputs, extra).map(|v| v.at) {
            if k.by_radius {
                k.bend = degrees(at.angle());
            } else {
                let r = at.axis_at().map_or(at.run.1 - at.run.0, |(_, r)| r * at.curvature.signum());
                k.radius = crate::canvas::format_len_drag(&app.session.doc, r, 1e-3, 3);
            }
        } else if k.radius.is_empty() {
            // No bodies yet to take one from.
            k.radius = "100 mm".into();
        }
        k.by_radius = by == 1;
    }
    enter |= host.show([if k.by_radius {
        Field::expr("deform_radius", tr!(app, "ui.deform_body.radius"), &mut k.radius, "")
    } else {
        Field::expr("deform_bend", tr!(app, "ui.deform_body.bend"), &mut k.bend, "")
    }]);
    if !k.by_radius {
        return enter | radius_note(app, host, k, inputs, extra);
    }
    if let Some(v) = bend_view(app, k, inputs, extra) {
        enter |= host.show([Field::hint("deform_bend_note", &tr!(app, "ui.deform_body.bend_note", angle = &degrees(v.at.angle())))]);
    }
    enter
}

/// The radius a bend by its angle or round its axis comes to.
fn radius_note(app: &SolveApp, host: &mut impl ToolBody, k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> bool {
    let Some((_, r)) = bend_view(app, k, inputs, extra).and_then(|v| v.at.axis_at()) else { return false };
    let radius = crate::canvas::format_len_drag(&app.session.doc, r, 0.01, 2);
    host.show([Field::hint("deform_radius_note", &tr!(app, "ui.deform_body.radius_note", radius = &radius))])
}

/// An angle (radians) as a field shows it, to a thousandth of a degree.
pub(crate) fn degrees(rad: f64) -> String {
    let text = format!("{:.3}", rad.to_degrees());
    let text = text.trim_end_matches('0').trim_end_matches('.');
    format!("{} deg", if text == "-0" { "0" } else { text })
}

/// The foldout with where the placed axis or Bend's plane lies.
/// A click in the dialog off the rows from `top` to its end puts the gizmo away.
fn place_rows(
    app: &SolveApp,
    host: &mut impl ToolBody,
    k: &mut DeformBody,
    inputs: &[SelInput],
    extra: &Map<String, Value>,
    top: Option<f32>,
) -> bool {
    if k.picked {
        return false;
    }
    let bend = k.op == Op::Bend;
    let mut enter = false;
    // Its values stay out of the way until asked for, but a closed foldout says they are set.
    let (label, tip) = match (bend, is_placed(app, k)) {
        (false, false) => (tr!(app, "ui.deform_body.axis_position"), tr!(app, "ui.deform_body.axis_show_tip")),
        (false, true) => (tr!(app, "ui.deform_body.axis_position_moved"), tr!(app, "ui.deform_body.axis_show_tip")),
        (true, false) => (tr!(app, "ui.deform_body.plane_position"), tr!(app, "ui.deform_body.plane_show_tip")),
        (true, true) => (tr!(app, "ui.deform_body.plane_position_moved"), tr!(app, "ui.deform_body.plane_show_tip")),
    };
    let (open, eye) = host.expanded_with_eye("deform_axis", label, k.placing, tip);
    // The eye shows the gizmo or puts it away. Opened or closed by hand, the foldout takes the gizmo
    // with it; nothing else opens or closes it.
    k.placing ^= eye;
    if k.axis_open.is_some_and(|was| was != open) {
        k.placing = open;
    }
    k.axis_open = Some(open);
    if open {
        let u = bend_box(app, &picked_bodies(inputs)).and_then(|b| ring_dir(app, k, inputs, extra, b));
        let [a, b, c] = u.map_or(["1", "2", "3"], place_names);
        let [o1, o2, o3, t1, t2, t3] = &mut k.place;
        // The point it tilts about, in the order X, Y, Z whichever way the axis runs; then the tilts.
        let mut origin = [("deform_offset_1", a, o1), ("deform_offset_2", b, o2), ("deform_offset_3", c, o3)];
        origin.sort_by_key(|(_, name, _)| *name);
        for (id, name, text) in origin {
            enter |= host.show([Field::expr(id, &offset_name(app, bend, name), text, "")]);
        }
        let mut tilts = vec![("deform_tilt_1", a, t1), ("deform_tilt_2", b, t2)];
        if bend {
            tilts.push(("deform_tilt_3", c, t3));
            tilts.sort_by_key(|(_, name, _)| *name);
        }
        for (id, name, text) in tilts {
            enter |= host.show([Field::expr(id, &tilt_name(app, bend, name), text, "")]);
        }
        if is_placed(app, k) {
            let mut reset = false;
            let label = if bend { tr!(app, "ui.deform_body.plane_reset") } else { tr!(app, "ui.deform_body.axis_reset") };
            enter |= host.show([Field::action("deform_axis_reset", label, true, &mut reset)]);
            if reset {
                k.place = UNPLACED.map(Into::into);
            }
        }
    }
    // A click on another field is done with the axis (one in the view: `deform_handles::dismiss`).
    if host.clicked_off(top) {
        k.placing = false;
    }
    enter
}

/// The name of the offset along the axis `name`, of Twist's and Taper's axis or Bend's plane.
pub(crate) fn offset_name(app: &SolveApp, bend: bool, name: &str) -> String {
    if bend { tr!(app, "ui.deform_body.plane_offset", axis = name) } else { tr!(app, "ui.deform_body.axis_offset", axis = name) }
}

/// The name of the tilt about the axis `name`.
pub(crate) fn tilt_name(app: &SolveApp, bend: bool, name: &str) -> String {
    if bend { tr!(app, "ui.deform_body.plane_tilt", axis = name) } else { tr!(app, "ui.deform_body.axis_tilt", axis = name) }
}

/// A value in mm (or a plain number), as the document evaluates it.
fn value(app: &SolveApp, text: &str, kind: ValueKind) -> Option<f64> {
    crate::length_input::eval(&app.session.doc, text, kind).ok()
}

/// An axis or direction as a reference that follows the model: an edge, a face or a sketch's
/// line as itself, where [`crate::dialogs::axis_param`] sends a straight one as numbers.
fn followed_axis(app: &SolveApp, sel: &Sel) -> Result<Value, String> {
    match sel {
        Sel::Edge { point, .. } if crate::dialogs::is_straight_edge(&app.session, sel) => Ok(json!({"edge": [point.x, point.y, point.z]})),
        Sel::SketchCurve { id, .. } => match crate::dialogs::picks_sketch(app, std::slice::from_ref(sel), None) {
            Some(sketch) => Ok(json!({"curve": id, "sketch": sketch})),
            None => crate::dialogs::axis_param(app, sel),
        },
        _ => crate::dialogs::axis_param(app, sel),
    }
}

/// The placed direction as the command takes it: the pick, the one carried over, else the
/// longest side now.
fn direction_arg(app: &SolveApp, k: &DeformBody, bodies: &[String], inputs: &[SelInput], extra: &Map<String, Value>) -> Result<Value, String> {
    Ok(match (direction_pick(k, inputs), extra.get(RING_DIR)) {
        (Some(sel), _) => followed_axis(app, sel)?,
        (None, Some(d)) => json!({"origin": [0, 0, 0], "dir": d}),
        (None, None) => {
            let b = bend_box(app, bodies).ok_or_else(|| tr!(app, "ui.deform_body.pick_bodies").to_string())?;
            json!(solidcraft_engine::doc::longest_side(b.1 - b.0))
        }
    })
}

/// The picked axis or line in the box `label` as the command takes it, or the one kept.
fn line_arg(app: &SolveApp, inputs: &[SelInput], extra: &Map<String, Value>, label: &str) -> Result<Option<Value>, String> {
    match picked(inputs, label) {
        Some(sel) => followed_axis(app, sel).map(Some),
        None => Ok(kept_key(label).and_then(|key| extra.get(key)).cloned()),
    }
}

/// The picked neutral plane as the command takes it, or the one kept.
fn neutral_arg(app: &SolveApp, inputs: &[SelInput], extra: &Map<String, Value>) -> Result<Option<Value>, String> {
    Ok(match picked(inputs, NEUTRAL) {
        Some(sel @ Sel::Face { .. }) => crate::sketch_attachment_ui::face_plane(app, sel),
        Some(sel @ Sel::SketchCurve { .. }) => Some(followed_axis(app, sel)?),
        Some(sel) => crate::dialogs::plane_value(&app.session, Some(sel)),
        None => extra.get(KEPT_NEUTRAL).cloned(),
    })
}

/// Writes where it starts and ends to the command's values `p`: the insets, or the places picked instead.
fn put_ends(app: &SolveApp, k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>, p: &mut Value) -> Result<(), String> {
    let or = |text: &str| if text.trim().is_empty() { "0 mm".to_string() } else { text.to_string() };
    p["range"] = json!({"start": or(&k.start), "end": or(&k.end)});
    for ((((label, key, kept), inset), on), beside) in LIMITS.into_iter().zip(["start", "end"]).zip(k.limits).zip(k.beside) {
        if on && let Some(place) = place_arg(app, inputs, extra, label, kept)? {
            p[key] = place;
            if !beside && let Some(range) = p["range"].as_object_mut() {
                range.remove(inset);
            }
        }
    }
    Ok(())
}

/// Bend's values as its command takes them.
fn bend_command(app: &SolveApp, k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>, bodies: &[String]) -> Result<Value, String> {
    let needed = || tr!(app, "ui.deform_body.bend_needed").to_string();
    let round = bends_round(k, inputs, extra);
    let mut p = json!({ "bodies": bodies, "tolerance": k.tolerance });
    let b = bend_box(app, bodies).ok_or_else(needed)?;
    let u = ring_dir(app, k, inputs, extra, b).ok_or_else(needed)?;
    let axis = if round { Some(bend_axis_line(app, inputs, extra).ok_or_else(needed)?.1) } else { None };
    let mut plane = json!({
        "direction": direction_arg(app, k, bodies, inputs, extra)?,
        "facing": if faces_second(k, b, u, axis) { "second" } else { "first" },
    });
    if round {
        for (key, value) in [("axis", line_arg(app, inputs, extra, BEND_AXIS)?), ("neutral", neutral_arg(app, inputs, extra)?)] {
            p[key] = value.ok_or_else(needed)?;
        }
    } else {
        for ((key, text), none) in ["offset_1", "offset_2", "offset_3", "tilt_1", "tilt_2", "tilt_3"].into_iter().zip(&k.place).zip(UNPLACED) {
            plane[key] = json!(if text.trim().is_empty() { none } else { text });
        }
        bend_amount(app, k).ok_or_else(needed)?;
        if k.by_radius {
            plane["radius"] = json!(k.radius);
        } else {
            plane["angle"] = json!(if k.bend.trim().is_empty() { "0 deg" } else { &k.bend });
        }
    }
    p["plane"] = plane;
    put_ends(app, k, inputs, extra, &mut p)?;
    // From end to end there is nothing to say, nor then which end is which.
    if LIMITS.iter().all(|(_, key, _)| p.get(*key).is_none())
        && whole(app, &k.start)
        && whole(app, &k.end)
        && let Some(p) = p.as_object_mut()
    {
        p.remove("range");
        if round {
            p.remove("plane");
        }
    }
    Ok(p)
}

pub fn commands(app: &SolveApp, k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> Result<Vec<(String, Value)>, String> {
    let bodies = picked_bodies(inputs);
    if bodies.is_empty() {
        return Err(tr!(app, "ui.deform_body.pick_bodies").into());
    }
    if k.op == Op::Bend {
        return Ok(vec![(k.op.command().into(), bend_command(app, k, inputs, extra, &bodies)?)]);
    }
    let mut p = json!({ "bodies": bodies, "tolerance": k.tolerance });
    put_ends(app, k, inputs, extra, &mut p)?;
    let axis = if k.picked { line_arg(app, inputs, extra, BEND_AXIS)? } else { None };
    if let Some(axis) = axis {
        p["axis"] = axis;
    } else {
        p["range"]["direction"] = direction_arg(app, k, &bodies, inputs, extra)?;
        if is_placed(app, k) {
            let or = |i: usize| k.place.get(i).filter(|t| !t.trim().is_empty()).cloned().unwrap_or_else(|| UNPLACED[i].into());
            p["range"]["placement"] = json!({"offset_1": or(0), "offset_2": or(1), "offset_3": or(2), "tilt_1": or(3), "tilt_2": or(4)});
        }
    }
    match k.op {
        Op::Twist => {
            p["angle"] = json!(k.angle);
            if let Some(rate) = &k.rate {
                p["per"] = if rate.per_set {
                    json!(rate.per)
                } else {
                    let g = range(app, k, inputs, extra).ok_or_else(|| tr!(app, "ui.deform_body.pick_axis").to_string())?;
                    json!(per_text(app, rate, g.bodies.1 - g.bodies.0))
                };
                let (label, key, kept) = ZERO;
                match if k.zero { place_arg(app, inputs, extra, label, kept)? } else { None } {
                    Some(place) => p[key] = place,
                    None => p["zero_at"] = json!(if rate.zero_at.trim().is_empty() { "0" } else { rate.zero_at.trim() }),
                }
                if k.align
                    && let Some(to) = line_arg(app, inputs, extra, ALIGN)?
                {
                    p["align"] = json!({ "to": to });
                    if let Some(side) = line_arg(app, inputs, extra, SIDE)? {
                        p["align"]["side"] = side;
                    }
                }
            }
        }
        _ => {
            let scales = [("scale", &k.scale), ("scale_across", &k.scale_2)];
            for (way, ((key, text), (_, fit, _))) in scales.into_iter().zip(FITS).enumerate().take(if k.unlinked { 2 } else { 1 }) {
                match fit_arg(app, k, inputs, extra, way)? {
                    Some(to) => p[fit] = to,
                    None => p[key] = json!(text),
                }
            }
            // The way found stored, unless the axis has turned from it.
            if let Some((way, _)) = &k.first_way
                && k.unlinked
                && range(app, k, inputs, extra).is_none_or(|g| g.stored_way)
            {
                p["direction"] = way.clone();
            }
        }
    }
    let id = |i: usize| match CONTINUITY.get(i) {
        Some(Continuity::G1) => "g1",
        Some(Continuity::G2) => "g2",
        _ => "g0",
    };
    p["start_continuity"] = json!(id(k.ends[0]));
    p["end_continuity"] = json!(id(k.ends[1]));
    if !k.formula.trim().is_empty() {
        p["formula"] = json!(k.formula.trim());
    }
    Ok(vec![(k.op.command().into(), p)])
}

/// Whether an inset is plainly none.
fn whole(app: &SolveApp, text: &str) -> bool {
    let text = text.trim();
    text.is_empty() || (value(app, text, ValueKind::Length) == Some(0.0) && solidcraft_engine::doc::expr::references(text).is_empty())
}

/// A stored axis as a pick, or the reference kept in `extra` under `key` when it cannot be shown.
fn refill_axis(app: &SolveApp, f: &Feature, axis: &AxisRef, input: Option<&mut SelInput>, extra: &mut Map<String, Value>, key: &str) {
    let s = &app.session;
    match crate::dialogs::axis_reference_pick(s, axis, None) {
        Some(pick) => {
            if let Some(input) = input {
                input.items = vec![pick];
            }
        }
        None => {
            let kept = match axis {
                AxisRef::Line { origin, dir } => {
                    Some(crate::dialogs::line_axis_value(s, &crate::dialogs::feature_frame(s, f.component), origin, dir.0))
                }
                AxisRef::Model { geo } => serde_json::to_value(geo).ok(),
                _ => None,
            };
            if let Some(kept) = kept {
                extra.insert(key.into(), kept);
            }
        }
    }
}

/// A stored way across the axis as the command takes it, and where it points; `None` where it is
/// found no more.
fn stored_way(app: &SolveApp, f: &Feature, way: &AxisRef) -> Option<(Value, Vec3)> {
    let (mut input, mut extra) = (SelInput::new(DIRECTION, DIRECTION_PICKS, false), Map::new());
    refill_axis(app, f, way, Some(&mut input), &mut extra, RING_DIR);
    match (input.items.first(), extra.remove(RING_DIR)) {
        (Some(sel), _) => Some((followed_axis(app, sel).ok()?, unit_direction(crate::dialogs::axis_of(app, sel)?.1)?)),
        (None, Some(kept)) => {
            let way = unit_direction(vec3(kept.get("dir"))?)?;
            Some((kept, way))
        }
        (None, None) => None,
    }
}

/// Puts a stored place in a box of its own, kept as it is stored until another is picked.
fn refill_place(
    app: &SolveApp,
    stored: &solidcraft_engine::doc::construct::GeoRef,
    (label, kept): (&'static str, &str),
    accept: crate::selection::Accept,
    inputs: &mut Vec<SelInput>,
    extra: &mut Map<String, Value>,
) {
    let mut input = SelInput::new(label, accept, false).follows_control();
    if let Some(pick) = crate::dialogs::place_pick(&app.session, stored) {
        extra.insert(shown_key(kept), json!({"pick": pick, "stored": stored}));
        input.items = vec![pick];
    } else {
        extra.insert(kept.into(), json!(stored));
    }
    inputs.push(input);
}

/// Puts the stored start and end in their boxes. An only one, where it stops the side of `apart` it is on
/// whichever of the two it is saved as, goes in the box for that side: how far `apart.1` along the axis
/// `apart.0` that lies.
fn refill_limits(
    app: &SolveApp,
    mut stored: [Option<&solidcraft_engine::doc::construct::GeoRef>; 2],
    apart: Option<((Vec3, Vec3), f64)>,
    k: &mut DeformBody,
    inputs: &mut Vec<SelInput>,
    extra: &mut Map<String, Value>,
) {
    if let ([Some(only), None] | [None, Some(only)], Some((axis, zero))) = (stored, apart)
        && let Some(at) = crate::dialogs::place_pick(&app.session, only).and_then(|sel| station(app, &sel, axis))
    {
        stored = if at < zero { [Some(only), None] } else { [None, Some(only)] };
    }
    for ((stored, on), (label, _, kept)) in stored.into_iter().zip(&mut k.limits).zip(LIMITS) {
        if let Some(stored) = stored {
            *on = true;
            refill_place(app, stored, (label, kept), PLACE_PICKS, inputs, extra);
        }
    }
}

fn ends_of(c: &[Continuity; 2]) -> [usize; 2] {
    c.map(|g| CONTINUITY.iter().position(|x| *x == g).unwrap_or(0))
}

/// The insets of a feature made with a start and a length along its axis: the same range now, from
/// the bodies' ends. A start or length that reads parameters goes on reading them.
fn insets(
    app: &SolveApp,
    bodies: &[String],
    line: Option<(Vec3, Vec3)>,
    start: Option<&solidcraft_engine::doc::Expr>,
    length: &solidcraft_engine::doc::Expr,
) -> [String; 2] {
    let (s, l) = (start.map_or_else(|| "0 mm".into(), |e| shown_expr(e, ValueKind::Length)), shown_expr(length, ValueKind::Length));
    let around = line.zip(bend_box(app, bodies)).map(|((o, d), b)| box_along(b, o, d));
    let (Some((lo, hi)), Some(from), Some(run)) = (around, value(app, &s, ValueKind::Length), value(app, &l, ValueKind::Length)) else {
        return ["0 mm".into(), "0 mm".into()];
    };
    let reads = |text: &str| !solidcraft_engine::doc::expr::references(text).is_empty();
    let first = if reads(&s) { format!("({s}) - ({} mm)", round(lo)) } else { format!("{} mm", round(from - lo)) };
    let last = if reads(&s) || reads(&l) { format!("({} mm) - ({s}) - ({l})", round(hi)) } else { format!("{} mm", round(hi - from - run)) };
    [first, last]
}

pub fn for_feature(app: &SolveApp, f: &Feature) -> Option<(Kind, Vec<SelInput>, Map<String, Value>)> {
    let (op, bodies, axis, set_round) = match &f.kind {
        FeatureKind::TwistBody { bodies, axis, range, .. } => (Op::Twist, bodies, axis, range.as_ref().is_some_and(|r| r.centred)),
        FeatureKind::TaperBody { bodies, axis, range, .. } => (Op::Taper, bodies, axis, range.as_ref().is_some_and(|r| r.centred)),
        FeatureKind::BendBody { bodies, axis, ring, placed, .. } => (Op::Bend, bodies, axis, ring.is_some() || placed.is_some()),
        _ => return None,
    };
    let mut k = DeformBody::new(op);
    k.rate = match &f.kind {
        FeatureKind::TwistBody { rate: Some(rate), .. } => {
            Some(Rate { per: shown_expr(&rate.per, ValueKind::Length), per_set: true, zero_at: shown_expr(&rate.zero_at, ValueKind::Unitless) })
        }
        // A steady twist is one at a rate over all of the bodies, from its picked zero.
        FeatureKind::TwistBody { zero: Some(_), length, .. } => {
            Some(Rate { per: shown_expr(length, ValueKind::Length), per_set: true, ..Rate::default() })
        }
        _ => None,
    };
    k.picked = !set_round;
    let mut inputs = inputs(op, k.picked);
    let mut extra = Map::new();
    if let Some(input) = inputs.first_mut() {
        input.items = bodies.iter().map(|b| Sel::Body { name: b.0.clone() }).collect();
    }
    if op == Op::Bend && !set_round {
        inputs.push(SelInput::new(BEND_AXIS, DIRECTION_PICKS, false).follows_control());
    }
    refill_axis(app, f, axis, inputs.last_mut(), &mut extra, KEPT_AXIS);
    if op == Op::Bend && set_round {
        k.along = inputs.last_mut().and_then(|input| input.items.pop());
    }
    // A direction that is no pick.
    if set_round && let Some(d) = extra.remove(KEPT_AXIS).and_then(|v| v.get("dir").cloned()) {
        extra.insert(RING_DIR.into(), d);
    }
    if let FeatureKind::TwistBody { rate: Some(solidcraft_engine::doc::TwistRate { align: Some(align), .. }), .. } = &f.kind {
        k.align = true;
        for (axis, label, kept) in [(&align.side, SIDE, KEPT_SIDE), (&align.to, ALIGN, KEPT_ALIGN)] {
            inputs.push(SelInput::new(label, ALIGN_PICKS, false).follows_control());
            refill_axis(app, f, axis, inputs.last_mut(), &mut extra, kept);
        }
    }
    let run = match &f.kind {
        FeatureKind::TwistBody { zero, first_limit, second_limit, range, .. } if k.rate.is_some() => {
            let axis = axis_line(app, &inputs, &extra).filter(|_| range.is_none());
            if let Some(zero) = zero {
                let (label, _, kept) = ZERO;
                k.zero = true;
                refill_place(app, zero, (label, kept), PLACE_PICKS, &mut inputs, &mut extra);
            }
            // A steady twist's one limit stops the side of the zero it is on.
            let apart = axis.and_then(|axis| Some((axis, station(app, picked(&inputs, ZERO.0)?, axis)?)));
            refill_limits(app, [first_limit.as_ref(), second_limit.as_ref()], apart, &mut k, &mut inputs, &mut extra);
            if let Some(range) = range {
                [k.start, k.end] = [&range.start, &range.end].map(|e| shown_expr(e, ValueKind::Length));
            }
            None
        }
        FeatureKind::TwistBody { start, length, range, .. } => Some((start.as_ref(), length, range)),
        FeatureKind::TaperBody { start, length, range, .. } => Some((Some(start), length, range)),
        _ => None,
    };
    if let Some((start, length, range)) = run {
        [k.start, k.end] = match range {
            Some(range) => [shown_expr(&range.start, ValueKind::Length), shown_expr(&range.end, ValueKind::Length)],
            None => insets(app, &bodies.iter().map(|b| b.0.clone()).collect::<Vec<_>>(), axis_line(app, &inputs, &extra), start, length),
        };
    }
    if let FeatureKind::TwistBody { range: Some(range), .. } | FeatureKind::TaperBody { range: Some(range), .. } = &f.kind
        && let Some(p) = &range.placement
    {
        let (mm, angle) = (|e| shown_expr(e, ValueKind::Length), |e| shown_expr(e, ValueKind::Angle));
        k.place = [mm(&p.offset_1), mm(&p.offset_2), mm(&p.offset_3), angle(&p.tilt_1), angle(&p.tilt_2), UNPLACED[5].into()];
    }
    match &f.kind {
        FeatureKind::TwistBody { angle, tolerance, continuity, formula, .. } => {
            k.angle = shown_expr(angle, ValueKind::Angle);
            k.tolerance = shown_expr(tolerance, ValueKind::Length);
            k.ends = ends_of(continuity);
            k.formula = formula.clone().unwrap_or_default();
        }
        FeatureKind::TaperBody {
            scale, tolerance, direction, continuity, formula, fit, scale_across, fit_across, first_limit, second_limit, ..
        } => {
            k.scale = shown_expr(scale, ValueKind::Unitless);
            k.unlinked = direction.is_some() || scale_across.is_some() || fit_across.is_some();
            if k.unlinked {
                k.scale_2 = scale_across.as_ref().map_or_else(|| "1".into(), |e| shown_expr(e, ValueKind::Unitless));
            }
            k.tolerance = shown_expr(tolerance, ValueKind::Length);
            k.ends = ends_of(continuity);
            k.formula = formula.clone().unwrap_or_default();
            if let Some(direction) = direction {
                k.first_way = stored_way(app, f, direction);
            }
            refill_limits(app, [first_limit.as_ref(), second_limit.as_ref()], None, &mut k, &mut inputs, &mut extra);
            for ((on, stored), (label, _, kept)) in k.fits.iter_mut().zip([fit, fit_across]).zip(FITS) {
                if let Some(stored) = stored {
                    *on = true;
                    refill_place(app, stored, (label, kept), FIT_PICKS, &mut inputs, &mut extra);
                }
            }
        }
        FeatureKind::BendBody { neutral, tolerance, ring, placed, range, first_limit, second_limit, .. } => {
            k.tolerance = shown_expr(tolerance, ValueKind::Length);
            if let Some(range) = range {
                [k.start, k.end] = [&range.start, &range.end].map(|e| shown_expr(e, ValueKind::Length));
            }
            if let Some(p) = placed {
                let (mm, angle) = (|e| shown_expr(e, ValueKind::Length), |e| shown_expr(e, ValueKind::Angle));
                k.place = [mm(&p.offset_1), mm(&p.offset_2), mm(&p.offset_3), angle(&p.tilt_1), angle(&p.tilt_2), angle(&p.tilt_3)];
                k.facing = Some(p.faces_second);
                k.by_radius = matches!(p.amount, BendAmount::Radius { .. });
                match &p.amount {
                    BendAmount::Angle { angle: e } => k.bend = angle(e),
                    BendAmount::Radius { radius } => k.radius = mm(radius),
                    BendAmount::Axis { axis } => {
                        inputs.push(SelInput::new(BEND_AXIS, DIRECTION_PICKS, false).follows_control());
                        refill_axis(app, f, axis, inputs.last_mut(), &mut extra, KEPT_AXIS);
                    }
                }
            } else if let Some(ring) = ring {
                plane_of_ring(app, f, axis, ring, &mut k);
            }
            k.picked = ring.is_none() && placed.as_ref().is_none_or(|p| matches!(p.amount, BendAmount::Axis { .. }));
            if k.picked {
                inputs.push(SelInput::new(NEUTRAL, NEUTRAL_PICKS, false).follows_control());
                refill_neutral(app, f, neutral.as_ref(), inputs.last_mut(), &mut extra);
            }
            let mut limits = [first_limit.as_ref(), second_limit.as_ref()];
            let mut apart = None;
            if placed.is_none()
                && ring.is_none()
                && let Some(v) = bend_view(app, &k, &inputs, &extra)
            {
                if range.is_none() {
                    // By its axis and plane alone, a bend's one limit stops the side of the axis it is on.
                    apart = Some(((v.at.origin, v.at.along), 0.0));
                } else if stored_backwards(app, &inputs, &extra, v.at.along) {
                    limits.reverse();
                    std::mem::swap(&mut k.start, &mut k.end);
                }
            }
            refill_limits(app, limits, apart, &mut k, &mut inputs, &mut extra);
        }
        _ => {}
    }
    k.beside = [k.limits[0] && !whole(app, &k.start), k.limits[1] && !whole(app, &k.end)];
    Some((Kind::DeformBody(k), inputs, extra))
}

/// Whether a bend stored by its axis and neutral plane alone starts at the end the dialog, whose plane runs
/// `along`, calls the last: the way round its axis said which.
fn stored_backwards(app: &SolveApp, inputs: &[SelInput], extra: &Map<String, Value>, along: Vec3) -> bool {
    let frame = bend_axis_line(app, inputs, extra).and_then(|axis| round_axis(axis, picked_plane(app, inputs, extra, Some(axis.1))?));
    frame.is_some_and(|f| opposed(f.along, along))
}

/// The plane that bends as a stored ring does, by its radius.
fn plane_of_ring(app: &SolveApp, f: &Feature, axis: &AxisRef, ring: &solidcraft_engine::doc::BendRing, k: &mut DeformBody) {
    let s = &app.session;
    let (Ok(u), turn) = (
        solidcraft_engine::doc::bend_direction(&s.doc, &s.model.state(), f.component, axis),
        value(app, ring.turn.as_ref(), ValueKind::Angle).unwrap_or(0.0),
    ) else {
        return;
    };
    let (a, b) = place_across(u);
    let [first, other] = components(ring_ways(u, turn).0, [a, b]);
    let mut tilt = cad_geom::det::atan2(other, first);
    // Towards the second direction or the first as they are where it can be, else turned from the first.
    let second = (tilt.abs() - std::f64::consts::FRAC_PI_2).abs() < 1e-9;
    if second {
        tilt = if tilt > 0.0 { 0.0 } else { std::f64::consts::PI };
    }
    let (distance, offset) = (shown_expr(&ring.distance, ValueKind::Length), shown_expr(&ring.offset, ValueKind::Length));
    let by = value(app, &offset, ValueKind::Length).unwrap_or(0.0);
    k.facing = Some(second);
    k.by_radius = true;
    let reads = [&distance, &offset].iter().any(|t| !solidcraft_engine::doc::expr::references(t).is_empty());
    k.radius = match value(app, &distance, ValueKind::Length) {
        Some(d) if !reads => format!("{} mm", round(d - by)),
        _ => format!("({distance}) - ({offset})"),
    };
    let along = |part: f64| format!("{} mm", round(by * part));
    k.place = [along(first), along(other), shown_expr(&ring.position, ValueKind::Length), UNPLACED[3].into(), UNPLACED[4].into(), degrees(tilt)];
}

/// A stored neutral plane as a pick, or its numbers kept where it is none.
fn refill_neutral(app: &SolveApp, f: &Feature, neutral: Option<&BendNeutral>, input: Option<&mut SelInput>, extra: &mut Map<String, Value>) {
    use solidcraft_engine::doc::PlaneRef;
    let s = &app.session;
    let pick = match neutral {
        None => return,
        Some(BendNeutral::SketchLine { sketch, curve }) => Some(crate::selection::curve_pick(curve, *sketch, s.active_sketch)),
        Some(BendNeutral::Plane { plane: PlaneRef::Custom { plane } }) => {
            let kept = crate::dialogs::fixed_plane_value(&crate::dialogs::feature_frame(s, f.component), plane);
            extra.insert(KEPT_NEUTRAL.into(), kept);
            None
        }
        Some(BendNeutral::Plane { plane }) => crate::dialogs::plane_sel(s, plane),
    };
    if let Some(input) = input {
        input.items = pick.into_iter().collect();
    }
}

pub(crate) fn round(v: f64) -> f64 {
    // Adding zero turns -0 into 0, which would show as "-0 mm".
    (v * 1e6).round() / 1e6 + 0.0
}

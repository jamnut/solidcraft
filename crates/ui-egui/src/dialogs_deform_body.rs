//! Twist, Taper and Bend Body (`body.twist`, `body.taper` and `body.bend`): one dialog
//! for the three, with the bodies and the axis picked in the view and the values of each command
//! as it takes them.
//!
//! Twist and Taper run from `start` along the axis, measured from the axis's own origin, over
//! `length`. Left empty, they cover the picked bodies along the axis: an empty Start begins where
//! the bodies begin, an empty Length runs to where they end. The numbers found go to the command,
//! so the feature keeps them. Taper may also take a direction across the axis (a wedge).
//!
//! Twist turns at a rate ([`Rate`]): by its angle for each length along the axis. Where it turns by
//! nothing is a place along its range, in percent, or in Explicit a picked one; Explicit may also
//! pick the places its insets are measured from. A twist saved with the end's whole angle instead
//! keeps that and has none of these.
//!
//! Bend has two modes ([`BendMode`]). Interactive: a neutral plane through the bodies' middle, along
//! the picked direction, else their longest side, and facing the way they are thinnest; moved and
//! turned from there by the gizmo Twist's and Taper's axis has. The bend is the angle from one end
//! of the bodies to the other, 0 for flat, or (under Advanced) the plane's radius. The command keeps
//! these values (`plane`), so the bend follows the bodies. Explicit: the axis and the neutral plane
//! are picked. Each mode keeps its own values while the dialog is open ([`switch_mode`]).
use crate::dialogs::tool_body::ToolBody;
use crate::{
    SolveApp,
    dialogs::{Kind, shown_expr},
    selection::{AXES, AXIS_PICKS, BODIES, CONSTRUCTION_POINTS, CURVES, EDGES, PLANAR_FACES, PLANES, POINTS, SNAP_POINTS, SelInput, VERTICES},
    tool_form::Field,
};
use cad_geom::det::DetMath;
use cad_values::Vec3;
use serde_json::{Map, Value, json};
use solidcraft_engine::geom::prelude::*;
use solidcraft_engine::kernel::Continuity;
use solidcraft_engine::{
    Sel,
    doc::{AxisRef, BendAmount, BendNeutral, BendPlaneAt, Feature, FeatureKind, expr::Kind as ValueKind, ring_across},
};

/// The dialog's `extra` keys for a stored reference the view cannot show as a pick (a line, or an
/// edge or face that is gone): sent to the command as stored until another is picked.
const KEPT_AXIS: &str = "deform_axis";
const KEPT_DIRECTION: &str = "deform_direction";

/// Explicit, a twist at a rate: the pick where it turns by nothing, and those its insets are measured
/// from instead of the bodies' ends. Each with the command's name for it, and the key its stored
/// reference is kept under in `extra` where the view cannot show it.
pub(crate) const PLACES: [(&str, &str, &str); 3] = [
    ("Zero (optional)", "zero", "deform_zero"),
    ("Start limit (optional)", "first_limit", "deform_first_limit"),
    ("End limit (optional)", "second_limit", "deform_second_limit"),
];

/// What those take: a plane or face square to the axis, a line in such a plane, or a point.
pub(crate) const PLACE_PICKS: crate::selection::Accept =
    PLANES | PLANAR_FACES | AXES | EDGES | CURVES | VERTICES | POINTS | CONSTRUCTION_POINTS | SNAP_POINTS;

/// Explicit, a twist at a rate: the line it turns the bodies into line with instead of by an angle, and
/// the side of them that is lined up.
pub(crate) const ALIGN: &str = "Align to (optional)";
pub(crate) const SIDE: &str = "Side to align (optional)";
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

/// How the axis (and Bend's neutral plane) is given.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum BendMode {
    /// Set on the bodies: Bend's plane, Twist's and Taper's axis through their middle.
    #[default]
    Interactive,
    /// By picking it.
    Explicit,
}

#[derive(Clone, Debug)]
pub struct DeformBody {
    pub op: Op,
    /// How the axis is given.
    pub mode: BendMode,
    /// Twist and Taper: how far inside the bodies' first end along the axis the range starts.
    pub start: String,
    /// How far inside their last end it ends.
    pub end: String,
    /// Twist: the end's turn.
    pub angle: String,
    /// Taper: the end slice's size as a ratio of the start's.
    pub scale: String,
    pub tolerance: String,
    /// How smoothly the range starts and ends: 0 g0 (even), 1 g1, 2 g2.
    pub ends: [usize; 2],
    /// A profile in `u` instead of `ends`; empty for none.
    pub formula: String,
    /// Interactive: the three offsets of the axis (Bend: the plane) from the bodies' middle and its
    /// three tilts, by the directions of `place_across`. An axis has no third tilt.
    pub place: [String; 6],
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
    /// Interactive: the direction's pick and the direction itself when last drawn ([`follow_direction`]).
    direction: Option<(Option<Sel>, Vec3)>,
    /// The other mode's values, once it has been shown ([`switch_mode`]).
    other: Option<Box<DeformBody>>,
    /// While this is `other`: its Taper direction, the pick and what is kept without one.
    wedge: (Vec<Sel>, Option<Value>),
    /// Twist: `angle` is a rate. `None` in Edit Feature of one saved with the end's whole angle.
    pub rate: Option<Rate>,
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
            mode: BendMode::Interactive,
            start: "0 mm".into(),
            end: "0 mm".into(),
            angle: "90 deg".into(),
            scale: "0.5".into(),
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
            other: None,
            wedge: (Vec::new(), None),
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

/// Taper's one way across the axis to scale, always the pick after the axis or direction.
pub(crate) const WEDGE: &str = "Scale only along (optional)";

/// The picks of `op` in `mode`: the bodies, then the direction or the axis, then the operation's own
/// (`rated`: a twist at a rate).
fn inputs(op: Op, mode: BendMode, rated: bool) -> Vec<SelInput> {
    let explicit = mode == BendMode::Explicit;
    let mut v = vec![SelInput::new("Bodies", BODIES, true), SelInput::new(if explicit { BEND_AXIS } else { DIRECTION }, DIRECTION_PICKS, false)];
    match op {
        Op::Twist if explicit && rated => {
            v.extend(PLACES.map(|(label, ..)| SelInput::new(label, PLACE_PICKS, false)));
            v.extend([ALIGN, SIDE].map(|label| SelInput::new(label, ALIGN_PICKS, false)));
        }
        Op::Twist => {}
        Op::Taper => v.push(SelInput::new(WEDGE, AXES | EDGES | CURVES, false)),
        Op::Bend if explicit => v.push(SelInput::new(NEUTRAL, NEUTRAL_PICKS, false)),
        Op::Bend => {}
    }
    v
}

/// The dialog's `extra` key for a centre line direction that is no pick (carried over from a
/// picked axis), used while none is picked.
const RING_DIR: &str = "ring_dir";
/// The neutral plane an Explicit bend keeps as numbers while none is picked.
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

fn corners((lo, hi): (Vec3, Vec3)) -> [Vec3; 8] {
    std::array::from_fn(|i| {
        Vec3::new(if i & 1 == 0 { lo.x } else { hi.x }, if i & 2 == 0 { lo.y } else { hi.y }, if i & 4 == 0 { lo.z } else { hi.z })
    })
}

fn unit(v: Vec3) -> Option<Vec3> {
    let l = v.length();
    (l > 1e-12 && l.is_finite()).then(|| v * (1.0 / l))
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

/// Explicit: the axis line (a point and a unit direction), from the pick or the line kept.
pub(crate) fn axis_line(app: &SolveApp, inputs: &[SelInput], extra: &Map<String, Value>) -> Option<(Vec3, Vec3)> {
    let (o, d) = match crate::selection::items(inputs, 1).first() {
        Some(sel) => crate::dialogs::axis_of(app, sel)?,
        None => kept_line(extra, KEPT_AXIS)?,
    };
    Some((o, unit(d)?))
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
    /// Taper: the one way it scales, if one is picked.
    pub across: Option<Vec3>,
    /// Interactive: what the axis's placement is measured from.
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
    /// At a rate: the length its angle is turned over, where along the axis it turns by nothing, and
    /// whether that is a picked place.
    pub rate: Option<(f64, f64, bool)>,
}

/// Where the gizmo moves and tilts an axis from: the bodies' middle, the two directions square to
/// the axis's own ([`solidcraft_engine::doc::place_across`]) and its own, how far the bodies' box reaches along
/// each, and the values now (mm and radians).
#[derive(Clone, Copy)]
pub(crate) struct Placed {
    pub middle: Vec3,
    pub across: [Vec3; 3],
    pub half: [f64; 3],
    pub offset: [f64; 3],
    pub tilt: [f64; 3],
}

impl Placed {
    /// The point the axis or plane goes through and turns about.
    pub fn origin(&self) -> Vec3 {
        self.across.iter().zip(self.offset).fold(self.middle, |at, (way, by)| at + *way * by)
    }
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
    let (a, b) = solidcraft_engine::doc::place_across(u);
    let name =
        |v: Vec3, other: &'static str| [("X", v.x), ("Y", v.y), ("Z", v.z)].into_iter().find(|(_, c)| *c > 1.0 - 1e-9).map_or(other, |(n, _)| n);
    [name(a, "1"), name(b, "2"), name(u, "3")]
}

/// The placement now of an axis or plane along `u` on the box `b`.
fn placed(app: &SolveApp, k: &DeformBody, b: (Vec3, Vec3), u: Vec3) -> Option<Placed> {
    let (offset, tilt) = placement(app, k)?;
    let middle = (b.0 + b.1) * 0.5;
    let (p1, p2) = solidcraft_engine::doc::place_across(u);
    let half = [p1, p2, u].map(|p| solidcraft_engine::doc::box_along(b, middle, p).1);
    Some(Placed { middle, across: [p1, p2, u], half, offset, tilt })
}

/// Starts the placement afresh along a new direction: picked, or found from other bodies. The
/// tilts go, which were about the old one, and the offsets keep the point where it was.
fn follow_direction(app: &SolveApp, k: &mut DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) {
    use solidcraft_engine::doc::place_across;
    let Some(u) = bend_box(app, &picked_bodies(inputs)).and_then(|b| ring_dir(app, inputs, extra, b)) else { return };
    let now = (crate::selection::items(inputs, 1).first().cloned(), u);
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
        if let Some((_, same)) = from.iter().zip(&texts).find(|(f, _)| f.dot(way) > 1.0 - 1e-9) {
            text.clone_from(same);
        } else if let Some(offset) = was {
            *text = format!("{} mm", round(from.iter().zip(offset).map(|(f, o)| f.dot(way) * o).sum()));
        }
    }
    for (text, none) in k.place.iter_mut().zip(UNPLACED).skip(3) {
        *text = none.into();
    }
    k.facing = None;
}

/// What the Direction box says while nothing is picked in it: the direction that is used then.
pub(crate) fn direction_prompt(s: &solidcraft_engine::Session, d: &crate::dialogs::Dialog, input: &SelInput) -> Option<String> {
    if input.label != DIRECTION || !matches!(d.kind, Kind::DeformBody(_)) {
        return None;
    }
    let bodies = picked_bodies(&d.inputs);
    let names: Vec<&str> = bodies.iter().map(String::as_str).collect();
    Some(match solidcraft_engine::doc::bend_ring_box(&s.doc, &s.model.state(), s.active_component, &names) {
        Ok((min, max)) => tr!("ui.deform_body.direction_default_axis", axis = solidcraft_engine::doc::longest_side(max - min)),
        Err(_) => tr!("ui.deform_body.direction_default").to_string(),
    })
}

pub(crate) fn range(app: &SolveApp, k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> Option<Range> {
    let b = bend_box(app, &picked_bodies(inputs))?;
    let (origin, dir, placed) = match k.mode {
        BendMode::Interactive => {
            let (middle, u) = ((b.0 + b.1) * 0.5, ring_dir(app, inputs, extra, b)?);
            let at = placed(app, k, b, u)?;
            let (by, dir) = solidcraft_engine::doc::placed_axis(u, at.offset, [at.tilt[0], at.tilt[1]]);
            (middle + by, dir, Some(at))
        }
        BendMode::Explicit => {
            let (o, d) = axis_line(app, inputs, extra)?;
            (o, d, None)
        }
    };
    let (lo, hi) = solidcraft_engine::doc::box_along(b, origin, dir);
    let reach = corners(b).into_iter().fold(0.0_f64, |far, c| far.max((c - origin - dir * (c - origin).dot(dir)).length()));
    let inset = |text: &str| if text.trim().is_empty() { Some(0.0) } else { value(app, text, ValueKind::Length) };
    let places = if k.rate.is_some() && k.mode == BendMode::Explicit { stations(app, inputs, extra, (origin, dir))? } else { [None; 3] };
    let ends = solidcraft_engine::doc::twist_ends((lo, hi), [places[1], places[2]]);
    let start = ends.0 + inset(&k.start)?;
    let length = ends.1 - inset(&k.end)? - start;
    let aligned = if k.rate.is_some() && k.mode == BendMode::Explicit { aligned(app, inputs, extra, (origin, dir), b) } else { Some(None) };
    let twist = match aligned {
        Some(aligned) if k.op == Op::Twist => twist_at(app, k, places[0], aligned, hi - lo, (start, length)),
        _ => None,
    };
    let across = match crate::selection::items(inputs, 2).first() {
        _ if k.op != Op::Taper => None,
        Some(sel) => Some(unit(crate::dialogs::axis_of(app, sel)?.1)?),
        None => extra.get(KEPT_DIRECTION).and_then(|v| unit(vec3(v.get("dir"))?)),
    };
    // A tilted axis takes the way a wedge scales with it, as the feature does.
    let across = match across {
        Some(w) if placed.is_some_and(|p| p.tilt != [0.0; 3]) => Some(unit(w - dir * w.dot(dir))?),
        w => w,
    };
    Some(Range { origin, dir, start, length, reach: reach.max(1e-3 * (hi - lo).abs()).max(1e-3), bodies: (lo, hi), ends, twist, across, placed })
}

/// What an aligned twist lines up and by how much, for bodies in the box `b`; `Some(None)` where nothing
/// is picked to align to, `None` where what is cannot be used.
fn aligned(
    app: &SolveApp,
    inputs: &[SelInput],
    extra: &Map<String, Value>,
    (origin, dir): (Vec3, Vec3),
    b: (Vec3, Vec3),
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
        None => widest_across(arr(dir), arr(b.1 - b.0))?,
    };
    twist_align(arr(origin), arr(dir), side, (arr(at), arr(along))).ok().map(Some)
}

/// The pick in the box `label`.
fn picked<'a>(inputs: &'a [SelInput], label: &str) -> Option<&'a Sel> {
    inputs.iter().find(|i| i.label == label)?.items.first()
}

/// How far along the axis each of [`PLACES`] lies, `None` where none is picked. `None` altogether where
/// one cannot be found.
fn stations(app: &SolveApp, inputs: &[SelInput], extra: &Map<String, Value>, axis: (Vec3, Vec3)) -> Option<[Option<f64>; 3]> {
    let mut out = [None; 3];
    for (at, (label, _, kept)) in out.iter_mut().zip(PLACES) {
        *at = match picked(inputs, label) {
            Some(sel) => Some(station(app, sel, axis)?),
            // Stored as something the view has no pick for: only the feature knows where it is.
            None if extra.contains_key(kept) => return None,
            None => None,
        };
    }
    Some(out)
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
    match extra.get(&shown_key(kept)) {
        Some(was) if was.get("pick") == Some(&json!(sel)) => Ok(was.get("stored").cloned()),
        _ => crate::dialogs::construct_ref(app, sel).map(Some),
    }
}

/// The `extra` key of a stored place that is shown as a pick: both, so that it is sent back as it is.
fn shown_key(kept: &str) -> String {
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
    let law = profile(app, k)?;
    let there = solidcraft_engine::doc::twist_from_zero(|u| law(u).map(|v| v[0]), zero)?;
    let zero_at = start + zero * length;
    let (turn, ring, aligned) = match aligned {
        Some(by) => {
            let (end, turn) = solidcraft_engine::doc::twist_whole(|u| law(u).map(|v| v[0]), there, (by.at - start) / length, by.turn)?;
            let ways = [by.side, by.quarter].map(|[x, y, z]| Vec3::new(x, y, z));
            (turn, (start + end * length, by.turn), Some((ways, turn * per / length)))
        }
        None => (angle * length / per, (zero_at, angle), None),
    };
    let at_ends = (turn * (law(0.0)?[0] - there), turn * (law(1.0)?[0] - there));
    Some(Twist { whole: turn, there, at_ends, ring, aligned, rate: Some((per, zero_at, at.is_some())) })
}

/// The share of a twist or taper at each place along its range, from 0 to 1, and how fast it changes.
pub(crate) type Law = Box<dyn Fn(f64) -> Option<[f64; 2]>>;

/// The profile of a twist or taper as its command makes it: the formula's, else the eased ends'.
pub(crate) fn profile(app: &SolveApp, k: &DeformBody) -> Option<Law> {
    use solidcraft_engine::doc::expr::twist_law::{taper_profile, twist_profile};
    let (vals, _) = app.session.doc.param_values();
    let ends = k.ends.map(|i| CONTINUITY.get(i).copied().unwrap_or(Continuity::G0));
    let formula = Some(k.formula.as_str());
    let law = if k.op == Op::Twist { twist_profile(&vals, &ends, formula) } else { taper_profile(&vals, &ends, formula) }.ok()?;
    Some(Box::new(move |u| law.at(u).map(|v| [v[0], v[1]])))
}

/// Twist's end angle (radians) or Taper's end scale.
pub(crate) fn amount(app: &SolveApp, k: &DeformBody) -> Option<f64> {
    match k.op {
        Op::Twist => value(app, &k.angle, ValueKind::Angle),
        _ => value(app, &k.scale, ValueKind::Unitless).filter(|v| *v > 0.0),
    }
}

/// A Bend as the view shows it.
pub(crate) struct BendView {
    pub at: BendPlaneAt,
    /// Where the bodies' box starts and ends along the bend axis, from the plane's point.
    pub across: (f64, f64),
    /// Whether the dot for the bend's end stands against the bend axis's direction, not along it, and
    /// the start's the other way ([`BendView::dots_for`]).
    pub swapped: bool,
    /// Interactive: what the plane's placement is measured from.
    pub placed: Option<Placed>,
}

impl BendView {
    /// The dots of the start and the end on the sides away from the angle's: in the view as it stands
    /// the bent line, on past its end to that dot, and the bend axis may run much the same way.
    fn dots_for(mut self, app: &SolveApp) -> Self {
        let (sin, cos) = (self.at.curvature * self.turning(self.far_end()).0).det_sin_cos();
        let (line, look) = (self.at.along * cos + self.at.normal * sin, app.cam.basis().2);
        // The two are square to each other, so on the screen they run the same way where this is below 0.
        self.swapped = self.at.axis.dot(look) * line.dot(look) < 0.0;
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

    /// Where the plane's own point lies along it, the one that stays put: off the bend's foot
    /// ([`BendPlaneAt::origin`]) where it is on a straight part.
    pub fn still(&self) -> f64 {
        self.placed.as_ref().map_or(0.0, |p| (p.origin() - self.at.origin).dot(self.at.along))
    }

    /// The same bend between other ends, `run` measured as the one now is; the angle stays, or by
    /// radius (`by_radius`) that.
    pub fn with_run(&self, run: (f64, f64), by_radius: bool) -> Self {
        let mut at = self.at;
        let foot = self.still().max(run.0).min(run.1);
        let from_foot = |(a, b): (f64, f64)| (a - foot, b - foot);
        if !by_radius {
            at.curvature = self.at.angle() / (run.1 - run.0).max(1e-6);
        }
        (at.origin, at.ends, at.run) = (at.origin + at.along * foot, from_foot(at.ends), from_foot(run));
        Self { at, across: self.across, swapped: self.swapped, placed: self.placed }
    }

    /// The length that bends.
    pub fn bent_length(&self) -> f64 {
        (self.at.run.1 - self.at.run.0).max(1e-6)
    }
}

/// The Interactive bend's plane, if its values make one: flat too.
pub(crate) fn bend_view(app: &SolveApp, k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> Option<BendView> {
    let b = bend_box(app, &picked_bodies(inputs))?;
    if k.mode == BendMode::Explicit {
        let f = explicit_frame(app, inputs, extra)?;
        // At the bodies' middle along the axis, wherever the picked line has its origin.
        let (lo, hi) = solidcraft_engine::doc::box_along(b, f.origin, f.axis);
        let origin = f.origin + f.axis * (0.5 * (lo + hi));
        let ends = solidcraft_engine::doc::box_along(b, origin, f.along);
        // The axis has to lie over the part that bends: up to it, where the insets leave it out.
        let run = solidcraft_engine::doc::bend_run(ends, bend_insets(app, k)?).ok()?;
        let run = (run.0.min(0.0), run.1.max(0.0));
        let at = BendPlaneAt { origin, along: f.along, normal: f.towards, axis: f.axis, ends, run, curvature: 1.0 / f.radius };
        return Some(BendView { at, across: (0.5 * (lo - hi), 0.5 * (hi - lo)), swapped: false, placed: None }.dots_for(app));
    }
    let u = ring_dir(app, inputs, extra, b)?;
    let placed = placed(app, k, b, u)?;
    let at = solidcraft_engine::doc::bend_plane(b, u, faces_second(k, b, u), placed.offset, placed.tilt, bend_amount(app, k)?, bend_insets(app, k)?)
        .ok()?;
    Some(BendView { at, across: solidcraft_engine::doc::box_along(b, at.origin, at.axis), swapped: false, placed: Some(placed) }.dots_for(app))
}

/// How far the Interactive bend goes: an angle (radians) or a radius (mm).
fn bend_amount(app: &SolveApp, k: &DeformBody) -> Option<(ValueKind, f64)> {
    if k.by_radius {
        value(app, &k.radius, ValueKind::Length).filter(|r| r.abs() > 1e-6).map(|r| (ValueKind::Length, r))
    } else if k.bend.trim().is_empty() {
        Some((ValueKind::Angle, 0.0))
    } else {
        value(app, &k.bend, ValueKind::Angle).map(|a| (ValueKind::Angle, a))
    }
}

/// How far inside the bodies' ends the bend starts and ends (mm).
fn bend_insets(app: &SolveApp, k: &DeformBody) -> Option<[f64; 2]> {
    let inset = |text: &str| if text.trim().is_empty() { Some(0.0) } else { value(app, text, ValueKind::Length) };
    Some([inset(&k.start)?, inset(&k.end)?])
}

fn faces_second(k: &DeformBody, b: (Vec3, Vec3), u: Vec3) -> bool {
    k.facing.unwrap_or_else(|| solidcraft_engine::doc::thinnest_is_second(b.1 - b.0, u))
}

/// The bend itself, as the kernel's map takes it: a point of the neutral plane that stays put, the
/// directions along the part, towards the axis and along the axis (right-handed in that order),
/// and the neutral radius.
#[derive(Clone, Copy, Debug)]
pub(crate) struct BendFrame {
    pub origin: Vec3,
    pub along: Vec3,
    pub towards: Vec3,
    pub axis: Vec3,
    pub radius: f64,
    /// Where along the part the bend starts and ends, from `origin`; it runs on straight past them.
    pub run: (f64, f64),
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

/// The bend the dialog's values or picks make, if they make one.
pub(crate) fn bend_frame(app: &SolveApp, k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> Option<BendFrame> {
    let at = bend_view(app, k, inputs, extra)?.at;
    let (towards, radius) = at.axis_at()?;
    // As far as the bodies go the whole bend has no ends.
    let near = 1e-9 * (1.0 + at.ends.1 - at.ends.0);
    let first = if at.run.0 > at.ends.0 + near { at.run.0 } else { f64::NEG_INFINITY };
    let last = if at.run.1 < at.ends.1 - near { at.run.1 } else { f64::INFINITY };
    Some(BendFrame { origin: at.origin, along: at.along, towards, axis: at.along.cross(towards), radius, run: (first, last) })
}

/// An Explicit bend's axis and neutral plane, picked or kept, as the kernel reads them; `None`
/// while one is missing, or where they are not parallel or meet.
fn explicit_frame(app: &SolveApp, inputs: &[SelInput], extra: &Map<String, Value>) -> Option<BendFrame> {
    let (o, d) = axis_line(app, inputs, extra)?;
    let (c, n) = match crate::selection::items(inputs, 2).first() {
        Some(Sel::Plane { name, feature }) => {
            let p = crate::dialogs::plane_of_pick(&app.session, name, *feature)?;
            (p.origin, p.normal())
        }
        Some(Sel::Face { body, index, .. }) => crate::dialogs::planar_face(&app.session, body, *index)?,
        // A sketch's line: the plane through it along the axis.
        Some(sel) => {
            let (o, l) = crate::dialogs::axis_of(app, sel)?;
            (o, d.cross(unit(l)?))
        }
        None => {
            let v = extra.get(KEPT_NEUTRAL)?;
            let n = vec3(v.get("normal")).or_else(|| Some(vec3(v.get("x_dir"))?.cross(vec3(v.get("y_dir"))?)))?;
            (vec3(v.get("origin"))?, n)
        }
    };
    let n = unit(n)?;
    let far = (o - c).dot(n);
    if d.dot(n).abs() > 1e-6 || far.abs() < 1e-6 {
        return None;
    }
    let towards = if far < 0.0 { n * -1.0 } else { n };
    let run = (f64::NEG_INFINITY, f64::INFINITY);
    Some(BendFrame { origin: o - towards * far.abs(), along: towards.cross(d), towards, axis: d, radius: far.abs(), run })
}

/// The Interactive direction: the picked one, else the one carried over, else
/// the bodies' box's longest side.
fn ring_dir(app: &SolveApp, inputs: &[SelInput], extra: &Map<String, Value>, b: (Vec3, Vec3)) -> Option<Vec3> {
    if let Some(sel) = crate::selection::items(inputs, 1).first() {
        return unit(crate::dialogs::axis_of(app, sel)?.1);
    }
    if let Some(d) = extra.get(RING_DIR) {
        return unit(vec3(Some(d))?);
    }
    Some(match solidcraft_engine::doc::longest_side(b.1 - b.0) {
        "Z" => Vec3::Z,
        "Y" => Vec3::Y,
        _ => Vec3::X,
    })
}

/// Switches the dialog between its modes. Each has its own values and picks while the dialog is
/// open: a mode shown for the first time starts from the defaults with no axis picked, and one
/// shown before comes back as it was left. The bodies and the tolerance are for both. Only the
/// mode shown is sent to the command ([`commands`]).
pub(crate) fn switch_mode(d: &mut crate::dialogs::Dialog, to: BendMode) {
    let wedge = d.inputs.iter().position(|i| i.label == WEDGE);
    let Kind::DeformBody(k) = &mut d.kind else { return };
    if k.mode == to {
        return;
    }
    let (op, rated) = (k.op, k.rate.is_some());
    let mut next = k.other.take().map_or_else(|| DeformBody::new(k.op), |other| *other);
    next.mode = to;
    if k.rate.is_none() {
        next.rate = None;
    }
    next.tolerance.clone_from(&k.tolerance);
    // Taper's one direction stands in both modes' rows, so its pick is put by here.
    let mut picks = std::mem::take(&mut next.wedge);
    if let Some(input) = wedge.and_then(|at| d.inputs.get_mut(at)) {
        std::mem::swap(&mut input.items, &mut picks.0);
    }
    let kept = d.extra.remove(KEPT_DIRECTION);
    if let Some(v) = picks.1.take() {
        d.extra.insert(KEPT_DIRECTION.into(), v);
    }
    picks.1 = kept;
    let mut left = std::mem::replace(k, next);
    left.wedge = picks;
    left.placing = false;
    k.other = Some(Box::new(left));
    d.deform_picks(to == BendMode::Explicit, op, rated);
}

/// Whether the dialog makes its feature without a pick in the box `label`.
pub(crate) fn optional_pick(kind: &Kind, label: &str) -> bool {
    matches!(kind, Kind::DeformBody(_)) && ([ALIGN, SIDE].contains(&label) || PLACES.iter().any(|(place, ..)| *place == label))
}

/// The open Twist, Taper or Bend dialog's mode; `None` for any other dialog.
pub(crate) fn deform_mode(d: &crate::dialogs::Dialog) -> Option<BendMode> {
    match &d.kind {
        Kind::DeformBody(k) => Some(k.mode),
        _ => None,
    }
}

pub fn start(_: &SolveApp, id: &str) -> Option<(Kind, Vec<SelInput>)> {
    let op = Op::of(id)?;
    Some((Kind::DeformBody(DeformBody::new(op)), inputs(op, BendMode::Interactive, true)))
}

/// The `extra` key of what the pick box `label` uses while nothing is picked in it: a line, direction
/// or plane the feature stores as numbers, or whose geometry is gone. The box shows it as Custom Axis
/// or a fixed plane, and its clear button or a pick drops it.
pub(crate) fn kept_key(label: &str) -> Option<&'static str> {
    match label {
        BEND_AXIS => Some(KEPT_AXIS),
        NEUTRAL => Some(KEPT_NEUTRAL),
        DIRECTION => Some(RING_DIR),
        WEDGE => Some(KEPT_DIRECTION),
        ALIGN => Some(KEPT_ALIGN),
        SIDE => Some(KEPT_SIDE),
        _ => PLACES.iter().find(|(place, ..)| *place == label).map(|(.., kept)| *kept),
    }
}

pub fn rows(app: &SolveApp, host: &mut impl ToolBody, k: &mut DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> bool {
    if k.mode == BendMode::Interactive {
        follow_direction(app, k, inputs, extra);
    }
    if k.op == Op::Bend {
        return bend_rows(app, host, k, inputs, extra);
    }
    let mut enter = host.show([
        Field::expr("deform_start", tr!(app, "ui.deform_body.start"), &mut k.start, ""),
        Field::expr("deform_end", tr!(app, "ui.deform_body.end"), &mut k.end, ""),
    ]);
    enter |= place_rows(app, host, k, inputs, extra);
    enter |= match k.op {
        Op::Twist if k.rate.is_some() => rate_rows(app, host, k, inputs, extra),
        Op::Twist => host.show([Field::expr("deform_angle", tr!(app, "ui.deform_body.angle"), &mut k.angle, "")]),
        _ => host.show([Field::expr("deform_scale", tr!(app, "ui.deform_body.scale"), &mut k.scale, "")]),
    };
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

/// The rate of a twist, how far that turns the bodies, and where it turns by nothing.
fn rate_rows(app: &SolveApp, host: &mut impl ToolBody, k: &mut DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> bool {
    let now = range(app, k, inputs, extra);
    let twist = now.as_ref().and_then(|g| g.twist);
    let turns = twist.map(|t| degrees(t.at_ends.1 - t.at_ends.0));
    let Some(rate) = &mut k.rate else { return false };
    if let Some(g) = now.filter(|_| !rate.per_set) {
        rate.per = per_text(app, rate, g.bodies.1 - g.bodies.0);
    }
    let was = rate.per.clone();
    let mut enter = false;
    if picked(inputs, ALIGN).is_none() && !(k.mode == BendMode::Explicit && extra.contains_key(KEPT_ALIGN)) {
        enter |= host.show([Field::expr("deform_angle", tr!(app, "ui.deform_body.rate"), &mut k.angle, "")]);
    } else if let Some((_, angle)) = twist.and_then(|t| t.aligned) {
        // The line picked sets it.
        enter |= host.show([Field::hint("deform_align_note", &tr!(app, "ui.deform_body.align_note", angle = &degrees(angle)))]);
    }
    enter |= host.show([Field::expr("deform_per_length", tr!(app, "ui.deform_body.per_length"), &mut rate.per, "")]);
    rate.per_set |= rate.per != was;
    if let Some(turns) = turns {
        enter |= host.show([Field::hint("deform_turns_note", &tr!(app, "ui.deform_body.turns_note", angle = &turns))]);
    }
    // A picked place says it.
    let [(zero, _, kept), ..] = PLACES;
    if k.mode == BendMode::Interactive || (picked(inputs, zero).is_none() && !extra.contains_key(kept)) {
        enter |= host.show([Field::expr("deform_zero", tr!(app, "ui.deform_body.zero_at"), &mut rate.zero_at, "")]);
    }
    enter
}

/// Bend's rows: how far it bends, the plane's placement, and the rest under Advanced.
fn bend_rows(app: &SolveApp, host: &mut impl ToolBody, k: &mut DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> bool {
    let mut enter = false;
    let explicit = k.mode == BendMode::Explicit;
    if !explicit {
        let mut by = usize::from(k.by_radius);
        let names = [tr!(app, "ui.deform_body.by_angle"), tr!(app, "ui.deform_body.by_radius")];
        enter |= host.show([Field::choice("deform_bend_by", tr!(app, "ui.deform_body.bend_by"), &mut by, &names)]);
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
    }
    // The other measure of the same bend.
    let at = bend_view(app, k, inputs, extra).map(|v| v.at);
    let radius = at.and_then(|at| at.axis_at()).map(|(_, r)| r);
    if let Some(at) = at.filter(|_| !explicit && k.by_radius) {
        enter |= host.show([Field::hint("deform_bend_note", &tr!(app, "ui.deform_body.bend_note", angle = &degrees(at.angle())))]);
    } else if let Some(r) = radius {
        let radius = crate::canvas::format_len_drag(&app.session.doc, r, 0.01, 2);
        enter |= host.show([Field::hint("deform_radius_note", &tr!(app, "ui.deform_body.radius_note", radius = &radius))]);
    }
    enter |= host.show([
        Field::expr("deform_start", tr!(app, "ui.deform_body.start"), &mut k.start, ""),
        Field::expr("deform_end", tr!(app, "ui.deform_body.end"), &mut k.end, ""),
    ]);
    enter |= place_rows(app, host, k, inputs, extra);
    if explicit {
        return enter | host.show([Field::expr("deform_tolerance", tr!(app, "ui.deform_body.tolerance"), &mut k.tolerance, "")]);
    }
    if host.expanded("deform_advanced", tr!(app, "ui.deform_body.advanced"), false) {
        enter |= host.show([Field::expr("deform_tolerance", tr!(app, "ui.deform_body.tolerance"), &mut k.tolerance, "")]);
    }
    enter
}

/// An angle (radians) as a field shows it, to a thousandth of a degree.
pub(crate) fn degrees(rad: f64) -> String {
    let text = format!("{:.3}", rad.to_degrees());
    let text = text.trim_end_matches('0').trim_end_matches('.');
    format!("{} deg", if text == "-0" { "0" } else { text })
}

/// Interactive: the foldout with where the axis or Bend's plane lies.
fn place_rows(app: &SolveApp, host: &mut impl ToolBody, k: &mut DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> bool {
    if k.mode != BendMode::Interactive {
        return false;
    }
    let bend = k.op == Op::Bend;
    let mut enter = false;
    let top = host.next_top();
    // Its values stay out of the way until asked for, but a closed foldout says they are set.
    let label = match (bend, is_placed(app, k)) {
        (false, false) => tr!(app, "ui.deform_body.axis_group"),
        (false, true) => tr!(app, "ui.deform_body.axis_moved"),
        (true, false) => tr!(app, "ui.deform_body.plane_group"),
        (true, true) => tr!(app, "ui.deform_body.plane_moved"),
    };
    let open = host.expanded("deform_axis", label, false);
    // Opened or closed by hand, it takes the gizmo with it; nothing else opens or closes it.
    if k.axis_open.is_some_and(|was| was != open) {
        k.placing = open;
    }
    k.axis_open = Some(open);
    if open {
        let u = bend_box(app, &picked_bodies(inputs)).and_then(|b| ring_dir(app, inputs, extra, b));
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

/// The axis as the command takes it: the pick, else the reference Edit Feature kept.
fn axis_arg(app: &SolveApp, picks: &[Sel], extra: &Map<String, Value>, kept: &str) -> Result<Option<Value>, String> {
    match picks.first() {
        Some(sel) => crate::dialogs::axis_param(app, sel).map(Some),
        None => Ok(extra.get(kept).cloned()),
    }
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

/// The Interactive direction as the command takes it: the pick, the one carried over, else the
/// longest side now.
fn direction_arg(app: &SolveApp, bodies: &[String], picks: &[Sel], extra: &Map<String, Value>) -> Result<Value, String> {
    Ok(match (picks.first(), extra.get(RING_DIR)) {
        (Some(sel), _) => followed_axis(app, sel)?,
        (None, Some(d)) => json!({"origin": [0, 0, 0], "dir": d}),
        (None, None) => {
            let b = bend_box(app, bodies).ok_or_else(|| tr!(app, "ui.deform_body.pick_bodies").to_string())?;
            json!(solidcraft_engine::doc::longest_side(b.1 - b.0))
        }
    })
}

pub fn commands(app: &SolveApp, k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> Result<Vec<(String, Value)>, String> {
    let picks = |i: usize| crate::selection::items(inputs, i);
    let bodies = picked_bodies(inputs);
    if bodies.is_empty() {
        return Err(tr!(app, "ui.deform_body.pick_bodies").into());
    }
    if k.op == Op::Bend {
        if k.mode == BendMode::Explicit {
            let axis = match picks(1).first() {
                Some(sel) => followed_axis(app, sel)?,
                None => extra.get(KEPT_AXIS).cloned().ok_or_else(|| tr!(app, "ui.deform_body.pick_axis").to_string())?,
            };
            let neutral = match picks(2).first() {
                Some(sel @ Sel::Face { .. }) => crate::sketch_attachment_ui::face_plane(app, sel),
                Some(sel @ Sel::SketchCurve { .. }) => Some(followed_axis(app, sel)?),
                Some(sel) => crate::dialogs::plane_value(&app.session, Some(sel)),
                None => extra.get(KEPT_NEUTRAL).cloned(),
            }
            .ok_or_else(|| tr!(app, "ui.deform_body.pick_neutral").to_string())?;
            let mut p = json!({ "bodies": bodies, "axis": axis, "neutral": neutral, "tolerance": k.tolerance });
            if let Some(range) = bend_range(app, k) {
                p["range"] = range;
            }
            return Ok(vec![(k.op.command().into(), p)]);
        }
        let b = bend_box(app, &bodies).filter(|_| bend_amount(app, k).is_some()).ok_or_else(|| tr!(app, "ui.deform_body.bend_needed").to_string())?;
        let u = ring_dir(app, inputs, extra, b).ok_or_else(|| tr!(app, "ui.deform_body.bend_needed").to_string())?;
        let mut plane = json!({
            "direction": direction_arg(app, &bodies, picks(1), extra)?,
            "facing": if faces_second(k, b, u) { "second" } else { "first" },
        });
        for ((key, text), none) in ["offset_1", "offset_2", "offset_3", "tilt_1", "tilt_2", "tilt_3"].into_iter().zip(&k.place).zip(UNPLACED) {
            plane[key] = json!(if text.trim().is_empty() { none } else { text });
        }
        if k.by_radius {
            plane["radius"] = json!(k.radius);
        } else {
            plane["angle"] = json!(if k.bend.trim().is_empty() { "0 deg" } else { &k.bend });
        }
        let mut p = json!({ "bodies": bodies, "plane": plane, "tolerance": k.tolerance });
        if let Some(range) = bend_range(app, k) {
            p["range"] = range;
        }
        return Ok(vec![(k.op.command().into(), p)]);
    }
    let or = |text: &str| if text.trim().is_empty() { "0 mm".to_string() } else { text.to_string() };
    let mut p = json!({ "bodies": bodies, "tolerance": k.tolerance, "range": {"start": or(&k.start), "end": or(&k.end)} });
    if k.mode == BendMode::Explicit {
        p["axis"] = match picks(1).first() {
            Some(sel) => followed_axis(app, sel)?,
            None => extra.get(KEPT_AXIS).cloned().ok_or_else(|| tr!(app, "ui.deform_body.pick_axis").to_string())?,
        };
    } else {
        p["range"]["direction"] = direction_arg(app, &bodies, picks(1), extra)?;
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
                if k.mode == BendMode::Explicit {
                    for (label, key, kept) in PLACES {
                        if let Some(place) = place_arg(app, inputs, extra, label, kept)? {
                            p[key] = place;
                        }
                    }
                    let line = |label: &str, kept: &str| match picked(inputs, label) {
                        Some(sel) => followed_axis(app, sel).map(Some),
                        None => Ok(extra.get(kept).cloned()),
                    };
                    if let Some(to) = line(ALIGN, KEPT_ALIGN)? {
                        p["align"] = json!({ "to": to });
                        if let Some(side) = line(SIDE, KEPT_SIDE)? {
                            p["align"]["side"] = side;
                        }
                    }
                }
                if p.get("zero").is_none() {
                    p["zero_at"] = json!(if rate.zero_at.trim().is_empty() { "0" } else { rate.zero_at.trim() });
                }
            }
        }
        _ => {
            p["scale"] = json!(k.scale);
            if let Some(dir) = axis_arg(app, picks(2), extra, KEPT_DIRECTION)? {
                p["direction"] = dir;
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

/// Bend's insets as the command takes them; `None` where it bends the bodies from end to end.
fn bend_range(app: &SolveApp, k: &DeformBody) -> Option<Value> {
    let whole = |text: &str| {
        let text = text.trim();
        text.is_empty() || (value(app, text, ValueKind::Length) == Some(0.0) && solidcraft_engine::doc::expr::references(text).is_empty())
    };
    let or = |text: &str| if text.trim().is_empty() { "0 mm".to_string() } else { text.to_string() };
    (!(whole(&k.start) && whole(&k.end))).then(|| json!({"start": or(&k.start), "end": or(&k.end)}))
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

/// Puts a twist's stored zero and limits in their boxes ([`PLACES`]), each kept as it is stored until
/// another is picked. A `steady` twist's one limit stops the side of the zero it is on, whichever of the
/// two it is saved as: here it goes in the box for that side.
fn refill_places(
    app: &SolveApp,
    stored: [Option<&solidcraft_engine::doc::construct::GeoRef>; 3],
    steady: bool,
    inputs: &mut [SelInput],
    extra: &mut Map<String, Value>,
) {
    let axis = axis_line(app, inputs, extra);
    let picks = stored.map(|g| g.and_then(|g| crate::dialogs::place_pick(&app.session, g)));
    let mut order = [0, 1, 2];
    if steady && (stored[1].is_some() != stored[2].is_some()) {
        let from = if stored[1].is_some() { 1 } else { 2 };
        let at = |i: usize| picks.get(i)?.as_ref().zip(axis).and_then(|(sel, axis)| station(app, sel, axis));
        let first = at(from).zip(at(0)).is_some_and(|(limit, zero)| limit < zero);
        order = if first == (from == 1) { [0, 1, 2] } else { [0, 2, 1] };
    }
    for ((label, _, kept), from) in PLACES.into_iter().zip(order) {
        let (Some(Some(stored)), Some(pick)) = (stored.get(from), picks.get(from)) else { continue };
        match (pick, inputs.iter_mut().find(|i| i.label == label)) {
            (Some(pick), Some(input)) => {
                extra.insert(shown_key(kept), json!({"pick": pick, "stored": stored}));
                input.items = vec![pick.clone()];
            }
            _ => {
                extra.insert(kept.into(), json!(stored));
            }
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
    let around = line.zip(bend_box(app, bodies)).map(|((o, d), b)| solidcraft_engine::doc::box_along(b, o, d));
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
    k.mode = if set_round { BendMode::Interactive } else { BendMode::Explicit };
    let mut inputs = inputs(op, k.mode, k.rate.is_some());
    let mut extra = Map::new();
    if let Some(input) = inputs.first_mut() {
        input.items = bodies.iter().map(|b| Sel::Body { name: b.0.clone() }).collect();
    }
    refill_axis(app, f, axis, inputs.get_mut(1), &mut extra, KEPT_AXIS);
    // A direction that is no pick.
    if set_round && let Some(d) = extra.remove(KEPT_AXIS).and_then(|v| v.get("dir").cloned()) {
        extra.insert(RING_DIR.into(), d);
    }
    if let FeatureKind::TwistBody { rate: Some(solidcraft_engine::doc::TwistRate { align: Some(align), .. }), .. } = &f.kind {
        for (axis, label, kept) in [(&align.to, ALIGN, KEPT_ALIGN), (&align.side, SIDE, KEPT_SIDE)] {
            refill_axis(app, f, axis, inputs.iter_mut().find(|i| i.label == label), &mut extra, kept);
        }
    }
    let run = match &f.kind {
        FeatureKind::TwistBody { zero, first_limit, second_limit, range, .. } if k.rate.is_some() => {
            refill_places(app, [zero.as_ref(), first_limit.as_ref(), second_limit.as_ref()], range.is_none(), &mut inputs, &mut extra);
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
        let (length, angle) = (|e| shown_expr(e, ValueKind::Length), |e| shown_expr(e, ValueKind::Angle));
        k.place = [length(&p.offset_1), length(&p.offset_2), length(&p.offset_3), angle(&p.tilt_1), angle(&p.tilt_2), UNPLACED[5].into()];
    }
    match &f.kind {
        FeatureKind::TwistBody { angle, tolerance, continuity, formula, .. } => {
            k.angle = shown_expr(angle, ValueKind::Angle);
            k.tolerance = shown_expr(tolerance, ValueKind::Length);
            k.ends = ends_of(continuity);
            k.formula = formula.clone().unwrap_or_default();
        }
        FeatureKind::TaperBody { scale, tolerance, direction, continuity, formula, .. } => {
            k.scale = shown_expr(scale, ValueKind::Unitless);
            k.tolerance = shown_expr(tolerance, ValueKind::Length);
            k.ends = ends_of(continuity);
            k.formula = formula.clone().unwrap_or_default();
            if let Some(direction) = direction {
                refill_axis(app, f, direction, inputs.get_mut(2), &mut extra, KEPT_DIRECTION);
            }
        }
        FeatureKind::BendBody { neutral, tolerance, ring, placed, range, .. } => {
            k.tolerance = shown_expr(tolerance, ValueKind::Length);
            if let Some(range) = range {
                [k.start, k.end] = [&range.start, &range.end].map(|e| shown_expr(e, ValueKind::Length));
            }
            if let Some(p) = placed {
                let (length, angle) = (|e| shown_expr(e, ValueKind::Length), |e| shown_expr(e, ValueKind::Angle));
                k.place = [length(&p.offset_1), length(&p.offset_2), length(&p.offset_3), angle(&p.tilt_1), angle(&p.tilt_2), angle(&p.tilt_3)];
                k.facing = Some(p.faces_second);
                k.by_radius = matches!(p.amount, BendAmount::Radius { .. });
                match &p.amount {
                    BendAmount::Angle { angle: e } => k.bend = angle(e),
                    BendAmount::Radius { radius } => k.radius = length(radius),
                }
            } else if let Some(ring) = ring {
                plane_of_ring(app, f, axis, ring, &mut k);
            } else {
                refill_neutral(app, f, neutral.as_ref(), inputs.get_mut(2), &mut extra);
            }
        }
        _ => {}
    }
    Some((Kind::DeformBody(k), inputs, extra))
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
    let (e1, e2) = ring_across(u);
    let (a, b) = solidcraft_engine::doc::place_across(u);
    let towards = e1 * turn.det_cos() + e2 * turn.det_sin();
    let mut tilt = cad_geom::det::atan2(towards.dot(b), towards.dot(a));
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
    let along = |way: Vec3| format!("{} mm", round(by * towards.dot(way)));
    k.place = [along(a), along(b), shown_expr(&ring.position, ValueKind::Length), UNPLACED[3].into(), UNPLACED[4].into(), degrees(tilt)];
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

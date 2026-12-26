//! `body.twist`: twist bodies about an axis, the turn growing over a length: evenly, eased at
//! either end, or as a formula in `u` says. The reply's `note` says how smoothly the twist
//! starts and ends.

use serde_json::{Value, json};
use solidcraft_doc::expr::Kind;
use solidcraft_doc::expr::twist_law::{twist_profile, twist_report};
use solidcraft_doc::kernel::Continuity;
use solidcraft_doc::{AxisPlacement, AxisRef, BodyName, DeformRange, Expr, FeatureKind, TwistAlign, TwistRate};

use super::CommandSpec;
use super::features::{add_feature, axis_param};
use crate::params::{bad, expr, string_list};
use crate::schema::body_twist::TwistBodyParams;
use crate::schema::features::FeatureResult;
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const CONTRACT: TypedContract<TwistBodyParams> = TypedContract::new();

pub static COMMANDS: &[CommandSpec] = &[CommandSpec::new("body.twist", "Twist Body", crate::checked!("body.twist", twist_body))
    .icon("body_twist")
    .begins_edit()
    .at("MODEL", "MODIFY")
    .contract(&CONTRACT)
    .output(output_schema_for::<FeatureResult>)
    .params(
        "bodies: [body names]; axis: X|Y|Z, a construction axis, {origin?, dir}, {sketch, curve} (a line of a sketch) or {edge: [x,y,z]} (the twist axis, a line); start?: length or expr (where the twist starts, along the axis from its origin; default 0; not with zero); length: length or expr (how far along the axis it runs; with zero, the length angle is turned over); range?: instead of start and length, {direction?, start?, end?, placement?} measured from the bodies' own ends, which it follows: start and end are how far inside each end it runs (default 0), direction?, instead of axis, is the direction of an axis through the middle of the bodies' box (default its longest side), placement?: {offset_1?, offset_2?, offset_3?, tilt_1?, tilt_2?} moves that axis off the middle and tilts it about the point moved to, by the two directions square to it (Y and Z for X, Z and X for Y, X and Y for Z); offset_3 is along its own direction; angle: angle or expr (the end's turn, right-handed about the axis; past the end the body turns rigidly by it; with per, the turn over each per; with zero alone, over each length); per?: length or expr, with range: the twist turns by angle for each per along the axis, whatever the range's length, spread as the continuity or formula says; zero_at?: with per, where it turns by nothing, in percent of the range from its start (default 0; 50 turns the two ends opposite ways), or pick that place as zero; align?: with per and axis, {to, side?}: instead of by angle, it turns the bodies' side (a direction in any form axis takes; default the way their box is widest across the axis) parallel to the line `to` (the same forms, not along the axis) by the least turn at an end of the range: the one that line passes the axis at or past, else the one that turns further; zero?: where a steady twist turns by nothing, square to the axis: a flat face {face: [x,y,z]} or a plane {plane: XY|name|{origin, normal}}, a line in such a plane ({edge: [x,y,z]}, {sketch, curve} or {axis: name}), or a point ({vertex|point: [x,y,z]}, {sketch, point} or {construct_point: name}); from there it turns by angle more for each length, the other way on the other side; without per it is a steady twist over the whole body, not with start, range, a continuity or formula; first_limit?, second_limit?: places picked as zero is; with per, the first stands in for the bodies' first end and the second for their last, which the range is measured from; without it, where a steady twist stops (one limit stops the side of the zero it is on; two in either order); past a limit the body turns rigidly by the turn there; tolerance?: length or expr (default 0.005 mm); start_continuity?, end_continuity?: g0|g1|g2 (how smoothly the twist starts and ends: g0 position, an even twist, the default; g1 tangent; g2 curvature); formula?: an expression in u, 0 at the start to 1 at the end, giving the share of `angle` turned there (`u` is the even twist, `(2*u - 1)^3` a cuff); smooth functions only (sin, cos, tan, exp, ln, log, sqrt, sinh, cosh, tanh, atan, asinh, pow, ^); it sets the continuity aside; rigid?: [body name | {body, anchor?}] (bodies carried along without being deformed: moved and turned as the deformation moves and turns space at the anchor, a frame as solid.align's from_frame takes one, default the body's centre of mass; never also in bodies)",
    )];

/// Where a twist or taper runs, as its feature keeps it: the axis, the start and length along it,
/// and the range from the bodies' own ends that stands in for them.
pub(super) struct Run {
    pub axis: AxisRef,
    pub start: Expr,
    pub length: Expr,
    pub range: Option<DeformRange>,
}

/// The line `v`'s `axis` gives, named `key` in a refusal. There is no profile sketch: a line of a sketch
/// must name its sketch.
fn line_param(s: &Session, v: &Value, key: &str, cmd: &str) -> Result<AxisRef> {
    let axis = axis_param(s, 0, v, cmd)?;
    if matches!(axis, AxisRef::SketchLine { sketch: None, .. } | AxisRef::SketchAxis { .. }) {
        return Err(bad(cmd, format!("`{key}` must be X, Y, Z, a construction axis, {{origin, dir}}, {{sketch, curve}} or {{edge: [x,y,z]}}")));
    }
    Ok(axis)
}

/// Reads a twist's `align` about `axis`. The side is settled here when it is left out, so a later change
/// of the bodies does not turn it.
fn align_param(s: &Session, align: &Value, cmd: &str, bodies: &[String], axis: &AxisRef) -> Result<TwistAlign> {
    let given = |k: &str| align.get(k).filter(|v| !v.is_null());
    let to = given("to").ok_or_else(|| bad(cmd, "`align.to` is required"))?;
    let to = line_param(s, &json!({ "axis": to }), "align.to", cmd)?;
    let side = match given("side") {
        Some(side) => json!({ "axis": side }),
        None => {
            let (st, component) = (s.model.state(), s.active_component);
            let names: Vec<&str> = bodies.iter().map(String::as_str).collect();
            let (min, max) = solidcraft_doc::bend_ring_box(&s.doc, &st, component, &names).map_err(|e| bad(cmd, e.to_string()))?;
            let (dir, size) = (solidcraft_doc::bend_direction(&s.doc, &st, component, axis).map_err(|e| bad(cmd, e.to_string()))?, max - min);
            let widest = solidcraft_doc::kernel::services::twist::widest_across([dir.x, dir.y, dir.z], [size.x, size.y, size.z]);
            let dir = widest.ok_or_else(|| bad(cmd, "the bodies have no width across the axis: give `align.side`"))?;
            json!({ "axis": {"origin": [0, 0, 0], "dir": dir} })
        }
    };
    Ok(TwistAlign { to, side: line_param(s, &side, "align.side", cmd)? })
}

/// Reads `axis`, `start`, `length` and `range`. A range's direction is settled here when it is left
/// out, so a later change of the bodies does not turn the axis.
pub(super) fn run_params(s: &Session, p: &Value, cmd: &str, bodies: &[String]) -> Result<Run> {
    let given = |v: &Value, k: &str| v.get(k).is_some_and(|v| !v.is_null());
    let line = |v: &Value, key: &str| line_param(s, v, key, cmd);
    let Some(range) = p.get("range").filter(|r| !r.is_null()) else {
        return Ok(Run {
            axis: line(p, "axis")?,
            start: expr(p, "start").unwrap_or_else(|| Expr::from("0 mm")),
            length: expr(p, "length").ok_or_else(|| bad(cmd, "`length` is required"))?,
            range: None,
        });
    };
    if given(p, "start") || given(p, "length") {
        return Err(bad(cmd, "give either `range`, or `start` and `length`"));
    }
    let centred = !given(p, "axis");
    let axis = match range.get("direction").filter(|d| !d.is_null()) {
        Some(_) if !centred => return Err(bad(cmd, "give either `axis` or `range.direction`")),
        Some(d) => line(&json!({ "axis": d }), "range.direction")?,
        None if !centred => line(p, "axis")?,
        None => {
            let names: Vec<&str> = bodies.iter().map(String::as_str).collect();
            let (min, max) =
                solidcraft_doc::bend_ring_box(&s.doc, &s.model.state(), s.active_component, &names).map_err(|e| bad(cmd, e.to_string()))?;
            AxisRef::World { axis: solidcraft_doc::longest_side(max - min).into() }
        }
    };
    let inset = |k: &str| expr(range, k).unwrap_or_else(|| Expr::from("0 mm"));
    let placement = match range.get("placement").filter(|p| !p.is_null()) {
        Some(_) if !centred => return Err(bad(cmd, "`range.placement` moves the axis through the bodies' middle: leave out `axis`")),
        Some(p) => {
            let or = |k: &str, zero: &str| expr(p, k).unwrap_or_else(|| Expr::from(zero));
            Some(AxisPlacement {
                offset_1: or("offset_1", "0 mm"),
                offset_2: or("offset_2", "0 mm"),
                offset_3: or("offset_3", "0 mm"),
                tilt_1: or("tilt_1", "0 deg"),
                tilt_2: or("tilt_2", "0 deg"),
            })
        }
        None => None,
    };
    let range = DeformRange { centred, start: inset("start"), end: inset("end"), placement };
    Ok(Run { axis, start: Expr::from("0 mm"), length: Expr::from("0 mm"), range: Some(range) })
}

fn twist_body(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "body.twist";
    let bodies = string_list(cmd, p, "bodies")?;
    if bodies.is_empty() {
        return Err(bad(cmd, "`bodies` must name at least one body"));
    }
    if bodies.len() > 1024 {
        return Err(bad(cmd, "too many bodies"));
    }
    for b in &bodies {
        if s.model.state().body(b).is_none() {
            return Err(bad(cmd, format!("no body `{b}`")));
        }
    }
    let Run { axis, start, length, range } = run_params(s, p, cmd, &bodies)?;
    let pick = |key: &str| match p.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(v) => super::construct::geo(s, Some(v), cmd, key).map(Some),
    };
    let (zero, first_limit, second_limit) = (pick("zero")?, pick("first_limit")?, pick("second_limit")?);
    let given = |key: &str| p.get(key).is_some_and(|v| !v.is_null());
    let align = match p.get("align").filter(|v| !v.is_null()) {
        Some(_) if !given("per") => return Err(bad(cmd, "`align` sets a rate: give `per` too")),
        Some(_) if range.as_ref().is_some_and(|r| r.centred) => return Err(bad(cmd, "`align` needs a picked `axis`")),
        Some(align) => Some(align_param(s, align, cmd, &bodies, &axis)?),
        None => None,
    };
    let rate = expr(p, "per").map(|per| TwistRate { per, zero_at: expr(p, "zero_at").unwrap_or_else(|| Expr::from("0")), align });
    if rate.is_some() {
        if range.is_none() {
            return Err(bad(cmd, "`per` goes with `range`, not with `start` and `length`"));
        }
        if zero.is_some() && given("zero_at") {
            return Err(bad(cmd, "give either `zero` or `zero_at`"));
        }
    } else if given("zero_at") {
        return Err(bad(cmd, "`zero_at` goes with `per`: a twist without it turns by nothing at its start"));
    } else if zero.is_some() {
        if let Some(key) = ["start", "range", "start_continuity", "end_continuity", "formula"].into_iter().find(|k| given(k)) {
            return Err(bad(
                cmd,
                format!(
                    "`{key}` does not go with `zero`: a steady twist turns evenly about its zero, over the whole body or between its limits; give `per` for a rate with a `range`"
                ),
            ));
        }
    } else if first_limit.is_some() || second_limit.is_some() {
        return Err(bad(cmd, "limits stop a twist at a rate only: give `per` with a `range`, or `zero`"));
    }
    let start = (rate.is_some() || zero.is_none()).then_some(start);
    let angle = expr(p, "angle").ok_or_else(|| bad(cmd, "`angle` is required"))?;
    let tolerance = expr(p, "tolerance").unwrap_or_else(|| Expr::from("0.005 mm"));
    let end = |key: &str| -> Result<Continuity> {
        match p.get(key) {
            None | Some(Value::Null) => Ok(Continuity::G0),
            Some(v) => v
                .as_str()
                .and_then(Continuity::parse)
                .filter(|g| *g <= Continuity::G2)
                .ok_or_else(|| bad(cmd, format!("`{key}` must be g0, g1 or g2"))),
        }
    };
    let continuity = [end("start_continuity")?, end("end_continuity")?];
    let formula = match p.get("formula") {
        None | Some(Value::Null) => None,
        Some(Value::String(f)) if f.trim().is_empty() => None,
        Some(Value::String(f)) => {
            // Checked here, so the error names the formula's own fault, not the evaluation's.
            let (vals, _) = s.doc.param_values();
            twist_profile(&vals, &continuity, Some(f)).map_err(|e| bad(cmd, e.to_string()))?;
            Some(f.clone())
        }
        Some(_) => return Err(bad(cmd, "`formula` must be an expression in u")),
    };
    let (vals, _) = s.doc.param_values();
    // A steady twist's ends lie past the body or at its limits, and a rate's turn is not its
    // angle: no ends to report on.
    let note = (zero.is_none() && rate.is_none())
        .then(|| twist_profile(&vals, &continuity, formula.as_deref()))
        .and_then(|law| law.ok())
        .zip(solidcraft_doc::expr::eval_with(&angle, &|n| vals.get(n).copied().ok_or_else(|| solidcraft_doc::DocError::Expr(n.into()))).ok())
        .and_then(|(law, a)| a.to_kind(Kind::Angle).ok().map(|a| twist_report(&law, a)));
    let rigid = super::features_more::rigid_param(s, p, cmd, &bodies)?;
    let bodies = bodies.into_iter().map(BodyName::from).collect();
    let mut out = add_feature(
        s,
        p,
        FeatureKind::TwistBody {
            bodies,
            axis,
            start,
            length,
            angle,
            tolerance,
            continuity,
            formula,
            range,
            zero,
            first_limit,
            second_limit,
            rate,
            rigid,
        },
    )?;
    if let (Some(note), Some(o)) = (note, out.as_object_mut())
        && o.get("note").is_none_or(Value::is_null)
    {
        o.insert("note".into(), Value::String(note));
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use crate::Session;
    use serde_json::{Value, json};

    fn run(s: &mut Session, c: &str, p: Value) -> Value {
        s.execute(c, &p).unwrap_or_else(|e| panic!("{c}: {e}"))
    }

    /// The body's volume and its box's least and greatest corners.
    fn measure(s: &Session, body: &str) -> (f64, [f64; 3], [f64; 3]) {
        let m = solidcraft_kernel::measure(&s.model.state().body(body).unwrap().body).unwrap();
        (m.volume, [m.bbox.min.x, m.bbox.min.y, m.bbox.min.z], [m.bbox.max.x, m.bbox.max.y, m.bbox.max.z])
    }

    /// A 4 x 4 x 30 bar along Z twisted a quarter turn about Z over 10 mm from z = 10: a twist
    /// keeps volume, so the bar keeps its 480 mm³; past the end its square has turned a quarter
    /// turn onto itself, and between, its corners swing out no further than `2√2`. It follows an
    /// angle parameter (an eighth turn puts the top's corners on the axes, out to `2√2`), and
    /// undo takes the twist away.
    #[test]
    fn body_twist_turns_a_bar_and_follows_its_angle() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "parameters.add", json!({"name": "A", "expression": "90 deg"}));
        run(&mut s, "solid.box", json!({"corner": [-2, -2, 0], "length": 4, "width": 4, "height": 30, "body_name": "Bar"}));
        run(&mut s, "body.twist", json!({"bodies": ["Bar"], "axis": "Z", "start": 10, "length": 10, "angle": "A", "name": "Twist1"}));
        let (v, _, hi) = measure(&s, "Bar");
        assert!((v - 480.0).abs() < 480.0 * 1e-5, "volume {v}");
        let r = 2.0 * 2.0_f64.sqrt();
        assert!(hi[0] <= r + 1e-3 && hi[0] > 2.5, "{hi:?}");

        run(&mut s, "parameters.change", json!({"name": "A", "expression": "45 deg"}));
        let (v, _, hi) = measure(&s, "Bar");
        assert!((v - 480.0).abs() < 480.0 * 1e-5, "volume {v}");
        assert!((hi[0] - r).abs() < 1e-3 && (hi[1] - r).abs() < 1e-3, "{hi:?}");

        run(&mut s, "edit.undo", json!({}));
        run(&mut s, "edit.undo", json!({}));
        let (v, _, hi) = measure(&s, "Bar");
        assert!((v - 480.0).abs() < 1e-6 && (hi[0] - 2.0).abs() < 1e-9, "{v} {hi:?}");
    }

    /// A range measured from the bar's own ends: an even twist or taper over all of an off-centre
    /// bar runs about the bar's middle, stays symmetric about it, and keeps doing so when the bar
    /// grows longer, moves and gets wider than it is long. A picked axis keeps its own place.
    #[test]
    fn a_range_from_the_bodies_ends_follows_them() {
        for (cmd, amount) in [("body.twist", json!({"angle": "90 deg"})), ("body.taper", json!({"scale": "0.5"}))] {
            let mut s = Session::new(solidcraft_doc::Document::new("test"));
            for (n, e) in [("L", "30 mm"), ("W", "4 mm"), ("X", "50 mm")] {
                run(&mut s, "parameters.add", json!({"name": n, "expression": e}));
            }
            run(&mut s, "solid.box", json!({"corner": ["X", 7, 5], "length": "W", "width": 4, "height": "L", "body_name": "Bar"}));
            let mut p = json!({"bodies": ["Bar"], "range": {"start": 5, "end": 10}, "name": "D"});
            p.as_object_mut().unwrap().extend(amount.as_object().unwrap().clone());
            run(&mut s, cmd, p.clone());
            let check = |s: &Session, x: f64, w: f64, l: f64| {
                let (v, lo, hi) = measure(s, "Bar");
                // A twist keeps volume; a taper from 1 to a half over `n` keeps 7/12 of that part.
                let n = l - 15.0;
                let want = if cmd == "body.twist" { w * 4.0 * l } else { w * 4.0 * (5.0 + n * 7.0 / 12.0 + 10.0 / 4.0) };
                assert!((v - want).abs() < want * 1e-4, "{cmd} volume {v}, not {want}");
                assert!((lo[0] + hi[0] - 2.0 * x - w).abs() < 0.02 && (lo[1] + hi[1] - 18.0).abs() < 0.02, "{cmd} {lo:?} {hi:?}");
            };
            check(&s, 50.0, 4.0, 30.0);
            for (n, e) in [("L", "40 mm"), ("X", "-20 mm"), ("W", "45 mm")] {
                run(&mut s, "parameters.change", json!({"name": n, "expression": e}));
            }
            let errors: Vec<String> = s.doc.features.iter().filter_map(|f| s.model.result(f.id).and_then(|r| r.error.clone())).collect();
            assert!(errors.is_empty(), "{cmd}: {errors:?}");
            check(&s, -20.0, 45.0, 40.0);

            // Refused: both ways of giving the range or the axis, and insets that meet.
            for bad in [
                json!({"start": 0}),
                json!({"axis": "Z", "range": {"direction": "Z"}}),
                json!({"range": {"start": 30, "end": 30}}),
                json!({"axis": "Z", "range": {"placement": {}}}),
            ] {
                let mut q = p.clone();
                q.as_object_mut().unwrap().extend(bad.as_object().unwrap().clone());
                assert!(s.execute(cmd, &q).is_err(), "{cmd} accepted {bad}");
            }
        }
        // Through the middle moved to the bar's side: a taper keeps that side straight, also once
        // the bar is wider. Tilted a quarter turn from Z about X the axis runs along -Y.
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "parameters.add", json!({"name": "W", "expression": "4 mm"}));
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": "W", "width": 4, "height": 30, "body_name": "Bar"}));
        run(&mut s, "body.taper", json!({"bodies": ["Bar"], "range": {"direction": "Z", "placement": {"offset_1": "W / 2"}}, "scale": "0.5"}));
        for w in [4.0, 10.0] {
            run(&mut s, "parameters.change", json!({"name": "W", "expression": format!("{w} mm")}));
            let mesh = s.model.state().body("Bar").unwrap().mesh();
            assert!(mesh.positions.iter().filter(|p| p.z > 29.999).all(|p| p.x > w / 2.0 - 1e-3), "the end keeps to the side at {w}");
            let (v, lo, hi) = measure(&s, "Bar");
            let want = w * 4.0 * 30.0 * 7.0 / 12.0;
            assert!((v - want).abs() < want * 1e-4 && lo[0].abs() < 1e-3 && (hi[0] - w).abs() < 1e-3, "{w}: {v} {lo:?} {hi:?}");
        }
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 4, "width": 20, "height": 30, "body_name": "Bar"}));
        let tilted = json!({"direction": "Z", "placement": {"tilt_1": "90 deg"}});
        // Scaled along X alone: the picked direction is square to the tilted axis.
        run(&mut s, "body.taper", json!({"bodies": ["Bar"], "range": tilted, "scale": "0.5", "direction": "X"}));
        let (v, ..) = measure(&s, "Bar");
        assert!((v - 4.0 * 20.0 * 30.0 * 0.75).abs() < 0.2, "{v}");
        let slim = s.model.state().body("Bar").unwrap().mesh();
        assert!(slim.positions.iter().filter(|p| p.y < 1e-3).all(|p| (p.x - 2.0).abs() < 1.01), "it narrows towards -Y");
        // Tilted about a point 10 mm up from the middle: the end closes in on z 25.
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 4, "width": 20, "height": 30, "body_name": "Bar"}));
        let raised = json!({"direction": "Z", "placement": {"offset_3": "10 mm", "tilt_1": "90 deg"}});
        run(&mut s, "body.taper", json!({"bodies": ["Bar"], "range": raised, "scale": "0.5"}));
        let mesh = s.model.state().body("Bar").unwrap().mesh();
        let end: Vec<f64> = mesh.positions.iter().filter(|p| p.y < 1e-3).map(|p| p.z).collect();
        let (lo, hi) = end.iter().fold((f64::MAX, f64::MIN), |(lo, hi), z| (lo.min(*z), hi.max(*z)));
        assert!((lo - 12.5).abs() < 1e-2 && (hi - 27.5).abs() < 1e-2, "{lo} {hi}");
        // About the bar's edge instead of its middle: a half turn swings the far end across it.
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [0, 0, 5], "length": 4, "width": 4, "height": 30, "body_name": "Bar"}));
        run(&mut s, "body.twist", json!({"bodies": ["Bar"], "axis": "Z", "range": {}, "angle": "180 deg"}));
        let (_, lo, hi) = measure(&s, "Bar");
        assert!(lo[0] < -3.9 && hi[0] > 3.9, "{lo:?} {hi:?}");
    }

    /// The axis can be a line of a sketch, and runs from its first point: a line on XZ from
    /// (0, 0) to (0, 30) runs along the Z axis one way or the other, and a twist of an eighth
    /// turn from 10 mm along it turns the far part of a square bar along that half of Z, whose
    /// corners then reach out to `2√2` where the bar's sides were at 2.
    #[test]
    fn body_twist_takes_a_sketch_line_as_its_axis() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "sketch.create", json!({"plane": "XZ", "name": "Axis"}));
        run(&mut s, "sketch.line", json!({"points": [[0, 0], [0, 30]], "ids": ["ax"]}));
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "solid.box", json!({"corner": [-2, -2, -30], "length": 4, "width": 4, "height": 60, "body_name": "Bar"}));
        run(&mut s, "body.twist", json!({"bodies": ["Bar"], "axis": {"sketch": "Axis", "curve": "ax"}, "start": 10, "length": 10, "angle": 45}));
        let (v, lo, hi) = measure(&s, "Bar");
        assert!((v - 960.0).abs() < 960.0 * 1e-5, "volume {v}");
        let r = 2.0 * 2.0_f64.sqrt();
        assert!((hi[0] - r).abs() < 1e-3 && (lo[2] + 30.0).abs() < 1e-9 && (hi[2] - 30.0).abs() < 1e-9, "{lo:?} {hi:?}");
    }

    /// The body's centre of mass.
    fn centre(s: &Session, body: &str) -> [f64; 3] {
        let c = solidcraft_kernel::measure_mass(&s.model.state().body(body).unwrap().body).unwrap().centroid;
        [c.x, c.y, c.z]
    }

    /// How far `p` is from `body`'s surface.
    fn gap(s: &mut Session, body: &str, p: [f64; 3]) -> f64 {
        let r = run(s, "inspect.distance_to_body", json!({"body": body, "points": [p]}));
        r["results"][0]["distance_mm"].as_f64().unwrap_or_else(|| panic!("{r}"))
    }

    /// Rigid: a round boss standing on a 40 x 10 x 2 plate rides a quarter twist of the plate
    /// about its middle line (y = 0, z = 1, along x) without being twisted. Anchored at the
    /// circle of its foot, (30, 0, 2), it lands where the twist takes that point, 30/40 of a
    /// quarter turn round (67.5°), on the twisted plate, and stands out from it; its volume is
    /// exactly what it was. Unanchored, its centre of mass, (30, 0, 3.5), goes exactly where the
    /// twist takes it.
    #[test]
    fn body_twist_carries_a_rigid_boss_on_its_plate() {
        let build = |rigid: Value| {
            let mut s = Session::new(solidcraft_doc::Document::new("test"));
            run(&mut s, "solid.box", json!({"corner": [0, -5, 0], "length": 40, "width": 10, "height": 2, "body_name": "Plate"}));
            run(&mut s, "solid.cylinder", json!({"base": [30, 0, 2], "radius": 2, "height": 3, "body_name": "Boss"}));
            let v0 = measure(&s, "Boss").0;
            let twist = json!({"bodies": ["Plate"], "axis": {"origin": [0, 0, 1], "dir": [1, 0, 0]}, "length": 40, "angle": 90, "rigid": rigid});
            run(&mut s, "body.twist", twist);
            (s, v0)
        };
        let t = 67.5 * std::f64::consts::PI / 180.0;
        let (sin, cos) = cad_geom::det::sin_cos(t);

        let (mut s, v0) = build(json!([{"body": "Boss", "anchor": {"circle": [32, 0, 2]}}]));
        assert!((measure(&s, "Boss").0 - v0).abs() < v0 * 1e-9, "the boss keeps its volume");
        let foot = [30.0, -sin, 1.0 + cos];
        let on_boss = gap(&mut s, "Boss", foot);
        let on_plate = gap(&mut s, "Plate", foot);
        assert!(on_boss.abs() < 1e-6, "the foot is on the boss: {on_boss}");
        assert!(on_plate.abs() < 1e-3, "the foot is on the twisted plate: {on_plate}");
        // It stands out from the plate: its middle is 1.5 out along the plate's turned normal (the
        // twist leans the surface a little along x, by its rate there).
        let c = centre(&s, "Boss");
        assert!((c[1] - (foot[1] - 1.5 * sin)).abs() < 0.01 && (c[2] - (foot[2] + 1.5 * cos)).abs() < 0.01, "{c:?}");
        assert!((c[0] - 30.0).abs() < 0.1, "{c:?}");

        let (s, v0) = build(json!(["Boss"]));
        assert!((measure(&s, "Boss").0 - v0).abs() < v0 * 1e-9);
        let c = centre(&s, "Boss");
        let want = [30.0, -2.5 * sin, 1.0 + 2.5 * cos];
        assert!((0..3).all(|i| (c[i] - want[i]).abs() < 1e-6), "{c:?} vs {want:?}");
    }

    /// Undo puts a rigid body back where it was drawn, and redo carries it again.
    #[test]
    fn body_twist_undo_and_redo_move_a_rigid_body_back_and_again() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [0, -5, 0], "length": 40, "width": 10, "height": 2, "body_name": "Plate"}));
        run(&mut s, "solid.cylinder", json!({"base": [30, 0, 2], "radius": 2, "height": 3, "body_name": "Boss"}));
        let drawn = centre(&s, "Boss");
        let twist = json!({"bodies": ["Plate"], "axis": {"origin": [0, 0, 1], "dir": [1, 0, 0]}, "length": 40, "angle": 90,
            "rigid": [{"body": "Boss", "anchor": {"circle": [32, 0, 2]}}]});
        run(&mut s, "body.twist", twist);
        let carried = centre(&s, "Boss");
        assert!((carried[1] - drawn[1]).abs() > 1.0, "the twist moved the boss: {carried:?}");
        let same = |a: [f64; 3], b: [f64; 3]| (0..3).all(|i| (a[i] - b[i]).abs() < 1e-9);
        run(&mut s, "edit.undo", json!({}));
        assert!(same(centre(&s, "Boss"), drawn), "{:?}", centre(&s, "Boss"));
        run(&mut s, "edit.redo", json!({}));
        assert!(same(centre(&s, "Boss"), carried), "{:?}", centre(&s, "Boss"));
    }

    /// A rigid body must be a body, listed once, and not deformed too; its anchor must be a frame.
    #[test]
    fn body_twist_refuses_bad_rigid_bodies() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [0, -5, 0], "length": 40, "width": 10, "height": 2, "body_name": "Plate"}));
        run(&mut s, "solid.cylinder", json!({"base": [30, 0, 2], "radius": 2, "height": 3, "body_name": "Boss"}));
        for rigid in [
            json!(["Plate"]),
            json!(["Nope"]),
            json!(["Boss", "Boss"]),
            json!([{"anchor": {"circle": [32, 0, 2]}}]),
            json!([{"body": "Boss", "anchor": 3}]),
            json!([{"body": "Boss", "at": [0, 0, 0]}]),
            json!("Boss"),
        ] {
            let p = json!({"bodies": ["Plate"], "axis": "X", "length": 40, "angle": 90, "rigid": rigid});
            assert!(s.execute("body.twist", &p).is_err(), "accepted {rigid}");
        }
        assert_eq!(s.doc.features.len(), 2, "nothing was added");
    }

    #[test]
    fn body_twist_refuses_bad_params() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [-2, -2, 0], "length": 4, "width": 4, "height": 30, "body_name": "Bar"}));
        for p in [
            json!({"bodies": [], "axis": "Z", "length": 10, "angle": 90}),
            json!({"bodies": ["Nope"], "axis": "Z", "length": 10, "angle": 90}),
            json!({"bodies": ["Bar"], "axis": "Z", "angle": 90}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 10}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 0, "angle": 90}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": -5, "angle": 90}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 10, "angle": 90, "tolerance": 0}),
            json!({"bodies": ["Bar"], "axis": "x", "length": 10, "angle": 90}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 10, "angle": 90, "start_continuity": "g3"}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 10, "angle": 90, "end_continuity": "smooth"}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 10, "angle": 90, "formula": 3}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 10, "angle": 90, "formula": "abs(2u - 1)"}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 10, "angle": 90, "formula": "sqrt(u - 0.5)"}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 10, "angle": 90, "formula": "u mm"}),
        ] {
            assert!(s.execute("body.twist", &p).is_err(), "accepted {p}");
            assert!(s.model.state().body("Bar").is_some());
        }
    }

    /// Eased at both ends (curvature continuous), a quarter turn still turns the top a quarter
    /// turn and keeps the volume, and the reply says how the twist starts and ends.
    #[test]
    fn body_twist_eases_its_ends_and_says_so() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [-2, -2, 0], "length": 4, "width": 4, "height": 30, "body_name": "Bar"}));
        let out = run(
            &mut s,
            "body.twist",
            json!({"bodies": ["Bar"], "axis": "Z", "start": 10, "length": 10, "angle": 90, "start_continuity": "g2", "end_continuity": "g1"}),
        );
        assert_eq!(out["note"], "The twist starts curvature (G2) and ends tangent (G1) continuous.", "{out}");
        let (v, _, hi) = measure(&s, "Bar");
        assert!((v - 480.0).abs() < 480.0 * 1e-5, "volume {v}");
        assert!(hi[0] <= 2.0 * 2.0_f64.sqrt() + 1e-3 && hi[0] > 2.5, "{hi:?}");
    }

    /// A twist's ends change after it is made, by the names the command gives them: Edit
    /// Feature takes `end_continuity` alone (the start keeps its stored value) and Redefine
    /// rebuilds the twist in place from `body.twist`'s own parameters.
    #[test]
    fn body_twist_ends_change_by_edit_and_redefine() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [-2, -2, 0], "length": 4, "width": 4, "height": 30, "body_name": "Bar"}));
        let made = run(&mut s, "body.twist", json!({"bodies": ["Bar"], "axis": "Z", "start": 10, "length": 10, "angle": 90, "name": "Twist1"}));
        let id = made["feature"].clone();
        let ends = |s: &mut Session| run(s, "timeline.inspect", json!({"feature": "Twist1"}))["definition"]["continuity"].clone();
        assert_eq!(ends(&mut s), Value::Null, "an even twist stores no ends");

        run(&mut s, "timeline.edit", json!({"feature": "Twist1", "set": {"end_continuity": "g1"}}));
        assert_eq!(ends(&mut s), json!(["g0", "g1"]));
        run(&mut s, "timeline.edit", json!({"feature": "Twist1", "set": {"continuity": ["g2", "g2"]}}));
        assert_eq!(ends(&mut s), json!(["g2", "g2"]));
        let both = json!({"feature": "Twist1", "set": {"continuity": ["g1", "g1"], "start_continuity": "g0"}});
        assert!(s.execute("timeline.edit", &both).is_err(), "accepted {both}");

        let out = run(
            &mut s,
            "timeline.redefine",
            json!({"feature": "Twist1", "command": "body.twist", "params": {"bodies": ["Bar"], "axis": "Z", "start": 10, "length": 10, "angle": 45, "start_continuity": "g1", "end_continuity": "g1"}}),
        );
        assert_eq!(out["feature"], id, "{out}");
        assert_eq!(ends(&mut s), json!(["g1", "g1"]));
        // each twisted face is fitted within a quarter of the 0.005 mm tolerance over the 160 mm²
        // that twists, which can move the volume by up to 0.2 mm³
        let (v, ..) = measure(&s, "Bar");
        assert!((v - 480.0).abs() < 0.2, "volume {v}");
    }

    /// A sketch attaches to a face of a twisted body and follows it: the 20 x 20 x 40 bar's top
    /// face, turned by the twist, takes a sketch whose 3 mm circle cuts a 5 mm deep hole
    /// (16000 - 45π); changing the angle turns the top, and the hole with it, the volume the same.
    /// A side face split by the twist's start plane takes a sketch too.
    #[test]
    fn body_twist_faces_keep_their_names_for_sketches() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "parameters.add", json!({"name": "A", "expression": "45 deg"}));
        run(&mut s, "solid.box", json!({"center": [0, 0, 20], "length": 20, "width": 20, "height": 40, "body_name": "Bar"}));
        run(&mut s, "body.twist", json!({"bodies": ["Bar"], "axis": "Z", "start": 10, "length": 20, "angle": "A", "name": "Twist1"}));
        run(&mut s, "sketch.create", json!({"plane": {"face": [0, 0, 40]}, "name": "OnTop"}));
        run(&mut s, "sketch.circle.center", json!({"center": [0, 0], "radius": 3}));
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "solid.extrude", json!({"sketch": "OnTop", "distance": 5, "operation": "cut", "direction": "negative", "name": "Hole"}));
        let want = 16000.0 - 45.0 * std::f64::consts::PI;
        let (v, ..) = measure(&s, "Bar");
        assert!((v - want).abs() < want * 1e-5, "volume {v}, expected {want}");
        run(&mut s, "parameters.change", json!({"name": "A", "expression": "30 deg"}));
        let errors: Vec<String> = s.doc.features.iter().filter_map(|f| s.model.result(f.id).and_then(|r| r.error.clone())).collect();
        assert!(errors.is_empty(), "{errors:?}");
        let (v, ..) = measure(&s, "Bar");
        assert!((v - want).abs() < want * 1e-5, "volume {v}, expected {want}");
        run(&mut s, "sketch.create", json!({"plane": {"face": [0, -10, 5]}, "name": "OnSide"}));
    }

    /// The cuff: `(2u - 1)^3` of a quarter turn holds the middle still and turns the ends a
    /// quarter turn opposite ways. The formula reads a parameter (`P`, the power) and follows
    /// it: at power 1 the twist is even again, from -90 to 90 degrees.
    #[test]
    fn body_twist_follows_a_formula() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "parameters.add", json!({"name": "P", "expression": "3", "unit": ""}));
        run(&mut s, "solid.box", json!({"corner": [-2, -2, 0], "length": 4, "width": 4, "height": 30, "body_name": "Bar"}));
        let out = run(&mut s, "body.twist", json!({"bodies": ["Bar"], "axis": "Z", "start": 10, "length": 10, "angle": 45, "formula": "(2u - 1)^P"}));
        let note = out["note"].as_str().unwrap_or_default();
        assert!(note.contains("starts position (G0) and ends position (G0)") && note.contains("-45 deg") && note.contains("by 45 deg"), "{out}");
        let (v, lo, hi) = measure(&s, "Bar");
        assert!((v - 480.0).abs() < 480.0 * 1e-5, "volume {v}");
        // both ends turned an eighth of a turn: the corners on the axes, out to 2√2
        let r = 2.0 * 2.0_f64.sqrt();
        assert!((hi[0] - r).abs() < 1e-3 && (lo[0] + r).abs() < 1e-3, "{lo:?} {hi:?}");
        run(&mut s, "parameters.change", json!({"name": "P", "expression": "2"}));
        // (2u - 1)^2 turns both ends forward: still a valid body of the same volume
        let (v, ..) = measure(&s, "Bar");
        assert!((v - 480.0).abs() < 480.0 * 1e-5, "volume {v}");
    }

    /// The corners of a bar round the Z axis on the plane at height `z`: their angle about Z in
    /// degrees, within a quarter turn, all the same.
    #[allow(clippy::disallowed_methods, reason = "the corners' expected places, by hand")]
    fn corner_turn(s: &mut Session, z: f64) -> f64 {
        let edges = run(s, "model.edges", json!({"body": "Bar"}));
        let ends = edges["edges"].as_array().unwrap().iter().flat_map(|e| [e["start"].clone(), e["end"].clone()]);
        let at: Vec<f64> = ends
            .map(|p| [0, 1, 2].map(|i| p[i].as_f64().unwrap()))
            .filter(|p| (p[2] - z).abs() < 1e-6 && p[0].hypot(p[1]) > 2.5)
            .map(|p| (p[1].atan2(p[0]).to_degrees() + 0.01).rem_euclid(90.0) - 0.01)
            .collect();
        assert!(at.len() >= 4 && at.iter().all(|a| (a - at[0]).abs() < 1e-3), "{z}: {at:?}");
        at[0]
    }

    /// A twist at a rate: 4 deg for each mm of a bar from z 0 to 30, whose corners stand at 45 deg.
    /// The turn is nothing where `zero_at` or a picked `zero` says, also with an ease, a formula and
    /// insets, and goes on at the same rate where the bar grows. Limits stand in for its ends.
    #[test]
    fn body_twist_at_a_rate_turns_from_its_zero() {
        let bar = || {
            let mut s = Session::new(solidcraft_doc::Document::new("test"));
            run(&mut s, "parameters.add", json!({"name": "H", "expression": "30 mm"}));
            run(&mut s, "construct.plane", json!({"refs": [{"plane": "XY"}], "with": {"offset": "10 mm", "name": "Low"}}));
            run(&mut s, "solid.box", json!({"corner": [-2, -2, 0], "length": 4, "width": 4, "height": "H", "body_name": "Bar"}));
            s
        };
        let near = |a: f64, b: f64| ((a - b + 45.0).rem_euclid(90.0) - 45.0).abs() < 1e-2;
        // What is asked for besides the rate, and how far the bar's two ends then turn.
        for (more, low, high) in [
            (json!({}), 0.0, 120.0),
            (json!({"zero_at": 50}), -60.0, 60.0),
            (json!({"zero_at": 100}), -120.0, 0.0),
            (json!({"zero": {"plane": "Low"}}), -40.0, 80.0),
            (json!({"zero_at": 50, "start_continuity": "g2", "end_continuity": "g2"}), -60.0, 60.0),
            (json!({"zero_at": 50, "formula": "u^2"}), -30.0, 90.0),
            (json!({"zero_at": 50, "range": {"start": 5, "end": 10}}), -30.0, 30.0),
            // Before the range the count goes on at the rate: 10 mm from the plane to its start.
            (json!({"zero": {"plane": "XY"}, "range": {"start": 10}}), 40.0, 120.0),
            (json!({"first_limit": {"plane": "Low"}}), 0.0, 80.0),
            (json!({"first_limit": {"plane": "Low"}, "range": {"start": 5, "end": 5}}), 0.0, 40.0),
            // Two of them the wrong way round.
            (json!({"first_limit": {"point": [0, 0, 25]}, "second_limit": {"plane": "Low"}}), 0.0, 60.0),
        ] {
            let mut s = bar();
            let mut p = json!({"bodies": ["Bar"], "range": {}, "angle": 40, "per": 10});
            p.as_object_mut().unwrap().extend(more.as_object().unwrap().clone());
            run(&mut s, "body.twist", p);
            let (a, b) = (corner_turn(&mut s, 0.0), corner_turn(&mut s, 30.0));
            assert!(near(a, 45.0 + low) && near(b, 45.0 + high), "{more}: {a} {b}");
            assert!((measure(&s, "Bar").0 - 480.0).abs() < 480.0 * 1e-4, "{more}");
        }
        // It follows the bar, and saves and reads back as it is.
        let mut s = bar();
        run(&mut s, "body.twist", json!({"bodies": ["Bar"], "range": {}, "angle": 40, "per": 10, "zero_at": 50}));
        run(&mut s, "parameters.change", json!({"name": "H", "expression": "35 mm"}));
        assert!(near(corner_turn(&mut s, 0.0), 45.0 - 70.0) && near(corner_turn(&mut s, 35.0), 45.0 + 70.0));
        let kind = &s.doc.features.last().unwrap().kind;
        let saved = serde_json::to_value(kind).unwrap();
        assert_eq!(serde_json::to_value(serde_json::from_value::<solidcraft_doc::FeatureKind>(saved.clone()).unwrap()).unwrap(), saved);

        let mut s = bar();
        for refused in [
            json!({"axis": "Z", "length": 10, "per": 10}),
            json!({"range": {}, "zero_at": 50}),
            json!({"range": {}, "per": 0}),
            json!({"range": {}, "per": 10, "zero_at": 50, "zero": {"plane": "XY"}}),
            json!({"range": {}, "per": 10, "zero": {"plane": "XZ"}}),
            json!({"range": {}, "first_limit": {"plane": "Low"}}),
        ] {
            let mut p = json!({"bodies": ["Bar"], "angle": 40});
            p.as_object_mut().unwrap().extend(refused.as_object().unwrap().clone());
            assert!(s.execute("body.twist", &p).is_err(), "accepted {refused}");
        }
    }

    /// A twist aligned to a line turns the wide side of a 10 x 4 strip along Z parallel to it at an end,
    /// whatever the zero, the ease and the length its angle is given for, and follows it.
    #[test]
    #[allow(clippy::disallowed_methods, reason = "the corners' expected places, by hand")]
    fn body_twist_aligns_to_a_line() {
        let strip = || {
            let mut s = Session::new(solidcraft_doc::Document::new("test"));
            run(&mut s, "parameters.add", json!({"name": "A", "expression": "30 deg"}));
            run(&mut s, "solid.box", json!({"corner": [-5, -2, 0], "length": 10, "width": 4, "height": 30, "body_name": "Bar"}));
            s
        };
        // A corner of the strip stands at this angle from its wide side; the turn is told by the four of
        // them, half a turn apart in pairs.
        let turned = |s: &mut Session, z: f64, by: f64| {
            let edges = run(s, "model.edges", json!({"body": "Bar"}));
            let ends = edges["edges"].as_array().unwrap().iter().flat_map(|e| [e["start"].clone(), e["end"].clone()]);
            let at: Vec<f64> = ends
                .map(|p| [0, 1, 2].map(|i| p[i].as_f64().unwrap()))
                .filter(|p| (p[2] - z).abs() < 1e-6 && p[0].hypot(p[1]) > 5.0)
                .map(|p| p[1].atan2(p[0]).to_degrees())
                .collect();
            let corner = 2.0_f64.atan2(5.0).to_degrees();
            let off = |a: f64, b: f64| ((a - b + 90.0).rem_euclid(180.0) - 90.0).abs();
            assert!(at.len() >= 4 && at.iter().all(|a| off(*a, by + corner).min(off(*a, by - corner)) < 1e-2), "{z} {by}: {at:?}");
        };
        let dir = |deg: f64| [deg.to_radians().cos(), deg.to_radians().sin(), 0.0];
        for (more, z, line, low, high) in [
            (json!({}), 30, 30.0, 0.0, 30.0),
            (json!({}), 30, 120.0, 0.0, -60.0),
            // Past the end the strip has the end's turn.
            (json!({}), 50, 30.0, 0.0, 30.0),
            (json!({"zero_at": 50}), 30, 30.0, -30.0, 30.0),
            (json!({"zero_at": 100}), 0, 30.0, 30.0, 0.0),
            // Between the ends, or at the zero, the end that turns further lines up.
            (json!({}), 15, 30.0, 0.0, 30.0),
            (json!({}), 0, 30.0, 0.0, 30.0),
            (json!({"zero_at": 75}), 20, 60.0, 60.0, -20.0),
            (json!({"formula": "u^2"}), 15, 10.0, 0.0, 10.0),
            (json!({"start_continuity": "g2", "end_continuity": "g2"}), 30, 45.0, 0.0, 45.0),
        ] {
            let mut s = strip();
            let to = json!({"origin": [20, 0, z], "dir": dir(line)});
            let mut p = json!({"bodies": ["Bar"], "axis": "Z", "range": {}, "angle": 90, "per": 100, "align": {"to": to}});
            p.as_object_mut().unwrap().extend(more.as_object().unwrap().clone());
            run(&mut s, "body.twist", p.clone());
            turned(&mut s, 0.0, low);
            turned(&mut s, 30.0, high);
            // Its other side instead: a quarter turn from the wide one.
            let mut s = strip();
            p["align"]["side"] = json!("Y");
            run(&mut s, "body.twist", p);
            let least = |a: f64| 90.0 - (90.0 - a).rem_euclid(180.0);
            turned(&mut s, 30.0, high * least(line - 90.0) / least(line));
        }

        // The edge of another body, which is then turned.
        let mut s = strip();
        run(&mut s, "solid.box", json!({"corner": [20, 0, 30], "length": 30, "width": 5, "height": 5, "body_name": "Next"}));
        run(&mut s, "solid.move", json!({"bodies": ["Next"], "origin": [20, 0, 30], "axis": [0, 0, 1], "angle": "A"}));
        let edge = [20.0 + 15.0 * 30.0_f64.to_radians().cos(), 15.0 * 30.0_f64.to_radians().sin(), 30.0];
        run(&mut s, "body.twist", json!({"bodies": ["Bar"], "axis": "Z", "range": {}, "angle": 90, "per": 100, "align": {"to": {"edge": edge}}}));
        turned(&mut s, 30.0, 30.0);
        run(&mut s, "parameters.change", json!({"name": "A", "expression": "50 deg"}));
        turned(&mut s, 30.0, 50.0);
        let kind = &s.doc.features.last().unwrap().kind;
        let saved = serde_json::to_value(kind).unwrap();
        assert_eq!(serde_json::to_value(serde_json::from_value::<solidcraft_doc::FeatureKind>(saved.clone()).unwrap()).unwrap(), saved);

        let x = json!({"origin": [0, 0, 30], "dir": [1, 0, 0]});
        for refused in [
            json!({"axis": "Z", "range": {}, "align": {"to": x}}),
            json!({"range": {}, "per": 10, "align": {"to": x}}),
            json!({"axis": "Z", "range": {}, "per": 10, "align": {}}),
            json!({"axis": "Z", "range": {}, "per": 10, "align": {"to": "Z"}}),
            // Neither end turns.
            json!({"axis": "Z", "range": {}, "per": 10, "formula": "0*u", "align": {"to": "Y"}}),
        ] {
            let mut p = json!({"bodies": ["Bar"], "angle": 40});
            p.as_object_mut().unwrap().extend(refused.as_object().unwrap().clone());
            assert!(strip().execute("body.twist", &p).is_err(), "accepted {refused}");
        }
    }

    /// A steady twist about a construction plane: a 4 x 4 bar along Z from 0 to 30, turned an
    /// eighth of a turn for every 10 mm from the plane `Z0` above the XY plane, where it turns by
    /// nothing. With Z0 = 10 the bar's top corners (20 mm from the zero) turn a quarter turn
    /// onto the corners' places again, its bottom ones (10 mm before it) an eighth the other
    /// way, onto the axes; the zero follows the parameter (Z0 = 20 puts an eighth on the top and
    /// a quarter on the bottom), and the sides are never split. A limit at z = 25 stops the top
    /// at an eighth and a half turned; `start` with `zero`, and limits without it, are refused.
    #[test]
    #[allow(clippy::disallowed_methods, reason = "the corners' expected places, by hand")]
    fn body_twist_turns_steadily_about_a_picked_zero() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "parameters.add", json!({"name": "Z0", "expression": "10 mm"}));
        run(&mut s, "construct.plane", json!({"refs": [{"plane": "XY"}], "with": {"offset": "Z0", "name": "Zero"}}));
        run(&mut s, "solid.box", json!({"corner": [-2, -2, 0], "length": 4, "width": 4, "height": 30, "body_name": "Bar"}));
        run(&mut s, "body.twist", json!({"bodies": ["Bar"], "axis": "Z", "zero": {"plane": "Zero"}, "length": 10, "angle": 45, "name": "Twist1"}));
        let r = 2.0 * 2.0_f64.sqrt();
        // The bar's corners on the plane at height `z`, by their angle about Z in degrees.
        let corners = |s: &mut Session, z: f64| -> Vec<f64> {
            let edges = run(s, "model.edges", json!({"body": "Bar"}));
            let mut found: Vec<f64> = Vec::new();
            for e in edges["edges"].as_array().unwrap() {
                for end in ["start", "end"] {
                    let p = &e[end];
                    let (x, y, pz) = (p[0].as_f64().unwrap(), p[1].as_f64().unwrap(), p[2].as_f64().unwrap());
                    // Edges' ends meet to within the fits' rounding, and 0 and 360 are one angle.
                    let deg = y.atan2(x).to_degrees().rem_euclid(360.0);
                    let deg = if 360.0 - deg < 1e-3 { 0.0 } else { deg };
                    if (pz - z).abs() < 1e-6 && (x.hypot(y) - r).abs() < 1e-6 && !found.iter().any(|d| (d - deg).abs() < 1e-3) {
                        found.push(deg);
                    }
                }
            }
            found.sort_by(f64::total_cmp);
            found
        };
        let near = |got: &[f64], want: [f64; 4]| got.len() == 4 && got.iter().zip(want).all(|(g, w)| (g - w).abs() < 1e-3);
        let faces = |s: &mut Session| run(s, "model.faces", json!({"body": "Bar"}))["faces"].as_array().unwrap().len();
        assert_eq!(faces(&mut s), 6);
        // A twist keeps volume; each of the four 4 x 30 sides, turned 135 degrees along its
        // length and not split, is fitted within the 0.005 mm tolerance, which could move the
        // volume by up to 2.4 mm³. The fits land within 0.05 mm³.
        let (v, ..) = measure(&s, "Bar");
        assert!((v - 480.0).abs() < 0.05, "volume {v}");
        assert!(near(&corners(&mut s, 30.0), [45.0, 135.0, 225.0, 315.0]), "{:?}", corners(&mut s, 30.0));
        assert!(near(&corners(&mut s, 0.0), [0.0, 90.0, 180.0, 270.0]), "{:?}", corners(&mut s, 0.0));

        run(&mut s, "parameters.change", json!({"name": "Z0", "expression": "20 mm"}));
        assert_eq!(faces(&mut s), 6);
        assert!(near(&corners(&mut s, 30.0), [0.0, 90.0, 180.0, 270.0]), "{:?}", corners(&mut s, 30.0));
        assert!(near(&corners(&mut s, 0.0), [45.0, 135.0, 225.0, 315.0]), "{:?}", corners(&mut s, 0.0));

        run(&mut s, "edit.undo", json!({}));
        run(&mut s, "edit.undo", json!({}));
        run(
            &mut s,
            "body.twist",
            json!({"bodies": ["Bar"], "axis": "Z", "zero": {"plane": "Zero"}, "first_limit": {"point": [0, 0, 25]}, "length": 10, "angle": 45}),
        );
        // 15 mm past the zero at the limit: 67.5 degrees, held to the top.
        assert!(near(&corners(&mut s, 30.0), [22.5, 112.5, 202.5, 292.5]), "{:?}", corners(&mut s, 30.0));
        assert!(near(&corners(&mut s, 25.0), [22.5, 112.5, 202.5, 292.5]), "{:?}", corners(&mut s, 25.0));

        for bad in [
            json!({"bodies": ["Bar"], "axis": "Z", "zero": {"plane": "Zero"}, "start": 5, "length": 10, "angle": 45}),
            json!({"bodies": ["Bar"], "axis": "Z", "zero": {"plane": "Zero"}, "formula": "u", "length": 10, "angle": 45}),
            json!({"bodies": ["Bar"], "zero": {"plane": "Zero"}, "range": {}, "angle": 45}),
            json!({"bodies": ["Bar"], "axis": "Z", "first_limit": {"point": [0, 0, 25]}, "length": 10, "angle": 45}),
        ] {
            assert!(s.execute("body.twist", &bad).is_err(), "{bad}");
        }
    }
}

//! `body.twist`: twist bodies about an axis, the turn growing over a length: evenly, eased at
//! either end, or as a formula in `u` says. The reply's `note` says how smoothly the twist
//! starts and ends.

use serde_json::Value;
use solidcraft_doc::expr::Kind;
use solidcraft_doc::expr::twist_law::{twist_profile, twist_report};
use solidcraft_doc::kernel::Continuity;
use solidcraft_doc::{AxisRef, BodyName, Expr, FeatureKind};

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
    .contract(&CONTRACT)
    .output(output_schema_for::<FeatureResult>)
    .params(
        "bodies: [body names]; axis: X|Y|Z, a construction axis, {origin?, dir}, {sketch, curve} (a line of a sketch) or {edge: [x,y,z]} (the twist axis, a line); start?: length or expr (where the twist starts, along the axis from its origin; default 0); length: length or expr (how far along the axis it runs); angle: angle or expr (the end's turn, right-handed about the axis; past the end the body turns rigidly by it); tolerance?: length or expr (default 0.005 mm); start_continuity?, end_continuity?: g0|g1|g2 (how smoothly the twist starts and ends: g0 position, an even twist, the default; g1 tangent; g2 curvature); formula?: an expression in u, 0 at the start to 1 at the end, giving the share of `angle` turned there (`u` is the even twist, `(2*u - 1)^3` a cuff); smooth functions only (sin, cos, tan, exp, ln, log, sqrt, sinh, cosh, tanh, atan, asinh, pow, ^); it sets the continuity aside",
    )];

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
    // No profile sketch: a line of a sketch must name its sketch.
    let axis = axis_param(s, 0, p, cmd)?;
    if matches!(axis, AxisRef::SketchLine { sketch: None, .. } | AxisRef::SketchAxis { .. }) {
        return Err(bad(cmd, "`axis` must be X, Y, Z, a construction axis, {origin, dir}, {sketch, curve} or {edge: [x,y,z]}"));
    }
    let start = expr(p, "start").unwrap_or_else(|| Expr::from("0 mm"));
    let length = expr(p, "length").ok_or_else(|| bad(cmd, "`length` is required"))?;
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
    let note = twist_profile(&vals, &continuity, formula.as_deref())
        .ok()
        .zip(solidcraft_doc::expr::eval_with(&angle, &|n| vals.get(n).copied().ok_or_else(|| solidcraft_doc::DocError::Expr(n.into()))).ok())
        .and_then(|(law, a)| a.to_kind(Kind::Angle).ok().map(|a| twist_report(&law, a)));
    let bodies = bodies.into_iter().map(BodyName::from).collect();
    let mut out = add_feature(s, p, FeatureKind::TwistBody { bodies, axis, start, length, angle, tolerance, continuity, formula })?;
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
}

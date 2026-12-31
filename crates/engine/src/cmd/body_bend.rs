//! `body.bend`: bend bodies round an axis line, keeping lengths on a neutral plane parallel to
//! it. The radius is the axis's distance from the plane; the reply's `note` gives it. Up to two
//! limits stop the bend along the part, which runs on straight past them.

use serde_json::{Value, json};
use solidcraft_doc::{AxisRef, BendAmount, BendNeutral, BendPlane, BendRange, BodyName, Expr, FeatureKind};

use super::CommandSpec;
use super::features::{add_feature, axis_param, mirror_plane, sketch_id};
use crate::params::{bad, expr, str_, string_list};
use crate::schema::body_bend::BendBodyParams;
use crate::schema::features::FeatureResult;
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const CONTRACT: TypedContract<BendBodyParams> = TypedContract::new();

pub static COMMANDS: &[CommandSpec] = &[CommandSpec::new("body.bend", "Bend Body", crate::checked!("body.bend", bend_body))
    .icon("body_bend")
    .begins_edit()
    .at("MODEL", "MODIFY")
    .contract(&CONTRACT)
    .output(output_schema_for::<FeatureResult>)
    .params(
        "bodies: [body names]; axis: the bend axis line: X|Y|Z, a construction axis, {origin, dir}, {edge: [x,y,z]} (a straight or round edge), {face: [x,y,z]} (a cylinder, cone or torus) or {curve, sketch} (a circle, arc or line of a sketch; a circle's radius is not used); neutral: the neutral plane, parallel to the axis: XY|XZ|YZ, a construction plane, {origin, normal}, {face: [x,y,z]} or {curve, sketch} (a sketch line: the plane through it along the axis); plane: instead of axis and neutral, a neutral plane set on the bodies' own box, which it follows: {direction?: the way it runs, as axis (default the box's longest side), facing?: first|second, the direction across it the plane faces and the bend goes (default the thinnest), angle or radius: the turn from end to end (0 is flat, below zero the other way) or the plane's radius (or give axis too, parallel to the plane, and it bends round that), offset_1..3?: its point that stays put, from the middle along the first, second and own direction (default 0), tilt_1..3?: its turns about them, 3 first (default 0)}; with plane and neutral, the plane is the one picked, and plane gives only the way it runs along it, from its start to its end, and how far it bends; first_limit?, second_limit?: where the bend stops along the part, each optional and in either order, each square to the way the part runs round the bend: a flat face {face: [x,y,z]} or a plane {plane: XY|name|{origin, normal}}, a line in such a plane ({edge: [x,y,z]}, {sketch, curve} or {axis: name}), or a point it goes through ({vertex|point: [x,y,z]}, {sketch, point} or {construct_point: name}); past a limit the part runs on straight, tangent to the bend. One limit bends from it towards the line the bend leaves in place and on past it; two bend between them and, without a range, must have the axis between them (or level with one), never both on one side. Default: none, the bend runs all the way. With plane or range the first stands in for the bodies' first end along the plane and the second for their last, which range is measured from; range?: {start?, end?}: how far inside the bodies' ends along the plane the bend starts and ends (default 0), past which they run on straight; tolerance?: length or expr (default 0.005 mm). The radius is the axis's distance from the neutral plane, and the bend goes towards the axis; rigid?: [body name | {body, anchor?}] (bodies carried along without being deformed: moved and turned as the deformation moves and turns space at the anchor, a frame as solid.align's from_frame takes one, default the body's centre of mass; never also in bodies)",
    )];

fn bend_body(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "body.bend";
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
    let tolerance = expr(p, "tolerance").unwrap_or_else(|| Expr::from("0.005 mm"));
    let range = match p.get("range").filter(|r| !r.is_null()) {
        Some(r) => {
            let inset = |k: &str| match r.get(k).filter(|v| !v.is_null()) {
                Some(_) => crate::params::req_expr(cmd, r, k),
                None => Ok(Expr::from("0 mm")),
            };
            Some(BendRange { start: inset("start")?, end: inset("end")? })
        }
        None => None,
    };
    let rigid = super::features_more::rigid_param(s, p, cmd, &bodies)?;
    let limit = |key: &str| match p.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(v) => super::construct::geo(s, Some(v), cmd, key).map(Some),
    };
    let (first_limit, second_limit) = (limit("first_limit")?, limit("second_limit")?);
    let given = |k: &str| p.get(k).is_some_and(|v| !v.is_null());
    let plane = p.get("plane").filter(|r| !r.is_null());
    let axis = if plane.is_none() || given("axis") { Some(line_param(s, p, "axis")?) } else { None };
    let neutral = match p.get("neutral").filter(|v| !v.is_null()) {
        None if plane.is_none() => return Err(bad(cmd, "`neutral` is required: the plane whose lengths the bend keeps")),
        None => None,
        Some(v) => Some(neutral_param(s, v)?),
    };
    let bodies: Vec<BodyName> = bodies.into_iter().map(BodyName::from).collect();
    let kind = |axis: AxisRef, neutral: Option<BendNeutral>, placed: Option<BendPlane>| FeatureKind::BendBody {
        bodies: bodies.clone(),
        axis,
        neutral,
        tolerance,
        ring: None,
        placed,
        range,
        first_limit,
        second_limit,
        rigid,
    };
    // Checked here, so a plane that is not parallel to the axis, or a value that makes no bend, is refused
    // in its own words, and the radius it gives is reported.
    let (kind, radius) = match (plane, axis, neutral) {
        (Some(plane), axis, neutral) => {
            let (dir, placed) = plane_param(s, plane, &bodies, axis)?;
            let kind = kind(dir, neutral, Some(placed));
            let radius = solidcraft_doc::bend_placed_radius(&s.doc, &s.model.state(), s.active_component, &kind);
            (kind, radius.map_err(|e| bad(cmd, e.to_string()))?)
        }
        (None, Some(axis), Some(neutral)) => {
            let radius = solidcraft_doc::bend_radius(&s.doc, &s.model.state(), s.active_component, &axis, &neutral);
            (kind(axis, Some(neutral), None), Some(radius.map_err(|e| bad(cmd, e.to_string()))?))
        }
        _ => return Err(bad(cmd, "give either `plane`, or `axis` and `neutral`")),
    };
    let mut out = add_feature(s, p, kind)?;
    if let Some(radius) = radius {
        note_radius(&mut out, radius);
    }
    Ok(out)
}

/// Reads the line `v` keeps in `axis`, named `key` in a refusal. No sketch of its own: a bare name is a
/// construction axis or nothing; a sketch's curve is named with its sketch.
fn line_param(s: &Session, v: &Value, key: &str) -> Result<AxisRef> {
    let cmd = "body.bend";
    let axis = axis_param(s, 0, v, cmd)?;
    if matches!(axis, AxisRef::SketchLine { sketch: None, .. } | AxisRef::SketchAxis { .. }) {
        return Err(bad(cmd, format!("`{key}` must be X, Y, Z, a construction axis, {{origin, dir}}, {{edge|face: [x,y,z]}} or {{curve, sketch}}")));
    }
    Ok(axis)
}

fn neutral_param(s: &mut Session, v: &Value) -> Result<BendNeutral> {
    let cmd = "body.bend";
    if v.get("curve").is_some() {
        let curve = str_(v, "curve").ok_or_else(|| bad(cmd, "`neutral.curve` must be a sketch line id"))?;
        let sketch = sketch_id(s, v.get("sketch"), cmd, "neutral.sketch")?;
        return Ok(BendNeutral::SketchLine { sketch, curve: curve.into() });
    }
    let wrapped = json!({ "plane": v });
    let plane = mirror_plane(s, &wrapped, cmd)?;
    if v.get("face").is_some() {
        super::sketch::face::capture_positions(s, &plane)?;
    }
    Ok(BendNeutral::Plane { plane })
}

/// Reads `plane`, with the `round` axis when one is given instead of an angle or radius. The way it
/// runs and faces is settled here where it is left out, so a later change of the bodies does not turn
/// the bend.
fn plane_param(s: &Session, plane: &Value, bodies: &[BodyName], round: Option<AxisRef>) -> Result<(AxisRef, BendPlane)> {
    let cmd = "body.bend";
    let given = |k: &str| plane.get(k).filter(|v| !v.is_null());
    let names: Vec<&str> = bodies.iter().map(|b| b.0.as_str()).collect();
    let around = solidcraft_doc::bend_ring_box(&s.doc, &s.model.state(), s.active_component, &names).map_err(|e| bad(cmd, e.to_string()))?;
    let size = around.1 - around.0;
    let axis = match given("direction") {
        Some(dir) => line_param(s, &json!({ "axis": dir }), "plane.direction")?,
        None => AxisRef::World { axis: solidcraft_doc::longest_side(size).into() },
    };
    let direction =
        |axis: &AxisRef| solidcraft_doc::bend_direction(&s.doc, &s.model.state(), s.active_component, axis).map_err(|e| bad(cmd, e.to_string()));
    let dir = direction(&axis)?;
    let faces_second = match (given("facing").map(Value::as_str), &round) {
        (None, None) => solidcraft_kernel::services::deform_place::thinnest_is_second(size, dir),
        (None, Some(round)) => solidcraft_kernel::services::deform_place::faces_round(size, dir, direction(round)?, None),
        (Some(Some("first")), _) => false,
        (Some(Some("second")), _) => true,
        (Some(_), _) => return Err(bad(cmd, "`plane.facing` must be first or second")),
    };
    let value = |k: &str, default: &str| match given(k) {
        Some(_) => crate::params::req_expr(cmd, plane, k),
        None => Ok(Expr::from(default)),
    };
    let amount = match (given("angle"), given("radius"), round) {
        (Some(_), None, None) => BendAmount::Angle { angle: value("angle", "")? },
        (None, Some(_), None) => BendAmount::Radius { radius: value("radius", "")? },
        (None, None, Some(axis)) => BendAmount::Axis { axis },
        _ => return Err(bad(cmd, "a bend by `plane` needs one of `plane.angle`, `plane.radius` and `axis`")),
    };
    let plane = BendPlane {
        amount,
        faces_second,
        offset_1: value("offset_1", "0 mm")?,
        offset_2: value("offset_2", "0 mm")?,
        offset_3: value("offset_3", "0 mm")?,
        tilt_1: value("tilt_1", "0 deg")?,
        tilt_2: value("tilt_2", "0 deg")?,
        tilt_3: value("tilt_3", "0 deg")?,
    };
    Ok((axis, plane))
}

fn note_radius(out: &mut Value, radius: f64) {
    if let Some(o) = out.as_object_mut()
        && o.get("note").is_none_or(Value::is_null)
    {
        o.insert("note".into(), Value::String(format!("The neutral radius is {} mm.", solidcraft_doc::expr::round_reported(radius))));
    }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::disallowed_methods)]
    use crate::Session;
    use serde_json::{Value, json};
    use solidcraft_geom::prelude::*;

    fn run(s: &mut Session, c: &str, p: Value) -> Value {
        s.execute(c, &p).unwrap_or_else(|e| panic!("{c}: {e}"))
    }

    /// A 20 x 1.2 x 8 plate on the neutral plane y = 0, bent round the Z-parallel axis through
    /// (0, R): each slice keeps its length on the neutral plane and lies between radii `R` and
    /// `R + 1.2`, so the volume is `20 * 8 * 1.2 * (1 + 1.2 / 2R)` (Pappus: the mean radius over
    /// the neutral one). The radius is the axis's distance from the plane, so the bend follows a
    /// parameter that moves the axis, the reply gives the radius, and undo takes the bend away.
    #[test]
    fn body_bend_wraps_a_plate_and_follows_its_radius() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        let vol = |r: f64| 20.0 * 8.0 * 1.2 * (1.0 + 1.2 / (2.0 * r));
        run(&mut s, "parameters.add", json!({"name": "R", "expression": "30 mm"}));
        run(&mut s, "solid.box", json!({"corner": [0, -1.2, -4], "length": 20, "width": 1.2, "height": 8, "body_name": "Plate"}));
        let out = run(
            &mut s,
            "body.bend",
            json!({"bodies": ["Plate"], "axis": {"origin": [0, "R", 0], "dir": [0, 0, 1]}, "neutral": {"origin": [0, 0, 0], "normal": [0, 1, 0]}, "tolerance": 0.001, "name": "Bend1"}),
        );
        assert_eq!(out["note"], "The neutral radius is 30 mm.", "{out}");
        let m = solidcraft_kernel::measure(&s.model.state().body("Plate").unwrap().body).unwrap();
        // Each fit is within a quarter of the tolerance over about 360 mm² of faces.
        assert!((m.volume - vol(30.0)).abs() < 0.1, "volume {} vs {}", m.volume, vol(30.0));
        // The far end (20 mm along the neutral plane) turns phi = 2/3 rad: the inside face rises to
        // R (1 - cos phi), the outside reaches out to (R + 1.2) sin phi.
        let phi = 20.0_f64 / 30.0;
        assert!((m.bbox.max.y - 30.0 * (1.0 - phi.cos())).abs() < 0.01, "{:?}", m.bbox);
        assert!(m.bbox.min.x.abs() < 1e-6 && (m.bbox.max.x - 31.2 * phi.sin()).abs() < 0.01, "{:?}", m.bbox);

        run(&mut s, "parameters.change", json!({"name": "R", "expression": "45 mm"}));
        let m = solidcraft_kernel::measure(&s.model.state().body("Plate").unwrap().body).unwrap();
        assert!((m.volume - vol(45.0)).abs() < 0.1, "volume {} vs {}", m.volume, vol(45.0));

        run(&mut s, "edit.undo", json!({}));
        run(&mut s, "edit.undo", json!({}));
        let m = solidcraft_kernel::measure(&s.model.state().body("Plate").unwrap().body).unwrap();
        assert!((m.volume - 192.0).abs() < 1e-6 && m.bbox.max.y.abs() < 1e-9, "{:?}", m.bbox);
    }

    fn sizes(s: &Session, body: &str) -> solidcraft_kernel::BodyMeasure {
        solidcraft_kernel::measure(&s.model.state().body(body).unwrap().body).unwrap()
    }

    /// A bend set by a plane follows its body: it runs along the bar's longest side (z) through its
    /// middle and faces the thinnest (x), so after the bar grows from 40 to 60 mm it still bends
    /// evenly about the bar's own middle, towards +x, by the same angle. With the plane `o` off the
    /// middle each slice scales by its mean radius over the neutral one, `(R + o) / R`. A
    /// negative angle bends towards -x, and an angle of 0 leaves the bar as it is.
    #[test]
    fn body_bend_by_a_plane_follows_the_body() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "parameters.add", json!({"name": "L", "expression": "40 mm"}));
        run(&mut s, "parameters.add", json!({"name": "A", "expression": "40 deg"}));
        run(&mut s, "parameters.add", json!({"name": "W", "expression": "10 mm"}));
        run(&mut s, "solid.box", json!({"corner": [0, -10, 0], "length": "W", "width": 20, "height": "L", "body_name": "Bar"}));
        run(&mut s, "body.bend", json!({"bodies": ["Bar"], "plane": {"angle": "A", "offset_1": 3}, "name": "Bend1"}));
        let check = |s: &Session, w: f64, l: f64, deg: f64| {
            let errors: Vec<String> = s.doc.features.iter().filter_map(|f| s.model.result(f.id).and_then(|res| res.error.clone())).collect();
            assert!(errors.is_empty(), "{errors:?}");
            let m = sizes(s, "Bar");
            let volume = w * 20.0 * l * (1.0 + 3.0 * deg.to_radians() / l);
            assert!((m.volume - volume).abs() < 1e-3 * volume, "volume {} vs {volume}", m.volume);
            assert!((m.bbox.min.z + m.bbox.max.z - l).abs() < 0.02, "{:?}", m.bbox);
            assert_eq!((m.bbox.max.x > w + 1.0, m.bbox.min.x < -1.0), (deg > 0.0, deg < 0.0), "{:?}", m.bbox);
        };
        check(&s, 10.0, 40.0, 40.0);
        run(&mut s, "parameters.change", json!({"name": "L", "expression": "60 mm"}));
        check(&s, 10.0, 60.0, 40.0);
        run(&mut s, "parameters.change", json!({"name": "A", "expression": "-40 deg"}));
        check(&s, 10.0, 60.0, -40.0);
        // Wider than it is long and thinnest the other way: both were settled when the bend was made.
        run(&mut s, "parameters.change", json!({"name": "W", "expression": "70 mm"}));
        check(&s, 70.0, 60.0, -40.0);
        run(&mut s, "parameters.change", json!({"name": "A", "expression": "0 deg"}));
        check(&s, 70.0, 60.0, 0.0);
        for plane in [
            json!({}),
            json!({"angle": 10, "radius": 50}),
            json!({"radius": 0}),
            json!({"angle": 10, "direction": "Nope"}),
            json!({"angle": 10, "facing": "up"}),
        ] {
            assert!(s.execute("body.bend", &json!({"bodies": ["Bar"], "plane": plane})).is_err(), "accepted {plane}");
        }
        assert!(s.execute("body.bend", &json!({"bodies": ["Bar"], "axis": "Z", "plane": {"angle": 10}})).is_err(), "axis and plane together");
    }

    /// A 100 x 20 x 2 strip along x, bent 90 degrees between insets of 20 and 50 mm: 30 mm of it turn,
    /// round a radius of 30 / (pi / 2), and the rest runs on straight. The plane's point is on the far
    /// straight part, near the bend or not, which stays where it was while the near end comes up, or on
    /// the near one, and the far end does. The range follows
    /// the strip's length, and the axis and neutral plane of the same bend take the same range, but
    /// only with the axis over it.
    #[test]
    fn body_bend_between_insets_runs_on_straight() {
        let r = 30.0 / std::f64::consts::FRAC_PI_2;
        let strip = |l: f64| {
            let mut s = Session::new(solidcraft_doc::Document::new("test"));
            run(&mut s, "parameters.add", json!({"name": "L", "expression": format!("{l} mm")}));
            run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": "L", "width": 20, "height": 2, "body_name": "Strip"}));
            s
        };
        let ok = |s: &Session| {
            let errors: Vec<String> = s.doc.features.iter().filter_map(|f| s.model.result(f.id).and_then(|res| res.error.clone())).collect();
            assert!(errors.is_empty(), "{errors:?}");
        };
        let near = |a: f64, b: f64| (a - b).abs() < 0.02;
        for (offset, still) in [("10 mm", 50.0), ("40 mm", 50.0), ("-45 mm", 20.0)] {
            let mut s = strip(100.0);
            run(
                &mut s,
                "body.bend",
                json!({"bodies": ["Strip"], "plane": {"angle": 90, "offset_3": offset}, "range": {"start": 20, "end": 50}, "name": "B"}),
            );
            let m = sizes(&s, "Strip");
            // The neutral plane runs through the middle, so the strip keeps its volume.
            assert!(near(m.volume, 4000.0), "{offset}: {}", m.volume);
            // The straight parts are 20 and 50 long. Turned up they are square to the one that stays put.
            let (up, still_at) = if still > 40.0 { (20.0, (m.bbox.max.x, 100.0)) } else { (50.0, (m.bbox.min.x, 0.0)) };
            assert!(near(still_at.0, still_at.1), "{offset}: {:?}", m.bbox);
            assert!(near(m.bbox.max.z, 1.0 + r + up) && near(m.bbox.min.z, 0.0), "{offset}: {:?}", m.bbox);
            let reach = if still > 40.0 { 50.0 + r + 1.0 } else { 20.0 + r + 1.0 };
            assert!(near(m.bbox.max.x - m.bbox.min.x, reach), "{offset}: {:?}", m.bbox);
            // 10 mm longer: the bend turns as far over 40 mm.
            run(&mut s, "parameters.change", json!({"name": "L", "expression": "110 mm"}));
            ok(&s);
            assert!(near(sizes(&s, "Strip").bbox.max.z, 1.0 + 40.0 / std::f64::consts::FRAC_PI_2 + up), "{offset}: {:?}", sizes(&s, "Strip").bbox);
        }
        // By the axis over the strip's 30 mm mark: 10 mm turn to its left and 20 to its right.
        let explicit = |x: f64| json!({"bodies": ["Strip"], "axis": {"origin": [x, 0, 1.0 + r], "dir": [0, -1, 0]}, "neutral": {"origin": [0, 0, 1], "normal": [0, 0, 1]}, "range": {"start": 20, "end": 50}});
        let mut s = strip(100.0);
        // Which end is the start depends on the axis's direction: here the way the bend runs is +x.
        run(&mut s, "body.bend", explicit(30.0));
        ok(&s);
        assert!(near(sizes(&s, "Strip").volume, 4000.0));
        let e = strip(100.0).execute("body.bend", &explicit(80.0)).unwrap_err().to_string();
        assert!(e.contains("axis must lie between them"), "{e}");
        for range in [json!({"start": 60, "end": 60}), json!({"start": "Nope"})] {
            let p = json!({"bodies": ["Strip"], "plane": {"angle": 10}, "range": range});
            assert!(strip(100.0).execute("body.bend", &p).is_err(), "accepted {range}");
        }
    }

    /// A 100 x 20 x 2 strip along x bent by its whole range of angles: the turn reaches 355
    /// degrees, a nearly closed hoop whose radius is the strip's length over the turn, and a full
    /// turn is refused. By `radius` the same bend comes out, whichever the length.
    #[test]
    fn body_bend_by_angle_and_radius_agree() {
        for deg in [1.0_f64, 90.0, 180.0, 270.0, 355.0] {
            let radius = 100.0 / deg.to_radians();
            let boxes: Vec<_> = [json!({"angle": deg}), json!({"radius": radius})]
                .into_iter()
                .map(|plane| {
                    let mut s = Session::new(solidcraft_doc::Document::new("test"));
                    run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 100, "width": 20, "height": 2, "body_name": "Strip"}));
                    run(&mut s, "body.bend", json!({"bodies": ["Strip"], "plane": plane}));
                    let m = sizes(&s, "Strip");
                    assert!((m.volume - 4000.0).abs() < 4.0, "{deg}: {}", m.volume);
                    m.bbox
                })
                .collect();
            let [a, b] = &boxes[..] else { panic!("two") };
            assert!((a.min - b.min).length() < 1e-3 && (a.max - b.max).length() < 1e-3, "{deg}: {a:?} {b:?}");
            // Its middle stays, its underside there at z = 0, and it bends up, thinnest along z.
            assert!(a.min.z.abs() < 0.02, "{deg}: {a:?}");
            if deg >= 180.0 {
                let half = 0.5 * deg.to_radians();
                // At a half turn the ends stand upright: inside and outside end as high.
                let top = 1.0 + radius - (radius + 1.0) * half.cos();
                assert!((a.max.z - top).abs() < 0.05, "{deg}: {a:?} against {top}");
            }
        }
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 100, "width": 20, "height": 2, "body_name": "Strip"}));
        assert!(s.execute("body.bend", &json!({"bodies": ["Strip"], "plane": {"angle": 360}})).is_err());
    }

    /// A quarter turn about the strip's length makes it bend sideways, and one about the plane's own
    /// normal makes it bend across its width: each the bend its facing or direction gives.
    #[test]
    fn body_bend_turned_a_quarter_is_the_bend_the_other_way() {
        let bent = |plane: Value| {
            let mut s = Session::new(solidcraft_doc::Document::new("test"));
            run(&mut s, "solid.box", json!({"corner": [-50, -10, -1], "length": 100, "width": 20, "height": 2, "body_name": "Strip"}));
            run(&mut s, "body.bend", json!({"bodies": ["Strip"], "plane": plane}));
            sizes(&s, "Strip").bbox
        };
        let same = |a: Value, b: Value| {
            let (p, q) = (bent(a.clone()), bent(b.clone()));
            assert!((p.min - q.min).length() < 0.02 && (p.max - q.max).length() < 0.02, "{a} {p:?}, {b} {q:?}");
        };
        // From facing Z about X back to -Y, and on to +Y.
        same(json!({"angle": 40, "tilt_3": 90}), json!({"angle": -40, "facing": "first"}));
        same(json!({"angle": 40, "tilt_3": -90}), json!({"angle": 40, "facing": "first"}));
        same(json!({"radius": 30, "tilt_2": 90}), json!({"radius": 30, "direction": "Y", "facing": "first"}));
    }

    /// A design saved with a ring keeps its bend.
    #[test]
    fn a_bend_saved_with_a_ring_still_bends() {
        let old = json!({"type": "bend_body", "bodies": ["Bar"], "axis": {"type": "world", "axis": "Z"}, "tolerance": "0.005 mm",
            "ring": {"position": "5 mm", "distance": "60 mm", "offset": "4 mm", "turn": "90 deg"}});
        let old: solidcraft_doc::FeatureKind = serde_json::from_value(old).unwrap();
        let bent = |by: &dyn Fn(&mut Session)| {
            let mut s = Session::new(solidcraft_doc::Document::new("test"));
            run(&mut s, "solid.box", json!({"corner": [-10, -10, 0], "length": 20, "width": 20, "height": 40, "body_name": "Bar"}));
            by(&mut s);
            sizes(&s, "Bar").bbox
        };
        let ring = bent(&|s| {
            crate::cmd::features::add_feature(s, &json!({}), old.clone()).unwrap();
        });
        // Along Z the ring's first and second directions are X and Y: a quarter turn faces Y.
        let plane = bent(&|s| {
            run(s, "body.bend", json!({"bodies": ["Bar"], "plane": {"radius": 56, "facing": "second", "offset_2": 4, "offset_3": 5}}));
        });
        assert!((ring.min - plane.min).length() < 0.01 && (ring.max - plane.max).length() < 0.01, "{ring:?} {plane:?}");
    }

    /// A sketch attaches to the far end of the bent plate (turned by phi = 20/R about the axis)
    /// and follows it: a 0.5 mm circle at the end's middle cuts a 2 mm hole out of the plate's
    /// bent volume, and after R becomes 45 the sketch lies on the end's new plane, the one through
    /// the axis at phi = 20/45. (Within that plane a sketch attached by a face's history keeps the
    /// plane's own frame, as on a Revolve's end face whose angle changes, so only the plane is
    /// checked there.)
    #[test]
    fn body_bend_faces_keep_their_names_for_sketches() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        let hole = std::f64::consts::PI * 0.25 * 2.0;
        let vol = |r: f64| 20.0 * 8.0 * 1.2 * (1.0 + 1.2 / (2.0 * r)) - hole;
        run(&mut s, "parameters.add", json!({"name": "R", "expression": "30 mm"}));
        run(&mut s, "solid.box", json!({"corner": [0, -1.2, -4], "length": 20, "width": 1.2, "height": 8, "body_name": "Plate"}));
        run(
            &mut s,
            "body.bend",
            json!({"bodies": ["Plate"], "axis": {"origin": [0, "R", 0], "dir": [0, 0, 1]}, "neutral": {"origin": [0, 0, 0], "normal": [0, 1, 0]}, "tolerance": 0.001, "name": "Bend1"}),
        );
        // the end face's middle, at radius R + 0.6 from the axis, turned phi from the start
        let phi = 20.0_f64 / 30.0;
        let end = [30.6 * phi.sin(), 30.0 - 30.6 * phi.cos(), 0.0];
        run(&mut s, "sketch.create", json!({"plane": {"face": end}, "name": "OnEnd"}));
        // the end's middle in the sketch's own coordinates
        let r = run(&mut s, "sketch.inspect", json!({}));
        let v = |key: &str| -> [f64; 3] {
            let a = r["plane"][key].as_array().unwrap_or_else(|| panic!("plane.{key}: {r}"));
            [0, 1, 2].map(|i| a[i].as_f64().unwrap())
        };
        let (o, x, y) = (v("origin"), v("x_dir"), v("y_dir"));
        let d = [end[0] - o[0], end[1] - o[1], end[2] - o[2]];
        let dot = |a: [f64; 3]| a[0] * d[0] + a[1] * d[1] + a[2] * d[2];
        run(&mut s, "sketch.circle.center", json!({"center": [dot(x), dot(y)], "radius": 0.5}));
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "solid.extrude", json!({"sketch": "OnEnd", "distance": 2, "operation": "cut", "direction": "negative", "name": "Hole"}));
        let m = solidcraft_kernel::measure(&s.model.state().body("Plate").unwrap().body).unwrap();
        assert!((m.volume - vol(30.0)).abs() < 0.1, "volume {} vs {}", m.volume, vol(30.0));
        run(&mut s, "parameters.change", json!({"name": "R", "expression": "45 mm"}));
        let errors: Vec<String> = s.doc.features.iter().filter_map(|f| s.model.result(f.id).and_then(|res| res.error.clone())).collect();
        assert!(errors.is_empty(), "{errors:?}");
        // the end's plane holds the axis (0, 45) and the direction (sin phi, -cos phi)
        let phi = 20.0_f64 / 45.0;
        let n = [phi.cos(), phi.sin(), 0.0];
        let r = run(&mut s, "sketch.inspect", json!({"sketch": "OnEnd"}));
        let v = |key: &str| -> [f64; 3] { [0, 1, 2].map(|i| r["plane"][key][i].as_f64().unwrap_or(f64::NAN)) };
        let (o, x, y) = (v("origin"), v("x_dir"), v("y_dir"));
        let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        assert!(dot([o[0], o[1] - 45.0, o[2]], n).abs() < 1e-6, "{r}");
        assert!(dot(x, n).abs() < 1e-9 && dot(y, n).abs() < 1e-9, "{r}");
    }

    /// The same plate bent by a sketch: a circle of diameter 10 centred at (0, 30) on XY gives
    /// the axis (its own radius is not used) and a line along y = 0 gives the neutral plane, so
    /// the bend is the one of radius 30. Moving the circle moves the axis and so the radius.
    #[test]
    fn body_bend_takes_its_axis_from_a_circle_and_its_plane_from_a_line() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        let vol = |r: f64| 20.0 * 8.0 * 1.2 * (1.0 + 1.2 / (2.0 * r));
        run(&mut s, "solid.box", json!({"corner": [0, -1.2, -4], "length": 20, "width": 1.2, "height": 8, "body_name": "Plate"}));
        run(&mut s, "sketch.create", json!({"plane": "XY", "name": "Wrap"}));
        let circle = run(&mut s, "sketch.circle.center", json!({"center": [0, 30], "diameter": 10}));
        let circle = circle["created"]["curves"][0].as_str().unwrap().to_string();
        let line = run(&mut s, "sketch.line", json!({"points": [[-5, 0], [25, 0]]}));
        let line = line["created"]["curves"][0].as_str().unwrap().to_string();
        run(&mut s, "sketch.finish", json!({}));
        let out = run(
            &mut s,
            "body.bend",
            json!({"bodies": ["Plate"], "axis": {"curve": circle, "sketch": "Wrap"}, "neutral": {"curve": line, "sketch": "Wrap"}, "tolerance": 0.001, "name": "Bend1"}),
        );
        assert_eq!(out["note"], "The neutral radius is 30 mm.", "{out}");
        let m = solidcraft_kernel::measure(&s.model.state().body("Plate").unwrap().body).unwrap();
        assert!((m.volume - vol(30.0)).abs() < 0.1, "volume {} vs {}", m.volume, vol(30.0));
        let feature = run(&mut s, "timeline.inspect", json!({"feature": "Bend1"}));
        assert_eq!(feature["definition"]["neutral"]["type"], "sketch_line", "{feature}");
    }

    /// A washer from a sketch (circles of diameter 20 and 5 on XZ, extruded 5 mm to +y), bent
    /// round the Z-parallel axis through (0, -30), with its sketch-plane face (y = 0) as the
    /// neutral plane. The sketch's plane faces are trimmed by circles that reach the edges of
    /// their trims' box, and their trims could not be certified when only that box was refitted;
    /// at 1e-4 the outer side's certificate ran out of cells, then its trim's ran out of depth at
    /// the seam. Every slice lies `y` outside the neutral plane, so the volume is the flat one
    /// times the mean `(30 + y) / 30`, `1 + 2.5 / 30`; the outside face (radius 35) reaches out to
    /// `35 sin(10 / 30)`. A bend given no tolerance keeps the default, 0.005 mm, in its feature.
    #[test]
    fn body_bend_bends_a_sketched_washer_by_its_face() {
        let exact = std::f64::consts::PI * (100.0 - 6.25) * 5.0 * (1.0 + 2.5 / 30.0);
        for tolerance in [None, Some(0.001), Some(0.0001)] {
            let mut s = Session::new(solidcraft_doc::Document::new("test"));
            run(&mut s, "sketch.create", json!({"plane": "XZ"}));
            run(&mut s, "sketch.circle.center", json!({"center": [0, 0], "diameter": 20}));
            run(&mut s, "sketch.circle.center", json!({"center": [0, 0], "diameter": 5}));
            run(&mut s, "sketch.finish", json!({}));
            run(&mut s, "solid.extrude", json!({"distance": 5, "body_name": "Washer"}));
            let mut bend =
                json!({"bodies": ["Washer"], "axis": {"origin": [0, -30, 0], "dir": [0, 0, 1]}, "neutral": {"face": [0, 0, 6]}, "name": "Bend1"});
            if let Some(t) = tolerance {
                bend["tolerance"] = json!(t);
            }
            run(&mut s, "body.bend", bend);
            if tolerance.is_none() {
                let feature = run(&mut s, "timeline.inspect", json!({"feature": "Bend1"}));
                assert_eq!(feature["definition"]["tolerance"], json!("0.005 mm"), "{feature}");
            }
            let tolerance = tolerance.unwrap_or(0.005);
            let m = solidcraft_kernel::measure(&s.model.state().body("Washer").unwrap().body).unwrap();
            assert!((m.volume - exact).abs() < 0.01, "at {tolerance}: volume {} vs {exact}", m.volume);
            let reach = 35.0 * (10.0_f64 / 30.0).sin();
            assert!((m.bbox.max.x - reach).abs() < 0.01 && (m.bbox.min.x + reach).abs() < 0.01, "at {tolerance}: {:?}", m.bbox);
        }
    }

    /// A closed spline profile sketched on YZ and extruded 20 mm along x, the direction the bend
    /// wraps: every slice square to x turns rigidly, so the extrusion's side bends exactly to the
    /// profile swept round the axis and its ends turn as planes. A bend's volume is the flat one
    /// times `(R - d) / R` at the centroid's depth `d` (here its `y`), so with every face exact
    /// the volume matches to rounding even at a loose 0.05 mm tolerance, where a fitted side
    /// would be off by far more.
    #[test]
    fn body_bend_bends_a_profile_extruded_along_the_bend_exactly() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "sketch.create", json!({"plane": "YZ"}));
        run(&mut s, "sketch.spline.fit_point", json!({"points": [[-1.5, -0.4], [0.5, -1.2], [1.6, 0.3], [0.2, 1.1], [-1.1, 0.8]], "periodic": true}));
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "solid.extrude", json!({"distance": 20, "body_name": "Bar"}));
        let flat = run(&mut s, "inspect.measure", json!({}));
        let body = &flat["bodies"][0];
        let (volume, centroid_y) = (body["volume_mm3"].as_f64().unwrap(), body["center_of_mass"][1].as_f64().unwrap());
        run(
            &mut s,
            "body.bend",
            json!({"bodies": ["Bar"], "axis": {"origin": [0, 30, 0], "dir": [0, 0, 1]}, "neutral": "XZ", "tolerance": 0.05, "name": "Bend1"}),
        );
        let exact = volume * (30.0 - centroid_y) / 30.0;
        let m = solidcraft_kernel::measure(&s.model.state().body("Bar").unwrap().body).unwrap();
        assert!((m.volume - exact).abs() < 1e-6 * exact, "volume {} vs {exact} (flat {volume}, centroid y {centroid_y})", m.volume);
    }

    #[test]
    fn body_bend_refuses_bad_params() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [0, -1, -4], "length": 20, "width": 1, "height": 8, "body_name": "Plate"}));
        run(&mut s, "sketch.create", json!({"plane": "XY", "name": "Wrap"}));
        let line = run(&mut s, "sketch.line", json!({"points": [[0, 0], [0, 10]]}));
        let line = line["created"]["curves"][0].as_str().unwrap().to_string();
        run(&mut s, "sketch.finish", json!({}));
        let plane = json!({"origin": [0, 0, 0], "normal": [0, 1, 0]});
        let axis = |r: f64| json!({"origin": [0, r, 0], "dir": [0, 0, 1]});
        for p in [
            json!({"bodies": [], "neutral": plane, "axis": axis(30.0)}),
            json!({"bodies": ["Nope"], "neutral": plane, "axis": axis(30.0)}),
            // no neutral plane, or the old form with a radius
            json!({"bodies": ["Plate"], "axis": axis(30.0)}),
            json!({"bodies": ["Plate"], "plane": plane, "axis": "Z", "radius": 30}),
            // a plane tilted from the axis by a millionth of a degree, or square to it
            json!({"bodies": ["Plate"], "neutral": {"origin": [0, 0, 0], "normal": [0, 1, 1.7e-8]}, "axis": axis(30.0)}),
            json!({"bodies": ["Plate"], "neutral": plane, "axis": "Y"}),
            // the axis in the neutral plane
            json!({"bodies": ["Plate"], "neutral": plane, "axis": "Z"}),
            // a neutral line along the axis (the sketch line runs along y, as the axis does)
            json!({"bodies": ["Plate"], "neutral": {"curve": line, "sketch": "Wrap"}, "axis": {"origin": [5, 0, 0], "dir": [0, 1, 0]}}),
            // a sketch line with no sketch, as an axis or a neutral line
            json!({"bodies": ["Plate"], "neutral": {"curve": line}, "axis": axis(30.0)}),
            json!({"bodies": ["Plate"], "neutral": plane, "axis": line}),
            // tighter than the part: it reaches 1 mm towards an axis 0.5 mm away
            json!({"bodies": ["Plate"], "neutral": plane, "axis": axis(-0.5)}),
            // a full turn: 20 mm at radius 3 is more than 2 pi 3
            json!({"bodies": ["Plate"], "neutral": plane, "axis": axis(3.0)}),
        ] {
            assert!(s.execute("body.bend", &p).is_err(), "accepted {p}");
            assert!(s.model.state().body("Plate").is_some());
        }
    }

    /// A 30 x 1.2 x 8 plate on the neutral plane (x from -10 to 20), bent at radius 30 between
    /// two limit faces on bodies of their own: the end face of a stop at x = -5 and one at x = L,
    /// given the far one first (either order is the same bend).
    /// The stretch between them bends to `len * 8 * 1.2 * (1 + 0.6 / 30)` (the mean radius over
    /// the neutral one), the rest keeps its flat volume, and the far end runs on straight from
    /// the limit, tangent to the bend. Moving the stop with L moves the limit; a bend given no
    /// limits saves none.
    #[test]
    fn body_bend_stops_at_limit_faces_on_other_bodies() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        let r = 30.0;
        let vol = |bent: f64| bent * 8.0 * 1.2 * (1.0 + 0.6 / r) + (30.0 - bent) * 8.0 * 1.2;
        run(&mut s, "parameters.add", json!({"name": "L", "expression": "10 mm"}));
        run(&mut s, "solid.box", json!({"corner": [-10, -1.2, -4], "length": 30, "width": 1.2, "height": 8, "body_name": "Plate"}));
        run(&mut s, "solid.box", json!({"corner": [-6, 2, -4], "length": 1, "width": 1, "height": 1, "body_name": "StopA"}));
        run(&mut s, "solid.box", json!({"corner": ["L", 2, -4], "length": 1, "width": 1, "height": 1, "body_name": "StopB"}));
        run(
            &mut s,
            "body.bend",
            json!({"bodies": ["Plate"], "axis": {"origin": [0, r, 0], "dir": [0, 0, 1]}, "neutral": "XZ",
                "first_limit": {"face": [10, 2.5, -3.5]}, "second_limit": {"face": [-5, 2.5, -3.5]}, "tolerance": 0.001, "name": "Bend1"}),
        );
        let m = solidcraft_kernel::measure(&s.model.state().body("Plate").unwrap().body).unwrap();
        assert!((m.volume - vol(15.0)).abs() < 0.1, "volume {} vs {}", m.volume, vol(15.0));
        // The far end's outer corner (depth -1.2), 10 past the limit at x = 10, along the bend's
        // direction there: it reaches furthest in x.
        let far = |e: f64| {
            let (phi, u) = (e / r, 20.0 - e);
            (r + 1.2) * phi.sin() + u * phi.cos()
        };
        assert!((m.bbox.max.x - far(10.0)).abs() < 0.01, "{:?} vs {}", m.bbox, far(10.0));
        // The stops are left as they are.
        let stop = solidcraft_kernel::measure(&s.model.state().body("StopB").unwrap().body).unwrap();
        assert!((stop.volume - 1.0).abs() < 1e-9 && (stop.bbox.min.x - 10.0).abs() < 1e-9, "{:?}", stop.bbox);
        let feature = run(&mut s, "timeline.inspect", json!({"feature": "Bend1"}));
        assert_eq!(feature["definition"]["first_limit"]["type"], "face", "{feature}");
        assert_eq!(feature["definition"]["second_limit"]["type"], "face", "{feature}");

        run(&mut s, "parameters.change", json!({"name": "L", "expression": "13 mm"}));
        let m = solidcraft_kernel::measure(&s.model.state().body("Plate").unwrap().body).unwrap();
        assert!((m.volume - vol(18.0)).abs() < 0.1, "volume {} vs {}", m.volume, vol(18.0));
        assert!((m.bbox.max.x - far(13.0)).abs() < 0.01, "{:?} vs {}", m.bbox, far(13.0));

        run(&mut s, "solid.box", json!({"corner": [-10, -1.2, 10], "length": 30, "width": 1.2, "height": 8, "body_name": "Open"}));
        run(&mut s, "body.bend", json!({"bodies": ["Open"], "axis": {"origin": [0, r, 0], "dir": [0, 0, 1]}, "neutral": "XZ", "name": "Bend2"}));
        let feature = run(&mut s, "timeline.inspect", json!({"feature": "Bend2"}));
        let def = &feature["definition"];
        assert!(def.get("first_limit").is_none() && def.get("second_limit").is_none(), "{feature}");
    }

    /// A limit may be a straight edge square to the part (the plane square to it through the
    /// edge) or a vertex (the plane through it). One limit bends from it towards the line the bend
    /// leaves in place and on past it: limited at x = 10 by a stop's edge, the plate bends from
    /// x = -10 to 10; limited at x = -5 by a stop's vertex, from -5 to 20. Either field may
    /// hold a single limit.
    #[test]
    fn body_bend_stops_at_an_edge_or_a_vertex() {
        let r = 30.0;
        let vol = |bent: f64| bent * 8.0 * 1.2 * (1.0 + 0.6 / r) + (30.0 - bent) * 8.0 * 1.2;
        for (key, limit, bent) in [("first_limit", json!({"edge": [10, 2, -3.5]}), 20.0), ("second_limit", json!({"vertex": [-5, 2, -4]}), 25.0)] {
            let mut s = Session::new(solidcraft_doc::Document::new("test"));
            run(&mut s, "solid.box", json!({"corner": [-10, -1.2, -4], "length": 30, "width": 1.2, "height": 8, "body_name": "Plate"}));
            run(&mut s, "solid.box", json!({"corner": [10, 2, -4], "length": 1, "width": 1, "height": 1, "body_name": "StopB"}));
            run(&mut s, "solid.box", json!({"corner": [-6, 2, -4], "length": 1, "width": 1, "height": 1, "body_name": "StopA"}));
            let mut bend = json!({"bodies": ["Plate"], "axis": {"origin": [0, r, 0], "dir": [0, 0, 1]}, "neutral": "XZ", "tolerance": 0.001});
            bend[key] = limit.clone();
            run(&mut s, "body.bend", bend);
            let m = solidcraft_kernel::measure(&s.model.state().body("Plate").unwrap().body).unwrap();
            assert!((m.volume - vol(bent)).abs() < 0.1, "{limit}: volume {} vs {}", m.volume, vol(bent));
        }
    }

    // Rigid bodies on the plate of `rigid_session`: its top (y = 0) is the neutral plane, bent
    // to radius 30 round the axis at (0, 30) along z, so the plate's point x along the top
    // lands `x / 30` rad round the bend.

    /// A 30 x 1.2 x 8 plate under y = 0 from x = -10, and a pin (radius 1, 2 tall, up y) on its
    /// top at x = `at` for each `(name, at)`.
    fn rigid_session(pins: &[(&str, f64)]) -> Session {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [-10, -1.2, -4], "length": 30, "width": 1.2, "height": 8, "body_name": "Plate"}));
        for (name, at) in pins {
            run(&mut s, "solid.cylinder", json!({"base": [at, 0, 0], "axis": "Y", "radius": 1, "height": 2, "body_name": name}));
        }
        s
    }

    /// The bend of `rigid_session` with `extra` keys added.
    fn rigid_bend(extra: Value) -> Value {
        let mut p = json!({"bodies": ["Plate"], "axis": {"origin": [0, 30, 0], "dir": [0, 0, 1]}, "neutral": "XZ", "name": "Bend1"});
        for (k, v) in extra.as_object().unwrap() {
            p[k] = v.clone();
        }
        p
    }

    /// Where the bend takes the top's point at `x`, and the top's outward normal there.
    fn bent_top(x: f64) -> ([f64; 3], [f64; 3]) {
        let (sin, cos) = cad_geom::det::sin_cos(x / 30.0);
        ([30.0 * sin, 30.0 - 30.0 * cos, 0.0], [-sin, cos, 0.0])
    }

    fn centre(s: &Session, body: &str) -> [f64; 3] {
        let c = solidcraft_kernel::measure_mass(&s.model.state().body(body).unwrap().body).unwrap().centroid;
        [c.x, c.y, c.z]
    }

    fn gap(s: &mut Session, body: &str, p: [f64; 3]) -> f64 {
        let r = run(s, "inspect.distance_to_body", json!({"body": body, "points": [p]}));
        r["results"][0]["distance_mm"].as_f64().unwrap_or_else(|| panic!("{r}"))
    }

    fn near(a: [f64; 3], b: [f64; 3], tol: f64) -> bool {
        (0..3).all(|i| (a[i] - b[i]).abs() < tol)
    }

    /// A pin anchored at its foot, `at` along the top, stands on the bent top there: its middle
    /// is 1 out along the bent top's normal from where the foot lands.
    fn pin_middle(at: f64) -> [f64; 3] {
        let (foot, up) = bent_top(at);
        [foot[0] + up[0], foot[1] + up[1], foot[2] + up[2]]
    }

    /// Rigid: a pin standing on a plate rides the plate's bend without being bent. The plate's
    /// top (y = 0) is the neutral plane, bent to radius 30 round the axis at (0, 30) along z; the
    /// pin's foot, anchored at its circle, (10, 0, 0), keeps its 10 mm along the plate, so it lands
    /// 1/3 rad round the bend, at (30 sin ⅓, 30 − 30 cos ⅓, 0), and the pin stands out from the
    /// bent top towards the axis; its volume is exactly what it was.
    #[test]
    fn body_bend_carries_a_rigid_pin_on_its_plate() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [-10, -1.2, -4], "length": 30, "width": 1.2, "height": 8, "body_name": "Plate"}));
        run(&mut s, "solid.cylinder", json!({"base": [10, 0, 0], "axis": "Y", "radius": 1, "height": 2, "body_name": "Pin"}));
        let v0 = solidcraft_kernel::measure(&s.model.state().body("Pin").unwrap().body).unwrap().volume;
        let bend = json!({"bodies": ["Plate"], "axis": {"origin": [0, 30, 0], "dir": [0, 0, 1]}, "neutral": "XZ",
            "rigid": [{"body": "Pin", "anchor": {"circle": [11, 0, 0]}}]});
        run(&mut s, "body.bend", bend);
        let v = solidcraft_kernel::measure(&s.model.state().body("Pin").unwrap().body).unwrap().volume;
        assert!((v - v0).abs() < v0 * 1e-9, "the pin keeps its volume: {v} vs {v0}");
        let (sin, cos) = cad_geom::det::sin_cos(1.0 / 3.0);
        let foot = [30.0 * sin, 30.0 - 30.0 * cos, 0.0];
        for body in ["Pin", "Plate"] {
            let r = run(&mut s, "inspect.distance_to_body", json!({"body": body, "points": [foot]}));
            let d = r["results"][0]["distance_mm"].as_f64().unwrap();
            assert!(d.abs() < 1e-6, "the foot is on {body}: {d}");
        }
        // The pin's middle, 1 up its axis, which now points from the bent top at the bend's axis.
        let c = solidcraft_kernel::measure_mass(&s.model.state().body("Pin").unwrap().body).unwrap().centroid;
        let want = [foot[0] - sin, foot[1] + cos, 0.0];
        assert!((c.x - want[0]).abs() < 1e-6 && (c.y - want[1]).abs() < 1e-6 && c.z.abs() < 1e-6, "{c:?} vs {want:?}");
    }

    /// Rigid with limits at x = 0 and x = 6: a pin at x = 3 rides the bend, a third of the way
    /// round its 0.2 rad; a pin at x = 10, past the second limit, rides the straight run on past
    /// it, 4 mm along the bend's end tangent, turned the full 0.2 rad. Both stand on the plate.
    #[test]
    fn body_bend_carries_rigid_pins_inside_and_past_its_limits() {
        let mut s = rigid_session(&[("Inside", 3.0), ("Past", 10.0)]);
        run(
            &mut s,
            "body.bend",
            rigid_bend(json!({"first_limit": {"point": [0, 0, 0]}, "second_limit": {"point": [6, 0, 0]},
            "rigid": [{"body": "Inside", "anchor": {"circle": [4, 0, 0]}}, {"body": "Past", "anchor": {"circle": [11, 0, 0]}}]})),
        );
        let (inside_foot, _) = bent_top(3.0);
        assert!(near(centre(&s, "Inside"), pin_middle(3.0), 1e-6), "{:?}", centre(&s, "Inside"));
        let (end, up) = bent_top(6.0);
        let tangent = [up[1], -up[0], 0.0];
        let foot = [end[0] + 4.0 * tangent[0], end[1] + 4.0 * tangent[1], 0.0];
        let want = [foot[0] + up[0], foot[1] + up[1], 0.0];
        assert!(near(centre(&s, "Past"), want, 1e-6), "{:?} vs {want:?}", centre(&s, "Past"));
        for (body, p) in [("Inside", inside_foot), ("Past", foot)] {
            assert!(gap(&mut s, body, p).abs() < 1e-6 && gap(&mut s, "Plate", p).abs() < 1e-6, "{body}'s foot is on the plate");
        }
    }

    /// An edit that names no rigid bodies, as the Bend window's, keeps the stored ones; `[]` drops
    /// them, and a body now bent is carried no more. A bend set by a plane carries them too. Limits go
    /// when an edit leaves them out.
    #[test]
    fn an_edit_keeps_the_rigid_bodies_it_does_not_name() {
        let mut s = rigid_session(&[("Pin", 10.0)]);
        let limits = json!({"first_limit": {"point": [0, 0, 0]}, "second_limit": {"point": [6, 0, 0]}});
        let mut all = rigid_bend(limits.clone());
        all["rigid"] = json!([{"body": "Pin", "anchor": {"circle": [11, 0, 0]}}]);
        let id = run(&mut s, "body.bend", all)["feature"].clone();
        let kind = |s: &Session| serde_json::to_value(&s.doc.features.iter().find(|f| json!(f.id) == id).unwrap().kind).unwrap();
        let (made, before) = (kind(&s), sizes(&s, "Pin").bbox);
        let edit = |s: &mut Session, params: Value| run(s, "timeline.redefine", json!({"feature": id, "command": "body.bend", "params": params}));
        edit(&mut s, rigid_bend(limits.clone()));
        assert_eq!(kind(&s), made);
        let after = sizes(&s, "Pin").bbox;
        assert!((after.min - before.min).length() < 1e-9 && (after.max - before.max).length() < 1e-9, "{before:?} {after:?}");

        // By a plane on the plate: the limits go, the pin still rides, whole.
        let volume = sizes(&s, "Pin").volume;
        let bodies = rigid_bend(json!({}))["bodies"].clone();
        edit(&mut s, json!({"bodies": bodies, "plane": {"angle": 40}}));
        let by_plane = kind(&s);
        assert_eq!((&by_plane["rigid"], &by_plane["first_limit"]), (&made["rigid"], &Value::Null), "{by_plane}");
        assert!((sizes(&s, "Pin").volume - volume).abs() < 1e-6 * volume);
        assert!((sizes(&s, "Pin").bbox.min - before.min).length() > 1e-3, "the pin did not move with the plate");
        edit(&mut s, json!({"bodies": [bodies[0], "Pin"], "plane": {"angle": 40}}));
        assert_eq!(kind(&s)["rigid"], Value::Null, "bent now, so carried no more");
        edit(&mut s, json!({"bodies": bodies, "plane": {"angle": 40}, "rigid": ["Pin"]}));
        edit(&mut s, json!({"bodies": bodies, "plane": {"angle": 40}, "rigid": []}));
        assert_eq!(kind(&s)["rigid"], Value::Null);
    }

    /// The plane and how far it bends are each set on the bodies or picked, and so is each end, in any
    /// mix: each bends the bar as the same bend given one way throughout.
    #[test]
    fn body_bend_mixes_what_is_placed_and_picked() {
        let bent = |p: Value| {
            let mut s = Session::new(solidcraft_doc::Document::new("test"));
            run(&mut s, "solid.box", json!({"length": 80, "width": 16, "height": 12, "body_name": "Bar"}));
            let mut p = p;
            p["bodies"] = json!(["Bar"]);
            run(&mut s, "body.bend", p);
            sizes(&s, "Bar")
        };
        let same = |p: Value, as_: Value| {
            let (a, b) = (bent(p.clone()), bent(as_));
            let apart = (a.bbox.min - b.bbox.min).length() + (a.bbox.max - b.bbox.max).length();
            assert!(apart < 1e-6 && (a.volume - b.volume).abs() < 1e-6 * b.volume, "{p}: {apart} {} {}", a.volume, b.volume);
        };
        let pin = json!({"origin": [30, 0, 66], "dir": [0, -1, 0]});
        let middle = json!({"origin": [0, 0, 6], "normal": [0, 0, 1]});
        let at = |x: f64| json!({"point": [x, 3, 4]});
        // The plane on the bodies, the axis picked: also one along the bar's thinnest way.
        same(json!({"plane": {}, "axis": pin}), json!({"axis": pin, "neutral": middle}));
        let side = json!({"origin": [30, 90, 0], "dir": [0, 0, 1]});
        same(json!({"plane": {}, "axis": side}), json!({"axis": side, "neutral": {"origin": [0, 8, 0], "normal": [0, 1, 0]}}));
        // The plane picked, either way round, the angle or radius given.
        for normal in [1, -1] {
            let picked = json!({"origin": [0, 0, 6], "normal": [0, 0, normal]});
            for amount in ["angle", "radius"] {
                same(json!({"plane": {amount: 50}, "neutral": picked}), json!({"plane": {amount: 50}}));
            }
        }
        // Ends picked, either or both, and in either order, against the same insets.
        let inset = json!({"plane": {"angle": 50}, "range": {"start": 20, "end": 10}});
        same(json!({"plane": {"angle": 50}, "first_limit": at(20.0), "second_limit": at(70.0)}), inset.clone());
        same(json!({"plane": {"angle": 50}, "first_limit": at(70.0), "second_limit": at(20.0)}), inset.clone());
        same(json!({"plane": {"angle": 50}, "first_limit": at(20.0), "range": {"end": 10}}), inset);
        let inset = json!({"axis": pin, "neutral": middle, "range": {"start": 20, "end": 10}});
        same(json!({"axis": pin, "neutral": middle, "second_limit": at(70.0), "range": {"start": 20}}), inset.clone());
        // With the plane's way along the bar the start is at its first end, whichever way the axis runs.
        for dir in [1, -1] {
            let pin = json!({"origin": [30, 0, 66], "dir": [0, dir, 0]});
            for neutral in [json!(null), middle.clone()] {
                let p = json!({"plane": {}, "axis": pin, "neutral": neutral});
                let with = |more: Value| {
                    let mut p = p.clone();
                    p.as_object_mut().unwrap().extend(more.as_object().unwrap().clone());
                    p
                };
                same(with(json!({"first_limit": at(20.0), "second_limit": at(70.0)})), inset.clone());
                same(with(json!({"first_limit": at(20.0), "range": {"end": 10}})), inset.clone());
                same(with(json!({"range": {"start": 20, "end": 10}})), inset.clone());
            }
        }

        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"length": 80, "width": 16, "height": 12, "body_name": "Bar"}));
        for (p, why) in [
            (json!({"plane": {"angle": 20}, "axis": pin}), "needs one of"),
            (json!({"plane": {}}), "needs one of"),
            (json!({"plane": {"tilt_3": "20 deg"}, "axis": pin}), "parallel"),
            (json!({"plane": {"angle": 20}, "first_limit": {"face": [30, 8, 12]}}), "start or end"),
        ] {
            let mut p = p;
            p["bodies"] = json!(["Bar"]);
            let refused = s.execute("body.bend", &p).map_err(|e| e.to_string());
            assert!(matches!(&refused, Err(e) if e.contains(why)), "{p}: {refused:?}");
        }
    }

    /// Several rigid bodies each follow their own anchor, whatever order they are listed in.
    #[test]
    fn body_bend_carries_several_rigid_bodies_each_by_its_anchor() {
        for order in [["A", "B"], ["B", "A"]] {
            let mut s = rigid_session(&[("A", 5.0), ("B", 15.0)]);
            let foot = |name: &str| if name == "A" { json!([6, 0, 0]) } else { json!([16, 0, 0]) };
            let rigid: Vec<Value> = order.iter().map(|n| json!({"body": n, "anchor": {"circle": foot(n)}})).collect();
            run(&mut s, "body.bend", rigid_bend(json!({"rigid": rigid})));
            assert!(near(centre(&s, "A"), pin_middle(5.0), 1e-6), "{order:?}: {:?}", centre(&s, "A"));
            assert!(near(centre(&s, "B"), pin_middle(15.0), 1e-6), "{order:?}: {:?}", centre(&s, "B"));
        }
    }

    /// A rigid body in another component rides the bend as one in the plate's does; an anchor
    /// in another component than its body is refused, and nothing is added.
    #[test]
    fn body_bend_carries_a_rigid_body_of_another_component() {
        let mut s = rigid_session(&[]);
        run(&mut s, "sketch.create", json!({"plane": "XY", "name": "Marks"}));
        run(&mut s, "sketch.point", json!({"point": [10, 0], "id": "a"}));
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "component.create", json!({"name": "PinPart"}));
        run(&mut s, "solid.cylinder", json!({"base": [10, 0, 0], "axis": "Y", "radius": 1, "height": 2, "body_name": "Pin"}));
        run(&mut s, "component.activate", json!({"component": 0}));
        let features = s.doc.features.len();
        let refused = s.execute("body.bend", &rigid_bend(json!({"rigid": [{"body": "Pin", "anchor": {"sketch": "Marks", "point": "a"}}]})));
        assert!(refused.is_err(), "an anchor in the plate's component for a pin in PinPart");
        assert_eq!(s.doc.features.len(), features, "nothing was added");
        run(&mut s, "body.bend", rigid_bend(json!({"rigid": ["Pin"]})));
        // Unanchored, the pin follows the bend at its centre of mass, (10, 1, 0), on the line through
        // the axis its foot is on, which the bend turns rigidly: it lands as one anchored at its foot.
        assert!(near(centre(&s, "Pin"), pin_middle(10.0), 1e-6), "{:?}", centre(&s, "Pin"));
    }

    /// A design with rigid bodies saves them and opens with them where they were: an anchored one
    /// as {body, anchor}, a plain one as {body}; a design that lists a rigid body by its name
    /// alone opens the same.
    #[test]
    fn rigid_bodies_are_saved_and_open_where_they_were() {
        let mut s = rigid_session(&[("Pin", 10.0), ("Peg", 15.0)]);
        run(&mut s, "body.bend", rigid_bend(json!({"rigid": [{"body": "Pin", "anchor": {"circle": [11, 0, 0]}}, "Peg"]})));
        let (pin, peg) = (centre(&s, "Pin"), centre(&s, "Peg"));
        let text = s.doc.to_json();
        let mut saved: Value = serde_json::from_str(&text).unwrap();
        let bend = saved["features"].as_array_mut().unwrap().iter_mut().find(|f| f["name"] == "Bend1").unwrap();
        let kind = if bend.get("kind").is_some() { &mut bend["kind"] } else { bend };
        assert_eq!(kind["rigid"][0]["body"], "Pin", "{kind}");
        assert!(kind["rigid"][0]["anchor"].is_object(), "{kind}");
        assert_eq!(kind["rigid"][1], json!({"body": "Peg"}), "{kind}");
        kind["rigid"][1] = json!("Peg");
        for design in [text, saved.to_string()] {
            let opened = Session::new(solidcraft_doc::format::read(&design).unwrap());
            assert!(near(centre(&opened, "Pin"), pin, 1e-9) && near(centre(&opened, "Peg"), peg, 1e-9));
        }
    }

    /// Editing the bend's anchor: a sketch point on the same line through the axis as the pin's
    /// foot (inside the pin, at (10, 1.5)) leaves the pin where it was; one 2 mm along, at
    /// (12, 0), makes the pin follow the bend there: it turns 0.4 rad and lands 2 mm back from
    /// that point along the bent top's tangent.
    #[test]
    fn body_bend_edits_its_rigid_anchor() {
        let mut s = rigid_session(&[("Pin", 10.0)]);
        run(&mut s, "sketch.create", json!({"plane": "XY", "name": "Marks"}));
        run(&mut s, "sketch.point", json!({"point": [10, 1.5], "id": "on"}));
        run(&mut s, "sketch.point", json!({"point": [12, 0], "id": "off"}));
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "body.bend", rigid_bend(json!({"rigid": [{"body": "Pin", "anchor": {"circle": [11, 0, 0]}}]})));
        let redefine = |s: &mut Session, point: &str| {
            let params = rigid_bend(json!({"rigid": [{"body": "Pin", "anchor": {"sketch": "Marks", "point": point}}]}));
            run(s, "timeline.redefine", json!({"feature": "Bend1", "command": "body.bend", "params": params}));
        };
        redefine(&mut s, "on");
        assert!(near(centre(&s, "Pin"), pin_middle(10.0), 1e-6), "{:?}", centre(&s, "Pin"));
        redefine(&mut s, "off");
        let (at, up) = bent_top(12.0);
        let tangent = [up[1], -up[0], 0.0];
        let want = [at[0] - 2.0 * tangent[0] + up[0], at[1] - 2.0 * tangent[1] + up[1], 0.0];
        assert!(near(centre(&s, "Pin"), want, 1e-6), "{:?} vs {want:?}", centre(&s, "Pin"));
    }

    /// An anchor on the pin follows the design: the pin placed by a parameter rides the bend to
    /// where the parameter puts it.
    #[test]
    fn a_rigid_anchor_follows_a_parameter() {
        let mut s = rigid_session(&[]);
        run(&mut s, "parameters.add", json!({"name": "X", "expression": "10 mm"}));
        run(&mut s, "solid.cylinder", json!({"base": ["X", 0, 0], "axis": "Y", "radius": 1, "height": 2, "body_name": "Pin"}));
        run(&mut s, "body.bend", rigid_bend(json!({"rigid": [{"body": "Pin", "anchor": {"circle": [11, 0, 0]}}]})));
        assert!(near(centre(&s, "Pin"), pin_middle(10.0), 1e-6), "{:?}", centre(&s, "Pin"));
        run(&mut s, "parameters.change", json!({"name": "X", "expression": "5 mm"}));
        assert!(near(centre(&s, "Pin"), pin_middle(5.0), 1e-6), "{:?}", centre(&s, "Pin"));
    }

    /// An anchor a later feature named: a pin shelled open at its top, anchored at its inside
    /// floor's circle, still rides the bend when the wall thickness changes; its foot and its
    /// inside floor's middle (`T` up its axis) land where the bend takes them.
    #[test]
    fn a_rigid_anchor_on_a_shelled_body_follows_the_shell() {
        let mut s = rigid_session(&[("Pin", 10.0)]);
        run(&mut s, "parameters.add", json!({"name": "T", "expression": "0.2 mm"}));
        run(&mut s, "solid.shell", json!({"faces": [[10, 2, 0.5]], "thickness": "T"}));
        run(&mut s, "body.bend", rigid_bend(json!({"rigid": [{"body": "Pin", "anchor": {"circle": [10.8, 0.2, 0]}}]})));
        let (foot, up) = bent_top(10.0);
        for t in [0.2, 0.4] {
            run(&mut s, "parameters.change", json!({"name": "T", "expression": format!("{t} mm")}));
            let floor = [foot[0] + t * up[0], foot[1] + t * up[1], 0.0];
            for p in [foot, floor] {
                assert!(gap(&mut s, "Pin", p).abs() < 1e-6, "T = {t}: {p:?} is on the pin");
            }
            assert!(gap(&mut s, "Plate", foot).abs() < 1e-6, "T = {t}: the foot is on the plate");
        }
    }

    /// Bend refuses the rigid bodies Twist refuses.
    #[test]
    fn body_bend_refuses_bad_rigid_bodies() {
        let mut s = rigid_session(&[("Pin", 10.0)]);
        for rigid in [
            json!(["Plate"]),
            json!(["Nope"]),
            json!(["Pin", "Pin"]),
            json!([{"anchor": {"circle": [11, 0, 0]}}]),
            json!([{"body": "Pin", "anchor": 3}]),
            json!([{"body": "Pin", "at": [0, 0, 0]}]),
            json!("Pin"),
        ] {
            assert!(s.execute("body.bend", &rigid_bend(json!({"rigid": rigid}))).is_err(), "accepted {rigid}");
        }
        assert_eq!(s.doc.features.len(), 2, "nothing was added");
    }

    /// A limit must be square to the way the part runs round the bend: a face that is slanted
    /// (the stop's top, square to z) or curved is refused, as are a single limit on the line the
    /// bend leaves in place, two at one place, and a limit that is no reference.
    #[test]
    fn body_bend_refuses_bad_limits() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [-10, -1.2, -4], "length": 30, "width": 1.2, "height": 8, "body_name": "Plate"}));
        run(&mut s, "solid.box", json!({"corner": [10, 2, -4], "length": 1, "width": 1, "height": 1, "body_name": "Stop"}));
        run(&mut s, "solid.cylinder", json!({"base": [5, 6, -4], "radius": 1, "height": 3, "body_name": "Pin"}));
        let bend = |limits: Value| {
            let mut p = json!({"bodies": ["Plate"], "axis": {"origin": [0, 30, 0], "dir": [0, 0, 1]}, "neutral": "XZ"});
            for (k, v) in limits.as_object().unwrap() {
                p[k] = v.clone();
            }
            p
        };
        for limits in [
            json!({"first_limit": {"face": [10.5, 2.5, -3]}}),
            json!({"second_limit": {"face": [6, 6, -2]}}),
            json!({"first_limit": {"point": [0, 5, 0]}}),
            json!({"first_limit": {"point": [4, 0, 0]}, "second_limit": {"point": [4, 3, 1]}}),
            json!({"first_limit": 5}),
        ] {
            assert!(s.execute("body.bend", &bend(limits.clone())).is_err(), "accepted {limits}");
            let m = solidcraft_kernel::measure(&s.model.state().body("Plate").unwrap().body).unwrap();
            assert!((m.volume - 288.0).abs() < 1e-6, "{limits}");
        }
    }

    /// A bend saved before the axis line set the radius (its neutral plane under `plane`, with
    /// `flip` and `radius`) reads with no neutral plane, and is refused until picked again.
    #[test]
    fn a_bend_saved_with_a_radius_asks_for_its_plane_again() {
        let old = json!({"type": "bend_body", "bodies": ["Plate"], "plane": {"type": "origin", "name": "XZ"}, "axis": {"type": "world", "axis": "Z"}, "radius": "30 mm", "tolerance": "0.005 mm"});
        let kind: solidcraft_doc::FeatureKind = serde_json::from_value(old).unwrap();
        assert!(matches!(kind, solidcraft_doc::FeatureKind::BendBody { neutral: None, .. }), "{kind:?}");
    }
}

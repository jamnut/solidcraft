//! `body.lattice`: deform bodies by moving points of a lattice fitted round them. The
//! bodies follow the points smoothly.

use serde_json::Value;
use solidcraft_doc::{BodyName, Expr, FeatureKind, LatticeCurve, LatticeMove, LatticePivot, LatticeSelection, SketchId};

use super::CommandSpec;
use super::features::{add_feature, sketch_id};
use crate::params::{bad, expr, string_list};
use crate::schema::body_lattice::LatticeBodyParams;
use crate::schema::features::FeatureResult;
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const CONTRACT: TypedContract<LatticeBodyParams> = TypedContract::new();

pub static COMMANDS: &[CommandSpec] = &[CommandSpec::new("body.lattice", "Curve/Lattice Deform", crate::checked!("body.lattice", lattice_body))
    .begins_edit()
    .at("MODEL", "MODIFY")
    .icon("body_lattice")
    .contract(&CONTRACT)
    .output(output_schema_for::<FeatureResult>)
    .params(
        "bodies: [body names]; counts: [x, y, z] (points of the lattice along X, Y and Z, 4 to 16 each; it is fitted round the bodies' box, which it follows); moves: [{at: [i, j, k], by: [x, y, z]}] (points moved from where they rest: a point's place along each direction from 0, and by how much in mm; the bodies follow the points smoothly); curves?: [{sketch, curve, name?, parent?, pivots: [{at, amount, direction?, hinge?, to_start?, twist?, scale?, scaled?}]}] (open sketch curves that bend the lattice before the moves: parent is the place in this list of the curve it rides on; a pivot sits at 0 to 1 along the curve and turns what is past it by amount degrees, up from the sketch plane at direction 0 and sideways at 90; hinge is the width in mm the turn is made in, without it the turn grows to the curve's end; to_start turns the part before it instead; twist turns the part round the curve by degrees, scale 0.05 to 20 tapers it to that size, in the directions of scaled: [length along the curve, width sideways, height up], by default the last two); selections?: [{name, points: [[i, j, k]]}] (named groups of points kept for later edits; they do not change the shape); tolerance?: length or expr (default 0.01 mm)",
    )];

fn lattice_body(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "body.lattice";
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
    let counts: [u32; 3] =
        p.get("counts").cloned().and_then(|v| serde_json::from_value(v).ok()).ok_or_else(|| bad(cmd, "`counts` must be three whole numbers"))?;
    let moves: Vec<LatticeMove> = match p.get("moves") {
        None | Some(Value::Null) => Vec::new(),
        Some(v) => serde_json::from_value(v.clone()).map_err(|e| bad(cmd, format!("`moves`: {e}")))?,
    };
    let selections: Vec<LatticeSelection> = match p.get("selections") {
        None | Some(Value::Null) => Vec::new(),
        Some(v) => serde_json::from_value(v.clone()).map_err(|e| bad(cmd, format!("`selections`: {e}")))?,
    };
    for (i, s) in selections.iter().enumerate() {
        if s.name.trim().is_empty() || selections[..i].iter().any(|o| o.name == s.name) {
            return Err(bad(cmd, "each of `selections` needs a name of its own"));
        }
        if s.points.iter().any(|at| (0..3).any(|a| at[a] >= counts[a])) {
            return Err(bad(cmd, format!("selection `{}` has a point outside the lattice", s.name)));
        }
    }
    let curves = curves(s, p, cmd)?;
    let guides = solidcraft_doc::lattice_guides(&s.doc, &s.model.state(), s.active_component, &curves).map_err(|e| bad(cmd, e.to_string()))?;
    let names: Vec<&str> = bodies.iter().map(String::as_str).collect();
    let around = solidcraft_doc::bend_ring_box(&s.doc, &s.model.state(), s.active_component, &names).map_err(|e| bad(cmd, e.to_string()))?;
    // Checked here, so the error names the parameter's own fault, not the evaluation's.
    solidcraft_doc::lattice_options(around, counts, &moves, guides, 0.005).map_err(|e| bad(cmd, e.to_string()))?;
    let tolerance = expr(p, "tolerance").unwrap_or_else(|| Expr::from("0.01 mm"));
    let bodies = bodies.into_iter().map(BodyName::from).collect();
    add_feature(s, p, FeatureKind::LatticeBody { bodies, counts, moves, curves, selections, tolerance })
}

fn curves(s: &Session, p: &Value, cmd: &str) -> Result<Vec<LatticeCurve>> {
    let list = match p.get("curves") {
        None | Some(Value::Null) => return Ok(Vec::new()),
        Some(v) => v.as_array().filter(|l| l.len() <= 256).ok_or_else(|| bad(cmd, "`curves` must be a list"))?,
    };
    let name = |c: &Value| c.get("name").and_then(Value::as_str).unwrap_or_default().trim().to_string();
    let names: Vec<String> = list.iter().map(name).filter(|n| !n.is_empty()).collect();
    if names.iter().enumerate().any(|(i, n)| names[..i].contains(n)) {
        return Err(bad(cmd, "`curves`: two have the same `name`"));
    }
    list.iter()
        .map(|c| {
            let curve = c.get("curve").and_then(Value::as_str).ok_or_else(|| bad(cmd, "`curves`: each needs the `curve` of a sketch"))?;
            let parent = match c.get("parent") {
                None | Some(Value::Null) => None,
                Some(v) => {
                    Some(v.as_u64().and_then(|n| u32::try_from(n).ok()).ok_or_else(|| bad(cmd, "`curves`: `parent` must be a place in the list"))?)
                }
            };
            let pivots: Vec<LatticePivot> = match c.get("pivots") {
                None | Some(Value::Null) => Vec::new(),
                Some(v) => serde_json::from_value(v.clone()).map_err(|e| bad(cmd, format!("`curves`: `pivots`: {e}")))?,
            };
            if pivots.iter().any(|v| !(0.0..=1.0).contains(&v.at) || v.hinge.is_some_and(|w| w.is_nan() || w <= 0.0)) {
                return Err(bad(cmd, "`curves`: a pivot's `at` is from 0 to 1, and a `hinge` wider than 0"));
            }
            if pivots.iter().any(|v| !(0.05..=20.0).contains(&v.scale)) {
                return Err(bad(cmd, "`curves`: a pivot's `scale` is from 0.05 to 20"));
            }
            Ok(LatticeCurve {
                sketch: SketchId(sketch_id(s, c.get("sketch"), cmd, "curves.sketch")?),
                curve: curve.into(),
                name: name(c),
                parent,
                pivots,
            })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use crate::Session;
    use serde_json::{Value, json};

    fn run(s: &mut Session, c: &str, p: Value) -> Value {
        s.execute(c, &p).unwrap_or_else(|e| panic!("{c}: {e}"))
    }

    fn measure(s: &Session, body: &str) -> (f64, [f64; 3], [f64; 3]) {
        let m = solidcraft_kernel::measure(&s.model.state().body(body).unwrap().body).unwrap();
        (m.volume, [m.bbox.min.x, m.bbox.min.y, m.bbox.min.z], [m.bbox.max.x, m.bbox.max.y, m.bbox.max.z])
    }

    fn block() -> Session {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "parameters.add", json!({"name": "H", "expression": "10 mm", "unit": "mm"}));
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 20, "width": 20, "height": "H", "body_name": "Block"}));
        s
    }

    /// The whole top layer, 4 x 4 points.
    fn top(by: [f64; 3]) -> Value {
        let at = |i: u32, j: u32| json!({"at": [i, j, 3], "by": by});
        Value::Array((0..16).map(|n| at(n / 4, n % 4)).collect())
    }

    /// Lifting the inner points of the top layer raises the top's middle and leaves the bottom flat;
    /// a sketch still attaches to the bottom, the lattice follows a taller block, and undo takes
    /// the lattice away.
    #[test]
    fn body_lattice_lifts_a_block_and_follows_it() {
        let mut s = block();
        let moves: Vec<Value> = [[1, 1], [1, 2], [2, 1], [2, 2]].iter().map(|[i, j]| json!({"at": [i, j, 3], "by": [0, 0, 4]})).collect();
        run(&mut s, "body.lattice", json!({"bodies": ["Block"], "counts": [4, 4, 4], "moves": moves}));
        let (v, lo, hi) = measure(&s, "Block");
        assert!(v > 4100.0 && hi[2] > 11.5 && hi[2] < 14.0, "{v} {hi:?}");
        assert!(lo[2].abs() < 0.05, "{lo:?}");
        run(&mut s, "parameters.change", json!({"name": "H", "expression": "20 mm"}));
        let (_, _, taller) = measure(&s, "Block");
        assert!((taller[2] - hi[2] - 10.0).abs() < 0.2, "{taller:?} after {hi:?}");
        run(&mut s, "edit.undo", json!({}));
        run(&mut s, "edit.undo", json!({}));
        let (v, ..) = measure(&s, "Block");
        assert!((v - 4000.0).abs() < 1e-6, "{v}");
    }

    /// Every point moved alike moves the block and keeps it exact; none moved leaves it.
    #[test]
    fn body_lattice_moves_as_a_whole() {
        let mut s = block();
        run(&mut s, "body.lattice", json!({"bodies": ["Block"], "counts": [4, 4, 4], "moves": []}));
        assert!((measure(&s, "Block").0 - 4000.0).abs() < 1e-6);
        let all: Vec<Value> = (0..64).map(|n| json!({"at": [n / 16, n / 4 % 4, n % 4], "by": [5, 0, 0]})).collect();
        run(&mut s, "body.lattice", json!({"bodies": ["Block"], "counts": [4, 4, 4], "moves": all}));
        let (v, lo, _) = measure(&s, "Block");
        assert!((v - 4000.0).abs() < 1e-6 && (lo[0] - 5.0).abs() < 1e-6, "{v} {lo:?}");
    }

    /// A sketch line bends the block it runs through, a second line attached to it rides along, a
    /// moved point comes on top, and the bend follows the sketch.
    #[test]
    fn body_lattice_bends_along_sketch_curves() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [0, -5, -2], "length": 60, "width": 10, "height": 4, "body_name": "Bar"}));
        run(&mut s, "parameters.add", json!({"name": "L", "expression": "60 mm", "unit": "mm"}));
        run(&mut s, "sketch.create", json!({"plane": "XY", "name": "Guides"}));
        let mut line =
            |a: [f64; 2], b: [f64; 2]| run(&mut s, "sketch.line", json!({"points": [a, b]}))["created"]["curves"][0].as_str().unwrap().to_string();
        let (trunk, branch) = (line([0.0, 0.0], [60.0, 0.0]), line([50.0, 5.0], [50.0, 0.5]));
        run(&mut s, "sketch.finish", json!({}));
        let p = |amount: f64, direction: f64| {
            json!({"bodies": ["Bar"], "counts": [11, 4, 4], "curves": [
                {"sketch": "Guides", "curve": trunk, "name": "Trunk", "pivots": [{"at": 0.3, "amount": amount, "direction": direction}]},
                {"sketch": "Guides", "curve": branch, "parent": 0}]})
        };
        run(&mut s, "body.lattice", p(60.0, 0.0));
        let (v, lo, hi) = measure(&s, "Bar");
        assert!((v - 2400.0).abs() < 40.0 && hi[2] > 18.0 && hi[0] < 57.0 && lo[2] > -2.1, "{v} {lo:?} {hi:?}");
        run(&mut s, "edit.undo", json!({}));
        run(&mut s, "body.lattice", p(60.0, 90.0));
        let (_, lo, hi) = measure(&s, "Bar");
        assert!(hi[1] > 20.0 && hi[2] < 2.1 && lo[2] > -2.1, "{lo:?} {hi:?}");
        run(&mut s, "edit.undo", json!({}));
        // Twisted and tapered in height only: a quarter turn stands the wide bar on edge at its end.
        let mut turned = p(0.0, 0.0);
        turned["curves"][0]["pivots"][0]["twist"] = json!(90.0);
        run(&mut s, "body.lattice", turned);
        let (_, lo, hi) = measure(&s, "Bar");
        assert!(hi[2] > 4.0 && lo[2] < -4.0 && (hi[0] - 60.0).abs() < 0.2, "{lo:?} {hi:?}");
        run(&mut s, "edit.undo", json!({}));
        let mut thin = p(0.0, 0.0);
        thin["curves"][0]["pivots"][0]["scale"] = json!(0.5);
        thin["curves"][0]["pivots"][0]["scaled"] = json!([false, false, true]);
        run(&mut s, "body.lattice", thin);
        let (v, lo, hi) = measure(&s, "Bar");
        assert!(v < 2100.0 && v > 1900.0 && (hi[1] - lo[1] - 10.0).abs() < 0.1, "{v} {lo:?} {hi:?}");
        for (key, value) in [
            ("pivots", json!([{"at": 0.5, "amount": 5, "scale": 0}])),
            ("parent", json!(1)),
            ("name", json!("Trunk")),
            ("parent", json!(5)),
            ("curve", json!("nope")),
            ("pivots", json!([{"at": 2, "amount": 5}])),
        ] {
            let mut p = p(10.0, 0.0);
            p["curves"][1][key] = value;
            assert!(s.execute("body.lattice", &p).is_err(), "accepted {p}");
        }
    }

    #[test]
    fn body_lattice_refuses_bad_params_and_folds() {
        let mut s = block();
        for p in [
            json!({"bodies": [], "counts": [4, 4, 4], "moves": []}),
            json!({"bodies": ["Nope"], "counts": [4, 4, 4], "moves": []}),
            json!({"bodies": ["Block"], "counts": [3, 4, 4], "moves": []}),
            json!({"bodies": ["Block"], "counts": [4, 4, 17], "moves": []}),
            json!({"bodies": ["Block"], "counts": [4, 4, 4], "moves": [{"at": [4, 0, 0], "by": [0, 0, 1]}]}),
            json!({"bodies": ["Block"], "counts": [4, 4, 4], "moves": [], "tolerance": 0}),
            json!({"bodies": ["Block"], "counts": [4, 4, 4], "selections": [{"name": "A", "points": [[0, 4, 0]]}]}),
            json!({"bodies": ["Block"], "counts": [4, 4, 4], "selections": [{"name": "", "points": []}]}),
            json!({"bodies": ["Block"], "counts": [4, 4, 4], "selections": [{"name": "A", "points": []}, {"name": "A", "points": []}]}),
            // The top pushed through the bottom.
            json!({"bodies": ["Block"], "counts": [4, 4, 4], "moves": top([0.0, 0.0, -30.0])}),
        ] {
            assert!(s.execute("body.lattice", &p).is_err(), "accepted {p}");
            assert!((measure(&s, "Block").0 - 4000.0).abs() < 1e-6, "{p}");
        }
    }
}

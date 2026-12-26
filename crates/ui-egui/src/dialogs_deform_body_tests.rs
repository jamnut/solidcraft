//! Twist, Taper and Bend Body dialogs: the picks and values become
//! the commands, set round the bodies unless an axis is picked, the features they make reopen with their values and picks, and the three sit under MODEL › MODIFY › Deform.

use crate::dialogs::{self, Dialog, Kind};
use crate::scenario::Harness;
use serde_json::{Value, json};
use solidcraft_engine::Sel;
use solidcraft_engine::doc::FeatureKind;
use solidcraft_engine::geom::prelude::*;

/// A 20 × 20 × 40 box from z 0 to 40, named `Bar`, centred on the Z axis.
fn bar() -> Harness {
    let mut h = Harness::new();
    h.app.run("solid.box", json!({"corner": [-10, -10, 0], "length": 20, "width": 20, "height": 40, "body_name": "Bar"})).unwrap();
    h
}

fn dialog(h: &Harness, command: &str, picks: Vec<Vec<Sel>>) -> Dialog {
    let mut d = Dialog::for_command(&h.app, command).expect("a dialog");
    for (input, items) in d.inputs.iter_mut().zip(picks) {
        input.items = items;
    }
    d
}

fn body(name: &str) -> Sel {
    Sel::Body { name: name.into() }
}

fn axis(name: &str) -> Sel {
    Sel::Axis { name: name.into(), feature: None }
}

fn params(h: &Harness, d: &Dialog) -> Value {
    let cmds = dialogs::apply_commands(&h.app, d).expect("commands");
    assert_eq!(cmds.len(), 1, "{cmds:?}");
    let (command, p) = &cmds[0];
    // An edit sends the command's values through timeline.redefine.
    if command == "timeline.redefine" { p["params"].clone() } else { p.clone() }
}

/// With only the body picked, Twist and Taper run along its longest side (Z), through its middle
/// and from end to end.
#[test]
fn twist_and_taper_run_round_the_body_without_an_axis() {
    let h = bar();
    for (command, amount, value) in [("body.twist", "angle", "90 deg"), ("body.taper", "scale", "0.5")] {
        let p = params(&h, &dialog(&h, command, vec![vec![body("Bar")]]));
        assert_eq!(p["bodies"], json!(["Bar"]));
        assert_eq!(p["range"], json!({"direction": "Z", "start": "0 mm", "end": "0 mm"}));
        assert!(p.get("axis").is_none(), "{p}");
        assert_eq!(p[amount], json!(value));
    }
}

/// Each mode has its own values and picks while the dialog is open: Explicit starts from the
/// defaults with no axis, and either comes back as it was left. Only the one shown is sent.
#[test]
fn each_mode_keeps_its_own_values() {
    use crate::dialogs_deform_body::{BendMode, switch_mode};
    let mut h = bar();
    h.app.run("construct.axis.two_points", json!({"a": {"point": [10, 10, 0]}, "b": {"point": [10, 0, 0]}, "name": "Pin"})).unwrap();
    let mut d = dialog(&h, "body.taper", vec![vec![body("Bar")]]);
    let k = bend(&mut d);
    (k.start, k.end, k.scale, k.tolerance) = ("5 mm".into(), "8 mm".into(), "0.7".into(), "0.02 mm".into());
    k.place = ["4 mm", "0 mm", "3 mm", "10 deg", "0 deg", "0 deg"].map(Into::into);
    d.inputs[1].items = vec![axis("Z")];
    d.inputs[2].items = vec![axis("X")];
    let interactive = params(&h, &d);

    switch_mode(&mut d, BendMode::Explicit);
    assert_eq!(d.inputs.iter().map(|i| i.label).collect::<Vec<_>>(), ["Bodies", "Axis", "Scale only along (optional)"]);
    assert!(d.inputs[1].items.is_empty() && d.inputs[2].items.is_empty());
    assert!(dialogs::apply_commands(&h.app, &d).is_err(), "no axis picked, nothing to do");
    d.inputs[1].items = vec![axis("Pin")];
    let p = params(&h, &d);
    assert_eq!((&p["axis"], &p["range"], &p["scale"]), (&json!("Pin"), &json!({"start": "0 mm", "end": "0 mm"}), &json!("0.5")));
    assert!(p.get("direction").is_none_or(Value::is_null), "{p}");
    assert_eq!((&p["bodies"], &p["tolerance"]), (&json!(["Bar"]), &json!("0.02 mm")), "both modes share these");
    bend(&mut d).scale = "0.6".into();
    let explicit = params(&h, &d);

    for _ in 0..2 {
        switch_mode(&mut d, BendMode::Interactive);
        assert_eq!(params(&h, &d), interactive);
        switch_mode(&mut d, BendMode::Explicit);
        assert_eq!(params(&h, &d), explicit);
    }
}

/// A placed axis: moved and tilted from the bar's middle, sent as its placement and kept when the
/// dialog reopens.
#[test]
fn a_placed_axis_reopens_and_keeps_its_place() {
    use crate::dialogs_deform_body::range;
    let mut h = bar();
    h.app.run("parameters.add", json!({"name": "S", "expression": "6 mm"})).unwrap();
    let mut d = dialog(&h, "body.twist", vec![vec![body("Bar")]]);
    assert!(params(&h, &d)["range"].get("placement").is_none());
    let k = bend(&mut d);
    k.angle = "20 deg".into();
    k.place = ["S".into(), "2 mm".into(), "5 mm".into(), "10 deg".into(), String::new(), "0 deg".into()];
    let sent = json!({"offset_1": "S", "offset_2": "2 mm", "offset_3": "5 mm", "tilt_1": "10 deg", "tilt_2": "0 deg"});
    assert_eq!(params(&h, &d)["range"]["placement"], sent);
    let line = |h: &Harness, d: &Dialog| {
        let Kind::DeformBody(k) = &d.kind else { panic!("deform dialog") };
        let g = range(&h.app, k, &d.inputs, &d.extra).expect("a range");
        (g.origin, g.dir)
    };
    let (o, u) = line(&h, &d);
    let (sin, cos) = cad_geom::det::sin_cos(10.0_f64.to_radians());
    assert!(
        (o - cad_values::Vec3::new(6.0, 2.0, 25.0)).length() < 1e-9 && (u - cad_values::Vec3::new(0.0, -sin, cos)).length() < 1e-9,
        "{o:?} {u:?}"
    );
    dialogs::run_dialog(&mut h.app, &d).expect("the twist runs");
    let id = h.app.session.doc.features.last().unwrap().id;
    let d = dialogs::for_feature(&h.app, id, None).expect("twist reopens");
    assert_eq!(params(&h, &d)["range"]["placement"], sent);
}

/// A twist made by the command with a start and a length opens as the same range measured from
/// the bar's ends; a start that reads a parameter goes on reading it.
#[test]
fn a_twist_with_a_start_and_length_opens_as_insets() {
    let mut h = bar();
    h.app.run("parameters.add", json!({"name": "S", "expression": "6 mm"})).unwrap();
    for (start, first, last) in [("10 mm", "10 mm", "18 mm"), ("S", "(S) - (0 mm)", "(40 mm) - (S) - (12 mm)")] {
        h.app.run("body.twist", json!({"bodies": ["Bar"], "axis": "Z", "start": start, "length": "12 mm", "angle": "20 deg"})).unwrap();
        let id = h.app.session.doc.features.last().unwrap().id;
        let d = dialogs::for_feature(&h.app, id, None).expect("twist reopens");
        let Kind::DeformBody(k) = &d.kind else { panic!("deform dialog") };
        assert_eq!((k.start.as_str(), k.end.as_str(), k.mode), (first, last, crate::dialogs_deform_body::BendMode::Explicit));
        assert_eq!(params(&h, &d)["axis"], json!("Z"));
        h.app.run("edit.undo", json!({})).unwrap();
    }
}

#[test]
fn each_dialog_asks_for_what_its_command_needs() {
    let h = bar();
    let no_bodies = dialog(&h, "body.taper", vec![vec![], vec![axis("Z")]]);
    assert!(dialogs::apply_commands(&h.app, &no_bodies).is_err());
    let mut no_axis = dialog(&h, "body.twist", vec![vec![body("Bar")]]);
    no_axis.deform_picks(true, crate::dialogs_deform_body::Op::Twist, true);
    bend(&mut no_axis).mode = crate::dialogs_deform_body::BendMode::Explicit;
    assert!(dialogs::apply_commands(&h.app, &no_axis).is_err());
    let no_bodies = dialog(&h, "body.bend", vec![vec![]]);
    assert!(dialogs::apply_commands(&h.app, &no_bodies).is_err());
}

#[test]
fn the_three_make_their_features_and_reopen_with_their_values() {
    let mut h = bar();
    // Twist over the middle, eased in.
    let mut d = dialog(&h, "body.twist", vec![vec![body("Bar")], vec![axis("Z")]]);
    let Kind::DeformBody(k) = &mut d.kind else { panic!("deform dialog") };
    (k.start, k.end, k.angle, k.ends) = ("10 mm".into(), "12 mm".into(), "45 deg".into(), [1, 0]);
    dialogs::run_dialog(&mut h.app, &d).expect("twist runs");
    // Taper to 0.8 along the whole bar.
    let d = dialog(&h, "body.taper", vec![vec![body("Bar")], vec![axis("Z")]]);
    let Kind::DeformBody(_) = &d.kind else { panic!("deform dialog") };
    let mut d = d;
    if let Kind::DeformBody(k) = &mut d.kind {
        k.scale = "0.8".into();
    }
    dialogs::run_dialog(&mut h.app, &d).expect("taper runs");
    let ids: Vec<(u64, &'static str)> = h
        .app
        .session
        .doc
        .features
        .iter()
        .filter_map(|f| match &f.kind {
            FeatureKind::TwistBody { .. } => Some((f.id, "body.twist")),
            FeatureKind::TaperBody { .. } => Some((f.id, "body.taper")),
            _ => None,
        })
        .collect();
    assert_eq!(ids.iter().map(|(_, c)| *c).collect::<Vec<_>>(), ["body.twist", "body.taper"]);
    let twist = dialogs::for_feature(&h.app, ids[0].0, None).expect("twist reopens");
    let Kind::DeformBody(k) = &twist.kind else { panic!("deform dialog") };
    assert_eq!((k.start.as_str(), k.end.as_str(), k.angle.as_str(), k.ends), ("10 mm", "12 mm", "45 deg", [1, 0]));
    assert_eq!(twist.inputs[0].items, vec![body("Bar")]);
    assert_eq!(twist.inputs[1].items, vec![axis("Z")]);
    let taper = dialogs::for_feature(&h.app, ids[1].0, None).expect("taper reopens");
    let Kind::DeformBody(k) = &taper.kind else { panic!("deform dialog") };
    assert_eq!(k.scale, "0.8");
}

fn bend(d: &mut Dialog) -> &mut crate::dialogs_deform_body::DeformBody {
    let Kind::DeformBody(k) = &mut d.kind else { panic!("deform dialog") };
    k
}

fn frame_of(h: &Harness, d: &Dialog) -> crate::dialogs_deform_body::BendFrame {
    let Kind::DeformBody(k) = &d.kind else { panic!("deform dialog") };
    crate::dialogs_deform_body::bend_frame(&h.app, k, &d.inputs, &d.extra).expect("a bend")
}

/// The same bend: the same axis line, neutral plane and side.
fn same_bend(a: &crate::dialogs_deform_body::BendFrame, b: &crate::dialogs_deform_body::BendFrame) -> bool {
    let near = |v: cad_values::Vec3| v.length() < 1e-5;
    near(a.towards - b.towards) && near(a.axis.cross(b.axis)) && (a.radius - b.radius).abs() < 1e-5 && near((a.origin - b.origin).cross(a.axis))
}

/// Interactive Bend: bent a little to begin with, along the bar's longest side (Z) through its middle and
/// facing X. The command keeps the plane's values, Edit Feature opens on them, and the plane follows
/// the bar when it grows.
#[test]
fn bend_runs_on_its_plane_and_follows_the_body() {
    let mut h = bar();
    let mut d = dialog(&h, "body.bend", vec![vec![body("Bar")]]);
    let p = params(&h, &d);
    assert_eq!(
        p["plane"],
        json!({"direction": "Z", "facing": "first", "angle": "10 deg", "offset_1": "0 mm", "offset_2": "0 mm", "offset_3": "0 mm",
            "tilt_1": "0 deg", "tilt_2": "0 deg", "tilt_3": "0 deg"})
    );
    assert!(p.get("axis").is_none() && p.get("neutral").is_none(), "{p}");
    let k = bend(&mut d);
    let place = ["0 mm", "4 mm", "5 mm", "0 deg", "0 deg", "90 deg"].map(String::from);
    (k.bend, k.place) = ("60 deg".into(), place.clone());
    // Turned a quarter about Z the plane faces +Y.
    let f = frame_of(&h, &d);
    let radius = 40.0 / 60f64.to_radians();
    assert!((f.origin - cad_values::Vec3::new(0.0, 4.0, 25.0)).length() < 1e-9 && (f.radius - radius).abs() < 1e-9, "{f:?}");
    assert!((f.towards - cad_values::Vec3::Y).length() < 1e-9, "{f:?}");
    dialogs::run_dialog(&mut h.app, &d).expect("bend runs");
    let id = h.app.session.doc.features.iter().find(|f| matches!(f.kind, FeatureKind::BendBody { .. })).unwrap().id;
    let old = h.app.session.doc.features[0].id;
    h.app
        .run(
            "timeline.redefine",
            json!({"feature": old, "command": "solid.box", "params": {"corner": [-10, -10, 0], "length": 20, "width": 20, "height": 60, "body_name": "Bar"}}),
        )
        .unwrap();
    // Edit Feature shows the model before the bend: roll back as it does.
    h.app.run("timeline.rollback", json!({"feature": id})).ok();
    let again = dialogs::for_feature(&h.app, id, None).expect("bend reopens");
    let Kind::DeformBody(k) = &again.kind else { panic!("deform dialog") };
    assert_eq!((k.bend.as_str(), &k.place, k.facing, k.by_radius), ("60 deg", &place, Some(false), false));
    assert_eq!(again.inputs[1].items, vec![axis("Z")]);
}

/// A bend saved with a ring, as test builds made it, opens as the plane that bends the same: on each
/// side of the bar, and along each of its directions.
#[test]
fn a_bend_saved_with_a_ring_opens_as_a_plane() {
    use solidcraft_engine::geom::prelude::*;
    for along in ["X", "Y", "Z"] {
        for turn in ["0 deg", "90 deg", "-90 deg", "30 deg"] {
            let mut h = bar();
            let mut d = dialog(&h, "body.bend", vec![vec![body("Bar")], vec![axis(along)]]);
            bend(&mut d).bend = "10 deg".into();
            dialogs::run_dialog(&mut h.app, &d).expect("bend runs");
            let f = std::sync::Arc::make_mut(&mut h.app.session.doc).features.last_mut().unwrap();
            let id = f.id;
            let FeatureKind::BendBody { ring, placed, .. } = &mut f.kind else { panic!("a bend") };
            *placed = None;
            *ring = Some(serde_json::from_value(json!({"position": "5 mm", "distance": "60 mm", "offset": "4 mm", "turn": turn})).unwrap());
            // Before the bend: the plane is placed on the straight bar.
            h.app.run("timeline.step_back", json!({})).unwrap();
            let frame = frame_of(&h, &dialogs::for_feature(&h.app, id, None).expect("bend reopens"));
            let u = match along {
                "X" => cad_values::Vec3::X,
                "Y" => cad_values::Vec3::Y,
                _ => cad_values::Vec3::Z,
            };
            let b = (cad_values::Vec3::new(-10.0, -10.0, 0.0), cad_values::Vec3::new(10.0, 10.0, 40.0));
            let radians = turn.trim_end_matches(" deg").parse::<f64>().unwrap().to_radians();
            let ring = solidcraft_engine::doc::bend_ring(b, u, 5.0, 60.0, 4.0, radians).unwrap();
            assert!(
                (frame.origin - ring.neutral).length() < 1e-5 && (frame.towards - ring.towards).length() < 1e-5,
                "{along} {turn}: {frame:?} {ring:?}"
            );
            assert!((frame.radius - 56.0).abs() < 1e-5, "{along} {turn}: {frame:?}");
        }
    }
}

/// Explicit Bend takes the axis and neutral plane picked, as references, and reopens on them.
#[test]
fn an_explicit_bend_takes_its_picks_and_reopens_on_them() {
    use crate::dialogs_deform_body::{BendMode, deform_mode, switch_mode};
    let mut h = bar();
    h.app.run("construct.axis.two_points", json!({"a": {"point": [50, 0, 20]}, "b": {"point": [50, 10, 20]}, "name": "Pin"})).unwrap();
    let mut d = dialog(&h, "body.bend", vec![vec![body("Bar")]]);
    switch_mode(&mut d, BendMode::Explicit);
    assert_eq!(d.inputs.iter().map(|i| i.label).collect::<Vec<_>>(), ["Bodies", "Axis", "Neutral plane"]);
    d.inputs[1].items = vec![axis("Pin")];
    d.inputs[2].items = vec![Sel::Plane { name: "YZ".into(), feature: None }];
    let f = frame_of(&h, &d);
    assert!((f.radius - 50.0).abs() < 1e-9 && (f.origin - cad_values::Vec3::new(0.0, 0.0, 20.0)).length() < 1e-9, "{f:?}");
    let p = params(&h, &d);
    assert_eq!((&p["axis"], &p["neutral"]), (&json!("Pin"), &json!("YZ")));
    dialogs::run_dialog(&mut h.app, &d).expect("bend runs");
    let id = h.app.session.doc.features.iter().find(|f| matches!(f.kind, FeatureKind::BendBody { .. })).unwrap().id;
    h.app.run("timeline.rollback", json!({"feature": id})).ok();
    let again = dialogs::for_feature(&h.app, id, None).expect("bend reopens");
    assert_eq!(deform_mode(&again), Some(BendMode::Explicit));
    assert!(
        matches!(&again.inputs[1].items[..], [Sel::Axis { .. }]) && matches!(&again.inputs[2].items[..], [Sel::Plane { .. }]),
        "{:?}",
        again.inputs
    );
    assert!(same_bend(&f, &frame_of(&h, &again)));
}

/// Bend's plane and its picked axis and plane are each kept while the other mode is shown.
#[test]
fn a_bend_keeps_its_plane_and_its_picks_apart() {
    use crate::dialogs_deform_body::{BendMode, switch_mode};
    let mut h = bar();
    h.app.run("construct.axis.two_points", json!({"a": {"point": [-45, 0, 12]}, "b": {"point": [-45, 10, 12]}, "name": "Pin"})).unwrap();
    let mut d = dialog(&h, "body.bend", vec![vec![body("Bar")]]);
    let k = bend(&mut d);
    (k.bend, k.place[2], k.place[5]) = ("40 deg".into(), "5 mm".into(), "30 deg".into());
    let set = params(&h, &d);
    switch_mode(&mut d, BendMode::Explicit);
    assert!(dialogs::apply_commands(&h.app, &d).is_err(), "nothing picked");
    d.inputs[1].items = vec![axis("Pin")];
    d.inputs[2].items = vec![Sel::Plane { name: "YZ".into(), feature: None }];
    let picked = params(&h, &d);
    switch_mode(&mut d, BendMode::Interactive);
    assert_eq!(params(&h, &d), set);
    switch_mode(&mut d, BendMode::Explicit);
    assert_eq!(params(&h, &d), picked);
}

#[test]
fn the_three_sit_under_modify_deform() {
    for id in ["body.twist", "body.taper", "body.bend"] {
        let c = solidcraft_engine_app::find_command(id).expect(id);
        assert_eq!(c.icon, id.replace('.', "_"));
    }
}

/// A deformed body keeps its faces' names: a sketch attaches to the twisted bar's top face (it
/// was refused, "this face can't keep an attachment"), and moves with it when the twist changes.
#[test]
fn a_sketch_attaches_to_a_face_of_the_deformed_body() {
    let mut h = bar();
    for (cmd, extra) in [("body.twist", json!({"angle": "30 deg"})), ("body.taper", json!({"scale": "0.8"}))] {
        let mut p = json!({"bodies": ["Bar"], "axis": "Z", "start": "0 mm", "length": "40 mm"});
        p.as_object_mut().unwrap().extend(extra.as_object().unwrap().clone());
        h.app.run(cmd, p).unwrap_or_else(|e| panic!("{cmd}: {e}"));
    }
    h.app.run("sketch.create", json!({"plane": {"face": [0, 0, 40]}, "name": "OnTop"})).expect("a sketch on the deformed top face");
    let side = h.app.run("sketch.create", json!({"plane": {"face": [0, -8, 20]}, "name": "OnSide"}));
    assert!(side.is_err(), "the side is no longer flat: {side:?}");
}

/// A twist over part of the body splits its sides at the range's ends: the pieces are named
/// after the faces they were split from, so the top face and a sketch on it keep their names,
/// also when the range changes afterwards.
#[test]
fn a_sketch_on_a_face_survives_a_twist_over_part_of_the_body() {
    let mut h = bar();
    h.app.run("body.twist", json!({"bodies": ["Bar"], "axis": "Z", "start": "0 mm", "length": "40 mm", "angle": "45 deg"})).unwrap();
    h.app.run("sketch.create", json!({"plane": {"face": [0, 0, 40]}, "name": "OnTop"})).expect("a sketch on the twisted top");
    let twist = h.app.session.doc.features.iter().find(|f| matches!(f.kind, FeatureKind::TwistBody { .. })).unwrap().id;
    for (start, length) in [("0 mm", "30 mm"), ("10 mm", "20 mm")] {
        h.app
            .run(
                "timeline.redefine",
                json!({"feature": twist, "command": "body.twist",
                       "params": {"bodies": ["Bar"], "axis": "Z", "start": start, "length": length, "angle": "45 deg"}}),
            )
            .unwrap();
        let errors: Vec<String> = h.app.session.model.results.iter().filter_map(|r| r.error.clone()).collect();
        assert!(errors.is_empty(), "twist over {start} + {length}: {errors:?}");
        let sketch = h.app.session.doc.features.iter().find(|f| f.name == "OnTop").unwrap().id;
        let status = h.app.session.doc.sketch_face_attachment(sketch, &h.app.session.model);
        assert!(!matches!(status, solidcraft_engine::doc::FaceAttachmentStatus::Lost { .. }), "twist over {start} + {length}: {status:?}");
    }
}

/// Runs the dialog and checks that `map` puts the bar's display mesh where the kernel puts the solid:
/// the same box, within the share `flats` of the same volume, and every normal facing out.
fn fast_matches_kernel(h: &mut Harness, d: &Dialog, map: &impl crate::deform_preview::SliceMap, flats: f64) {
    use cad_values::Vec3;
    let mesh = h.app.session.model.state().body("Bar").unwrap().mesh();
    let (mut lo, mut hi, mut volume, mut turned) = (Vec3::new(1e9, 1e9, 1e9), Vec3::new(-1e9, -1e9, -1e9), 0.0, 0);
    crate::deform_preview::deform_mesh(
        map,
        &mesh,
        |t| {
            let [a, b, c] = t.map(|(p, _)| p);
            volume += a.dot(b.cross(c)) / 6.0;
            let flat = (b - a).cross(c - a);
            if flat.length() > 1e-9 && t.iter().any(|(_, n)| n.dot(flat) <= 0.0) {
                turned += 1;
            }
            for p in [a, b, c] {
                lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
                hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
            }
        },
        |_, _| {},
    );
    dialogs::run_dialog(&mut h.app, d).expect("the deform runs");
    let state = h.app.session.model.state();
    let m = solidcraft_engine::kernel::measure(&state.body("Bar").unwrap().body).unwrap();
    assert_eq!(turned, 0, "every normal faces out");
    assert!((volume - m.volume).abs() < flats * m.volume, "{volume} against {}", m.volume);
    let near = |a: Vec3, b: Vec3| (a - b).length() < 0.05;
    assert!(near(lo, m.bbox.min) && near(hi, m.bbox.max), "{lo:?} {hi:?} against {:?}", m.bbox);
}

/// Bent by angle and by radius, either way, moved and turned about all three directions.
#[test]
fn the_fast_bend_preview_matches_the_kernel() {
    let whole = ["0 mm", "0 mm"];
    for (by_radius, amount, place, insets) in [
        (true, "60 mm", ["0 mm", "4 mm", "-10 mm", "0 deg", "0 deg", "30 deg"], whole),
        (false, "-50 deg", ["2 mm", "0 mm", "0 mm", "0 deg", "0 deg", "0 deg"], whole),
        (false, "35 deg", ["0 mm", "3 mm", "6 mm", "20 deg", "-15 deg", "40 deg"], whole),
        // A part of it, with the plane's point in it, before it and past it.
        (false, "35 deg", ["2 mm", "0 mm", "0 mm", "0 deg", "0 deg", "0 deg"], ["5 mm", "12 mm"]),
        (false, "-30 deg", ["0 mm", "0 mm", "-15 mm", "0 deg", "0 deg", "0 deg"], ["12 mm", "8 mm"]),
        (true, "50 mm", ["0 mm", "0 mm", "15 mm", "0 deg", "0 deg", "20 deg"], ["0 mm", "15 mm"]),
    ] {
        let mut h = bar();
        let mut d = dialog(&h, "body.bend", vec![vec![body("Bar")]]);
        let k = bend(&mut d);
        (k.by_radius, k.radius, k.bend, k.place) = (by_radius, amount.into(), amount.into(), place.map(Into::into));
        [k.start, k.end] = insets.map(Into::into);
        let frame = frame_of(&h, &d);
        // The flats between the slices lie outside the hollow side: up to 0.25 % here.
        fast_matches_kernel(&mut h, &d, &frame, 4e-3);
    }
}

/// Over part of the bar, eased or by a formula, both ways across and as a wedge, and about an axis
/// moved to the bar's side and tilted.
#[test]
fn the_fast_twist_and_taper_previews_match_the_kernel() {
    let straight = ["0 mm", "0 mm", "0 mm", "0 deg", "0 deg", "0 deg"];
    let cases: [(&str, &str, [usize; 2], &str, Option<&str>, [&str; 6]); 8] = [
        ("body.twist", "70 deg", [0, 0], "", None, straight),
        ("body.twist", "-50 deg", [1, 2], "", None, straight),
        ("body.taper", "0.5", [0, 0], "", None, straight),
        ("body.taper", "1.6", [1, 1], "", Some("Y"), straight),
        ("body.taper", "0.6", [0, 0], "u^2", None, straight),
        ("body.twist", "40 deg", [0, 0], "", None, ["10 mm", "0 mm", "4 mm", "10 deg", "-15 deg", "0 deg"]),
        ("body.taper", "0.7", [0, 0], "", None, ["10 mm", "-3 mm", "-20 mm", "20 deg", "0 deg", "0 deg"]),
        ("body.taper", "0.7", [0, 0], "", Some("Y"), ["0 mm", "0 mm", "0 mm", "20 deg", "5 deg", "0 deg"]),
    ];
    for (command, amount, ends, formula, wedge, place) in cases {
        let mut h = bar();
        let mut d = dialog(&h, command, vec![vec![body("Bar")], vec![], wedge.map(axis).into_iter().collect()]);
        let k = bend(&mut d);
        (k.start, k.end, k.angle, k.scale, k.ends, k.formula) = ("6 mm".into(), "9 mm".into(), amount.into(), amount.into(), ends, formula.into());
        k.place = place.map(Into::into);
        if let Some(rate) = &mut k.rate {
            // By that angle over the whole bar.
            (rate.per, rate.per_set) = ("40 mm".into(), true);
        }
        let Kind::DeformBody(k) = &d.kind else { panic!("deform dialog") };
        let map = crate::deform_preview::axis_map(&h.app, k, &d.inputs, &d.extra).unwrap_or_else(|| panic!("{command} {amount}"));
        // The flats between a twist's slices lie outside the hollow sides: 0.3 % here at 70°,
        // half that with slices half as thick.
        fast_matches_kernel(
            &mut h,
            &d,
            &map,
            match (command, place == straight) {
                ("body.twist", true) => 4e-3,
                // Slices at a slant to the sides: 0.52 %, and half that with half as thick.
                ("body.twist", false) => 6e-3,
                _ => 2e-3,
            },
        );
    }
}

/// A changed bend shows in the same frame, before the kernel has answered; the kernel's solid
/// follows once the values stand still. One it refuses keeps the fast preview, with the reason.
#[test]
fn a_bend_shows_at_once_and_a_refused_one_stays_shown() {
    let mut h = bar();
    let set = |h: &mut Harness, radius: &str| {
        let d = h.app.dialog.as_mut().expect("the dialog");
        let Kind::DeformBody(k) = &mut d.kind else { panic!("deform dialog") };
        (k.by_radius, k.radius) = (true, radius.into());
    };
    let settle = |h: &mut Harness| {
        for _ in 0..40 {
            std::thread::sleep(std::time::Duration::from_millis(20));
            h.frame();
            h.app.preview.wait_for_worker();
            if h.app.preview.answer().is_some() {
                return;
            }
        }
        panic!("the kernel never answered");
    };
    h.app.dialog = Some(dialog(&h, "body.bend", vec![vec![body("Bar")]]));
    for radius in ["60 mm", "50 mm"] {
        set(&mut h, radius);
        h.frame();
        assert!(h.app.preview.active && h.app.preview.answer().is_none(), "{radius}: fast at once");
        assert_eq!(h.app.preview.replaced, ["Bar"]);
        settle(&mut h);
        assert_eq!(h.app.preview.answer(), Some(Ok(())), "{radius}");
    }
    // The bar reaches 10 mm towards an axis 8 mm away.
    set(&mut h, "8 mm");
    h.frame();
    assert!(h.app.preview.active);
    settle(&mut h);
    assert!(matches!(h.app.preview.answer(), Some(Err(_))), "{:?}", h.app.preview.answer());
    assert!(h.app.preview.active, "the fast preview stays");
}

/// The gizmo that moves the axis goes away at a click anywhere else, in the view or in the dialog,
/// and a click in the view does nothing more: the body stays picked and the dialog open. A click
/// on the axis's own fields leaves it, and Reset axis takes the offsets and tilts back to 0.
#[test]
fn the_axis_gizmo_goes_at_a_click_elsewhere_and_the_axis_resets() {
    let mut h = bar();
    h.app.dialog = Some(dialog(&h, "body.twist", vec![vec![body("Bar")]]));
    h.app.cam.fit(&solidcraft_engine::render::view_bounds(&solidcraft_engine::product_scene::extract(&h.app.session).unwrap().bounds));
    h.app.cam.distance *= 2.0;
    h.frames(4);
    let run = |h: &mut Harness, s: Value| {
        h.step(&s).unwrap_or_else(|e| panic!("{s}: {e}"));
        h.frames(2);
    };
    let state = |h: &mut Harness| {
        let d = h.app.dialog.as_mut().expect("the dialog stays open");
        assert_eq!(d.inputs[0].items, vec![body("Bar")], "the body stays picked");
        let k = bend(d);
        (k.placing, k.place.clone())
    };
    let unplaced = ["0 mm", "0 mm", "0 mm", "0 deg", "0 deg", "0 deg"].map(String::from);
    let on_axis = json!({"click": {"world": [0, 0, 8]}});
    // Beside the gizmo, whose upright arrow lies over the near edge.
    let on_body = json!({"click": {"world": [10, 8, 36]}});
    // Below the bar, clear of the toolbar and the dialog.
    let empty = json!({"click": {"world": [0, 0, -20]}});
    for away in [&on_body, &empty, &json!({"widget": "Twist rate"})] {
        run(&mut h, on_axis.clone());
        assert!(state(&mut h).0, "a click on the axis shows the gizmo");
        run(&mut h, away.clone());
        assert_eq!(state(&mut h), (false, unplaced.clone()), "{away}");
    }
    // Another handle puts it away as well, clicked or dragged, and a click there picks nothing.
    run(&mut h, on_axis.clone());
    run(&mut h, json!({"click": {"handle": "deform:end"}}));
    assert_eq!(state(&mut h), (false, unplaced.clone()));
    run(&mut h, json!({"click": {"handle": "deform:end"}}));
    assert_eq!(state(&mut h), (false, unplaced.clone()), "without the gizmo too");
    assert_eq!(bend(h.app.dialog.as_mut().unwrap()).end, "0 mm", "a click leaves the value as it was");
    run(&mut h, on_axis.clone());
    let [x, y] = h.at(&json!({"handle": "deform:rate"})).unwrap();
    run(&mut h, json!({"drag": [[x, y], [x + 20.0, y + 30.0]]}));
    assert!(!state(&mut h).0);
    assert_ne!(bend(h.app.dialog.as_mut().unwrap()).angle, "90 deg", "the drag turns the end");
    // The Axis foldout holds the values, says when they are set, and brings the gizmo with it.
    run(&mut h, on_axis);
    assert!(h.widget("Axis offset X").is_none(), "closed to begin with, and the axis does not open it");
    run(&mut h, empty);
    run(&mut h, json!({"widget": "Axis"}));
    assert!(state(&mut h).0);
    bend(h.app.dialog.as_mut().unwrap()).place = ["4 mm", "0 mm", "3 mm", "10 deg", "0 deg", "0 deg"].map(Into::into);
    h.frames(2);
    run(&mut h, json!({"widget": "Axis offset X"}));
    assert!(state(&mut h).0, "the axis's own fields keep it");
    run(&mut h, json!({"widget": "Axis (moved)"}));
    assert!(!state(&mut h).0 && h.widget("Axis offset X").is_none(), "closed");
    run(&mut h, json!({"widget": "Axis (moved)"}));
    // With its point at the bar's bottom the gizmo's centre is the one dragged, not the start's dot
    // under it.
    bend(h.app.dialog.as_mut().unwrap()).place = unplaced.clone();
    bend(h.app.dialog.as_mut().unwrap()).place[2] = "-20 mm".into();
    h.frames(2);
    let [x, y] = h.at(&json!({"handle": "move_ball"})).unwrap();
    run(&mut h, json!({"drag": [[x, y], [x + 30.0, y]]}));
    assert!(state(&mut h).0 && state(&mut h).1[0] != "0 mm", "{:?}", state(&mut h));
    assert_eq!(bend(h.app.dialog.as_mut().unwrap()).start, "0 mm");
    run(&mut h, json!({"widget": "Reset axis"}));
    assert_eq!(state(&mut h), (true, unplaced));
    assert!(h.widget("Reset axis").is_none(), "nothing left to reset");
}

/// A twist whose axis is stored as numbers opens with Custom Axis in its box, not Select; cleared,
/// the box is empty and the tool has no axis to run on.
#[test]
fn an_axis_stored_as_numbers_shows_in_its_box_and_can_be_cleared() {
    let mut h = bar();
    h.app
        .run(
            "body.twist",
            json!({"bodies": ["Bar"], "axis": {"origin": [3, 2, 0], "dir": [0, 0, 1]}, "start": "0 mm", "length": "40 mm", "angle": "20 deg"}),
        )
        .unwrap();
    let id = h.app.session.doc.features.last().unwrap().id;
    let d = dialogs::for_feature(&h.app, id, None).expect("twist reopens");
    assert!(d.inputs[1].items.is_empty() && dialogs::apply_commands(&h.app, &d).is_ok());
    h.app.dialog = Some(d);
    h.frames(4);
    assert!(h.widget("Custom Axis").is_some());
    let mut d = h.app.dialog.take().unwrap();
    dialogs::clear_input(&mut d, 1);
    assert!(dialogs::apply_commands(&h.app, &d).is_err(), "no axis, nothing to do");
    h.app.dialog = Some(d);
    h.frames(4);
    assert!(h.widget("Custom Axis").is_none());
}

/// Looking straight along X, Y or Z there is a view in which no handle lies on another, and none
/// but the dots on one line with the view hide each other in the rest.
#[test]
fn the_handles_keep_clear_of_each_other_in_the_standard_views() {
    use solidcraft_viewport::StandardView;
    // What may meet: dots along the axis seen from its end.
    let meet = |view: StandardView, a: &str, b: &str| match view {
        StandardView::Top => [a, b].iter().all(|n| ["deform:start", "deform:end"].contains(n)),
        _ => false,
    };
    for (command, names) in [
        ("body.bend", vec!["deform:start", "deform:end", "deform:bend", "deform:radius"]),
        ("body.twist", vec!["deform:start", "deform:end", "deform:rate", "deform:zero"]),
        ("body.taper", vec!["deform:start", "deform:end", "deform:scale"]),
    ] {
        for wedge in [false, true] {
            if wedge && command != "body.taper" {
                continue;
            }
            for view in [StandardView::Top, StandardView::Front, StandardView::Right] {
                let mut h = bar();
                h.app.dialog = Some(dialog(&h, command, vec![vec![body("Bar")], vec![], if wedge { vec![axis("X")] } else { vec![] }]));
                let k = bend(h.app.dialog.as_mut().unwrap());
                (k.by_radius, k.radius) = (true, "40 mm".into());
                h.app.cam.set_view(view);
                h.app.cam.fit(&solidcraft_engine::render::view_bounds(&solidcraft_engine::product_scene::extract(&h.app.session).unwrap().bounds));
                h.app.cam.distance *= 2.0;
                h.frames(4);
                let at: Vec<_> = names.iter().map(|n| (*n, h.at(&json!({"handle": n})).unwrap())).collect();
                for (i, (a, p)) in at.iter().enumerate() {
                    for (b, q) in &at[i + 1..] {
                        let apart = cad_geom::det::hypot(p[0] - q[0], p[1] - q[1]);
                        assert!(meet(view, a, b) || apart > 12.0, "{command} {view:?} wedge {wedge}: {a} {b} {apart:.1} px");
                    }
                }
            }
        }
    }
}

/// Taper's size follows a drag of its slanted dot, both ways across and one.
#[test]
fn the_slanted_dots_follow_their_drag() {
    for (command, name, wedge) in [("body.taper", "deform:scale", None), ("body.taper", "deform:scale", Some("X"))] {
        let mut h = bar();
        h.app.dialog = Some(dialog(&h, command, vec![vec![body("Bar")], vec![], wedge.map(axis).into_iter().collect()]));
        h.app.cam.set_view(solidcraft_viewport::StandardView::Top);
        h.app.cam.fit(&solidcraft_engine::render::view_bounds(&solidcraft_engine::product_scene::extract(&h.app.session).unwrap().bounds));
        h.app.cam.distance *= 4.0;
        h.frames(4);
        let at = |h: &mut Harness| h.at(&json!({"handle": name})).unwrap();
        let from = at(&mut h);
        // Straight right on the screen, a way each of them moves by.
        let to = [from[0] + 40.0, from[1]];
        h.step(&json!({"drag": [from, to]})).unwrap();
        h.frames(3);
        let now = at(&mut h);
        assert!(now[0] > from[0] + 10.0, "{command} {wedge:?}: {from:?} {now:?}");
    }
}

/// Resting on a handle names its field, and the name goes by itself.
#[test]
fn a_handles_name_shows_for_a_moment() {
    let mut h = bar();
    h.ctx.global_style_mut(|style| style.interaction.tooltip_delay = 0.0);
    h.app.dialog = Some(dialog(&h, "body.twist", vec![vec![body("Bar")]]));
    h.frames(4);
    // The dialog's own label is one; the name is the second.
    let shown = |h: &Harness| {
        let mut n = 0;
        for clipped in &h.shapes {
            crate::test_support::each_shape(&clipped.shape, &mut |shape| {
                if let egui::Shape::Text(text) = shape {
                    n += usize::from(text.galley.job.text == "Twist rate");
                }
            });
        }
        n
    };
    assert_eq!(shown(&h), 1);
    h.step(&json!({"move": {"handle": "deform:rate"}})).unwrap();
    h.frames(6);
    assert_eq!(shown(&h), 2, "the name is up");
    h.frames(240);
    assert_eq!(shown(&h), 1, "and gone");
}

/// Cmd held while a dot is dragged frees it of its steps and leaves the preview up, as on
/// SolidCraft's own handles (at rest it hides the preview to pick again), and Undo takes the drag back.
#[test]
fn cmd_frees_a_dots_drag_and_keeps_the_preview() {
    let mut h = bar();
    h.app.dialog = Some(dialog(&h, "body.twist", vec![vec![body("Bar")]]));
    h.frames(4);
    let [x, y] = h.at(&json!({"handle": "deform:rate"})).unwrap();
    let at = |d: f32| egui::pos2(x as f32 + d, y as f32 + d);
    let cmd = egui::Modifiers { command: true, mac_cmd: true, ..Default::default() };
    let button = |pos, pressed, modifiers| egui::Event::PointerButton { pos, button: egui::PointerButton::Primary, pressed, modifiers };
    h.frame_with(vec![egui::Event::PointerMoved(at(0.0))]);
    h.frame_with(vec![button(at(0.0), true, egui::Modifiers::NONE)]);
    for i in 1..=6 {
        h.frame_with(vec![egui::Event::PointerMoved(at(i as f32 * 4.0))]);
    }
    let stepped = bend(h.app.dialog.as_mut().unwrap()).angle.clone();
    let degrees = |t: &str| t.trim_end_matches(" deg").parse::<f64>().unwrap();
    assert!(stepped != "90 deg" && degrees(&stepped) % 5.0 == 0.0, "{stepped}");
    for i in 7..=12 {
        h.frame_with_modifiers(vec![egui::Event::PointerMoved(at(i as f32 * 4.0 + 1.0))], cmd);
        assert!(i == 7 || !h.app.preview.rolled_back, "the preview stays up");
    }
    let free = bend(h.app.dialog.as_mut().unwrap()).angle.clone();
    assert!(degrees(&free) % 5.0 != 0.0, "{free}");
    h.frame_with(vec![button(at(49.0), false, egui::Modifiers::NONE)]);
    h.frames(3);
    h.step(&json!({"key": "Z", "cmd": true})).unwrap();
    h.frames(3);
    assert_eq!(bend(h.app.dialog.as_mut().expect("the dialog stays open")).angle, "90 deg");
}

/// Bend's dot follows the pointer along its arc: straight out of the plane near flat, past a half
/// turn when dragged round, and the other way below the plane. It stops before the axis reaches the
/// material, and a drag back to the plane is flat again. The plane's gizmo opens on a click on the
/// plane, and a click beside it puts it away.
#[test]
fn a_bend_is_dragged_round_and_its_plane_is_clicked() {
    let mut h = Harness::new();
    h.app.run("solid.box", json!({"corner": [-50, -10, -1], "length": 100, "width": 20, "height": 2, "body_name": "Strip"})).unwrap();
    h.app.dialog = Some(dialog(&h, "body.bend", vec![vec![body("Strip")]]));
    h.app.cam.set_view(solidcraft_viewport::StandardView::Front);
    h.app.cam.fit(&solidcraft_engine::render::view_bounds(&solidcraft_engine::product_scene::extract(&h.app.session).unwrap().bounds));
    h.app.cam.distance *= 2.5;
    h.frames(4);
    let angle = |h: &mut Harness| bend(h.app.dialog.as_mut().unwrap()).bend.trim_end_matches(" deg").parse::<f64>().unwrap();
    let drag = |h: &mut Harness, to: [f64; 3]| {
        let from = h.at(&json!({"handle": "deform:bend"})).unwrap();
        let to = h.at(&json!({"world": to})).unwrap();
        h.step(&json!({"drag": [from, to]})).unwrap();
        h.frames(3);
    };
    assert_eq!(angle(&mut h), 10.0);
    // A quarter turn at each end puts the end at (r, r), with r = 100 / pi, and the dot 5 mm straight
    // on from there.
    drag(&mut h, [31.8, 0.0, 36.8]);
    assert_eq!(angle(&mut h), 180.0);
    drag(&mut h, [31.8, 0.0, -36.8]);
    assert_eq!(angle(&mut h), -180.0);
    drag(&mut h, [30.0, 0.0, 0.0]);
    assert_eq!(angle(&mut h), 0.0);
    drag(&mut h, [-8.0, 0.0, 40.0]);
    assert_eq!(angle(&mut h), 355.0);
    drag(&mut h, [50.0, 0.0, 0.0]);
    assert_eq!(angle(&mut h), 0.0);
    let placing = |h: &mut Harness| bend(h.app.dialog.as_mut().unwrap()).placing;
    h.app.cam.set_view(solidcraft_viewport::StandardView::Top);
    h.frames(4);
    for on in [true, false] {
        h.step(&json!({"click": {"world": [-40, 5, 0]}})).unwrap();
        h.frames(2);
        assert_eq!(placing(&mut h), on);
        assert_eq!(h.app.dialog.as_ref().unwrap().inputs[0].items, vec![body("Strip")], "the body stays picked");
    }
}

/// Bend's start and end are dragged along the bent line by the dots on their crosses,
/// and come back to the bodies' ends; the bend keeps its angle, and its dot, out on the straight part, still gives the
/// angle it is dragged to. Edit Feature opens on them. In Explicit they stop at the axis.
#[test]
fn a_bends_start_and_end_are_dragged() {
    use crate::dialogs_deform_body::BendMode;
    use cad_geom::det::DetMath as _;
    let mut h = Harness::new();
    h.app.run("solid.box", json!({"corner": [-50, -10, -1], "length": 100, "width": 20, "height": 2, "body_name": "Strip"})).unwrap();
    h.app.dialog = Some(dialog(&h, "body.bend", vec![vec![body("Strip")]]));
    let view = |h: &mut Harness, v| {
        h.app.cam.set_view(v);
        h.app.cam.fit(&solidcraft_engine::render::view_bounds(&solidcraft_engine::product_scene::extract(&h.app.session).unwrap().bounds));
        h.app.cam.distance *= 2.5;
        h.frames(4);
    };
    let drag = |h: &mut Harness, name: &str, to: [f64; 3]| {
        let from = h.at(&json!({"handle": name})).unwrap();
        let to = h.at(&json!({"world": to})).unwrap();
        h.step(&json!({"drag": [from, to]})).unwrap();
        h.frames(3);
    };
    let mm = |text: &str| text.trim_end_matches(" mm").parse::<f64>().unwrap();
    let insets = |h: &mut Harness| {
        let k = bend(h.app.dialog.as_mut().unwrap());
        [mm(&k.start), mm(&k.end)]
    };
    let near = |a: [f64; 2], b: [f64; 2]| a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1.5);
    view(&mut h, solidcraft_viewport::StandardView::Top);
    drag(&mut h, "deform:start", [-30.0, 15.0, 0.0]);
    drag(&mut h, "deform:end", [20.0, 15.0, 0.0]);
    assert!(near(insets(&mut h), [20.0, 30.0]), "{:?}", insets(&mut h));
    assert_eq!(bend(h.app.dialog.as_mut().unwrap()).bend, "10 deg");
    // The start stops short of the end, past the plane's point too.
    drag(&mut h, "deform:start", [45.0, 15.0, 0.0]);
    assert!(near(insets(&mut h), [69.0, 30.0]), "{:?}", insets(&mut h));
    drag(&mut h, "deform:start", [-70.0, 15.0, 0.0]);
    assert_eq!(insets(&mut h)[0], 0.0);
    // The dot stays under the pointer, also as the line gives way: the angle is then over less of it,
    // and the plane's point, moved to 5 mm from the start, on a straight part.
    view(&mut h, solidcraft_viewport::StandardView::Front);
    let k = bend(h.app.dialog.as_mut().unwrap());
    (k.bend, k.place[2]) = ("80 deg".into(), "-45 mm".into());
    h.frames(3);
    for (name, by) in [("deform:start", [60.0, -5.0]), ("deform:end", [-50.0, 10.0]), ("deform:start", [-40.0, 0.0])] {
        let from = h.at(&json!({"handle": name})).unwrap();
        // Along the line the dot is on: to the nearest place on it, so a second drag there is still.
        h.step(&json!({"drag": [from, [from[0] + by[0], from[1] + by[1]]]})).unwrap();
        h.frames(3);
        let (there, was) = (h.at(&json!({"handle": name})).unwrap(), insets(&mut h));
        assert!(cad_geom::det::hypot(there[0] - from[0], there[1] - from[1]) > 20.0, "{name} moved: {from:?} {there:?}");
        h.step(&json!({"drag": [from, there]})).ok();
        h.frames(3);
        assert!(near(insets(&mut h), was), "{name}: {was:?} {:?}", insets(&mut h));
    }
    let k = bend(h.app.dialog.as_mut().unwrap());
    (k.bend, k.place[2]) = ("10 deg".into(), "0 mm".into());
    [k.start, k.end] = ["0 mm", "30 mm"].map(Into::into);
    h.frames(3);
    // Bent from -50 to 20 with the middle still: 20 mm of the 50 on the right turn, then 30 go straight.
    // The left end turns further, 5/7 of the whole; the dot is 5 mm past it.
    let share = 5.0 / 7.0;
    for (turn, name) in [(70.0_f64, "70 deg"), (-105.0, "-105 deg")] {
        let phi = (turn * share).to_radians();
        let r = 50.0 / phi;
        drag(&mut h, "deform:bend", [-r * phi.det_sin() - 5.0 * phi.det_cos(), 0.0, r * (1.0 - phi.det_cos()) + 5.0 * phi.det_sin()]);
        assert_eq!(bend(h.app.dialog.as_mut().unwrap()).bend, name);
    }
    // Only the last 10 mm before 20 mm from the end turn; from there the end goes straight.
    let k = bend(h.app.dialog.as_mut().unwrap());
    [k.start, k.end, k.bend] = ["70 mm", "20 mm", "10 deg"].map(Into::into);
    h.frames(3);
    let (phi, r) = (std::f64::consts::FRAC_PI_3, 10.0 / std::f64::consts::FRAC_PI_3);
    drag(&mut h, "deform:bend", [20.0 + r * phi.det_sin() + 25.0 * phi.det_cos(), 0.0, r * (1.0 - phi.det_cos()) + 25.0 * phi.det_sin()]);
    assert_eq!(bend(h.app.dialog.as_mut().unwrap()).bend, "60 deg");
    let d = h.app.dialog.take().unwrap();
    assert_eq!(params(&h, &d)["range"], json!({"start": "70 mm", "end": "20 mm"}));
    dialogs::run_dialog(&mut h.app, &d).expect("bend runs");
    let id = h.app.session.doc.features.last().unwrap().id;
    h.app.run("timeline.step_back", json!({})).unwrap();
    let mut again = dialogs::for_feature(&h.app, id, None).expect("bend reopens");
    let k = bend(&mut again);
    assert_eq!((k.start.as_str(), k.end.as_str(), k.bend.as_str()), ("70 mm", "20 mm", "60 deg"));

    let mut h = Harness::new();
    h.app.run("solid.box", json!({"corner": [-50, -10, -1], "length": 100, "width": 20, "height": 2, "body_name": "Strip"})).unwrap();
    h.app.run("construct.axis.two_points", json!({"a": {"point": [10, 0, 40]}, "b": {"point": [10, -10, 40]}, "name": "Pin"})).unwrap();
    let mut d = dialog(&h, "body.bend", vec![vec![body("Strip")]]);
    crate::dialogs_deform_body::switch_mode(&mut d, BendMode::Explicit);
    d.inputs[1].items = vec![axis("Pin")];
    d.inputs[2].items = vec![Sel::Plane { name: "XY".into(), feature: None }];
    h.app.dialog = Some(d);
    view(&mut h, solidcraft_viewport::StandardView::Top);
    drag(&mut h, "deform:end", [-30.0, 15.0, 0.0]);
    // 30 mm along the plane from the axis, round a circle of 40 mm: at 10 - 40 sin(0.75).
    drag(&mut h, "deform:start", [-17.3, 15.0, 0.0]);
    assert!(near(insets(&mut h), [30.0, 40.0]), "the end stops at the axis: {:?}", insets(&mut h));
}

/// A ring turned with the plane sets the tilts that give the plane turned about its own direction,
/// near the ones before, also past a quarter turn about the second.
#[test]
fn a_ring_turns_the_plane_about_its_own_direction() {
    use cad_geom::det::DetMath as _;
    use solidcraft_engine::doc::plane_turned;
    use solidcraft_engine::geom::prelude::*;
    let u = cad_values::Vec3::X;
    for from in [[0.0; 3], [0.3, -0.4, 0.5], [0.2, std::f64::consts::FRAC_PI_2, 0.1], [1.0, 1.2, -2.0]] {
        for axis in 0..3 {
            let mut now = from;
            for i in 1..=40 {
                let angle = 0.1 * f64::from(i);
                let to = crate::deform_handles::turned_by(from, axis, angle, now);
                let (start, end) = (plane_turned(u, from), plane_turned(u, to));
                let (about, side) = (start[axis], start[(axis + 1) % 3]);
                let (sin, cos) = angle.det_sin_cos();
                let want = side * cos + about.cross(side) * sin;
                assert!((end[axis] - about).length() < 1e-9 && (end[(axis + 1) % 3] - want).length() < 1e-9, "{from:?} {axis} {angle}");
                now = to;
            }
            if from == [0.0; 3] {
                let mut alone = [0.0; 3];
                alone[axis] = 4.0;
                assert!(now.iter().zip(alone).all(|(a, b)| (a - b).abs() < 1e-9), "one ring from flat sets one tilt: {now:?}");
            }
        }
    }
}

/// A direction picked for a turned plane or axis starts it straight along that direction, its point
/// where it was; the Direction box names the side used while nothing is picked.
#[test]
fn a_picked_direction_starts_the_placement_afresh() {
    for command in ["body.bend", "body.twist"] {
        let mut h = bar();
        h.app.dialog = Some(dialog(&h, command, vec![vec![body("Bar")]]));
        h.frames(4);
        assert!(h.widget("Default (longest: Z)").is_some(), "{command}");
        let d = h.app.dialog.as_mut().unwrap();
        bend(d).place = ["1 mm", "2 mm", "3 mm", "10 deg", "20 deg", "0 deg"].map(Into::into);
        d.inputs[1].items = vec![axis("X")];
        h.frames(2);
        // Along Z the offsets were by X, Y and Z; along X they are by Y, Z and X.
        assert_eq!(bend(h.app.dialog.as_mut().unwrap()).place, ["2 mm", "3 mm", "1 mm", "0 deg", "0 deg", "0 deg"], "{command}");
        assert!(h.widget("Default (longest: Z)").is_none(), "{command}");
    }
}

/// Bodies a script had carried rigidly are not shown in the dialogs, and an edit through them keeps
/// them.
#[test]
fn an_edit_in_the_dialog_keeps_rigid_bodies() {
    for (command, amount) in
        [("body.twist", json!({"angle": 30})), ("body.taper", json!({"scale": 0.8})), ("body.bend", json!({"plane": {"angle": 20}}))]
    {
        let mut h = bar();
        h.app.run("solid.box", json!({"corner": [-2, -2, 40], "length": 4, "width": 4, "height": 4, "body_name": "Knob"})).unwrap();
        let mut p = json!({"bodies": ["Bar"], "rigid": ["Knob"]});
        p.as_object_mut().unwrap().extend(amount.as_object().unwrap().clone());
        if command != "body.bend" {
            p["range"] = json!({"start": 0, "end": 0});
        }
        let id = h.app.run(command, p).unwrap()["feature"].as_u64().unwrap();
        let rigid = |h: &Harness| match &h.app.session.doc.features.iter().find(|f| f.id == id).unwrap().kind {
            FeatureKind::TwistBody { rigid, .. } | FeatureKind::TaperBody { rigid, .. } | FeatureKind::BendBody { rigid, .. } => rigid.clone(),
            other => panic!("{other:?}"),
        };
        let before = rigid(&h);
        assert_eq!(before.len(), 1);
        let mut d = dialogs::for_feature(&h.app, id, None).expect("reopens");
        let k = bend(&mut d);
        (k.angle, k.scale, k.bend) = ("50 deg".into(), "0.6".into(), "35 deg".into());
        dialogs::run_dialog(&mut h.app, &d).expect("the edit runs");
        assert_eq!(rigid(&h), before, "{command}");
    }
}

/// A steady twist opens as one at a rate, its zero and limit in their boxes: the limit in the box for
/// the side of the zero it is on. OK leaves the body's shape as it was and the references as saved,
/// and another place can then be picked.
#[test]
fn a_steady_twist_opens_at_its_rate_and_keeps_its_shape() {
    for (limit, z) in [("first_limit", 20), ("second_limit", 20), ("first_limit", -5), ("second_limit", -5)] {
        let mut h = Harness::new();
        h.app.run("solid.box", json!({"corner": [-10, -10, -20], "length": 20, "width": 20, "height": 60, "body_name": "Bar"})).unwrap();
        let mut p = json!({"bodies": ["Bar"], "axis": "Z", "zero": {"plane": "XY"}, "length": "10 mm", "angle": "10 deg"});
        p[limit] = json!({"point": [0, 0, z]});
        let id = h.app.run("body.twist", p).unwrap()["feature"].as_u64().unwrap();
        let shape = |h: &Harness| {
            let state = h.app.session.model.state();
            let m = solidcraft_engine::kernel::measure(&state.body("Bar").unwrap().body).unwrap();
            (m.volume, m.bbox)
        };
        let before = shape(&h);
        let mut d = dialogs::for_feature(&h.app, id, None).expect("reopens");
        let side = if z > 0 { "End limit (optional)" } else { "Start limit (optional)" };
        let filled: Vec<_> = d.inputs.iter().filter(|i| !i.items.is_empty()).map(|i| i.label).collect();
        assert_eq!(filled, ["Bodies", "Axis", "Zero (optional)", side], "{limit} {z}");
        let k = bend(&mut d);
        assert_eq!((k.angle.as_str(), k.rate.as_ref().unwrap().per.as_str()), ("10 deg", "10 mm"));
        let p = params(&h, &d);
        assert_eq!((&p["range"], &p["zero"]["type"]), (&json!({"start": "0 mm", "end": "0 mm"}), &json!("plane")));
        dialogs::run_dialog(&mut h.app, &d).expect("the edit runs");
        let after = shape(&h);
        assert!((after.0 - before.0).abs() < 1e-3 * before.0, "{limit} {z}: {before:?} {after:?}");
        assert!((after.1.min - before.1.min).length() < 0.02 && (after.1.max - before.1.max).length() < 0.02, "{limit} {z}: {before:?} {after:?}");

        let mut d = dialogs::for_feature(&h.app, id, None).expect("reopens again");
        d.inputs[2].items = vec![Sel::Vertex { body: "Bar".into(), point: cad_values::Vec3::new(10.0, 10.0, -20.0) }];
        assert!(params(&h, &d)["zero"].get("vertex").is_some(), "{}", params(&h, &d));
        d.inputs[2].items.clear();
        let p = params(&h, &d);
        assert!(p.get("zero").is_none() && p["zero_at"] == json!("0"), "{p}");
    }
}

/// A new twist turns the bar by its angle for each 10 mm, the power of ten nearest its length, until
/// another length is typed. Its zero is a share of the range, and reopens as it was given.
#[test]
fn a_new_twist_turns_the_body_at_its_rate_and_from_its_zero() {
    let mut h = bar();
    h.app.dialog = Some(dialog(&h, "body.twist", vec![vec![body("Bar")]]));
    h.frames(4);
    assert!(h.widget("Per").is_some() && h.widget("Zero position (%)").is_some());
    let mut d = h.app.dialog.take().unwrap();
    assert_eq!(bend(&mut d).rate.as_ref().unwrap().per, "10 mm");
    let p = params(&h, &d);
    assert_eq!((&p["angle"], &p["per"], &p["zero_at"]), (&json!("90 deg"), &json!("10 mm"), &json!("0")));
    let rate = bend(&mut d).rate.as_mut().unwrap();
    (rate.per, rate.per_set, rate.zero_at) = ("20 mm".into(), true, "50".into());
    let ends = |h: &Harness, d: &Dialog| {
        let Kind::DeformBody(k) = &d.kind else { panic!("deform dialog") };
        let t = crate::dialogs_deform_body::range(&h.app, k, &d.inputs, &d.extra).and_then(|g| g.twist).expect("a twist");
        [t.at_ends.0.to_degrees().round(), t.at_ends.1.to_degrees().round()]
    };
    assert_eq!(ends(&h, &d), [-90.0, 90.0]);
    dialogs::run_dialog(&mut h.app, &d).expect("the twist runs");
    let id = h.app.session.doc.features.last().unwrap().id;
    let mut d = dialogs::for_feature(&h.app, id, None).expect("reopens");
    let rate = bend(&mut d).rate.clone().unwrap();
    assert_eq!((rate.per.as_str(), rate.zero_at.as_str()), ("20 mm", "50"));
    // Limits picked in Explicit stand in for the bar's ends, and a picked zero hides the share.
    crate::dialogs_deform_body::switch_mode(&mut d, crate::dialogs_deform_body::BendMode::Explicit);
    d.inputs[1].items = vec![axis("Z")];
    let at = |z| Sel::Vertex { body: String::new(), point: cad_values::Vec3::new(0.0, 0.0, z) };
    d.inputs[2].items = vec![at(20.0)];
    d.inputs[4].items = vec![at(30.0)];
    let rate = bend(&mut d).rate.as_mut().unwrap();
    (rate.per, rate.per_set) = ("10 mm".into(), true);
    assert_eq!(ends(&h, &d), [-180.0, 90.0]);
    h.app.dialog = Some(d);
    h.frames(4);
    assert!(h.widget("Per").is_some() && h.widget("Zero position (%)").is_none());
}

/// A twist saved with its end's whole angle keeps that: no rate and no zero.
#[test]
fn a_twist_with_a_whole_angle_stays_one() {
    let mut h = bar();
    let id = h.app.run("body.twist", json!({"bodies": ["Bar"], "range": {}, "angle": 60})).unwrap()["feature"].as_u64().unwrap();
    h.app.dialog = dialogs::for_feature(&h.app, id, None);
    h.frames(4);
    assert!(h.widget("Angle").is_some() && h.widget("Per").is_none() && h.widget("Zero position (%)").is_none());
    let mut d = h.app.dialog.take().unwrap();
    crate::dialogs_deform_body::switch_mode(&mut d, crate::dialogs_deform_body::BendMode::Explicit);
    assert_eq!(d.inputs.iter().map(|i| i.label).collect::<Vec<_>>(), ["Bodies", "Axis"]);
    d.inputs[1].items = vec![axis("Z")];
    assert!(params(&h, &d).get("per").is_none());
}

/// The zero is dragged along the axis and holds at the middle; the ring that sets the rate goes with it.
#[test]
fn a_twists_zero_is_dragged_and_its_ring_goes_with_it() {
    let mut h = bar();
    h.app.dialog = Some(dialog(&h, "body.twist", vec![vec![body("Bar")]]));
    h.app.cam.set_view(solidcraft_viewport::StandardView::Front);
    h.app.cam.fit(&solidcraft_engine::render::view_bounds(&solidcraft_engine::product_scene::extract(&h.app.session).unwrap().bounds));
    h.app.cam.distance *= 2.0;
    h.frames(4);
    let to_height = |h: &mut Harness, z: f64| {
        let from = h.at(&json!({"handle": "deform:zero"})).unwrap();
        let [_, low] = h.at(&json!({"world": [0, 0, 0]})).unwrap();
        let [_, high] = h.at(&json!({"world": [0, 0, 40]})).unwrap();
        h.step(&json!({"drag": [from, [from[0], low + (high - low) * z / 40.0]]})).unwrap();
        h.frames(3);
        bend(h.app.dialog.as_mut().unwrap()).rate.clone().unwrap().zero_at
    };
    // The three along the axis lie apart: the insets' dots out on their crosses, one to each side.
    let [zero, start, end] = ["deform:zero", "deform:start", "deform:end"].map(|n| h.at(&json!({"handle": n})).unwrap());
    assert!((start[0] - zero[0]) * (end[0] - zero[0]) < 0.0, "{start:?} {zero:?} {end:?}");
    assert_eq!(to_height(&mut h, 20.5), "50");
    assert_eq!(to_height(&mut h, 80.0), "100");
    // The ring stands at the zero, here at the bar's top, and shows the rate itself: half a turn round
    // on the screen from 90 degrees.
    let [_, dot] = h.at(&json!({"handle": "deform:rate"})).unwrap();
    let [_, high] = h.at(&json!({"world": [0, 0, 40]})).unwrap();
    assert!((dot - high).abs() < 3.0, "{dot} {high}");
    h.app.cam.set_view(solidcraft_viewport::StandardView::Top);
    h.frames(4);
    let from = h.at(&json!({"handle": "deform:rate"})).unwrap();
    let mid = h.at(&json!({"handle": "deform:zero"})).unwrap();
    let turned = [2.0 * mid[0] - from[0], 2.0 * mid[1] - from[1]];
    h.step(&json!({"drag": [from, turned]})).unwrap();
    h.frames(3);
    let k = bend(h.app.dialog.as_mut().unwrap());
    assert!(["-90 deg", "270 deg"].contains(&k.angle.as_str()), "{}", k.angle);
    assert_eq!(k.rate.as_ref().unwrap().per, "10 mm", "the bar is 40 mm long");
}

/// The length a new twist's rate is given for is the power of ten nearest the bodies' length.
#[test]
fn a_rate_starts_per_the_nearest_power_of_ten() {
    let mut doc = solidcraft_engine::doc::Document::new("test");
    for (long, per) in [(120.0, "100 mm"), (750.0, "1000 mm"), (8.0, "10 mm"), (40.0, "10 mm"), (0.3, "0.1 mm"), (100.0, "100 mm"), (0.0, "1 mm")] {
        assert_eq!(crate::length_input::nearest_decade(&doc, long), per, "{long}");
    }
    doc.units = "in".into();
    assert_eq!(crate::length_input::nearest_decade(&doc, 120.0), "1 in");
}

/// Aligned to a line, a twist takes its rate from that: no angle to give and no dot on the ring. The
/// preview turns as the kernel does, and the picks come back when it is edited.
#[test]
fn a_twist_aligns_to_a_picked_line() {
    use crate::dialogs_deform_body::{BendMode, range, switch_mode};
    let mut h = Harness::new();
    h.app.run("solid.box", json!({"corner": [-10, -2, 0], "length": 20, "width": 4, "height": 40, "body_name": "Bar"})).unwrap();
    let slope = 30.0_f64.to_radians();
    let dir = [cad_geom::det::cos(slope), cad_geom::det::sin(slope), 0.0];
    let line = |z: f64| json!({"refs": [{"point": [0, 0, z]}, {"point": [dir[0], dir[1], z]}], "with": {"name": format!("Line {z}")}});
    h.app.run("construct.axis", line(40.0)).unwrap();
    h.app.run("construct.axis", line(0.0)).unwrap();
    let mut d = dialog(&h, "body.twist", vec![vec![body("Bar")]]);
    switch_mode(&mut d, BendMode::Explicit);
    d.inputs[1].items = vec![axis("Z")];
    let labels: Vec<_> = d.inputs.iter().map(|i| i.label).collect();
    assert_eq!(labels[5..], ["Align to (optional)", "Side to align (optional)"]);
    d.inputs[5].items = vec![axis("Line 40")];
    let turns = |h: &Harness, d: &Dialog| {
        let Kind::DeformBody(k) = &d.kind else { panic!("deform dialog") };
        range(&h.app, k, &d.inputs, &d.extra)
            .and_then(|g| g.twist)
            .map(|t| [t.at_ends.0, t.at_ends.1, t.aligned.unwrap().1].map(|a| (a.to_degrees() * 10.0).round() / 10.0))
    };
    // 30 degrees over the bar's 40 mm are 7.5 for each 10.
    assert_eq!(turns(&h, &d), Some([0.0, 30.0, 7.5]));
    // The bar's thin side, turned the other way; along the axis there is none to line up.
    d.inputs[6].items = vec![axis("Y")];
    assert_eq!(turns(&h, &d), Some([0.0, -60.0, -15.0]));
    d.inputs[6].items = vec![axis("Z")];
    assert_eq!(turns(&h, &d), None);
    d.inputs[6].items.clear();
    // A line close to the zero gives the direction only: the end turns by the same, not the bar there.
    d.inputs[5].items = vec![axis("Line 0")];
    assert_eq!(turns(&h, &d), Some([0.0, 30.0, 7.5]));
    d.inputs[5].items = vec![axis("Line 40")];
    h.app.dialog = Some(d);
    h.frames(4);
    assert!(h.widget("Twist rate").is_none() && h.widget("Per").is_some());
    assert!(h.at(&json!({"handle": "deform:rate"})).is_err());
    let d = h.app.dialog.take().unwrap();
    dialogs::run_dialog(&mut h.app, &d).expect("the twist runs");
    let top = h.app.session.model.state().body("Bar").unwrap().mesh();
    let across = top.positions.iter().filter(|p| p.z > 39.999).map(|p| (p.y * dir[0] - p.x * dir[1]).abs()).fold(0.0, f64::max);
    assert!((across - 2.0).abs() < 1e-3, "the wide side lies along the line: {across}");
    let id = h.app.session.doc.features.last().unwrap().id;
    let mut d = dialogs::for_feature(&h.app, id, None).expect("reopens");
    assert_eq!(d.inputs[5].items.len(), 1);
    assert_eq!(turns(&h, &d), Some([0.0, 30.0, 7.5]));
    d.inputs[5].items.clear();
    assert!(params(&h, &d).get("align").is_none());
}

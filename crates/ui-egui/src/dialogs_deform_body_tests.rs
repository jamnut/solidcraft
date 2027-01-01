//! Twist, Taper and Bend Body dialogs: the picks and values become
//! the commands, set round the bodies unless an axis is picked, the features they make reopen with their values and picks, and the three sit under MODEL › MODIFY › Deform.

use crate::dialogs::{self, Dialog, Kind};
use crate::scenario::Harness;
use serde_json::{Value, json};
use solidcraft_engine::Sel;
use solidcraft_engine::doc::FeatureKind;
use solidcraft_engine::geom::prelude::*;
use solidcraft_kernel::services::bend::BendMap;
use solidcraft_kernel::services::deform_draw::{Drawn, place, shape, way};
use solidcraft_kernel::services::deform_place::bend_along;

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

/// Picks `sel` in the box `label`, shown first as its value's button would.
fn pick(d: &mut Dialog, label: &str, sel: Sel) {
    d.deform_picks();
    d.inputs.iter_mut().find(|i| i.label == label).unwrap_or_else(|| panic!("no box {label}")).items = vec![sel];
}

fn plane(name: &str) -> Sel {
    Sel::Plane { name: name.into(), feature: None }
}

/// Clicks the button that sets the value of `row` to be placed or picked.
fn press(h: &mut Harness, row: &str, which: &str) {
    let button = json!({"click": {"handle": format!("dialog:deform_{row}_from:{which}")}});
    h.step(&button).unwrap_or_else(|e| panic!("{button}: {e}"));
    h.frames(3);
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

/// Taper has no modes: its axis, its start and its end are each placed or picked by the buttons
/// at the end of their rows, in any mix, and each comes back as it was left.
#[test]
fn a_tapers_axis_start_and_end_are_each_placed_or_picked() {
    let mut h = bar();
    h.app.run("construct.axis.two_points", json!({"a": {"point": [10, 0, 0]}, "b": {"point": [10, 0, 10]}, "name": "Pin"})).unwrap();
    h.app.run("construct.plane.offset", json!({"base": "XY", "offset": 30, "name": "High"})).unwrap();
    h.app.run("construct.plane.offset", json!({"base": "XY", "offset": 10, "name": "Low"})).unwrap();
    let mut d = dialog(&h, "body.taper", vec![vec![body("Bar")]]);
    let k = bend(&mut d);
    (k.start, k.end) = ("5 mm".into(), "8 mm".into());
    k.place = ["4 mm", "0 mm", "3 mm", "10 deg", "0 deg", "0 deg"].map(Into::into);
    let placed = params(&h, &d);
    h.app.dialog = Some(d);
    h.frames(4);
    let press = |h: &mut Harness, row: &str, which: &str| {
        let button = json!({"click": {"handle": format!("dialog:deform_{row}_from:{which}")}});
        h.step(&button).unwrap_or_else(|e| panic!("{button}: {e}"));
        h.frames(3);
    };
    let labels = |h: &Harness| h.app.dialog.as_ref().unwrap().inputs.iter().map(|i| i.label).collect::<Vec<_>>();
    let set = |h: &mut Harness, label: &str, pick: Sel| {
        h.app.dialog.as_mut().unwrap().inputs.iter_mut().find(|i| i.label == label).unwrap().items = vec![pick];
        h.frames(2);
    };
    let sent = |h: &Harness| params(h, h.app.dialog.as_ref().unwrap());
    assert_eq!(labels(&h), ["Bodies", "Direction"]);
    assert!(h.at(&json!({"handle": "deform:end"})).is_ok());

    // The end picked, the rest still placed: its handle goes, its box takes the next click, and until
    // then all stays as it is.
    press(&mut h, "end", "pick");
    assert_eq!(labels(&h), ["Bodies", "Direction", "End at"]);
    assert_eq!(h.app.dialog.as_ref().unwrap().active, 2);
    assert!(h.at(&json!({"handle": "deform:end"})).is_err() && h.at(&json!({"handle": "deform:start"})).is_ok());
    assert_eq!(sent(&h), placed);
    set(&mut h, "End at", Sel::Plane { name: "High".into(), feature: None });
    let p = sent(&h);
    assert_eq!((&p["range"]["start"], p["range"].get("end")), (&json!("5 mm"), None), "{p}");
    assert_eq!((&p["range"]["placement"], p.get("first_limit")), (&placed["range"]["placement"], None), "{p}");
    assert!(!p["second_limit"].is_null(), "{p}");

    // The axis to be picked: its gizmo and its position go, and it stays where it was placed until it is.
    let before = p;
    assert!(h.widget("Interactive axis position (moved)").is_some());
    press(&mut h, "axis", "pick");
    assert_eq!(labels(&h)[1], "Axis");
    assert!(h.widget("Interactive axis position (moved)").is_none());
    assert_eq!(sent(&h), before);
    set(&mut h, "Axis", axis("Pin"));
    let p = sent(&h);
    assert_eq!((&p["axis"], &p["range"]), (&json!("Pin"), &json!({"start": "5 mm"})));

    // Placed again, everything is as it was, and so are the picks.
    press(&mut h, "axis", "place");
    press(&mut h, "end", "place");
    assert_eq!(sent(&h), placed);
    press(&mut h, "axis", "pick");
    press(&mut h, "end", "pick");
    assert_eq!(sent(&h), p);

    // Made and reopened, each value is set the way it was.
    let d = h.app.dialog.take().unwrap();
    dialogs::run_dialog(&mut h.app, &d).expect("the taper runs");
    let id = h.app.session.doc.features.last().unwrap().id;
    let mut d = dialogs::for_feature(&h.app, id, None).expect("taper reopens");
    assert_eq!(bend(&mut d).limits, [false, true]);
    // The same picks, now named by their features' ids.
    let again = params(&h, &d);
    assert_eq!((&again["range"], &again["scale"], again.get("first_limit")), (&p["range"], &p["scale"], None), "{again}");
    assert!(!again["axis"].is_null() && !again["second_limit"].is_null(), "{again}");
    assert_eq!(d.inputs.iter().find(|i| i.label == "End at").unwrap().items.len(), 1);
}

/// The axis's gizmo shows whenever its button is pressed, again too, when its position opens and when
/// the axis is clicked.
#[test]
fn a_tapers_axis_button_always_shows_the_gizmo() {
    let mut h = bar();
    h.app.dialog = Some(dialog(&h, "body.taper", vec![vec![body("Bar")]]));
    h.app.cam.fit(&solidcraft_engine::render::view_bounds(&solidcraft_engine::product_scene::extract(&h.app.session).unwrap().bounds));
    h.app.cam.distance *= 2.0;
    h.frames(4);
    let mut placing = |step: Value| {
        h.step(&step).unwrap_or_else(|e| panic!("{step}: {e}"));
        h.frames(3);
        bend(h.app.dialog.as_mut().unwrap()).placing
    };
    let button = |which: &str| json!({"click": {"handle": format!("dialog:deform_axis_from:{which}")}});
    let away = json!({"click": {"world": [0, 0, -20]}});
    assert!(placing(button("place")) && placing(button("place")));
    assert!(!placing(away.clone()) && placing(button("place")));
    assert!(!placing(button("pick")) && placing(button("place")));
    assert!(!placing(away.clone()) && placing(json!({"widget": "Interactive axis position"})));
    assert!(!placing(away.clone()) && placing(json!({"click": {"world": [0, 0, 8]}})));
    let eye = json!({"click": {"handle": "dialog:deform_axis:eye"}});
    assert!(!placing(away) && placing(eye.clone()) && !placing(eye.clone()) && placing(eye));
}

/// One scale by default; unlinked, one for each way across the axis, the second starting as the first,
/// each placed or picked: what is picked gives the scale, and until then it stays.
#[test]
fn a_tapers_scale_unlinks_and_fits_what_is_picked() {
    let mut h = bar();
    let size = bend_box_of(&h);
    h.app.run("solid.box", json!({"corner": [100, 0, 0], "length": 5, "width": 30, "height": 5, "body_name": "Pad"})).unwrap();
    h.app.dialog = Some(dialog(&h, "body.taper", vec![vec![body("Bar")]]));
    h.frames(4);
    let run = |h: &mut Harness, step: Value| {
        h.step(&step).unwrap_or_else(|e| panic!("{step}: {e}"));
        h.frames(3);
    };
    let press = |which: &str| json!({"click": {"handle": format!("dialog:deform_{which}")}});
    let sent = |h: &Harness| {
        let p = params(h, h.app.dialog.as_ref().unwrap());
        ["scale", "fit", "scale_across", "fit_across", "direction"].map(|key| p.get(key).cloned().unwrap_or_default())
    };
    let none = Value::Null;
    let dots = |h: &mut Harness| ["deform:scale", "deform:scale_2"].map(|name| h.at(&json!({"handle": name})).is_ok());
    assert_eq!((sent(&h), dots(&mut h)), ([json!("0.5"), none.clone(), none.clone(), none.clone(), none.clone()], [true, false]));
    run(&mut h, press("scale_from:pick"));
    assert_eq!((&sent(&h)[0], dots(&mut h)), (&json!("0.5"), [false; 2]), "nothing picked yet");
    run(&mut h, press("scale_from:place"));
    run(&mut h, json!({"widget": "Unlink scale"}));
    assert_eq!((sent(&h), dots(&mut h)), ([json!("0.5"), none.clone(), json!("0.5"), none.clone(), none.clone()], [true; 2]));
    assert!(h.widget("End scale X").is_some() && h.widget("End scale Y").is_some());

    // The second to the pad's top.
    run(&mut h, press("scale_2_from:pick"));
    let top = top_face(&h, "Pad");
    h.app.dialog.as_mut().unwrap().inputs.iter_mut().find(|i| i.label == "Scale the other way to").unwrap().items = vec![top];
    h.frames(3);
    let now = sent(&h);
    assert!(now[2].is_null() && !now[3].is_null(), "{now:?}");
    let scales = |h: &Harness| {
        let d = h.app.dialog.as_ref().unwrap();
        let Kind::DeformBody(k) = &d.kind else { panic!("deform dialog") };
        crate::dialogs_deform_body::range(&h.app, k, &d.inputs, &d.extra).unwrap().scales.unwrap()
    };
    assert!((scales(&h)[1] - 30.0 / size.y).abs() < 1e-9 && scales(&h)[0] == 0.5, "{:?}", scales(&h));
    assert_eq!(dots(&mut h), [true, false]);

    // The preview is the kernel's solid, and it reopens as it was.
    let d = h.app.dialog.take().unwrap();
    let Kind::DeformBody(k) = &d.kind else { panic!("deform dialog") };
    let map = crate::deform_preview::drawn(&h.app, k, &d.inputs, &d.extra).expect("a map");
    fast_matches_kernel(&mut h, &d, &map, 2e-3);
    dialogs::run_dialog(&mut h.app, &d).expect("the taper runs");
    let id = h.app.session.doc.features.last().unwrap().id;
    let mut again = dialogs::for_feature(&h.app, id, None).expect("taper reopens");
    let k = bend(&mut again);
    assert_eq!((k.unlinked, k.fits, k.scale.as_str()), (true, [false, true], "0.5"));

    // Linked, the larger of the two ratios; unlinked from a picked one, both ways take it.
    let mut d = dialog(&h, "body.taper", vec![vec![body("Pad")]]);
    bend(&mut d).fits[0] = true;
    d.deform_picks();
    d.inputs.iter_mut().find(|i| i.label == "Scale to").unwrap().items = vec![top_face(&h, "Pad")];
    h.app.dialog = Some(d);
    h.frames(3);
    run(&mut h, json!({"widget": "Unlink scale"}));
    let now = sent(&h);
    assert!(!now[1].is_null() && now[1] == now[3], "{now:?}");
}

/// The top face of a box, as picked in its middle.
fn top_face(h: &Harness, name: &str) -> Sel {
    let state = h.app.session.model.state();
    let mb = state.body(name).unwrap();
    let mesh = mb.mesh();
    let b = mesh.bounds();
    let point = cad_values::Vec3::new(0.5 * (b.min.x + b.max.x), 0.5 * (b.min.y + b.max.y), b.max.z);
    let index = (0..mb.body.face_count())
        .find(|i| dialogs::planar_face(&h.app.session, name, *i).is_some_and(|(o, n)| n.z > 0.99 && (o.z - point.z).abs() < 1e-6))
        .unwrap();
    Sel::Face { body: name.into(), index, point }
}

fn bend_box_of(h: &Harness) -> cad_values::Vec3 {
    let (min, max) = crate::dialogs_deform_body::bounds(&h.app, &["Bar".to_string()]).unwrap();
    max - min
}

/// A taper that scaled one way only opens as one with a scale each way, the other 1, and stays the same.
#[test]
fn a_one_way_taper_reopens_unlinked() {
    let mut h = bar();
    h.app.run("body.taper", json!({"bodies": ["Bar"], "axis": "Z", "length": 20, "scale": 0.5, "direction": "Y"})).unwrap();
    let id = h.app.session.doc.features.last().unwrap().id;
    let d = dialogs::for_feature(&h.app, id, None).expect("taper reopens");
    let p = params(&h, &d);
    assert_eq!((&p["scale"], &p["scale_across"], &p["direction"]), (&json!("0.5"), &json!("1"), &json!("Y")), "{p}");
}

/// The way a placed axis runs is chosen by name; the longest side is the default.
#[test]
fn a_tapers_direction_is_chosen_by_name() {
    let mut h = bar();
    h.app.dialog = Some(dialog(&h, "body.taper", vec![vec![body("Bar")]]));
    h.frames(3);
    assert!(h.widget("Auto (Z)").is_some());
    for (choice, sent) in [(Some("X"), "X"), (None, "Z")] {
        bend(h.app.dialog.as_mut().unwrap()).new_direction = Some(choice);
        h.frames(2);
        assert_eq!(params(&h, h.app.dialog.as_ref().unwrap())["range"]["direction"], json!(sent));
    }
}

/// A start picked past the end tapers the other way, in the preview as in the kernel's solid.
#[test]
fn a_tapers_picked_ends_match_the_kernel_either_way_round() {
    for (first, last) in [("Low", "High"), ("High", "Low")] {
        let mut h = bar();
        for (name, z) in [("Low", 10), ("High", 30)] {
            h.app.run("construct.plane.offset", json!({"base": "XY", "offset": z, "name": name})).unwrap();
        }
        let mut d = dialog(&h, "body.taper", vec![vec![body("Bar")]]);
        bend(&mut d).limits = [true, true];
        d.deform_picks();
        for (label, name) in [("Start at", first), ("End at", last)] {
            d.inputs.iter_mut().find(|i| i.label == label).unwrap().items = vec![Sel::Plane { name: name.into(), feature: None }];
        }
        let Kind::DeformBody(k) = &d.kind else { panic!("deform dialog") };
        let map = crate::deform_preview::drawn(&h.app, k, &d.inputs, &d.extra).expect("a map");
        fast_matches_kernel(&mut h, &d, &map, 2e-3);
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
        assert_eq!((k.start.as_str(), k.end.as_str(), k.picked), (first, last, true));
        assert_eq!(params(&h, &d)["axis"], json!("Z"));
        h.app.run("edit.undo", json!({})).unwrap();
    }
}

#[test]
fn each_dialog_asks_for_what_its_command_needs() {
    let h = bar();
    let no_bodies = dialog(&h, "body.taper", vec![vec![], vec![axis("Z")]]);
    assert!(dialogs::apply_commands(&h.app, &no_bodies).is_err());
    // An axis, plane, place or line still to be picked leaves the value as it was placed.
    for command in ["body.twist", "body.taper", "body.bend"] {
        let mut d = dialog(&h, command, vec![vec![body("Bar")]]);
        let placed = params(&h, &d);
        let k = bend(&mut d);
        (k.picked, k.limits, k.zero, k.align) = (true, [true; 2], true, true);
        d.deform_picks();
        assert_eq!(dialogs::preview_commands(&h.app, &d).unwrap()[0].1, placed, "{command}");
        // Bend's OK waits for its axis and plane.
        assert_eq!(dialogs::apply_commands(&h.app, &d).is_ok(), command != "body.bend", "{command}");
    }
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

fn frame_of(h: &Harness, d: &Dialog) -> BendMap {
    let Kind::DeformBody(k) = &d.kind else { panic!("deform dialog") };
    crate::deform_preview::bend(&h.app, k, &d.inputs, &d.extra).expect("a bend")
}

/// The neutral plane's point that stays put, the way towards the axis and the way along the part.
fn plane_of(m: &BendMap) -> [cad_values::Vec3; 3] {
    let (normal, axis) = (m.normal().into(), m.axis().into());
    [m.origin().into(), normal, bend_along(normal, axis)]
}

/// The same bend: the same axis line, neutral plane and side.
fn same_bend(a: &BendMap, b: &BendMap) -> bool {
    let near = |v: cad_values::Vec3| v.length() < 1e-5;
    let ([o, n, _], [o2, n2, _]) = (plane_of(a), plane_of(b));
    let [d, d2] = [a, b].map(|m| cad_values::Vec3::from(m.axis()));
    near(n - n2) && near(d.cross(d2)) && (a.radius() - b.radius()).abs() < 1e-5 && near((o - o2).cross(d))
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
    assert!((plane_of(&f)[0] - cad_values::Vec3::new(0.0, 4.0, 25.0)).length() < 1e-9 && (f.radius() - radius).abs() < 1e-9, "{f:?}");
    assert!((plane_of(&f)[1] - cad_values::Vec3::Y).length() < 1e-9, "{f:?}");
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
    assert_eq!((&k.along, again.inputs[1].items.len()), (&Some(axis("Z")), 0), "along Z still, with nothing picked to align to");
}

/// A bend saved with a ring, as test builds made it, opens as the plane that bends the same: on each
/// side of the bar, and along each of its directions.
#[test]
fn a_bend_saved_with_a_ring_opens_as_a_plane() {
    use solidcraft_engine::geom::prelude::*;
    for along in ["X", "Y", "Z"] {
        for turn in ["0 deg", "90 deg", "-90 deg", "30 deg"] {
            let mut h = bar();
            let mut d = dialog(&h, "body.bend", vec![vec![body("Bar")]]);
            let k = bend(&mut d);
            (k.along, k.bend) = (Some(axis(along)), "10 deg".into());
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
                (plane_of(&frame)[0] - ring.neutral).length() < 1e-5 && (plane_of(&frame)[1] - ring.towards).length() < 1e-5,
                "{along} {turn}: {frame:?} {ring:?}"
            );
            assert!((frame.radius() - 56.0).abs() < 1e-5, "{along} {turn}: {frame:?}");
        }
    }
}

/// Bend takes a picked neutral plane and bend axis, as references, and reopens on them.
#[test]
fn a_bend_takes_its_picks_and_reopens_on_them() {
    let mut h = bar();
    h.app.run("construct.axis.two_points", json!({"a": {"point": [50, 0, 20]}, "b": {"point": [50, 10, 20]}, "name": "Pin"})).unwrap();
    let mut d = dialog(&h, "body.bend", vec![vec![body("Bar")]]);
    let k = bend(&mut d);
    k.picked = true;
    pick(&mut d, "Axis", axis("Pin"));
    pick(&mut d, "Neutral plane", plane("YZ"));
    let f = frame_of(&h, &d);
    assert!((f.radius() - 50.0).abs() < 1e-9 && (plane_of(&f)[0] - cad_values::Vec3::new(0.0, 0.0, 20.0)).length() < 1e-9, "{f:?}");
    let p = params(&h, &d);
    assert_eq!((&p["axis"], &p["neutral"], p.get("plane"), p.get("range")), (&json!("Pin"), &json!("YZ"), None, None));
    dialogs::run_dialog(&mut h.app, &d).expect("bend runs");
    let id = h.app.session.doc.features.iter().find(|f| matches!(f.kind, FeatureKind::BendBody { .. })).unwrap().id;
    h.app.run("timeline.rollback", json!({"feature": id})).ok();
    let mut again = dialogs::for_feature(&h.app, id, None).expect("bend reopens");
    let k = bend(&mut again);
    assert!(k.picked);
    let filled: Vec<_> = again.inputs.iter().filter(|i| !i.items.is_empty()).map(|i| i.label).collect();
    assert_eq!(filled, ["Bodies", "Axis", "Neutral plane"]);
    assert!(same_bend(&f, &frame_of(&h, &again)));
}

/// Bend goes round a picked sketch circle, as its command does: the axis through the circle's centre,
/// square to its sketch (its radius is not used), with a line of the same sketch as the neutral plane.
/// A plate 1.2 thick along y = 0 to -1.2, a circle centred at (0, 30) on XY and a line along y = 0 give
/// the bend of radius 30 that the command's own test has. OK ran nothing before: the dialog read a
/// sketch curve as an axis only when it was straight.
#[test]
fn a_bend_goes_round_a_picked_sketch_circle() {
    let mut h = Harness::new();
    h.app.run("solid.box", json!({"corner": [0, -1.2, -4], "length": 20, "width": 1.2, "height": 8, "body_name": "Plate"})).unwrap();
    let sketch = h.app.run("sketch.create", json!({"plane": "XY", "name": "Wrap"})).unwrap()["sketch"].as_u64().unwrap();
    let circle =
        h.app.run("sketch.circle.center", json!({"center": [0, 30], "diameter": 10})).unwrap()["created"]["curves"][0].as_str().unwrap().to_string();
    let line = h.app.run("sketch.line", json!({"points": [[-5, 0], [25, 0]]})).unwrap()["created"]["curves"][0].as_str().unwrap().to_string();
    h.app.run("sketch.finish", json!({})).unwrap();
    let curve = |id: &str| Sel::SketchCurve { id: id.into(), sketch: Some(sketch) };
    let mut d = dialog(&h, "body.bend", vec![vec![body("Plate")]]);
    bend(&mut d).picked = true;
    pick(&mut d, "Axis", curve(&circle));
    pick(&mut d, "Neutral plane", curve(&line));
    let f = frame_of(&h, &d);
    assert!((f.radius() - 30.0).abs() < 1e-9, "{f:?}");
    let p = params(&h, &d);
    assert_eq!((&p["axis"], &p["neutral"]), (&json!({"curve": circle, "sketch": sketch}), &json!({"curve": line, "sketch": sketch})), "{p}");
    dialogs::run_dialog(&mut h.app, &d).expect("bend runs");
    let state = h.app.session.model.state();
    let m = solidcraft_engine::kernel::measure(&state.body("Plate").unwrap().body).unwrap();
    let bent = 20.0 * 8.0 * 1.2 * (1.0 + 1.2 / (2.0 * 30.0));
    assert!((m.volume - bent).abs() < 0.1, "volume {} against {bent}", m.volume);
}

/// Bend's axis and neutral plane are both picked or both placed, as the toggle says, and its start and end
/// each by the buttons in their rows. Every mix bends in the view as its feature does, and comes back as it
/// was left.
#[test]
fn a_bend_is_placed_or_goes_by_reference_geometry() {
    let mut h = Harness::new();
    h.app.run("solid.box", json!({"corner": [0, 0, 0], "length": 80, "width": 16, "height": 12, "body_name": "Bar"})).unwrap();
    h.app.run("construct.axis.two_points", json!({"a": {"point": [30, 0, 66]}, "b": {"point": [30, 10, 66]}, "name": "Pin"})).unwrap();
    h.app.run("construct.plane.offset", json!({"base": "XY", "offset": 4, "name": "Layer"})).unwrap();
    h.app.run("construct.plane.offset", json!({"base": "YZ", "offset": 20, "name": "Low"})).unwrap();
    h.app.run("construct.plane.offset", json!({"base": "YZ", "offset": 70, "name": "High"})).unwrap();
    let mut d = dialog(&h, "body.bend", vec![vec![body("Bar")]]);
    let k = bend(&mut d);
    (k.bend, k.start, k.end) = ("40 deg".into(), "5 mm".into(), "8 mm".into());
    k.place[2] = "3 mm".into();
    let placed = params(&h, &d);
    h.app.dialog = Some(d);
    h.frames(4);
    let sent = |h: &Harness| params(h, h.app.dialog.as_ref().unwrap());
    let set = |h: &mut Harness, label: &str, sel: Sel| {
        h.app.dialog.as_mut().unwrap().inputs.iter_mut().find(|i| i.label == label).unwrap().items = vec![sel];
        h.frames(2);
    };
    let active = |h: &Harness| h.app.dialog.as_ref().map(|d| d.inputs[d.active].label).unwrap();
    let filled = |h: &Harness, label: &str| h.app.dialog.as_ref().unwrap().inputs.iter().any(|i| i.label == label && !i.items.is_empty());
    let toggle = |h: &mut Harness, side: &str| {
        h.step(&json!({"click": {"handle": format!("dialog::{side}")}})).unwrap_or_else(|e| panic!("{side}: {e}"));
        h.frames(3);
    };
    let rows = [("start", "Start at", plane("Low")), ("end", "End at", plane("High"))];
    for mix in 0..8_u32 {
        let picked = mix & 4 != 0;
        if picked {
            let before = sent(&h);
            toggle(&mut h, "Reference geo");
            if !filled(&h, "Axis") {
                assert_eq!(active(&h), "Axis");
                let shown = |h: &Harness| dialogs::preview_commands(&h.app, h.app.dialog.as_ref().unwrap()).unwrap()[0].1.clone();
                assert_eq!(shown(&h), before, "nothing changes yet");
                set(&mut h, "Axis", axis("Pin"));
                assert_eq!(shown(&h), before, "nothing changes until both are picked");
                assert!(dialogs::apply_commands(&h.app, h.app.dialog.as_ref().unwrap()).is_err(), "OK waits for the plane");
                set(&mut h, "Neutral plane", plane("Layer"));
            } else {
                assert_eq!(active(&h), "Bodies", "nothing is left to pick");
            }
        }
        let on: Vec<_> = rows.iter().enumerate().filter(|(i, _)| mix & (1 << i) != 0).map(|(_, r)| r.clone()).collect();
        for (row, label, sel) in &on {
            let before = sent(&h);
            press(&mut h, row, "pick");
            // What an earlier mix picked is still there.
            if !filled(&h, label) {
                assert_eq!(active(&h), *label);
                assert_eq!(sent(&h), before, "nothing changes until {label} is picked");
            }
            set(&mut h, label, sel.clone());
        }
        let p = sent(&h);
        let has = |row: &str| if row == "bend" { picked } else { on.iter().any(|(r, ..)| *r == row) };
        for (row, key) in [("bend", "neutral"), ("bend", "axis"), ("start", "first_limit"), ("end", "second_limit")] {
            assert_eq!(p.get(key).is_some(), has(row), "{mix} {key}: {p}");
        }
        // The dots of what is picked are gone, the others there.
        for (handle, row) in [("deform:bend", "bend"), ("deform:start", "start"), ("deform:end", "end")] {
            assert_eq!(h.at(&json!({"handle": handle})).is_ok(), !has(row), "{mix} {handle}");
        }
        let d = h.app.dialog.take().unwrap();
        let shown = frame_of(&h, &d);
        // From start to end along the bar, though the pin runs the way that would turn that round.
        assert!(plane_of(&shown)[2].x > 0.9, "{mix}: {shown:?}");
        dialogs::run_dialog(&mut h.app, &d).unwrap_or_else(|e| panic!("{mix}: {e}"));
        // The feature's body lies where the view showed it.
        let ends = |v: &dyn Fn(cad_values::Vec3) -> cad_values::Vec3| [0.0, 80.0].map(|x| v(cad_values::Vec3::new(x, 0.0, 4.0)));
        let map = |p: cad_values::Vec3| place(shown.drawn().point(<[f64; 3]>::from(p).into()));
        let mesh = h.app.session.model.state().body("Bar").unwrap().mesh();
        for corner in ends(&map) {
            let gap = mesh.positions.iter().map(|q| (*q - corner).length()).fold(f64::INFINITY, f64::min);
            assert!(gap < 4.1, "{mix}: {corner:?} is {gap} from the body");
        }
        let id = h.app.session.doc.features.last().unwrap().id;
        h.app.run("timeline.step_back", json!({})).unwrap();
        let again = dialogs::for_feature(&h.app, id, None).expect("reopens");
        assert!(same_bend(&shown, &frame_of(&h, &again)), "{mix}: {shown:?} {:?}", frame_of(&h, &again));
        let Kind::DeformBody(k) = &again.kind else { panic!("deform dialog") };
        assert_eq!([k.limits[0], k.limits[1], k.picked], [0, 1, 2].map(|i| mix & (1 << i) != 0));
        assert_eq!(k.beside, [false; 2]);
        // The step back and the bend.
        for _ in 0..2 {
            h.app.run("edit.undo", json!({})).unwrap();
        }
        assert!(!h.app.session.doc.features.iter().any(|f| matches!(f.kind, FeatureKind::BendBody { .. })), "{mix}");
        // Placed again all is as it was, and what was picked is kept for the next time.
        h.app.dialog = Some(d);
        h.frames(3);
        for (row, ..) in &on {
            press(&mut h, row, "place");
        }
        if picked {
            toggle(&mut h, "Interactive");
            assert_eq!(active(&h), "Bodies", "Align to does not take the next click");
            assert!(bend(h.app.dialog.as_mut().unwrap()).placing, "the gizmo shows");
            bend(h.app.dialog.as_mut().unwrap()).placing = false;
        }
        assert_eq!(sent(&h), placed, "{mix}");
    }
}

/// A bend a script made by an axis and a plane alone starts at the end its axis's way round says. The
/// dialog, which goes by the bar, shows it from there, and OK leaves the body as it was.
#[test]
fn a_bend_stored_by_its_axis_keeps_its_ends() {
    for dir in [1, -1] {
        let mut h = Harness::new();
        h.app.run("solid.box", json!({"corner": [0, 0, 0], "length": 80, "width": 16, "height": 12, "body_name": "Bar"})).unwrap();
        let p = json!({"bodies": ["Bar"], "axis": {"origin": [40, 0, 66], "dir": [0, dir, 0]}, "neutral": "XY", "range": {"start": 5, "end": 20}});
        let id = h.app.run("body.bend", p).unwrap()["feature"].as_u64().unwrap();
        let bounds = |h: &Harness| h.app.session.model.state().body("Bar").unwrap().mesh().bounds();
        let before = bounds(&h);
        let mut d = dialogs::for_feature(&h.app, id, None).expect("reopens");
        let k = bend(&mut d);
        assert_eq!([k.start.as_str(), k.end.as_str()], if dir == 1 { ["20 mm", "5 mm"] } else { ["5 mm", "20 mm"] });
        dialogs::run_dialog(&mut h.app, &d).expect("the edit runs");
        let after = bounds(&h);
        assert!((after.min - before.min).length() < 0.02 && (after.max - before.max).length() < 0.02, "{dir}: {before:?} {after:?}");
    }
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
fn fast_matches_kernel(h: &mut Harness, d: &Dialog, map: &Drawn, flats: f64) {
    use cad_values::Vec3;
    let mesh = h.app.session.model.state().body("Bar").unwrap().mesh();
    let (mut lo, mut hi, mut volume, mut turned) = (Vec3::new(1e9, 1e9, 1e9), Vec3::new(-1e9, -1e9, -1e9), 0.0, 0);
    map.draw(
        &shape(&mesh),
        |t| {
            let t = t.map(|(p, n)| (place(p), way(n)));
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
        fast_matches_kernel(&mut h, &d, &frame.drawn(), 4e-3);
    }
}

/// Over part of the bar, eased or by a formula, both ways across alike and each by its own, and about an axis
/// moved to the bar's side and tilted.
#[test]
fn the_fast_twist_and_taper_previews_match_the_kernel() {
    let straight = ["0 mm", "0 mm", "0 mm", "0 deg", "0 deg", "0 deg"];
    let cases: [(&str, &str, [usize; 2], &str, Option<&str>, [&str; 6]); 8] = [
        ("body.twist", "70 deg", [0, 0], "", None, straight),
        ("body.twist", "-50 deg", [1, 2], "", None, straight),
        ("body.taper", "0.5", [0, 0], "", None, straight),
        ("body.taper", "1.6", [1, 1], "", Some("1.3"), straight),
        ("body.taper", "0.6", [0, 0], "u^2", None, straight),
        ("body.twist", "40 deg", [0, 0], "", None, ["10 mm", "0 mm", "4 mm", "10 deg", "-15 deg", "0 deg"]),
        ("body.taper", "0.7", [0, 0], "", None, ["10 mm", "-3 mm", "-20 mm", "20 deg", "0 deg", "0 deg"]),
        ("body.taper", "0.7", [0, 0], "", Some("1"), ["0 mm", "0 mm", "0 mm", "20 deg", "5 deg", "0 deg"]),
    ];
    for (command, amount, ends, formula, other, place) in cases {
        let mut h = bar();
        let mut d = dialog(&h, command, vec![vec![body("Bar")]]);
        let k = bend(&mut d);
        (k.unlinked, k.scale_2) = (other.is_some(), other.unwrap_or_default().into());
        (k.start, k.end, k.angle, k.scale, k.ends, k.formula) = ("6 mm".into(), "9 mm".into(), amount.into(), amount.into(), ends, formula.into());
        k.place = place.map(Into::into);
        if let Some(rate) = &mut k.rate {
            // By that angle over the whole bar.
            (rate.per, rate.per_set) = ("40 mm".into(), true);
        }
        let Kind::DeformBody(k) = &d.kind else { panic!("deform dialog") };
        let map = crate::deform_preview::drawn(&h.app, k, &d.inputs, &d.extra).unwrap_or_else(|| panic!("{command} {amount}"));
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
    run(&mut h, json!({"widget": "Interactive axis position"}));
    assert!(state(&mut h).0);
    bend(h.app.dialog.as_mut().unwrap()).place = ["4 mm", "0 mm", "3 mm", "10 deg", "0 deg", "0 deg"].map(Into::into);
    h.frames(2);
    run(&mut h, json!({"widget": "Axis offset X"}));
    assert!(state(&mut h).0, "the axis's own fields keep it");
    run(&mut h, json!({"widget": "Interactive axis position (moved)"}));
    assert!(!state(&mut h).0 && h.widget("Axis offset X").is_none(), "closed");
    run(&mut h, json!({"widget": "Interactive axis position (moved)"}));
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
/// the box is empty and the axis runs through the bar's middle until another is picked.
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
    assert_eq!(params(&h, &d)["range"]["direction"], json!("Z"));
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
        ("body.taper", vec!["deform:start", "deform:end", "deform:scale", "deform:scale_2"]),
    ] {
        for unlinked in [false, true] {
            if unlinked && command != "body.taper" {
                continue;
            }
            for view in [StandardView::Top, StandardView::Front, StandardView::Right] {
                let mut h = bar();
                h.app.dialog = Some(dialog(&h, command, vec![vec![body("Bar")]]));
                let k = bend(h.app.dialog.as_mut().unwrap());
                (k.unlinked, k.scale_2) = (unlinked, "0.8".into());
                (k.by_radius, k.radius) = (true, "40 mm".into());
                h.app.cam.set_view(view);
                h.app.cam.fit(&solidcraft_engine::render::view_bounds(&solidcraft_engine::product_scene::extract(&h.app.session).unwrap().bounds));
                h.app.cam.distance *= 2.0;
                h.frames(4);
                let names = names.iter().filter(|n| unlinked || **n != "deform:scale_2");
                let at: Vec<_> = names.map(|n| (*n, h.at(&json!({"handle": n})).unwrap())).collect();
                for (i, (a, p)) in at.iter().enumerate() {
                    for (b, q) in &at[i + 1..] {
                        let apart = cad_geom::det::hypot(p[0] - q[0], p[1] - q[1]);
                        assert!(meet(view, a, b) || apart > 12.0, "{command} {view:?} unlinked {unlinked}: {a} {b} {apart:.1} px");
                    }
                }
            }
        }
    }
}

/// Taper's size follows a drag of its slanted dot, linked and each way by its own.
#[test]
fn the_slanted_dots_follow_their_drag() {
    for (command, name, unlinked) in
        [("body.taper", "deform:scale", false), ("body.taper", "deform:scale", true), ("body.taper", "deform:scale_2", true)]
    {
        let mut h = bar();
        h.app.dialog = Some(dialog(&h, command, vec![vec![body("Bar")]]));
        let k = bend(h.app.dialog.as_mut().unwrap());
        (k.unlinked, k.scale_2) = (unlinked, "0.5".into());
        h.app.cam.set_view(solidcraft_viewport::StandardView::Top);
        h.app.cam.fit(&solidcraft_engine::render::view_bounds(&solidcraft_engine::product_scene::extract(&h.app.session).unwrap().bounds));
        h.app.cam.distance *= 4.0;
        h.frames(4);
        let at = |h: &mut Harness| h.at(&json!({"handle": name})).unwrap();
        let from = at(&mut h);
        // Straight right on the screen, a way the first ones move by; the second moves up.
        let up = name == "deform:scale_2";
        let to = if up { [from[0], from[1] - 40.0] } else { [from[0] + 40.0, from[1]] };
        h.step(&json!({"drag": [from, to]})).unwrap();
        h.frames(3);
        let now = at(&mut h);
        assert!(if up { now[1] < from[1] - 10.0 } else { now[0] > from[0] + 10.0 }, "{command} {name} {unlinked}: {from:?} {now:?}");
        // The other way's scale is as it was.
        let k = bend(h.app.dialog.as_mut().unwrap());
        assert_eq!(if up { &k.scale } else { &k.scale_2 }, "0.5");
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
/// angle it is dragged to. Edit Feature opens on them. They stop at a picked axis.
#[test]
fn a_bends_start_and_end_are_dragged() {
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
    let k = bend(&mut d);
    k.picked = true;
    pick(&mut d, "Axis", axis("Pin"));
    pick(&mut d, "Neutral plane", plane("XY"));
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
    use solidcraft_engine::geom::prelude::*;
    use solidcraft_kernel::services::deform_place::plane_turned;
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

/// A direction picked for a turned axis starts it straight along that direction, its point
/// where it was; the choice of directions names the side used while none is chosen.
#[test]
fn a_picked_direction_starts_the_placement_afresh() {
    for (command, longest) in [("body.taper", "Auto (Z)"), ("body.twist", "Auto (Z)")] {
        let mut h = bar();
        h.app.dialog = Some(dialog(&h, command, vec![vec![body("Bar")]]));
        h.frames(4);
        assert!(h.widget(longest).is_some(), "{command}");
        let d = h.app.dialog.as_mut().unwrap();
        bend(d).place = ["1 mm", "2 mm", "3 mm", "10 deg", "20 deg", "0 deg"].map(Into::into);
        d.inputs[1].items = vec![axis("X")];
        h.frames(2);
        // Along Z the offsets were by X, Y and Z; along X they are by Y, Z and X.
        assert_eq!(bend(h.app.dialog.as_mut().unwrap()).place, ["2 mm", "3 mm", "1 mm", "0 deg", "0 deg", "0 deg"], "{command}");
        assert!(h.widget(longest).is_none(), "{command}");
    }
}

/// Align to turns Bend's plane along the picked line by its tilts, shows the gizmo and keeps the
/// plane's point. Turned on by hand the pick goes and the turn stays; taken out, the pick takes its turn
/// with it. The feature keeps the turn.
#[test]
fn align_to_turns_the_neutral_plane() {
    let mut h = Harness::new();
    h.app.run("solid.box", json!({"corner": [0, 0, 0], "length": 80, "width": 16, "height": 12, "body_name": "Bar"})).unwrap();
    for (name, to) in [("Plan", [40, 30, 0]), ("Slope", [40, 0, -30])] {
        h.app.run("construct.axis.two_points", json!({"a": {"point": [0, 0, 0]}, "b": {"point": to}, "name": name})).unwrap();
    }
    h.app.dialog = Some(dialog(&h, "body.bend", vec![vec![body("Bar")]]));
    h.frames(4);
    bend(h.app.dialog.as_mut().unwrap()).place = ["1 mm", "2 mm", "3 mm", "10 deg", "20 deg", "5 deg"].map(Into::into);
    let align = |h: &mut Harness, to: Option<&str>| {
        let d = h.app.dialog.as_mut().unwrap();
        d.active = 1;
        d.inputs[1].items = to.map(axis).into_iter().collect();
        bend(d).placing = false;
        h.frames(3);
    };
    let place = |h: &mut Harness| bend(h.app.dialog.as_mut().unwrap()).place.clone();
    let along = |h: &Harness| plane_of(&frame_of(h, h.app.dialog.as_ref().unwrap()))[2];
    // Along X the three directions are Y, Z and X.
    align(&mut h, Some("Plan"));
    assert_eq!(place(&mut h), ["1 mm", "2 mm", "3 mm", "0 deg", "36.87 deg", "0 deg"]);
    assert!((along(&h) - cad_values::Vec3::new(0.8, 0.6, 0.0)).length() < 1e-5);
    assert!(bend(h.app.dialog.as_mut().unwrap()).placing);
    align(&mut h, Some("Slope"));
    assert!((along(&h) - cad_values::Vec3::new(0.8, 0.0, -0.6)).length() < 1e-5);
    let turned = place(&mut h);
    assert_eq!(turned[3], "36.87 deg");
    // Taken out again.
    align(&mut h, None);
    assert_eq!(place(&mut h), ["1 mm", "2 mm", "3 mm", "0 deg", "0 deg", "0 deg"]);
    // Turned on by hand.
    align(&mut h, Some("Plan"));
    bend(h.app.dialog.as_mut().unwrap()).place[5] = "15 deg".into();
    h.frames(3);
    let d = h.app.dialog.as_ref().unwrap();
    assert_eq!((d.inputs[1].items.len(), d.active), (0, 0));
    assert_eq!(place(&mut h)[3..], ["0 deg", "36.87 deg", "15 deg"]);
    let d = h.app.dialog.take().unwrap();
    let shown = frame_of(&h, &d);
    dialogs::run_dialog(&mut h.app, &d).expect("bend runs");
    let id = h.app.session.doc.features.last().unwrap().id;
    h.app.run("timeline.step_back", json!({})).unwrap();
    assert!(same_bend(&shown, &frame_of(&h, &dialogs::for_feature(&h.app, id, None).expect("reopens"))));
}

/// Twist's rate is given or comes from picked geometry, as the toggle says. Each side keeps what it had, and
/// with nothing left to pick a click goes to the bodies.
#[test]
fn a_twists_rate_is_given_or_aligned() {
    let mut h = bar();
    let mut d = dialog(&h, "body.twist", vec![vec![body("Bar")]]);
    bend(&mut d).angle = "25 deg".into();
    h.app.dialog = Some(d);
    h.frames(4);
    let toggle = |h: &mut Harness, side: &str| {
        h.step(&json!({"click": {"handle": format!("dialog::{side}")}})).unwrap_or_else(|e| panic!("{side}: {e}"));
        h.frames(3);
    };
    let active = |h: &Harness| h.app.dialog.as_ref().map(|d| d.inputs[d.active].label).unwrap();
    let sent = |h: &Harness| params(h, h.app.dialog.as_ref().unwrap());
    let given = sent(&h);
    assert!(h.widget("Twist rate").is_some() && h.widget("Per").is_some());
    toggle(&mut h, "Reference geo");
    assert!(h.widget("Twist rate").is_none() && h.widget("Per").is_none());
    assert_eq!((active(&h), sent(&h)), ("Align to", given.clone()), "nothing changes until a line is picked");
    h.app.dialog.as_mut().unwrap().inputs.iter_mut().find(|i| i.label == "Align to").unwrap().items = vec![axis("Y")];
    h.frames(2);
    let aligned = sent(&h);
    assert_ne!(aligned, given);
    for _ in 0..2 {
        toggle(&mut h, "Interactive");
        assert_eq!((active(&h), sent(&h)), ("Bodies", given.clone()));
        toggle(&mut h, "Reference geo");
        assert_eq!((active(&h), sent(&h)), ("Bodies", aligned.clone()));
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
        let side = if z > 0 { "End at" } else { "Start at" };
        let filled: Vec<_> = d.inputs.iter().filter(|i| !i.items.is_empty()).map(|i| i.label).collect();
        assert_eq!(filled, ["Bodies", "Axis", "Zero at", side], "{limit} {z}");
        let k = bend(&mut d);
        assert_eq!((k.angle.as_str(), k.rate.as_ref().unwrap().per.as_str()), ("10 deg", "10 mm"));
        let p = params(&h, &d);
        assert_eq!((&p["range"], &p["zero"]["type"]), (&json!({if z > 0 { "start" } else { "end" }: "0 mm"}), &json!("plane")));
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
    // A picked end stands in for the bar's, also about a placed axis, and a picked zero hides the share.
    let k = bend(&mut d);
    (k.limits, k.zero) = ([false, true], true);
    let at = |z| Sel::Vertex { body: String::new(), point: cad_values::Vec3::new(0.0, 0.0, z) };
    pick(&mut d, "Zero at", at(20.0));
    pick(&mut d, "End at", at(30.0));
    let rate = bend(&mut d).rate.as_mut().unwrap();
    (rate.per, rate.per_set) = ("10 mm".into(), true);
    assert_eq!(ends(&h, &d), [-180.0, 90.0]);
    h.app.dialog = Some(d);
    h.frames(4);
    assert!(h.widget("Per").is_some() && h.widget("Zero position (%)").is_none());
    assert!(h.at(&json!({"handle": "deform:zero"})).is_err() && h.at(&json!({"handle": "deform:end"})).is_err());
    press(&mut h, "zero", "place");
    assert!(h.widget("Zero position (%)").is_some() && h.at(&json!({"handle": "deform:zero"})).is_ok());
}

/// A picked end with an inset measured from it, as older twists have, keeps both until it is placed.
#[test]
fn a_twist_keeps_an_inset_beside_a_picked_end() {
    let mut h = bar();
    let p = json!({"bodies": ["Bar"], "axis": "Z", "range": {"start": "2 mm", "end": "4 mm"}, "per": 10, "angle": 10,
        "first_limit": {"point": [0, 0, 10]}});
    let id = h.app.run("body.twist", p).unwrap()["feature"].as_u64().unwrap();
    h.app.dialog = dialogs::for_feature(&h.app, id, None);
    h.frames(4);
    let sent = |h: &Harness| params(h, h.app.dialog.as_ref().unwrap());
    assert!(h.widget("Start inset").is_some());
    let p = sent(&h);
    assert_eq!((&p["range"]["start"], p.get("first_limit").is_some()), (&json!("2 mm"), true), "{p}");
    press(&mut h, "start", "place");
    press(&mut h, "start", "pick");
    let p = sent(&h);
    assert_eq!((p["range"].get("start"), p.get("first_limit").is_some()), (None, true), "{p}");
}

/// A twist saved with its end's whole angle keeps that: no rate and no zero, and only its axis is picked.
#[test]
fn a_twist_with_a_whole_angle_stays_one() {
    let mut h = bar();
    let id = h.app.run("body.twist", json!({"bodies": ["Bar"], "range": {}, "angle": 60})).unwrap()["feature"].as_u64().unwrap();
    h.app.dialog = dialogs::for_feature(&h.app, id, None);
    h.frames(4);
    assert!(h.widget("Angle").is_some() && h.widget("Per").is_none() && h.widget("Zero position (%)").is_none());
    for row in ["start", "end", "angle", "zero"] {
        assert!(h.at(&json!({"handle": format!("dialog:deform_{row}_from:pick")})).is_err(), "{row}");
    }
    press(&mut h, "axis", "pick");
    let mut d = h.app.dialog.take().unwrap();
    assert_eq!(d.inputs.iter().map(|i| i.label).collect::<Vec<_>>(), ["Bodies", "Axis"]);
    pick(&mut d, "Axis", axis("Z"));
    assert_eq!(params(&h, &d)["axis"], json!("Z"));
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
    use crate::dialogs_deform_body::range;
    let mut h = Harness::new();
    h.app.run("solid.box", json!({"corner": [-10, -2, 0], "length": 20, "width": 4, "height": 40, "body_name": "Bar"})).unwrap();
    let slope = 30.0_f64.to_radians();
    let dir = [cad_geom::det::cos(slope), cad_geom::det::sin(slope), 0.0];
    let line = |z: f64| json!({"refs": [{"point": [0, 0, z]}, {"point": [dir[0], dir[1], z]}], "with": {"name": format!("Line {z}")}});
    h.app.run("construct.axis", line(40.0)).unwrap();
    h.app.run("construct.axis", line(0.0)).unwrap();
    let mut d = dialog(&h, "body.twist", vec![vec![body("Bar")]]);
    bend(&mut d).align = true;
    pick(&mut d, "Align to", axis("Line 40"));
    let turns = |h: &Harness, d: &Dialog| {
        let Kind::DeformBody(k) = &d.kind else { panic!("deform dialog") };
        range(&h.app, k, &d.inputs, &d.extra)
            .and_then(|g| g.twist)
            .map(|t| [t.at_ends.0, t.at_ends.1, t.aligned.unwrap().1].map(|a| (a.to_degrees() * 10.0).round() / 10.0))
    };
    // 30 degrees over the bar's 40 mm are 7.5 for each 10.
    assert_eq!(turns(&h, &d), Some([0.0, 30.0, 7.5]));
    // The bar's thin side, turned the other way; along the axis there is none to line up.
    pick(&mut d, "Side to align", axis("Y"));
    assert_eq!(turns(&h, &d), Some([0.0, -60.0, -15.0]));
    pick(&mut d, "Side to align", axis("Z"));
    assert_eq!(turns(&h, &d), None);
    d.inputs.iter_mut().find(|i| i.label == "Side to align").unwrap().items.clear();
    // A line close to the zero gives the direction only: the end turns by the same, not the bar there.
    pick(&mut d, "Align to", axis("Line 0"));
    assert_eq!(turns(&h, &d), Some([0.0, 30.0, 7.5]));
    pick(&mut d, "Align to", axis("Line 40"));
    h.app.dialog = Some(d);
    h.frames(4);
    assert!(h.widget("Twist rate").is_none() && h.widget("Per").is_none());
    assert!(h.at(&json!({"handle": "deform:rate"})).is_err());
    let d = h.app.dialog.take().unwrap();
    dialogs::run_dialog(&mut h.app, &d).expect("the twist runs");
    let top = h.app.session.model.state().body("Bar").unwrap().mesh();
    let across = top.positions.iter().filter(|p| p.z > 39.999).map(|p| (p.y * dir[0] - p.x * dir[1]).abs()).fold(0.0, f64::max);
    assert!((across - 2.0).abs() < 1e-3, "the wide side lies along the line: {across}");
    let id = h.app.session.doc.features.last().unwrap().id;
    let mut d = dialogs::for_feature(&h.app, id, None).expect("reopens");
    assert!(bend(&mut d).align);
    assert_eq!(turns(&h, &d), Some([0.0, 30.0, 7.5]));
    d.inputs.iter_mut().find(|i| i.label == "Align to").unwrap().items.clear();
    assert!(params(&h, &d).get("align").is_none());
}

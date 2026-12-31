//! Curve/Lattice Deform's dialog: points picked and dragged in the view, Undo and Redo, another
//! number of points, the fast preview with its folds, and the feature it makes and opens again.
use crate::context_menu::Target;
use crate::dialogs::{self, Dialog, Kind};
use crate::dialogs_lattice::LatticeBody;
use crate::scenario::Harness;
use serde_json::{Value, json};
use solidcraft_engine::Sel;
use solidcraft_engine::doc::LatticePivot;

/// A 40 x 20 x 10 block, its Curve/Lattice Deform dialog open on it, seen from the corner.
fn open() -> Harness {
    let mut h = Harness::new();
    h.app.run("solid.box", json!({"corner": [0, 0, 0], "length": 40, "width": 20, "height": 10, "body_name": "Block"})).unwrap();
    let mut d = Dialog::for_command(&h.app, "body.lattice").expect("a dialog");
    d.inputs[0].items = vec![Sel::Body { name: "Block".into() }];
    h.app.dialog = Some(d);
    h.frames(6);
    h
}

fn lattice(h: &mut Harness) -> &mut LatticeBody {
    match &mut h.app.dialog.as_mut().expect("open").kind {
        Kind::LatticeBody(k) => k,
        k => panic!("{k:?}"),
    }
}

fn at(name: &str) -> egui::Pos2 {
    crate::scenario::handle_at(name).unwrap_or_else(|| panic!("no {name}"))
}

fn params(h: &Harness) -> Value {
    dialogs::apply_commands(&h.app, h.app.dialog.as_ref().unwrap()).unwrap()[0].1.clone()
}

/// The longest side gets the most points, and the clicks go to the points once a body is picked.
#[test]
fn the_lattice_fits_the_body() {
    let mut h = open();
    let k = lattice(&mut h);
    assert_eq!((k.counts, k.click, k.moves.len()), ([11, 8, 6], 0, 528));
    assert!(dialogs::apply_commands(&h.app, h.app.dialog.as_ref().unwrap()).is_ok(), "a lattice may leave the body as it is");
}

/// A click picks a point, Shift adds one, a click beside them lets go; a box takes the points in it,
/// and the arrow moves them as one change that Undo takes back and Redo makes again.
#[test]
fn points_are_picked_and_dragged() {
    let mut h = open();
    let corner = 10 * 8 * 6 + 5;
    h.step(&json!({"click": {"handle": format!("lattice:{corner}")}})).unwrap();
    assert_eq!(lattice(&mut h).picked.iter().copied().collect::<Vec<_>>(), [corner]);
    h.step(&json!({"click": {"handle": "lattice:5"}, "shift": true})).unwrap();
    assert_eq!(lattice(&mut h).picked.len(), 2);
    // Beside the lattice, and across it.
    let ends: Vec<egui::Pos2> = (0..528).map(|i| at(&format!("lattice:{i}"))).collect();
    let r = egui::Rect::from_points(&ends).expand(12.0);
    let (a, b) = (r.left_top(), r.right_bottom());
    h.step(&json!({"click": [a.x, a.y]})).unwrap();
    assert!(lattice(&mut h).picked.is_empty());
    h.step(&json!({"drag": [[a.x, a.y], [b.x, b.y]]})).unwrap();
    assert_eq!(lattice(&mut h).picked.len(), 528, "the box holds them all");

    h.step(&json!({"click": [a.x, a.y]})).unwrap();
    h.step(&json!({"click": {"handle": format!("lattice:{corner}")}})).unwrap();
    h.frames(3);
    let from = at("move_z");
    h.step(&json!({"drag": [[from.x, from.y], [from.x, from.y - 40.0]]})).unwrap();
    h.frames(3);
    let up = lattice(&mut h).moves[corner];
    assert!(up[2] > 0.5 && up[0] == 0.0 && up[1] == 0.0, "{up:?}");
    let p = params(&h);
    assert_eq!((&p["counts"], &p["moves"]), (&json!([11, 8, 6]), &json!([{"at": [10, 0, 5], "by": up}])));

    let mut d = h.app.dialog.take().unwrap();
    let Kind::LatticeBody(k) = &mut d.kind else { panic!() };
    k.step(&mut d.inputs, true);
    assert!(!k.moved());
    k.step(&mut d.inputs, true);
    assert!(!k.moved() && k.counts == [11, 8, 6], "nothing before that");
    k.step(&mut d.inputs, false);
    assert_eq!(k.moves[corner], up);
}

/// With Shift held a click picks a point the gizmo covers; without it the gizmo has the press. The
/// key is held throughout, as by a hand: a scenario's own click lets go of it before the press.
#[test]
fn shift_picks_through_the_gizmo() {
    let mut h = open();
    let first = 5 * 48 + 3 * 6 + 5;
    lattice(&mut h).picked.insert(first);
    h.frames(3);
    let (from, to) = (at("move_ball"), at("move_x"));
    // A point beside the red arrow's shaft, where the arrow takes a press.
    let along = |p: egui::Pos2| {
        let t = ((p - from).dot(to - from) / (to - from).length_sq()).clamp(0.3, 0.9);
        p.distance(from + (to - from) * t)
    };
    let (i, p) = (0..528).filter(|i| *i != first).map(|i| (i, at(&format!("lattice:{i}")))).min_by(|a, b| along(a.1).total_cmp(&along(b.1))).unwrap();
    let on = from + (to - from) * ((p - from).dot(to - from) / (to - from).length_sq()).clamp(0.3, 0.9);
    assert!(on.distance(p) < 4.0, "no point near the arrow: {}", on.distance(p));
    for shift in [false, true] {
        let m = egui::Modifiers { shift, ..Default::default() };
        let button = |pressed| egui::Event::PointerButton { pos: on, button: egui::PointerButton::Primary, pressed, modifiers: m };
        for events in [vec![egui::Event::PointerMoved(on)], vec![], vec![button(true)], vec![button(false)], vec![]] {
            h.frame_with_modifiers(events, m);
        }
        let k = lattice(&mut h);
        assert_eq!((k.picked.len(), k.moved()), (if shift { 2 } else { 1 }, false), "shift {shift}, point {i}");
        assert!(k.picked.contains(&first));
    }
}

/// The gizmo's squares scale the picked points about their middle.
#[test]
fn the_squares_scale() {
    let mut h = open();
    let ends = [0, 10 * 8 * 6];
    lattice(&mut h).picked.extend(ends);
    h.frames(3);
    let from = at("lattice:scale_all");
    h.step(&json!({"drag": [[from.x, from.y], [from.x + 60.0, from.y + 60.0]]})).unwrap();
    h.frames(2);
    let k = lattice(&mut h);
    let (a, b) = (k.moves[0], k.moves[480]);
    assert!(a[0] < -2.0 && b[0] > 2.0 && (a[0] + b[0]).abs() < 1e-5, "{a:?} {b:?}");
}

/// Another number of points keeps the shape, and going back gives the points as they were.
#[test]
fn another_number_of_points_keeps_the_shape() {
    use crate::dialogs_lattice::refresh;
    let mut h = open();
    lattice(&mut h).moves[5 * 48 + 4 * 6 + 5] = [0.0, 0.0, 6.0];
    let before = lattice(&mut h).moves.clone();
    let mut d = h.app.dialog.take().unwrap();
    let Kind::LatticeBody(k) = &mut d.kind else { panic!() };
    let to = |k: &mut LatticeBody, n: [usize; 3]| {
        k.type_counts(n);
        refresh(&h.app, k, &d.inputs);
    };
    to(k, [5, 8, 6]);
    assert_eq!((k.counts, k.moves.len()), ([5, 8, 6], 240));
    assert!(k.moves.iter().any(|m| m[2] > 0.5), "the bump is still there");
    to(k, [11, 8, 6]);
    assert_eq!(k.moves, before);
}

/// Pulled inside out the preview says so, and the kernel does not work until it is asked.
#[test]
fn the_preview_shows_folds_and_waits_for_the_kernel() {
    let mut h = open();
    lattice(&mut h).moves[5 * 48 + 4 * 6 + 5] = [0.0, 0.0, 3.0];
    h.frames(40);
    assert!(h.app.preview.active && !h.app.preview.busy && !crate::lattice_preview::folds());
    assert!(h.app.preview.answer().is_none(), "only the fast preview");
    lattice(&mut h).moves[5 * 48 + 4 * 6 + 5] = [0.0, 0.0, -60.0];
    h.frames(4);
    assert!(crate::lattice_preview::folds());
}

/// The feature opens again with its points, and moving one on keeps the others.
#[test]
fn a_lattice_opens_again() {
    let mut h = open();
    h.app.dialog = None;
    let moves = json!([{"at": [1, 2, 3], "by": [0.0, 0.0, 1.5]}]);
    h.app.run("body.lattice", json!({"bodies": ["Block"], "counts": [4, 5, 6], "moves": moves, "tolerance": "0.02 mm"})).unwrap();
    let id = h.app.session.doc.features.last().unwrap().id;
    h.app.dialog = dialogs::for_feature(&h.app, id, None);
    h.frames(4);
    assert_eq!(lattice(&mut h).counts, [4, 5, 6]);
    let p = params(&h);
    let p = p.get("params").unwrap_or(&p);
    assert_eq!((&p["moves"], &p["tolerance"], &p["bodies"]), (&moves, &json!("0.02 mm"), &json!(["Block"])));
}

/// Soft selection takes the points round the picked one along, less the farther they lie, and a
/// single point can then be turned and scaled about.
#[test]
fn soft_selection_takes_neighbours_along() {
    let mut h = open();
    let i = 5 * 48 + 3 * 6 + 5;
    let k = lattice(&mut h);
    k.picked.insert(i);
    k.soft.on = true;
    h.frames(3);
    let from = at("move_z");
    h.step(&json!({"drag": [[from.x, from.y], [from.x, from.y - 40.0]]})).unwrap();
    h.frames(3);
    let up = |h: &mut Harness, i: usize| lattice(h).moves[i][2];
    let (own, next, after, far) = (up(&mut h, i), up(&mut h, i + 48), up(&mut h, i + 96), up(&mut h, i + 4 * 48));
    assert!(own > next && next > after && after > 0.0 && far == 0.0, "{own} {next} {after} {far}");
    let from = at("lattice:scale_x");
    let ball = at("move_ball");
    let to = from + (from - ball) * 0.5;
    h.step(&json!({"drag": [[from.x, from.y], [to.x, to.y]]})).unwrap();
    h.frames(2);
    let k = lattice(&mut h);
    assert!(k.moves[i][0] == 0.0 && k.moves[i + 48][0] > 0.0 && k.moves[i - 48][0] < 0.0);
}

/// A selection is saved under the next free name, picked again, kept by Undo and by the feature,
/// and follows the lattice to another number of points.
#[test]
fn selections_are_saved() {
    use crate::dialogs_lattice::refresh;
    let mut h = open();
    let top: std::collections::BTreeSet<usize> = (0..528).filter(|i| i % 6 == 5).collect();
    let k = lattice(&mut h);
    k.picked = top.clone();
    k.save_picked();
    k.picked = [3].into();
    k.save_as = "Corner".into();
    k.save_picked();
    assert_eq!(k.saved.iter().map(|s| s.name.as_str()).collect::<Vec<_>>(), ["Selection 1", "Corner"]);
    k.moves[5] = [0.0, 0.0, 1.0];
    h.frames(3);
    let mut p = params(&h);
    assert_eq!(p["selections"][1], json!({"name": "Corner", "points": [[0, 0, 3]]}));
    if crate::scenario::handle_at("dialog:button::Selection 1").is_none() {
        h.step(&json!({"click": {"handle": "dialog:section:Saved selections"}})).unwrap();
        h.frames(3);
    }
    h.step(&json!({"click": {"handle": "dialog:button::Selection 1"}})).unwrap();
    assert_eq!(lattice(&mut h).picked, top);

    let mut d = h.app.dialog.take().unwrap();
    let Kind::LatticeBody(k) = &mut d.kind else { panic!() };
    k.type_counts([7, 8, 4]);
    refresh(&h.app, k, &d.inputs);
    let layer: std::collections::BTreeSet<usize> = (0..224).filter(|i| i % 4 == 3).collect();
    assert_eq!((&k.saved[0].points, &k.picked), (&layer, &layer));

    p["name"] = json!("L");
    h.app.run("body.lattice", p.clone()).unwrap();
    let id = h.app.session.doc.features.last().unwrap().id;
    h.app.dialog = dialogs::for_feature(&h.app, id, None);
    h.frames(3);
    assert_eq!(lattice(&mut h).saved[0].points, top);
}

/// A 60 x 10 x 4 bar with a sketch of two lines through it, both picked as guide curves.
fn guided() -> (Harness, u64) {
    let mut h = Harness::new();
    h.app.run("solid.box", json!({"corner": [0, -5, -2], "length": 60, "width": 10, "height": 4, "body_name": "Bar"})).unwrap();
    h.app.run("sketch.create", json!({"plane": "XY", "name": "Guides"})).unwrap();
    let mut line = |p: Value| h.app.run("sketch.line", json!({"points": p})).unwrap()["created"]["curves"][0].as_str().unwrap().to_string();
    let ids = [line(json!([[0, 0], [60, 0]])), line(json!([[50, 5], [50, 0.5]]))];
    h.app.run("sketch.finish", json!({})).unwrap();
    let sketch = h.app.session.doc.features.last().unwrap().id;
    let mut d = Dialog::for_command(&h.app, "body.lattice").expect("a dialog");
    d.inputs[0].items = vec![Sel::Body { name: "Bar".into() }];
    d.inputs[1].items = ids.map(|id| Sel::SketchCurve { id, sketch: Some(sketch) }).to_vec();
    h.app.dialog = Some(d);
    h.frames(6);
    (h, sketch)
}

/// Picked curves show with a flat pivot each; its dial, ring and place are dragged in the view, as
/// one change each, and the feature opens again with them.
#[test]
fn guide_curves_bend_the_lattice() {
    let (mut h, sketch) = guided();
    let k = lattice(&mut h);
    assert_eq!((k.curves.len(), k.curve, k.click, k.shapes()), (2, Some(1), 0, false));
    k.show_curve(Some(0));
    h.frames(3);
    let drag = |h: &mut Harness, from: &str, to: egui::Pos2| {
        let from = at(from);
        h.step(&json!({"drag": [[from.x, from.y], [to.x, to.y]]})).unwrap();
        h.frames(3);
    };
    // The dial's knob starts along the curve; a quarter turn takes it up over the pivot.
    let c = at("lattice:pivot_0");
    drag(&mut h, "lattice:pivot_amount", c - egui::vec2(0.0, 72.0));
    let p = lattice(&mut h).curves[0].pivots[0].clone();
    assert!(p.amount > 45.0 && p.amount < 135.0, "{p:?}");
    let (far, place) = (at("lattice:curve_0"), at("lattice:pivot_0"));
    drag(&mut h, "lattice:pivot_0", far);
    let q = lattice(&mut h).curves[0].pivots[0].clone();
    assert!((q.at - 1.0 / 3.0).abs() < 0.05 && q.amount == p.amount, "{q:?} from {place:?}");
    let c = at("lattice:pivot_0");
    let knob = at("lattice:pivot_direction");
    drag(&mut h, "lattice:pivot_direction", c - (knob - c));
    let q = lattice(&mut h).curves[0].pivots[0].clone();
    assert!(q.direction.abs() > 150.0, "{q:?}");
    assert!(!lattice(&mut h).moved(), "the points' own moves are left alone");

    lattice(&mut h).curves[1].parent = Some(0);
    // Twist and taper alone shape the bodies too, and are kept.
    let twisted = &mut lattice(&mut h).curves[1].pivots[0];
    (twisted.twist, twisted.scale, twisted.scaled) = (25.0, 0.8, [false, true, false]);
    assert!(!twisted.idle());
    let made = params(&h);
    assert_eq!((&made["curves"][0]["sketch"], &made["curves"][1]["parent"]), (&json!(sketch), &json!(0)));
    let mut d = h.app.dialog.take().unwrap();
    let Kind::LatticeBody(k) = &mut d.kind else { panic!() };
    let full = k.curves.clone();
    k.step(&mut d.inputs, true);
    assert_eq!(k.curves[1].parent, None);
    k.step(&mut d.inputs, true);
    assert_eq!((k.curves[0].pivots[0].direction, k.curves[0].pivots[0].amount), (0.0, p.amount));
    k.step(&mut d.inputs, false);
    k.step(&mut d.inputs, false);
    assert_eq!(k.curves, full);

    h.app.run("body.lattice", made).unwrap();
    let id = h.app.session.doc.features.last().unwrap().id;
    h.app.dialog = dialogs::for_feature(&h.app, id, None);
    h.frames(3);
    assert_eq!(lattice(&mut h).curves, full);
}

/// A click on a guide curve that is in already, on its sketch or where it is drawn, or a box over
/// it shows it and keeps its pivots.
#[test]
fn a_curve_picked_again_keeps_its_pivots() {
    let (mut h, _) = guided();
    lattice(&mut h).curves[0].pivots = vec![LatticePivot { amount: 40.0, ..LatticePivot::new(0.3) }, LatticePivot::new(0.8)];
    h.frames(2);
    let before = lattice(&mut h).curves.clone();
    let mut d = h.app.dialog.take().unwrap();
    d.active = 1;
    let (first, second) = (d.inputs[1].items[0].clone(), d.inputs[1].items[1].clone());
    d.pick(&h.app.session, first);
    h.app.dialog = Some(d);
    h.frames(3);
    let k = lattice(&mut h);
    assert_eq!((&k.curves, k.curve, k.click), (&before, Some(0), 2));

    let mut d = h.app.dialog.take().unwrap();
    d.take_box(&h.app.session, vec![second], false);
    h.app.dialog = Some(d);
    h.frames(3);
    assert_eq!(lattice(&mut h).curves, before);

    for i in [1, 0] {
        lattice(&mut h).show_curve(Some(1 - i));
        h.frames(2);
        let p = at(&format!("lattice:curve_{i}"));
        h.step(&json!({"click": [p.x, p.y]})).unwrap();
        h.frames(3);
        let k = lattice(&mut h);
        assert_eq!((&k.curves, k.curve), (&before, Some(i)));
    }
}

/// Rows of the list: a click shows a curve, a drag onto another attaches it, a cross takes it out.
#[test]
fn guide_curves_are_listed() {
    let (mut h, _) = guided();
    // The list itself: the rest of the form would scroll it out of sight.
    h.step(&json!({"click": {"handle": "dialog:section:Lattice"}})).unwrap();
    h.frames(4);
    let row = |i: usize| format!("dialog:list:lattice_curves:{i}");
    h.step(&json!({"click": {"handle": row(0)}})).unwrap();
    h.frames(2);
    assert_eq!(lattice(&mut h).curve, Some(0));
    let (a, b) = (at(&row(1)), at(&row(0)));
    h.step(&json!({"drag": [[a.x, a.y], [b.x, b.y]]})).unwrap();
    h.frames(3);
    assert_eq!(lattice(&mut h).curves[1].parent, Some(0));
    h.step(&json!({"click": {"handle": format!("{}:remove", row(0))}})).unwrap();
    h.frames(3);
    let k = lattice(&mut h);
    assert_eq!((k.curves.len(), k.curves[0].parent), (1, None));
    assert_eq!(h.app.dialog.as_ref().unwrap().inputs[1].items.len(), 1);
}

/// Curves have names of their own that stay with them and are saved; a rename is one change for
/// Undo, and Esc leaves the box, not the dialog. A pose is saved to a file and loaded by the names.
#[test]
fn curves_are_named_and_poses_loaded() {
    use crate::context_menu::{RenameWhat, start_rename};
    let (mut h, _) = guided();
    let names = |h: &mut Harness| lattice(h).curves.iter().map(|c| c.name.clone()).collect::<Vec<_>>();
    assert_eq!(names(&mut h), ["Curve 1", "Curve 2"]);
    start_rename(&mut h.app, RenameWhat::LatticeCurve(1), egui::pos2(400.0, 300.0));
    h.frames(3);
    h.step(&json!({"key": "Escape"})).unwrap();
    h.frames(3);
    assert!(h.app.menu.rename.is_none() && h.app.dialog.is_some());
    for (name, got) in [("curve 1", "curve 1 (2)"), ("Arm", "Arm")] {
        start_rename(&mut h.app, RenameWhat::LatticeCurve(1), egui::pos2(400.0, 300.0));
        h.frames(3);
        h.app.menu.rename.as_mut().unwrap().text = name.into();
        h.step(&json!({"key": "Enter"})).unwrap();
        h.frames(3);
        assert!(h.app.dialog.is_some(), "Enter keeps the name, not the dialog's values");
        assert_eq!(names(&mut h)[1], got);
    }
    assert_eq!(params(&h)["curves"][1]["name"], json!("Arm"));

    let path = std::env::temp_dir().join(format!("solidcraft-pose-{}.json", std::process::id()));
    let file = path.to_string_lossy().into_owned();
    let (to, from) = (file.clone(), file);
    h.app.services.pick_save = Some(Box::new(move |_, _| Box::pin(std::future::ready(Some(to.clone())))));
    h.app.services.pick_open = Some(Box::new(move |_| Box::pin(std::future::ready(Some(from.clone())))));
    let pose = LatticePivot { amount: 40.0, twist: 30.0, hinge: Some(3.0), ..LatticePivot::new(0.4) };
    lattice(&mut h).curves[1].pivots = vec![pose.clone()];
    lattice(&mut h).ask = Some(crate::lattice_pose::Ask::Save);
    h.frames(6);
    assert!(matches!(lattice(&mut h).said, Some(Ok(_))), "{:?}", lattice(&mut h).said);
    for c in &mut lattice(&mut h).curves {
        c.pivots = vec![LatticePivot { amount: 5.0, ..LatticePivot::new(0.5) }];
    }
    lattice(&mut h).curves[0].name = "Spine".into();
    lattice(&mut h).ask = Some(crate::lattice_pose::Ask::Load);
    h.frames(6);
    std::fs::remove_file(&path).unwrap();
    let k = lattice(&mut h);
    assert!(matches!(&k.said, Some(Ok(s)) if s.contains("Curve 1")), "names the one not found: {:?}", k.said);
    assert_eq!((k.curves[0].pivots[0].amount, &k.curves[1].pivots), (5.0, &vec![pose]));
    let d = h.app.dialog.as_mut().unwrap();
    let Kind::LatticeBody(k) = &mut d.kind else { panic!() };
    k.step(&mut d.inputs, true);
    assert_eq!(k.curves[1].pivots[0].amount, 5.0, "Undo takes the whole load back");
}

/// The menu on a pivot and on a curve: a pivot is added or takes another's values, a curve's pivots
/// are replaced once that is confirmed, and Undo brings them back. Hiding the lattice keeps clicks
/// off its points.
#[test]
fn pivots_are_copied_and_the_lattice_hides() {
    let (mut h, _) = guided();
    let p = LatticePivot { amount: 60.0, direction: 30.0, twist: 20.0, ..LatticePivot::new(0.2) };
    lattice(&mut h).curves[0].pivots = vec![p.clone()];
    h.frames(3);
    let pick = |h: &mut Harness, target: Target, id: &str| {
        lattice(h).menu = Some((egui::pos2(400.0, 300.0), target.clone()));
        h.frames(2);
        assert_eq!((h.app.menu.target.clone(), h.app.viewport.context_menu.is_some()), (target.clone(), true));
        let item = crate::context_menu::items(&h.app, &target).into_iter().find(|i| i.id == id).unwrap();
        crate::context_menu::close(&mut h.app);
        crate::context_menu::run_item(&mut h.app, &item, egui::Pos2::ZERO);
        h.frames(2);
        item.enabled
    };
    lattice(&mut h).menu = Some((egui::pos2(400.0, 300.0), Target::LatticeCurve { curve: 0 }));
    h.frames(3);
    h.step(&json!({"key": "Escape"})).unwrap();
    h.frames(3);
    assert!(h.app.viewport.context_menu.is_none() && h.app.dialog.is_some(), "Esc closes the menu, not the dialog");
    let (one, two) = (Target::LatticeCurve { curve: 0 }, Target::LatticeCurve { curve: 1 });
    assert!(!pick(&mut h, two.clone(), "ui.latticePaste"), "nothing is copied yet");
    pick(&mut h, Target::LatticePivot { curve: 0, pivot: 0 }, "ui.latticeCopy");
    assert!(pick(&mut h, two.clone(), "ui.latticePaste"));
    let k = lattice(&mut h);
    assert_eq!((k.curve, k.pivot, k.curves[1].pivots.len()), (Some(1), 1, 2));
    assert_eq!(k.curves[1].pivots[1], p);
    pick(&mut h, Target::LatticePivot { curve: 1, pivot: 0 }, "ui.latticePaste");
    assert_eq!(lattice(&mut h).curves[1].pivots[0], LatticePivot { at: 0.5, ..p.clone() });

    pick(&mut h, one.clone(), "ui.latticeCopy");
    assert!(!pick(&mut h, one, "ui.latticePaste"), "not on itself");
    let before = lattice(&mut h).curves.clone();
    for (key, len) in [("Escape", 2), ("Enter", 1)] {
        pick(&mut h, two.clone(), "ui.latticePaste");
        assert!(lattice(&mut h).replacing.is_some() && lattice(&mut h).curves == before, "it asks first");
        h.step(&json!({"key": key})).unwrap();
        h.frames(3);
        assert!(h.app.dialog.is_some(), "{key} answers the question, not the dialog");
        let k = lattice(&mut h);
        assert_eq!((k.replacing, k.curves[1].pivots.len()), (None, len), "{key}");
    }
    assert_eq!(lattice(&mut h).curves[1].pivots, [p]);
    let d = h.app.dialog.as_mut().unwrap();
    let Kind::LatticeBody(k) = &mut d.kind else { panic!() };
    k.step(&mut d.inputs, true);
    assert_eq!(k.curves, before);

    lattice(&mut h).click = 0;
    h.frames(3);
    let corner = at("lattice:0");
    lattice(&mut h).hide = true;
    h.frames(3);
    h.step(&json!({"click": [corner.x, corner.y]})).unwrap();
    assert!(lattice(&mut h).picked.is_empty());
}

/// A lattice that later features build on can be reset and kept: OK takes it, the body is as it was
/// before the lattice, and the later features still work.
#[test]
fn a_reset_lattice_can_be_kept() {
    for curves in [false, true] {
        let (mut h, _) = guided();
        if curves {
            lattice(&mut h).curves[0].pivots[0].amount = 30.0;
        } else {
            lattice(&mut h).moves[3][2] = 1.0;
        }
        h.frames(3);
        let made = params(&h);
        h.app.dialog = None;
        h.app.run("body.lattice", made).unwrap();
        let id = h.app.session.doc.features.last().unwrap().id;
        h.app.run("solid.box", json!({"corner": [0, -5, -2], "length": 5, "width": 5, "height": 2, "operation": "cut"})).unwrap();
        h.app.dialog = dialogs::for_feature(&h.app, id, None);
        h.frames(3);
        let k = lattice(&mut h);
        assert!(k.shapes());
        k.reset(true);
        for c in &mut k.curves {
            c.pivots.iter_mut().for_each(|p| p.amount = 0.0);
        }
        h.frames(3);
        assert!(!lattice(&mut h).shapes());
        h.step(&json!({"click": {"handle": "dialog:OK"}})).unwrap();
        h.frames(20);
        assert!(h.app.dialog.is_none(), "OK closes the dialog, curves {curves}: {:?}", h.app.dialog.as_ref().and_then(|d| d.error.clone()));
        let s = &h.app.session;
        assert_eq!(s.doc.features.len(), 4);
        let broken: Vec<_> = s.model.results.iter().filter_map(|r| r.error.as_ref()).collect();
        assert!(broken.is_empty(), "{broken:?}");
        let v = solidcraft_kernel::measure(&s.model.state().body("Bar").unwrap().body).unwrap().volume;
        assert!((v - 2350.0).abs() < 1e-6, "the box less the cut: {v}");
    }
}

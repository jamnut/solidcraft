//! Save and Load Curve Deform of Curve/Lattice Deform: the pivots of the guide curves
//! in a file, for a library of poses. A curve takes the pivots saved under its own name. What it is
//! attached to, its sketch and the lattice are not saved, so a pose fits any body whose curves have
//! the same names. A hinge's width is saved as a share of its curve, all else is angles and shares
//! already.
use std::fmt::Write as _;

use serde::{Deserialize, Serialize};
use solidcraft_engine::doc::LatticePivot;
use solidcraft_engine::io::vfs;

use crate::SolveApp;
use crate::dialogs::Kind;
use crate::dialogs_lattice::{LatticeBody, grid};
use crate::lattice_curves::shape;

const FILE: &str = "Curve deform.solidcraft-curves.json";
const FORMAT: &str = "solidcraft-curve-deform";
const VERSION: u32 = 1;
/// More than any real file, and little enough to read at once.
const MOST_BYTES: usize = 4 << 20;

/// What the buttons ask for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Ask {
    Save,
    Load,
}

#[derive(Debug, PartialEq, Serialize, Deserialize)]
struct File {
    format: String,
    version: u32,
    curves: Vec<Saved>,
}

#[derive(Debug, PartialEq, Serialize, Deserialize)]
struct Saved {
    name: String,
    /// With `hinge` as a share of the curve's length.
    pivots: Vec<LatticePivot>,
}

/// Whether two names are the same curve's: capitals do not matter.
pub(crate) fn same_name(a: &str, b: &str) -> bool {
    a.trim().to_lowercase() == b.trim().to_lowercase()
}

fn round(v: f64, by: f64) -> f64 {
    (v * by).round() / by
}

/// The file's text. `length` gives a curve's length.
fn write(k: &LatticeBody, length: impl Fn(usize) -> f64) -> Result<String, String> {
    let curves = k
        .curves
        .iter()
        .enumerate()
        .map(|(i, c)| {
            let share = |p: &LatticePivot| LatticePivot { hinge: p.hinge.map(|w| round(w / length(i).max(1e-9), 1e6)), ..p.clone() };
            Saved { name: c.name.clone(), pivots: c.pivots.iter().map(share).collect() }
        })
        .collect();
    serde_json::to_string_pretty(&File { format: FORMAT.into(), version: VERSION, curves }).map_err(|e| e.to_string())
}

fn read(text: &str) -> Result<Vec<Saved>, String> {
    let bad = || tr!("ui.lattice.pose_bad").to_string();
    let v: serde_json::Value = serde_json::from_str(text).map_err(|_| bad())?;
    if v["format"] != FORMAT {
        return Err(bad());
    }
    if v["version"].as_u64().is_none_or(|n| n > u64::from(VERSION)) {
        return Err(tr!("ui.lattice.pose_newer").into());
    }
    let file: File = serde_json::from_value(v).map_err(|_| bad())?;
    let fine = |p: &LatticePivot| {
        (0.0..=1.0).contains(&p.at)
            && (0.05..=20.0).contains(&p.scale)
            && p.hinge.is_none_or(|w| w > 0.0 && w.is_finite())
            && [p.amount, p.direction, p.twist].iter().all(|v| v.is_finite())
    };
    if file.curves.iter().any(|c| !c.pivots.iter().all(fine)) {
        return Err(bad());
    }
    Ok(file.curves)
}

/// Gives each curve the pivots saved under its name. Returns how many took some, and the names in
/// the file that no curve has.
fn put(k: &mut LatticeBody, saved: Vec<Saved>, length: impl Fn(usize) -> f64) -> (usize, Vec<String>) {
    let mut missing: Vec<String> = Vec::new();
    let mut set = std::collections::BTreeSet::new();
    for s in saved {
        let Some(i) = k.curves.iter().position(|c| same_name(&c.name, &s.name)) else {
            missing.push(s.name);
            continue;
        };
        if set.insert(i) {
            let width = |p: LatticePivot| LatticePivot { hinge: p.hinge.map(|w| round(w * length(i), 100.0).max(0.01)), ..p };
            k.curves[i].pivots = s.pivots.into_iter().map(width).collect();
        }
    }
    if !set.is_empty() {
        k.pivot = 0;
        k.held = None;
    }
    (set.len(), missing)
}

/// The curves' lengths, `None` while there are no bodies or a curve cannot guide.
fn lengths(app: &SolveApp) -> Option<Vec<f64>> {
    let d = app.dialog.as_ref()?;
    let Kind::LatticeBody(k) = &d.kind else { return None };
    let s = shape(app, k, &grid(app, k, &d.inputs)?);
    let g = s.guides.as_ref()?;
    Some((0..k.curves.len()).map(|i| g.length(i)).collect())
}

/// The dialog with the number it was opened under: a file dialog may outlast it.
fn open(app: &mut SolveApp, opened: u64) -> Option<(&mut LatticeBody, &[crate::selection::SelInput])> {
    let d = app.dialog.as_mut().filter(|d| d.opened == opened)?;
    if let Kind::LatticeBody(k) = &mut d.kind { Some((k, &d.inputs)) } else { None }
}

fn say(app: &mut SolveApp, opened: u64, said: Result<String, String>) {
    if let Some((k, _)) = open(app, opened) {
        k.said = Some(said);
    }
}

pub(crate) fn ask(app: &mut SolveApp, ask: Ask) {
    let Some(opened) = app.dialog.as_ref().map(|d| d.opened) else { return };
    match ask {
        Ask::Save => {
            let Some(long) = lengths(app) else { return };
            let Some((k, _)) = open(app, opened) else { return };
            let text = write(k, |i| long[i]);
            app.pick_save(FILE, &["json"], move |app, path| {
                let Some(path) = path else { return };
                let done = text.and_then(|t| vfs::write(&path, t.as_bytes()).map_err(|e| e.to_string()));
                let done = done.map(|()| tr!("ui.lattice.pose_saved").to_string()).map_err(|e| tr!("ui.lattice.pose_not_saved", why = &e));
                say(app, opened, done);
            });
        }
        Ask::Load => app.pick_open_for(&["json"], move |app, path| {
            let Some(path) = path else { return };
            let read = vfs::read_to_string(&path, MOST_BYTES).map_err(|e| e.to_string()).and_then(|t| read(&t));
            let said = match read {
                Ok(saved) => load(app, opened, saved),
                Err(e) => Err(e),
            };
            say(app, opened, said);
        }),
    }
}

fn load(app: &mut SolveApp, opened: u64, saved: Vec<Saved>) -> Result<String, String> {
    let (Some(long), Some((k, inputs))) = (lengths(app), open(app, opened)) else { return Err(tr!("ui.lattice.pose_no_body").into()) };
    k.record(inputs);
    let (count, missing) = put(k, saved, |i| long[i]);
    k.record(inputs);
    if count == 0 {
        return Err(tr!("ui.lattice.pose_none").into());
    }
    let mut said = tr!("ui.lattice.pose_loaded", count = &count.to_string(), all = &long.len().to_string());
    if !missing.is_empty() {
        let _ = write!(said, " {}", tr!("ui.lattice.pose_missing", names = &missing.join(", ")));
    }
    Ok(said)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lattice_curves::Curve;

    fn body(names: &[&str]) -> LatticeBody {
        let curve = |n: &&str| Curve { sketch: 1, id: (*n).into(), name: (*n).into(), parent: None, pivots: vec![LatticePivot::new(0.5)] };
        let mut k = LatticeBody::default();
        k.curves = names.iter().map(curve).collect();
        k
    }

    /// Saved from one body, a pose goes to the curves of the same names on another, whatever their
    /// order and what they hang on; a hinge's width keeps its share of the curve.
    #[test]
    fn a_pose_goes_by_the_names() {
        let mut from = body(&["Left arm", "Tail", "Spine"]);
        from.curves[0].pivots = vec![
            LatticePivot {
                amount: 60.0,
                direction: 30.0,
                twist: -20.0,
                scale: 0.5,
                scaled: [true, false, true],
                to_start: true,
                ..LatticePivot::new(0.25)
            },
            LatticePivot { amount: 10.0, hinge: Some(5.0), ..LatticePivot::new(0.7) },
        ];
        from.curves[2].pivots[0].amount = 15.0;
        let text = write(&from, |_| 50.0).unwrap();
        let mut to = body(&["Spine", "Right arm", "left arm"]);
        to.curves[2].parent = Some(0);
        to.curves[1].pivots[0].amount = 7.0;
        assert_eq!(put(&mut to, read(&text).unwrap(), |_| 200.0), (2, vec!["Tail".to_string()]));
        assert_eq!((to.curves[0].pivots[0].amount, to.curves[1].pivots[0].amount, to.curves[2].parent), (15.0, 7.0, Some(0)));
        let arm = &to.curves[2].pivots;
        assert_eq!((&arm[0], arm[1].hinge), (&from.curves[0].pivots[0], Some(20.0)));
    }

    #[test]
    fn other_files_are_refused() {
        let good = write(&body(&["A"]), |_| 1.0).unwrap();
        assert!(read(&good).is_ok());
        for bad in [
            "",
            "{}",
            "[1]",
            &good.replace(FORMAT, "x"),
            &good.replace("\"at\": 0.5", "\"at\": 2"),
            &good.replace("\"version\": 1", "\"version\": 2"),
        ] {
            assert!(read(bad).is_err(), "{bad}");
        }
    }
}

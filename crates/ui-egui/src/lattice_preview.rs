//! The fast preview of Curve/Lattice Deform: the bodies' display mesh, cut finely enough once,
//! with each corner moved by the lattice in the frame a point is dragged. The map is the kernel's own
//! cubic one; between the corners the preview is flat. Where the lattice turns the material inside
//! out the preview is red: the kernel cannot build that.
use std::cell::{Cell, RefCell};
use std::collections::HashMap;
use std::sync::Arc;

use cad_values::Vec3;
use solidcraft_engine::geom::{Aabb3, Mesh, prelude::*};

use crate::SolveApp;
use crate::dialogs::Kind;
use crate::dialogs_lattice::{Grid, grid};
use crate::gpu::GpuScene;
use crate::preview::{Built, Colors};

/// The longest triangle side, as a share of the bodies' diagonal.
const FINE: f64 = 1.0 / 48.0;

/// A corner of the cut mesh: its place, normal, and the lattice's basis there.
struct Corner {
    p: Vec3,
    n: Vec3,
    first: [usize; 3],
    /// Per direction the four functions that count, each with its slope.
    basis: [[[f64; 2]; 4]; 3],
}

struct Cut {
    grid: Arc<Grid>,
    revision: u64,
    corners: Vec<Corner>,
    tris: Vec<[u32; 3]>,
    lines: Vec<[u32; 2]>,
    bodies: Vec<String>,
}

thread_local! {
    static CUT: RefCell<Option<Cut>> = const { RefCell::new(None) };
    static FOLDS: Cell<bool> = const { Cell::new(false) };
}

/// Whether the last preview folded over itself.
pub(crate) fn folds() -> bool {
    FOLDS.with(Cell::get)
}

/// The corners shared by place and normal.
#[derive(Default)]
struct Corners {
    seen: HashMap<[u64; 6], u32>,
    all: Vec<(Vec3, Vec3)>,
}

impl Corners {
    fn at(&mut self, p: Vec3, n: Vec3) -> u32 {
        let all = &mut self.all;
        *self.seen.entry([p.x, p.y, p.z, n.x, n.y, n.z].map(f64::to_bits)).or_insert_with(|| {
            all.push((p, n));
            (all.len() - 1) as u32
        })
    }
}

type End = (Vec3, Vec3);

/// The middle of a side, the same whichever triangle asks.
fn middle(a: End, b: End) -> End {
    let n = a.1 + b.1;
    let l = n.length();
    ((a.0 + b.0) * 0.5, if l > 1e-12 { n * (1.0 / l) } else { a.1 })
}

/// Cuts a triangle until no side is longer than `h`. Each side is cut by its own length alone, so
/// neighbours meet at the same corners.
fn cut_tri(t: [End; 3], h: f64, out: &mut impl FnMut([End; 3]), left: usize) {
    let [a, b, c] = t;
    let long = |p: End, q: End| left > 0 && (p.0 - q.0).length() > h;
    let (ab, bc, ca) = (long(a, b).then(|| middle(a, b)), long(b, c).then(|| middle(b, c)), long(c, a).then(|| middle(c, a)));
    let mut go = |t: [End; 3]| cut_tri(t, h, out, left.saturating_sub(1));
    match (ab, bc, ca) {
        (None, None, None) => out(t),
        (Some(m), None, None) => [[a, m, c], [m, b, c]].into_iter().for_each(&mut go),
        (None, Some(m), None) => [[a, b, m], [a, m, c]].into_iter().for_each(&mut go),
        (None, None, Some(m)) => [[a, b, m], [m, b, c]].into_iter().for_each(&mut go),
        (Some(m), Some(n), None) => [[m, b, n], [a, m, n], [a, n, c]].into_iter().for_each(&mut go),
        (None, Some(m), Some(n)) => [[m, c, n], [a, b, m], [a, m, n]].into_iter().for_each(&mut go),
        (Some(m), None, Some(n)) => [[a, m, n], [m, b, c], [m, c, n]].into_iter().for_each(&mut go),
        (Some(x), Some(y), Some(z)) => [[a, x, z], [x, b, y], [z, y, c], [x, y, z]].into_iter().for_each(&mut go),
    }
}

fn cut(app: &SolveApp, grid: Arc<Grid>, bodies: Vec<String>) -> Option<Cut> {
    let h = ((grid.around.1 - grid.around.0).length() * FINE).max(1e-6);
    let state = app.session.model.state();
    let (mut corners, mut tris, mut lines) = (Corners::default(), Vec::new(), Vec::new());
    for name in &bodies {
        let mesh: Arc<Mesh> = state.body(name)?.mesh();
        let end = |k: u32| Some((*mesh.positions.get(k as usize)?, *mesh.normals.get(k as usize)?));
        for t in &mesh.triangles {
            let (Some(a), Some(b), Some(c)) = (end(t[0]), end(t[1]), end(t[2])) else { continue };
            cut_tri([a, b, c], h, &mut |t| tris.push(t.map(|(p, n)| corners.at(p, n))), 12);
        }
        for (i, e) in mesh.edges.iter().enumerate().filter(|(i, _)| mesh.shaded_edge_visible(*i)) {
            let _ = i;
            for w in e.windows(2) {
                let n = ((w[1] - w[0]).length() / h).ceil().clamp(1.0, 4096.0) as usize;
                let at = |s: usize| w[0] + (w[1] - w[0]) * (s as f64 / n as f64);
                for s in 0..n {
                    lines.push([corners.at(at(s), Vec3::ZERO), corners.at(at(s + 1), Vec3::ZERO)]);
                }
            }
        }
    }
    let corners = corners
        .all
        .into_iter()
        .map(|(p, n)| {
            let mut first = [0; 3];
            let mut basis = [[[0.0; 2]; 4]; 3];
            for (a, x) in [p.x, p.y, p.z].into_iter().enumerate() {
                let (at, values) = grid.map.basis(a, x);
                first[a] = at;
                for (to, v) in basis[a].iter_mut().zip(values) {
                    *to = v;
                }
            }
            Corner { p, n, first, basis }
        })
        .collect();
    Some(Cut { grid, revision: app.session.revision, corners, tris, lines, bodies })
}

/// Where the lattice puts a corner, with its normal and whether it is turned inside out there.
fn moved(c: &Corner, counts: [usize; 3], moves: &[[f64; 3]]) -> (Vec3, Vec3, bool) {
    // The displacement and its slopes along X, Y and Z, added up one direction at a time.
    let mut sum = [[0.0; 3]; 4];
    for (i, [x, dx]) in c.basis[0].iter().enumerate() {
        let mut in_x = [[0.0; 3]; 3];
        for (j, [y, dy]) in c.basis[1].iter().enumerate() {
            let at = ((c.first[0] + i) * counts[1] + c.first[1] + j) * counts[2] + c.first[2];
            let (mut v, mut dz) = ([0.0; 3], [0.0; 3]);
            for (m, [z, slope]) in moves.get(at..at + 4).unwrap_or_default().iter().zip(&c.basis[2]) {
                for r in 0..3 {
                    v[r] += z * m[r];
                    dz[r] += slope * m[r];
                }
            }
            for r in 0..3 {
                in_x[0][r] += y * v[r];
                in_x[1][r] += dy * v[r];
                in_x[2][r] += y * dz[r];
            }
        }
        for r in 0..3 {
            sum[0][r] += x * in_x[0][r];
            sum[1][r] += dx * in_x[0][r];
            sum[2][r] += x * in_x[1][r];
            sum[3][r] += x * in_x[2][r];
        }
    }
    let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
    let (sx, sy, sz) = (Vec3::X + v(sum[1]), Vec3::Y + v(sum[2]), Vec3::Z + v(sum[3]));
    let (yz, zx, xy) = (sy.cross(sz), sz.cross(sx), sx.cross(sy));
    let n = yz * c.n.x + zx * c.n.y + xy * c.n.z;
    let l = n.length();
    (c.p + v(sum[0]), if l > 1e-12 { n * (1.0 / l) } else { c.n }, sx.dot(yz) <= 0.0)
}

/// The open Curve/Lattice Deform dialog's bodies as its points move them; `None` for another dialog or while
/// there is nothing to show.
pub(crate) fn compute(app: &SolveApp, colors: Colors) -> Option<Built> {
    let d = app.dialog.as_ref()?;
    let Kind::LatticeBody(k) = &d.kind else { return None };
    let grid = grid(app, k, &d.inputs).filter(|g| g.counts == k.counts)?;
    CUT.with(|kept| {
        let mut kept = kept.borrow_mut();
        let bodies = crate::dialogs_deform_body::picked_bodies(&d.inputs);
        if !kept.as_ref().is_some_and(|c| Arc::ptr_eq(&c.grid, &grid) && c.revision == app.session.revision && c.bodies == bodies) {
            *kept = cut(app, grid, bodies);
        }
        let c = kept.as_ref()?;
        let by = crate::lattice_curves::displacements(k, &c.grid, &crate::lattice_curves::shape(app, k, &c.grid));
        let at: Vec<(Vec3, Vec3, bool)> = c.corners.iter().map(|p| moved(p, k.counts, &by)).collect();
        let mut scene = GpuScene::default();
        let (fill, edge) = (scene.color(colors.body), scene.color(colors.edge));
        let red = solidcraft_theme::Tokens::get().error;
        let red = scene.color([red.r(), red.g(), red.b(), 255]);
        let mut bounds = Aabb3::EMPTY;
        at.iter().for_each(|(p, _, _)| bounds.add(*p));
        let mut folds = false;
        for t in &c.tris {
            let ends = t.map(|i| at[i as usize]);
            let bad = ends.iter().any(|e| e.2);
            folds |= bad;
            for (p, n, _) in ends {
                scene.tri(p.to_f32(), n.to_f32(), if bad { red } else { fill });
            }
        }
        for [a, b] in &c.lines {
            scene.line(at[*a as usize].0.to_f32(), at[*b as usize].0.to_f32(), edge, 1.3, false);
        }
        FOLDS.with(|f| f.set(folds));
        let mut built = Built::of_scene(scene, bounds);
        built.replaced = c.bodies.clone();
        Some(built)
    })
}

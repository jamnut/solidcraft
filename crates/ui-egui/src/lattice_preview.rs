//! The fast preview of Curve/Lattice Deform: the bodies' display mesh, cut finely enough once,
//! with each corner moved by the lattice in the frame a point is dragged. The map is the kernel's own
//! cubic one; between the corners the preview is flat. Where the lattice turns the material inside
//! out the preview is red: the kernel cannot build that.
use std::cell::{Cell, RefCell};
use std::sync::Arc;

use cad_geom::lattice_mesh::{CutMesh, cut_mesh};
use solidcraft_engine::geom::{Aabb3, Mesh, prelude::*};

use crate::SolveApp;
use crate::dialogs::Kind;
use crate::dialogs_lattice::{Grid, grid};
use crate::gpu::GpuScene;
use crate::preview::{Built, Colors};

/// The longest triangle side, as a share of the bodies' diagonal.
const FINE: f64 = 1.0 / 48.0;

struct Cut {
    grid: Arc<Grid>,
    revision: u64,
    mesh: CutMesh,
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

fn cut(app: &SolveApp, grid: Arc<Grid>, bodies: Vec<String>) -> Option<Cut> {
    let h = ((grid.around.1 - grid.around.0).length() * FINE).max(1e-6);
    let state = app.session.model.state();
    let meshes = bodies.iter().map(|name| Some(state.body(name)?.mesh())).collect::<Option<Vec<Arc<Mesh>>>>()?;
    let mesh = cut_mesh(meshes.iter().map(AsRef::as_ref), h, |a, x| grid.map.basis(a, x));
    Some(Cut { grid, revision: app.session.revision, mesh, bodies })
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
        let at = c.mesh.moved(k.counts, &by);
        let mut scene = GpuScene::default();
        let (fill, edge) = (scene.color(colors.body), scene.color(colors.edge));
        let red = solidcraft_theme::Tokens::get().error;
        let red = scene.color([red.r(), red.g(), red.b(), 255]);
        let mut bounds = Aabb3::EMPTY;
        at.iter().for_each(|(p, _, _)| bounds.add(*p));
        let mut folds = false;
        for ends in c.mesh.triangles(&at) {
            let bad = ends.iter().any(|e| e.2);
            folds |= bad;
            for (p, n, _) in ends {
                scene.tri(p.to_f32(), n.to_f32(), if bad { red } else { fill });
            }
        }
        for [a, b] in c.mesh.lines(&at) {
            scene.line(a.to_f32(), b.to_f32(), edge, 1.3, false);
        }
        FOLDS.with(|f| f.set(folds));
        let mut built = Built::of_scene(scene, bounds);
        built.replaced = c.bodies.clone();
        Some(built)
    })
}

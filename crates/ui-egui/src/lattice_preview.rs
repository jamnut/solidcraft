//! The fast preview of Curve/Lattice Deform: the bodies' display mesh, cut finely enough once,
//! with each corner moved by the lattice in the frame a point is dragged. The map is the kernel's own
//! cubic one; between the corners the preview is flat. Where the lattice turns the material inside
//! out the preview is red: the kernel cannot build that.
use std::cell::{Cell, RefCell};
use std::sync::Arc;

use solidcraft_engine::geom::{Aabb3, Mesh, prelude::*};
use solidcraft_kernel::services::deform_draw::{Cut, place, shape, way};

use crate::SolveApp;
use crate::dialogs::Kind;
use crate::dialogs_lattice::{Grid, grid};
use crate::gpu::GpuScene;
use crate::preview::{Built, Colors};

/// The longest triangle side, as a share of the bodies' diagonal.
const FINE: f64 = 1.0 / 48.0;

struct Kept {
    grid: Arc<Grid>,
    revision: u64,
    mesh: Cut,
    bodies: Vec<String>,
}

thread_local! {
    static CUT: RefCell<Option<Kept>> = const { RefCell::new(None) };
    static FOLDS: Cell<bool> = const { Cell::new(false) };
}

/// Whether the last preview folded over itself.
pub(crate) fn folds() -> bool {
    FOLDS.with(Cell::get)
}

fn cut(app: &SolveApp, grid: Arc<Grid>, bodies: Vec<String>) -> Option<Kept> {
    let h = ((grid.around.1 - grid.around.0).length() * FINE).max(1e-6);
    let state = app.session.model.state();
    let meshes = bodies.iter().map(|name| Some(state.body(name)?.mesh())).collect::<Option<Vec<Arc<Mesh>>>>()?;
    let mesh = grid.map.cut(meshes.iter().map(|m| shape(m)), h);
    Some(Kept { grid, revision: app.session.revision, mesh, bodies })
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
        let bent = crate::lattice_curves::bent(k, &c.grid, &crate::lattice_curves::shape(app, k, &c.grid));
        let at = bent.moved(&c.mesh);
        let mut scene = GpuScene::default();
        let (fill, edge) = (scene.color(colors.body), scene.color(colors.edge));
        let red = solidcraft_theme::Tokens::get().error;
        let red = scene.color([red.r(), red.g(), red.b(), 255]);
        let mut bounds = Aabb3::EMPTY;
        at.iter().for_each(|c| bounds.add(place(c.point)));
        let mut folds = false;
        for ends in c.mesh.triangles(&at) {
            let bad = ends.iter().any(|e| e.folded);
            folds |= bad;
            for e in ends {
                scene.tri(place(e.point).to_f32(), way(e.normal).to_f32(), if bad { red } else { fill });
            }
        }
        for [a, b] in c.mesh.lines(&at).map(|l| l.map(place)) {
            scene.line(a.to_f32(), b.to_f32(), edge, 1.3, false);
        }
        FOLDS.with(|f| f.set(folds));
        let mut built = Built::of_scene(scene, bounds);
        built.replaced = c.bodies.clone();
        Some(built)
    })
}

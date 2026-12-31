//! Display meshes moved by a deform's map at a drag's pace (`solidcore::deform::draw` for the bend,
//! twist and taper, `solidcore-lattice`'s `draw` for the lattice).

use solidcore_record::Vec3;
use solidcraft_geom::Mesh;

pub use solidcore_ops::deform_draw::{Cut, Drawn, Moved, Shape};

/// `mesh` with its visible edges, as the drawing reads it.
#[must_use]
pub fn shape(mesh: &Mesh) -> Shape<'_, Vec3> {
    let Mesh { positions, normals, triangles, edges, .. } = mesh;
    let shown = |(i, _): &(usize, &Vec<Vec3>)| mesh.shaded_edge_visible(*i);
    Shape { points: positions, normals, triangles, lines: edges.iter().enumerate().filter(shown).map(|(_, e)| e.as_slice()).collect() }
}

/// A drawn place as the app's vector.
#[must_use]
pub fn place(p: impl Into<Vec3>) -> Vec3 {
    p.into()
}

/// A drawn direction as the app's vector.
#[must_use]
pub fn way(v: impl Into<Vec3>) -> Vec3 {
    v.into()
}

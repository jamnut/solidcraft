//! A display mesh moved by a lattice, fast enough to follow a drag: cut finely enough once, then each
//! corner moved by the lattice's own basis. Between the corners the mesh is flat.

use std::collections::HashMap;

use cad_mesh::Mesh;
use cad_values::Vec3;

use crate::vec_geom::Vec3Geom as _;

/// A corner of the cut mesh: its place, normal, and the lattice's basis there.
#[derive(Clone, Debug)]
struct Corner {
    p: Vec3,
    n: Vec3,
    first: [usize; 3],
    /// Per direction the four functions that count, each with its slope.
    basis: [[[f64; 2]; 4]; 3],
}

/// Meshes cut for a lattice ([`cut_mesh`]).
#[derive(Clone, Debug, Default)]
pub struct CutMesh {
    corners: Vec<Corner>,
    /// By corner.
    triangles: Vec<[u32; 3]>,
    /// The visible edges' pieces, by corner.
    lines: Vec<[u32; 2]>,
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
        *self
            .seen
            .entry([p.x, p.y, p.z, n.x, n.y, n.z].map(f64::to_bits))
            .or_insert_with(|| {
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
    (
        (a.0 + b.0) * 0.5,
        if l > 1e-12 { n * (1.0 / l) } else { a.1 },
    )
}

/// Cuts a triangle until no side is longer than `h`. Each side is cut by its own length alone, so
/// neighbours meet at the same corners.
fn cut_tri(t: [End; 3], h: f64, out: &mut impl FnMut([End; 3]), left: usize) {
    let [a, b, c] = t;
    let long = |p: End, q: End| left > 0 && (p.0 - q.0).length() > h;
    let (ab, bc, ca) = (
        long(a, b).then(|| middle(a, b)),
        long(b, c).then(|| middle(b, c)),
        long(c, a).then(|| middle(c, a)),
    );
    let mut go = |t: [End; 3]| cut_tri(t, h, out, left.saturating_sub(1));
    match (ab, bc, ca) {
        (None, None, None) => out(t),
        (Some(m), None, None) => [[a, m, c], [m, b, c]].into_iter().for_each(&mut go),
        (None, Some(m), None) => [[a, b, m], [a, m, c]].into_iter().for_each(&mut go),
        (None, None, Some(m)) => [[a, b, m], [m, b, c]].into_iter().for_each(&mut go),
        (Some(m), Some(n), None) => [[m, b, n], [a, m, n], [a, n, c]]
            .into_iter()
            .for_each(&mut go),
        (None, Some(m), Some(n)) => [[m, c, n], [a, b, m], [a, m, n]]
            .into_iter()
            .for_each(&mut go),
        (Some(m), None, Some(n)) => [[a, m, n], [m, b, c], [m, c, n]]
            .into_iter()
            .for_each(&mut go),
        (Some(x), Some(y), Some(z)) => [[a, x, z], [x, b, y], [z, y, c], [x, y, z]]
            .into_iter()
            .for_each(&mut go),
    }
}

/// `meshes` cut until no triangle side or edge piece is longer than `h`. `basis` gives, for a
/// direction (0 to 2) and a coordinate along it, the first of the lattice's four functions that
/// count there and the value and slope of each.
pub fn cut_mesh<'a, B: IntoIterator<Item = [f64; 2]>>(
    meshes: impl IntoIterator<Item = &'a Mesh>,
    h: f64,
    basis: impl Fn(usize, f64) -> (usize, B),
) -> CutMesh {
    let (mut corners, mut triangles, mut lines) = (Corners::default(), Vec::new(), Vec::new());
    for mesh in meshes {
        let end = |k: u32| {
            Some((
                *mesh.positions.get(k as usize)?,
                *mesh.normals.get(k as usize)?,
            ))
        };
        for [a, b, c] in &mesh.triangles {
            let (Some(a), Some(b), Some(c)) = (end(*a), end(*b), end(*c)) else {
                continue;
            };
            cut_tri(
                [a, b, c],
                h,
                &mut |t| triangles.push(t.map(|(p, n)| corners.at(p, n))),
                12,
            );
        }
        for (_, e) in mesh
            .edges
            .iter()
            .enumerate()
            .filter(|(i, _)| mesh.shaded_edge_visible(*i))
        {
            for (a, b) in e.iter().zip(e.iter().skip(1)) {
                let n = ((*b - *a).length() / h).ceil().clamp(1.0, 4096.0) as usize;
                let at = |s: usize| *a + (*b - *a) * (s as f64 / n as f64);
                for s in 0..n {
                    lines.push([
                        corners.at(at(s), Vec3::ZERO),
                        corners.at(at(s + 1), Vec3::ZERO),
                    ]);
                }
            }
        }
    }
    let on_lattice = |(p, n): (Vec3, Vec3)| {
        let along = [(0, p.x), (1, p.y), (2, p.z)].map(|(a, x)| {
            let (first, values) = basis(a, x);
            let mut four = [[0.0; 2]; 4];
            for (to, v) in four.iter_mut().zip(values) {
                *to = v;
            }
            (first, four)
        });
        Corner {
            p,
            n,
            first: along.map(|a| a.0),
            basis: along.map(|a| a.1),
        }
    };
    CutMesh {
        corners: corners.all.into_iter().map(on_lattice).collect(),
        triangles,
        lines,
    }
}

/// A corner a lattice has moved: its place, its normal, and whether the material is turned inside
/// out there.
pub type MovedCorner = (Vec3, Vec3, bool);

impl CutMesh {
    /// Every corner where a lattice of `counts` points a direction, moved by `moves` (the last
    /// direction's points next to each other), puts it.
    #[must_use]
    pub fn moved(&self, counts: [usize; 3], moves: &[[f64; 3]]) -> Vec<MovedCorner> {
        self.corners
            .iter()
            .map(|c| moved(c, counts, moves))
            .collect()
    }

    /// The triangles between the corners `at` that [`CutMesh::moved`] gave.
    pub fn triangles<'a>(
        &'a self,
        at: &'a [MovedCorner],
    ) -> impl Iterator<Item = [MovedCorner; 3]> + 'a {
        let corner = |i: u32| at.get(i as usize).copied();
        self.triangles
            .iter()
            .filter_map(move |[a, b, c]| Some([corner(*a)?, corner(*b)?, corner(*c)?]))
    }

    /// The visible edges' pieces between those corners.
    pub fn lines<'a>(&'a self, at: &'a [MovedCorner]) -> impl Iterator<Item = [Vec3; 2]> + 'a {
        let place = |i: u32| at.get(i as usize).map(|c| c.0);
        self.lines
            .iter()
            .filter_map(move |[a, b]| Some([place(*a)?, place(*b)?]))
    }
}

/// Where the lattice puts a corner, with its normal and whether it is turned inside out there.
#[allow(clippy::indexing_slicing)] // fixed-size arrays, indices below their lengths
fn moved(c: &Corner, counts: [usize; 3], moves: &[[f64; 3]]) -> (Vec3, Vec3, bool) {
    // The displacement and its slopes along X, Y and Z, added up one direction at a time.
    let mut sum = [[0.0; 3]; 4];
    for (i, [x, dx]) in c.basis[0].iter().enumerate() {
        let mut in_x = [[0.0; 3]; 3];
        for (j, [y, dy]) in c.basis[1].iter().enumerate() {
            let at = ((c.first[0] + i) * counts[1] + c.first[1] + j) * counts[2] + c.first[2];
            let (mut v, mut dz) = ([0.0; 3], [0.0; 3]);
            for (m, [z, slope]) in moves
                .get(at..at + 4)
                .unwrap_or_default()
                .iter()
                .zip(&c.basis[2])
            {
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
    let (sx, sy, sz) = (
        Vec3::X + v(sum[1]),
        Vec3::Y + v(sum[2]),
        Vec3::Z + v(sum[3]),
    );
    let (yz, zx, xy) = (sy.cross(sz), sz.cross(sx), sx.cross(sy));
    let n = yz * c.n.x + zx * c.n.y + xy * c.n.z;
    let l = n.length();
    (
        c.p + v(sum[0]),
        if l > 1e-12 { n * (1.0 / l) } else { c.n },
        sx.dot(yz) <= 0.0,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A lattice of 4 points a direction over 0..1, straight between its ends: points 0 and 3 count.
    fn straight(_: usize, x: f64) -> (usize, [[f64; 2]; 4]) {
        (0, [[1.0 - x, -1.0], [0.0; 2], [0.0; 2], [x, 1.0]])
    }

    fn square() -> Mesh {
        Mesh {
            positions: vec![Vec3::ZERO, Vec3::X, Vec3::X + Vec3::Y, Vec3::Y],
            normals: vec![Vec3::Z; 4],
            triangles: vec![[0, 1, 2], [0, 2, 3]],
            ..Mesh::default()
        }
    }

    /// Neighbours share their corners, the pieces cover the square, and no moves leave it be.
    #[test]
    fn a_mesh_is_cut_into_shared_corners() {
        let cut = cut_mesh([&square()], 0.3, straight);
        let at = cut.moved([4; 3], &[[0.0; 3]; 64]);
        assert!(cut.triangles.len() > 20 && at.len() < cut.triangles.len());
        let area: f64 = cut
            .triangles(&at)
            .map(|t| t.map(|c| c.0))
            .map(|[a, b, c]| 0.5 * (b - a).cross(c - a).length())
            .sum();
        assert!((area - 1.0).abs() < 1e-12);
        assert!(at.iter().all(|(_, n, folded)| *n == Vec3::Z && !folded));
    }

    /// The end points across X moved up by 1 tilt the square by 45 degrees; moved past the other
    /// end they turn it inside out.
    #[test]
    fn corners_follow_the_lattice() {
        let cut = cut_mesh([&square()], 2.0, straight);
        let by = |v: [f64; 3]| {
            (0..64)
                .map(|i| if i / 16 == 3 { v } else { [0.0; 3] })
                .collect::<Vec<_>>()
        };
        for (p, n, folded) in cut.moved([4; 3], &by([0.0, 0.0, 1.0])) {
            assert!((p.z - p.x).abs() < 1e-12 && !folded);
            assert!((n - Vec3::new(-1.0, 0.0, 1.0) * 0.5f64.sqrt()).length() < 1e-12);
        }
        assert!(cut.moved([4; 3], &by([-2.0, 0.0, 0.0])).iter().all(|c| c.2));
    }
}

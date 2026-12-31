//! Display meshes moved by a lattice, fast enough to follow a drag. Nothing here is certified.
//!
//! [`Cut`] cuts the meshes finely once, with the lattice's basis at each corner, and every step of a
//! drag only adds up the control points' moves. Every corner lands where the map puts it; between
//! them the drawing is flat where the body is curved.

use std::collections::HashMap;

use solidcore::deform::draw::End;
pub use solidcore::deform::draw::Shape;
use solidcore::geom::vector3d::{Point3, Vec3};

use crate::LatticeMap;

/// How often a triangle's sides are halved at most ([`Cut`]).
const MOST_HALVINGS: usize = 12;

fn unit(v: Vec3) -> Vec3 {
    let l = v.length();
    if l > 1e-12 {
        v * (1.0 / l)
    } else {
        v
    }
}

/// The lattice's functions that count at a corner, along one axis: the first one's index and each
/// one's value and slope.
type Basis = (usize, Vec<[f64; 2]>);

/// Meshes cut finely for a lattice ([`LatticeMap::cut`]).
#[derive(Debug, Clone, Default)]
pub struct Cut {
    corners: Vec<(End, [Basis; 3])>,
    /// By corner.
    triangles: Vec<[usize; 3]>,
    /// The lines' pieces, by corner.
    lines: Vec<[usize; 2]>,
}

/// A corner a lattice has moved.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Moved {
    /// Its place.
    pub point: Point3,
    /// The surface's unit normal.
    pub normal: Vec3,
    /// Whether the material is turned inside out there, which no body can be.
    pub folded: bool,
}

/// The corners, shared by place and normal.
#[derive(Default)]
struct Corners {
    seen: HashMap<[u64; 6], usize>,
    all: Vec<End>,
}

impl Corners {
    fn at(&mut self, (p, n): End) -> usize {
        let all = &mut self.all;
        *self
            .seen
            .entry([p.x, p.y, p.z, n.x, n.y, n.z].map(f64::to_bits))
            .or_insert_with(|| {
                all.push((p, n));
                all.len() - 1
            })
    }
}

/// The middle of a side, the same whichever triangle asks.
fn halfway(a: End, b: End) -> End {
    let n = a.1 + b.1;
    let n = if n.length() > 1e-12 { unit(n) } else { a.1 };
    ((a.0 + b.0) * 0.5, n)
}

/// Cuts a triangle until no side is longer than `h`. Each side is cut by its own length alone, so
/// neighbours meet at the same corners.
fn cut_triangle(t: [End; 3], h: f64, left: usize, out: &mut impl FnMut([End; 3])) {
    let [a, b, c] = t;
    let half = |p: End, q: End| (left > 0 && (p.0 - q.0).length() > h).then(|| halfway(p, q));
    let mut go = |parts: &[[End; 3]]| {
        for part in parts {
            cut_triangle(*part, h, left.saturating_sub(1), out);
        }
    };
    match (half(a, b), half(b, c), half(c, a)) {
        (None, None, None) => out(t),
        (Some(m), None, None) => go(&[[a, m, c], [m, b, c]]),
        (None, Some(m), None) => go(&[[a, b, m], [a, m, c]]),
        (None, None, Some(m)) => go(&[[a, b, m], [m, b, c]]),
        (Some(m), Some(n), None) => go(&[[m, b, n], [a, m, n], [a, n, c]]),
        (None, Some(m), Some(n)) => go(&[[m, c, n], [a, b, m], [a, m, n]]),
        (Some(m), None, Some(n)) => go(&[[a, m, n], [m, b, c], [m, c, n]]),
        (Some(x), Some(y), Some(z)) => go(&[[a, x, z], [x, b, y], [z, y, c], [x, y, z]]),
    }
}

impl LatticeMap {
    /// `shapes` cut until no triangle side or line piece is longer than `h`, to be moved by this
    /// lattice and any other over the same box with the same counts.
    #[must_use]
    pub fn cut<'a, P: Copy + Into<[f64; 3]> + 'a>(
        &self,
        shapes: impl IntoIterator<Item = Shape<'a, P>>,
        h: f64,
    ) -> Cut {
        let (mut corners, mut triangles, mut lines) = (Corners::default(), vec![], vec![]);
        for shape in shapes {
            for t in shape.triangles() {
                cut_triangle(t, h, MOST_HALVINGS, &mut |t| {
                    triangles.push(t.map(|end| corners.at(end)));
                });
            }
            for [a, b] in shape.pieces() {
                let n = ((b - a).length() / h).ceil().clamp(1.0, 4096.0) as u32;
                let mut at =
                    |s: u32| corners.at((a + (b - a) * (f64::from(s) / f64::from(n)), Vec3::ZERO));
                lines.extend((0..n).map(|s| [at(s), at(s + 1)]));
            }
        }
        let on_lattice = |(p, n): End| {
            let basis = [(0, p.x), (1, p.y), (2, p.z)].map(|(a, x)| self.basis(a, x));
            ((p, n), basis)
        };
        Cut {
            corners: corners.all.into_iter().map(on_lattice).collect(),
            triangles,
            lines,
        }
    }

    /// Every corner of `cut` where this lattice puts it.
    #[must_use]
    pub fn moved(&self, cut: &Cut) -> Vec<Moved> {
        cut.corners
            .iter()
            .map(|((p, n), basis)| {
                let [mut by, mut dx, mut dy, mut dz] = [Vec3::ZERO; 4];
                let [(i0, xs), (j0, ys), (k0, zs)] = basis;
                // One direction at a time, the last first.
                for (i, [x, x1]) in xs.iter().enumerate() {
                    let [mut v, mut vy, mut vz] = [Vec3::ZERO; 3];
                    for (j, [y, y1]) in ys.iter().enumerate() {
                        let (mut w, mut wz) = (Vec3::ZERO, Vec3::ZERO);
                        for (d, [z, z1]) in self.row(i0 + i, j0 + j, *k0).iter().zip(zs) {
                            let d = Vec3::from_array(*d);
                            w += d * *z;
                            wz += d * *z1;
                        }
                        v += w * *y;
                        vy += w * *y1;
                        vz += wz * *y;
                    }
                    by += v * *x;
                    dx += v * *x1;
                    dy += vy * *x;
                    dz += vz * *x;
                }
                let (sx, sy, sz) = (Vec3::X + dx, Vec3::Y + dy, Vec3::Z + dz);
                let (yz, zx, xy) = (sy.cross(sz), sz.cross(sx), sx.cross(sy));
                let turned = yz * n.x + zx * n.y + xy * n.z;
                Moved {
                    point: (*p + by),
                    normal: if turned.length() > 1e-12 {
                        unit(turned)
                    } else {
                        *n
                    },
                    folded: sx.dot(yz) <= 0.0,
                }
            })
            .collect()
    }
}

impl Cut {
    /// The triangles between the corners `at` ([`LatticeMap::moved`]).
    pub fn triangles<'a>(&'a self, at: &'a [Moved]) -> impl Iterator<Item = [Moved; 3]> + 'a {
        let corner = |i: usize| at.get(i).copied();
        self.triangles
            .iter()
            .filter_map(move |&[a, b, c]| Some([corner(a)?, corner(b)?, corner(c)?]))
    }

    /// The lines' pieces between those corners.
    pub fn lines<'a>(&'a self, at: &'a [Moved]) -> impl Iterator<Item = [Point3; 2]> + 'a {
        let place = |i: usize| at.get(i).map(|c| c.point);
        self.lines
            .iter()
            .filter_map(move |&[a, b]| Some([place(a)?, place(b)?]))
    }
}

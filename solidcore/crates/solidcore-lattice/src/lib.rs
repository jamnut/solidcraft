//! # lattice-deform
//!
//! A trivariate B-spline lattice (free-form deformation, "cage edit") as a solidcore
//! [`SpaceMap`], so that solidcore's certified, topology-preserving
//! [`solidcore::deform::deform_brep`] can deform B-rep bodies with it.
//!
//! ## The map
//!
//! The lattice spans an axis-aligned box `[min, max]`. Along each axis `a` it has `count[a]`
//! control points and a clamped uniform knot vector of degree `degree[a]` on the normalised
//! parameter `s_a = (x_a - min_a) / (max_a - min_a)`. Each control point has a *rest*
//! position at its Greville abscissae and a *displacement* `D_ijk`. The map is
//!
//! ```text
//! Φ(P) = P + Σ_ijk N_i(s_x) N_j(s_y) N_k(s_z) · D_ijk
//! ```
//!
//! which equals the classic FFD `Σ N N N · (G_ijk + D_ijk)` because clamped B-splines with
//! control points at their Greville abscissae reproduce linear functions exactly. Writing it
//! as identity-plus-displacement keeps edits meaningful when the cage is resized and keeps the
//! interval enclosures tight (only the displacement term is enclosed, never the large absolute
//! coordinates).
//!
//! Outside the cage the end spans' polynomials are continued (no kink, defined everywhere),
//! though a body is expected to lie inside the padded cage.
//!
//! `Φ` is, by definition, the polynomial whose per-span coefficients this crate stores; every
//! enclosure is of that polynomial, in outward-rounded interval arithmetic, plus a slack of
//! `1e-14` relative to the displacement that covers the float rounding of the coefficients at
//! span joins.

#![forbid(unsafe_code)]

use cad_geom::interval::{round_up, Ivl};
use solidcore::deform::{
    deform_brep_naming, Box3, DeformFailure, DeformOptions, Jacobian3, JetEnclosure,
    SecondJetEnclosure, SpaceMap,
};
use solidcore::error::{Result, SolidError};
use solidcore::geom::vector3d::Point3;
use solidcore::kernel::Kernel;
use solidcore::topology::brep::mirror::transform_matrix;
use solidcore::topology::brep::p3::brep_copy;
use solidcore::topology::Brep;

const OP: &str = "lattice_deform";

pub mod draw;
pub mod guides;

// ---------------------------------------------------------------------------------------------
// Polynomials (ascending power coefficients in the normalised parameter `s`)
// ---------------------------------------------------------------------------------------------

type Poly = Vec<f64>;

fn padd(a: &[f64], b: &[f64]) -> Poly {
    let n = a.len().max(b.len());
    (0..n)
        .map(|i| a.get(i).copied().unwrap_or(0.0) + b.get(i).copied().unwrap_or(0.0))
        .collect()
}

#[allow(clippy::indexing_slicing)] // `i + j` is below the product's length
fn pmul(a: &[f64], b: &[f64]) -> Poly {
    if a.is_empty() || b.is_empty() {
        return Vec::new();
    }
    let mut out = vec![0.0; a.len() + b.len() - 1];
    for (i, &x) in a.iter().enumerate() {
        for (j, &y) in b.iter().enumerate() {
            out[i + j] += x * y;
        }
    }
    out
}

fn pscale(a: &[f64], s: f64) -> Poly {
    a.iter().map(|&x| x * s).collect()
}

fn pderiv(a: &[f64]) -> Poly {
    if a.len() <= 1 {
        return vec![0.0];
    }
    a.iter()
        .enumerate()
        .skip(1)
        .map(|(i, &c)| c * i as f64)
        .collect()
}

fn horner(c: &[f64], s: f64) -> f64 {
    c.iter().rev().fold(0.0, |acc, &x| acc * s + x)
}

/// Encloses `p(s)` over the interval `s`. The polynomial is first re-expanded about the
/// interval's midpoint `m` (an interval Taylor shift, so the shifted coefficients are rigorous
/// enclosures), then evaluated by Horner over `τ = s - m`. Plain Horner in the global `s`
/// overestimates badly near `s ≈ 1`, where the power coefficients cancel.
#[allow(clippy::indexing_slicing)] // `n` <= 8 coefficients, `j + 1 < n`
fn horner_ivl(c: &[f64], s: Ivl) -> Ivl {
    let n = c.len();
    if n == 0 {
        return Ivl::from(0.0);
    }
    if n == 1 {
        return Ivl::from(c[0]);
    }
    let m = s.mid();
    let mi = Ivl::from(m);
    let tau = s - mi;
    // Degree <= 5, so at most 6 coefficients: a stack buffer (this runs per basis function
    // per derivative order per cell).
    assert!(n <= 8, "lattice polynomials have degree <= 5");
    let mut b = [Ivl::from(0.0); 8];
    for (bi, &x) in b.iter_mut().zip(c) {
        *bi = Ivl::from(x);
    }
    let b = &mut b[..n];
    for i in 0..n - 1 {
        for j in (i..n - 1).rev() {
            b[j] = b[j] + b[j + 1] * mi;
        }
    }
    b.iter()
        .rev()
        .skip(1)
        .fold(b[n - 1], |acc, &x| acc * tau + x)
}

// ---------------------------------------------------------------------------------------------
// One axis of the lattice
// ---------------------------------------------------------------------------------------------

/// The basis polynomials of one knot span: `n[j]`, `d1[j]`, `d2[j]` are basis function
/// `first + j` and its first and second derivatives with respect to `s`.
#[derive(Clone, Debug)]
struct Span {
    t0: f64,
    t1: f64,
    first: usize,
    n: Vec<Poly>,
    d1: Vec<Poly>,
    d2: Vec<Poly>,
    d3: Vec<Poly>,
}

#[derive(Clone, Debug)]
struct Axis {
    lo: f64,
    len: f64,
    degree: usize,
    count: usize,
    knots: Vec<f64>,
    spans: Vec<Span>,
}

/// Basis values of one axis at a point or over an interval: `(index, N, N', N'')`, the
/// derivatives taken with respect to the world coordinate (already divided by the axis length).
type Basis<T> = Vec<(usize, T, T, T)>;
/// The same over an interval, with derivative orders 0 to 3.
type BasisOver = Vec<(usize, [Ivl; 4])>;

impl Axis {
    #[allow(clippy::indexing_slicing)] // `i + rr + 1 <= p + count` is a knot, `n` holds `j` polynomials
    fn new(lo: f64, hi: f64, degree: usize, count: usize, kind: Knots) -> Result<Self> {
        if !(lo.is_finite() && hi.is_finite() && hi > lo) {
            return Err(SolidError::invalid_input(
                OP,
                "lattice box must have max > min",
            ));
        }
        if degree == 0 || degree > 5 {
            return Err(SolidError::invalid_input(
                OP,
                "lattice degree must be 1..=5",
            ));
        }
        if count <= degree || count > 64 {
            return Err(SolidError::invalid_input(
                OP,
                "lattice count must be degree+1..=64 per axis",
            ));
        }
        let p = degree;
        let nspans = count - p;
        let knots: Vec<f64> = match kind {
            Knots::Clamped => {
                let mut k = vec![0.0; p + 1];
                k.extend((1..nspans).map(|i| i as f64 / nspans as f64));
                k.extend(std::iter::repeat_n(1.0, p + 1));
                k
            }
            // Same spans inside [0, 1], the knots continued evenly past both ends.
            Knots::Uniform => (0..=count + p)
                .map(|i| (i as f64 - p as f64) / nspans as f64)
                .collect(),
        };

        let mut spans = Vec::with_capacity(nspans);
        for r in 0..nspans {
            let i = p + r; // knot span index: knots[i] <= s < knots[i+1]
                           // NURBS Book A2.2 with polynomial arithmetic.
            let mut n: Vec<Poly> = vec![vec![1.0]];
            for j in 1..=p {
                let mut saved: Poly = vec![0.0];
                let mut next: Vec<Poly> = Vec::with_capacity(j + 1);
                for rr in 0..j {
                    let right = vec![knots[i + rr + 1], -1.0]; // knots[i+rr+1] - s
                    let left = vec![-knots[i + 1 + rr - j], 1.0]; // s - knots[i+1-j+rr]
                    let denom = knots[i + rr + 1] - knots[i + 1 + rr - j];
                    let temp = pscale(&n[rr], 1.0 / denom);
                    next.push(padd(&saved, &pmul(&right, &temp)));
                    saved = pmul(&left, &temp);
                }
                next.push(saved);
                n = next;
            }
            let d1: Vec<Poly> = n.iter().map(|c| pderiv(c)).collect();
            let d2: Vec<Poly> = d1.iter().map(|c| pderiv(c)).collect();
            let d3: Vec<Poly> = d2.iter().map(|c| pderiv(c)).collect();
            spans.push(Span {
                t0: knots[i],
                t1: knots[i + 1],
                first: r,
                n,
                d1,
                d2,
                d3,
            });
        }
        Ok(Self {
            lo,
            len: hi - lo,
            degree,
            count,
            knots,
            spans,
        })
    }

    /// Greville abscissa of control point `i`, as a world coordinate.
    fn rest(&self, i: usize) -> f64 {
        let p = self.degree;
        let g: f64 = self
            .knots
            .get(i + 1..=i + p)
            .map_or(0.0, |k| k.iter().sum::<f64>())
            / p as f64;
        self.lo + self.len * g
    }

    #[allow(clippy::indexing_slicing)] // `r` is below the spans, of which there is at least one
    fn span_of(&self, s: f64) -> &Span {
        let nspans = self.spans.len();
        let r = if s.is_nan() {
            0
        } else {
            ((s * nspans as f64).floor().max(0.0) as usize).min(nspans - 1)
        };
        &self.spans[r]
    }

    #[allow(clippy::indexing_slicing)] // each span has `degree + 1` functions
    fn basis_at(&self, x: f64) -> Basis<f64> {
        let s = (x - self.lo) / self.len;
        let sp = self.span_of(s);
        let inv = 1.0 / self.len;
        (0..=self.degree)
            .map(|j| {
                (
                    sp.first + j,
                    horner(&sp.n[j], s),
                    horner(&sp.d1[j], s) * inv,
                    horner(&sp.d2[j], s) * inv * inv,
                )
            })
            .collect()
    }

    /// The basis over the world interval `x`, one list per knot span it meets (the end spans
    /// continued past the cage). `None` if `x` is not finite.
    #[allow(clippy::indexing_slicing)] // each span has `degree + 1` functions
    fn basis_over(&self, x: (f64, f64)) -> Option<Vec<BasisOver>> {
        if !(x.0.is_finite() && x.1.is_finite()) {
            return None;
        }
        let s = (Ivl::checked(x.0, x.1) - Ivl::from(self.lo)) / Ivl::from(self.len);
        let inv = Ivl::from(1.0) / Ivl::from(self.len);
        let (inv2, last) = (inv * inv, self.spans.len() - 1);
        let inv3 = inv2 * inv;
        let mut out = Vec::new();
        for (r, sp) in self.spans.iter().enumerate() {
            let lo = if r == 0 { s.lo } else { s.lo.max(sp.t0) };
            let hi = if r == last { s.hi } else { s.hi.min(sp.t1) };
            if lo > hi {
                continue;
            }
            let piece = Ivl::new(lo, hi);
            out.push(
                (0..=self.degree)
                    .map(|j| {
                        (
                            sp.first + j,
                            [
                                horner_ivl(&sp.n[j], piece),
                                horner_ivl(&sp.d1[j], piece) * inv,
                                horner_ivl(&sp.d2[j], piece) * inv2,
                                horner_ivl(&sp.d3[j], piece) * inv3,
                            ],
                        )
                    })
                    .collect(),
            );
        }
        Some(out)
    }
}

/// Displacement derivatives over a box: `h[r][a][b]` and `t[r][a][b][c]` (second and third
/// partials of component `r`).
type Ivl3 = [[[Ivl; 3]; 3]; 3];
type Ivl4 = [[[[Ivl; 3]; 3]; 3]; 3];

/// All partial derivatives of the displacement up to order 3, indexed by [`DIDX`]: entry
/// `DIDX[ox][oy][oz]` holds `∂^(ox+oy+oz) D / ∂x^ox ∂y^oy ∂z^oz` (three components).
type Derivs = [[Ivl; 3]; 20];

/// The 20 multi-indices `(ox, oy, oz)` with `ox + oy + oz <= 3`, and their positions.
const ORDERS: [[usize; 3]; 20] = orders_table().0;
const DIDX: [[[usize; 4]; 4]; 4] = orders_table().1;
#[allow(clippy::indexing_slicing)] // the loops stay within orders 0 to 3, 20 in all
const fn orders_table() -> ([[usize; 3]; 20], [[[usize; 4]; 4]; 4]) {
    let mut list = [[0usize; 3]; 20];
    let mut idx = [[[usize::MAX; 4]; 4]; 4];
    let mut n = 0;
    let mut ox = 0;
    while ox <= 3 {
        let mut oy = 0;
        while ox + oy <= 3 {
            let mut oz = 0;
            while ox + oy + oz <= 3 {
                list[n] = [ox, oy, oz];
                idx[ox][oy][oz] = n;
                n += 1;
                oz += 1;
            }
            oy += 1;
        }
        ox += 1;
    }
    (list, idx)
}
/// Index in [`Derivs`] of the partial along the axes listed (each 0..3).
#[allow(clippy::indexing_slicing)] // at most 3 axes, each below 3, so each order is at most 3
fn didx_of(axes: &[usize]) -> usize {
    let mut o = [0usize; 3];
    for &a in axes {
        o[a] += 1;
    }
    DIDX[o[0]][o[1]][o[2]]
}

/// The version of a lattice's displacements: a fresh number from this counter whenever a
/// lattice is made or a control point moves, so a memo keyed by it never outlives the values.
static VERSIONS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
fn next_version() -> u64 {
    VERSIONS.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}

type Jet2 = Option<([[Ivl; 3]; 3], Ivl3)>;
std::thread_local! {
    /// A one-entry memo of [`LatticeMap::jet2_tight`] per thread (the kernel asks for the
    /// first and the second jet of the same cell back to back, and with faces refitted on
    /// several threads each thread works its own cells): `(lattice version, box, answer)`.
    static JET_MEMO: std::cell::Cell<Option<(u64, Box3, Jet2)>> = const { std::cell::Cell::new(None) };
}

// ---------------------------------------------------------------------------------------------
// The lattice map
// ---------------------------------------------------------------------------------------------

/// Knot vector layout of a lattice axis.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Knots {
    /// Clamped uniform (end knots repeated): the outer control points lie on the cage
    /// boundary; the cells next to the boundary are shorter.
    #[default]
    Clamped,
    /// Uniform, unclamped: equidistant control points, the outer layer one cell outside the
    /// cage (the map is defined, and edited, over the cage only).
    Uniform,
}

/// A trivariate B-spline lattice deformation (see the crate docs).
#[derive(Clone, Debug)]
pub struct LatticeMap {
    axes: [Axis; 3],
    /// Displacements, index `(i * ny + j) * nz + k`.
    disp: Vec<[f64; 3]>,
    /// Third-derivative control nets of the displacement, built on first use (cleared when a
    /// control point moves). See [`LatticeMap::third_net_hull`].
    nets3: std::sync::OnceLock<Vec<DerivNet>>,
    /// See [`next_version`].
    version: u64,
}

/// The control net of one partial derivative `∂^(ox+oy+oz) D / ∂x^ox ∂y^oy ∂z^oz` of the
/// displacement, as a tensor B-spline in its own right (in world units, enclosed in intervals).
#[derive(Clone, Debug)]
struct DerivNet {
    orders: [usize; 3],
    dims: [usize; 3],
    /// Knot vector (in `s ∈ [0, 1]`) and degree per axis.
    knots: [Vec<f64>; 3],
    degree: [usize; 3],
    pts: Vec<[Ivl; 3]>,
}

/// Result of [`LatticeMap::certify_no_fold`].
#[derive(Clone, Debug, PartialEq)]
pub enum FoldCheck {
    /// `det J > 0` proved over the whole region: the map does not fold there.
    Proved {
        /// The least `det J` can be over the region.
        min_det_lower_bound: f64,
        /// How many boxes were looked at.
        boxes: usize,
    },
    /// `det J <= 0` proved somewhere in the box: the map folds or collapses there.
    Folds {
        /// The box with the fold.
        at: Box3,
    },
    /// Neither proved within the subdivision budget.
    Undecided {
        /// The box looked at last.
        at: Box3,
    },
}

impl LatticeMap {
    /// An identity lattice (all displacements zero) over `[min, max]`.
    ///
    /// # Errors
    /// [`SolidError::InvalidInput`] for an empty box, a degree outside `1..=5`, or a count
    /// outside `degree+1..=64`.
    pub fn new(
        min: [f64; 3],
        max: [f64; 3],
        degree: [usize; 3],
        count: [usize; 3],
    ) -> Result<Self> {
        Self::with_knots(min, max, degree, count, Knots::Clamped)
    }

    /// As [`LatticeMap::new`] with the given knot layout.
    ///
    /// # Errors
    /// As [`LatticeMap::new`].
    pub fn with_knots(
        min: [f64; 3],
        max: [f64; 3],
        degree: [usize; 3],
        count: [usize; 3],
        kind: Knots,
    ) -> Result<Self> {
        let axes = [
            Axis::new(min[0], max[0], degree[0], count[0], kind)?,
            Axis::new(min[1], max[1], degree[1], count[1], kind)?,
            Axis::new(min[2], max[2], degree[2], count[2], kind)?,
        ];
        let n = count[0] * count[1] * count[2];
        Ok(Self {
            axes,
            disp: vec![[0.0; 3]; n],
            nets3: std::sync::OnceLock::new(),
            version: next_version(),
        })
    }

    /// An identity lattice around the box `[bmin, bmax]`, padded on every side by `padding`
    /// times that side's length (at least `1e-3` mm), as the Lattice Deform feature creates it.
    ///
    /// # Errors
    /// As [`LatticeMap::new`].
    pub fn around(
        bmin: [f64; 3],
        bmax: [f64; 3],
        padding: f64,
        degree: [usize; 3],
        count: [usize; 3],
    ) -> Result<Self> {
        Self::around_with(bmin, bmax, padding, degree, count, Knots::Clamped)
    }

    /// As [`LatticeMap::around`] with the given knot layout.
    ///
    /// # Errors
    /// As [`LatticeMap::new`].
    #[allow(clippy::indexing_slicing)] // the indices run over the 3 axes
    pub fn around_with(
        bmin: [f64; 3],
        bmax: [f64; 3],
        padding: f64,
        degree: [usize; 3],
        count: [usize; 3],
        kind: Knots,
    ) -> Result<Self> {
        let mut lo = [0.0; 3];
        let mut hi = [0.0; 3];
        for a in 0..3 {
            let pad = ((bmax[a] - bmin[a]) * padding).max(1e-3);
            lo[a] = bmin[a] - pad;
            hi[a] = bmax[a] + pad;
        }
        Self::with_knots(lo, hi, degree, count, kind)
    }

    /// Control points per axis.
    #[must_use]
    pub fn count(&self) -> [usize; 3] {
        [self.axes[0].count, self.axes[1].count, self.axes[2].count]
    }

    /// The lattice box `[min, max]`.
    #[must_use]
    pub fn bounds(&self) -> Box3 {
        let b = |a: &Axis| (a.lo, a.lo + a.len);
        [b(&self.axes[0]), b(&self.axes[1]), b(&self.axes[2])]
    }

    fn idx(&self, i: usize, j: usize, k: usize) -> usize {
        (i * self.axes[1].count + j) * self.axes[2].count + k
    }

    /// The lattice over the same box with its points displaced by `by` from rest, in the order
    /// [`LatticeMap::rest_point`] counts them (the last axis's points next to each other); `None`
    /// for another number of them.
    #[must_use]
    pub fn displaced(&self, by: &[[f64; 3]]) -> Option<Self> {
        (by.len() == self.disp.len()).then(|| Self {
            axes: self.axes.clone(),
            disp: by.to_vec(),
            nets3: std::sync::OnceLock::new(),
            version: next_version(),
        })
    }

    /// The displacements of the points `(i, j, k)`, `(i, j, k + 1)` and on to the last along the
    /// third axis.
    fn row(&self, i: usize, j: usize, k: usize) -> &[[f64; 3]] {
        let [nx, ny, nz] = self.count();
        if i >= nx || j >= ny || k >= nz {
            return &[];
        }
        let from = self.idx(i, j, k);
        self.disp.get(from..from + (nz - k)).unwrap_or_default()
    }

    /// Rest (undeformed) position of control point `(i, j, k)`.
    #[must_use]
    pub fn rest_point(&self, i: usize, j: usize, k: usize) -> [f64; 3] {
        [
            self.axes[0].rest(i),
            self.axes[1].rest(j),
            self.axes[2].rest(k),
        ]
    }

    /// The four (degree + 1) basis functions of axis `a` that count at coordinate `x`: the first
    /// one's index, their values and their first derivatives. For previews: a point's image is the
    /// sum of `value * value * value * displacement` over them.
    #[must_use]
    #[allow(clippy::indexing_slicing)] // `a` is held at 2
    pub fn basis(&self, a: usize, x: f64) -> (usize, Vec<[f64; 2]>) {
        let b = self.axes[a.min(2)].basis_at(x);
        (
            b.first().map_or(0, |v| v.0),
            b.iter().map(|v| [v.1, v.2]).collect(),
        )
    }

    /// The displacement of control point `(i, j, k)`, none for one that is not there.
    #[must_use]
    pub fn displacement(&self, i: usize, j: usize, k: usize) -> [f64; 3] {
        self.disp
            .get(self.idx(i, j, k))
            .copied()
            .unwrap_or_default()
    }

    /// The same deformation on another number of control points per axis: the new map agrees with
    /// this one at the new points' rest positions. Fewer points lose detail; the same number gives
    /// the same map.
    ///
    /// # Errors
    /// As [`LatticeMap::new`].
    #[allow(clippy::indexing_slicing)] // `a` < 3; the points are `count` along each axis, as the strides say
    pub fn resampled(&self, count: [usize; 3]) -> Result<Self> {
        let axis = |a: usize| {
            Axis::new(
                self.axes[a].lo,
                self.axes[a].lo + self.axes[a].len,
                self.axes[a].degree,
                count[a],
                Knots::Clamped,
            )
        };
        let axes = [axis(0)?, axis(1)?, axis(2)?];
        let at = |a: usize| -> Vec<f64> { (0..count[a]).map(|i| axes[a].rest(i)).collect() };
        let (xs, ys, zs) = (at(0), at(1), at(2));
        let mut disp = Vec::with_capacity(count[0] * count[1] * count[2]);
        for &x in &xs {
            for &y in &ys {
                for &z in &zs {
                    let q = self.eval([x, y, z]);
                    disp.push([q[0] - x, q[1] - y, q[2] - z]);
                }
            }
        }
        // The values wanted at the rest positions, turned into control displacements one axis at
        // a time.
        let strides = [count[1] * count[2], count[2], 1];
        for a in 0..3 {
            let n = count[a];
            let mut m = vec![vec![0.0; n]; n];
            for (row, r) in m.iter_mut().enumerate() {
                for (k, v, _, _) in axes[a].basis_at(axes[a].rest(row)) {
                    r[k] = v;
                }
            }
            let inv = inverse(m)
                .ok_or_else(|| SolidError::invalid_input(OP, "the lattice cannot be resampled"))?;
            let before = disp.clone();
            for (at, d) in disp.iter_mut().enumerate() {
                let i = at / strides[a] % n;
                let base = at - i * strides[a];
                *d = std::array::from_fn(|c| {
                    (0..n)
                        .map(|k| inv[i][k] * before[base + k * strides[a]][c])
                        .sum()
                });
            }
        }
        Ok(Self {
            axes,
            disp,
            nets3: std::sync::OnceLock::new(),
            version: next_version(),
        })
    }

    /// Deformed position of control point `(i, j, k)`.
    #[must_use]
    pub fn control_point(&self, i: usize, j: usize, k: usize) -> [f64; 3] {
        let (r, d) = (self.rest_point(i, j, k), self.displacement(i, j, k));
        [r[0] + d[0], r[1] + d[1], r[2] + d[2]]
    }

    /// Moves control point `(i, j, k)` to `p`; one that is not there is left.
    pub fn set_control_point(&mut self, i: usize, j: usize, k: usize, p: [f64; 3]) {
        let r = self.rest_point(i, j, k);
        let at = self.idx(i, j, k);
        let Some(d) = self.disp.get_mut(at) else {
            return;
        };
        *d = [p[0] - r[0], p[1] - r[1], p[2] - r[2]];
        self.nets3 = std::sync::OnceLock::new();
        self.version = next_version();
    }

    /// Moves control point `(i, j, k)` by `by` from where it is; one that is not there is left.
    pub fn move_control_point(&mut self, i: usize, j: usize, k: usize, by: [f64; 3]) {
        let p = self.control_point(i, j, k);
        self.set_control_point(i, j, k, [p[0] + by[0], p[1] + by[1], p[2] + by[2]]);
    }

    /// Sets every control point to `f(rest)`: the lattice then approximates the space map `f`
    /// (exactly if `f` is affine).
    pub fn apply(&mut self, f: impl Fn([f64; 3]) -> [f64; 3]) {
        let [nx, ny, nz] = self.count();
        for i in 0..nx {
            for j in 0..ny {
                for k in 0..nz {
                    let p = f(self.rest_point(i, j, k));
                    self.set_control_point(i, j, k, p);
                }
            }
        }
    }

    /// The largest control point displacement, mm.
    pub fn max_disp(&self) -> f64 {
        self.disp
            .iter()
            .flat_map(|d| d.iter())
            .fold(0.0_f64, |m, &x| m.max(x.abs()))
    }

    fn slack(&self) -> f64 {
        round_up(1e-14 * (self.max_disp() + 1e-300))
    }

    /// The 4×4 matrix (column-vector convention: `p' = M·[p, 1]`, translation in column 3) of
    /// the map when it is exactly affine (displacements an affine function
    /// of the rest positions, to `1e-12` relative), else `None`.
    #[must_use]
    #[allow(clippy::indexing_slicing)] // the points are within `count`, the rows and columns below 3
    pub fn affine_matrix(&self) -> Option<[[f64; 4]; 4]> {
        // Displacement of the corner (0,0,0) and the three edge-adjacent first-span corners
        // determine the candidate affine map; then every control point is checked against it.
        let [nx, ny, nz] = self.count();
        let o = self.rest_point(0, 0, 0);
        let d0 = self.disp[self.idx(0, 0, 0)];
        let ends = [(nx - 1, 0, 0), (0, ny - 1, 0), (0, 0, nz - 1)];
        let mut a = [[0.0; 3]; 3]; // a[row][col] = ∂D_row/∂x_col
        for (col, &(i, j, k)) in ends.iter().enumerate() {
            let r = self.rest_point(i, j, k);
            let d = self.disp[self.idx(i, j, k)];
            let dx = r[col] - o[col];
            for row in 0..3 {
                a[row][col] = (d[row] - d0[row]) / dx;
            }
        }
        let scale =
            self.max_disp().max(1e-9) + self.bounds().iter().map(|b| b.1 - b.0).fold(0.0, f64::max);
        for i in 0..nx {
            for j in 0..ny {
                for k in 0..nz {
                    let r = self.rest_point(i, j, k);
                    let d = self.disp[self.idx(i, j, k)];
                    for row in 0..3 {
                        let pred = d0[row] + (0..3).map(|c| a[row][c] * (r[c] - o[c])).sum::<f64>();
                        if (pred - d[row]).abs() > 1e-12 * scale {
                            return None;
                        }
                    }
                }
            }
        }
        let mut m = [[0.0; 4]; 4];
        for row in 0..3 {
            for c in 0..3 {
                m[row][c] = a[row][c] + if row == c { 1.0 } else { 0.0 };
            }
            m[row][3] = d0[row] - (0..3).map(|c| a[row][c] * o[c]).sum::<f64>();
        }
        m[3][3] = 1.0;
        Some(m)
    }

    /// Interval enclosures of all partials of the displacement up to order `max_order` (<= 3)
    /// over `b`: the hull over the knot-span combinations `b` meets; orders above `max_order`
    /// are left zero. Per span combination the tensor sum `Σ_ijk Nx_i Ny_j Nz_k D_ijk` is
    /// contracted one axis at a time (z, then y, then x), so each basis enclosure multiplies a
    /// partial sum instead of every control point; by subdistributivity this is never wider
    /// than the expanded sum, and it is a rigorous enclosure of the same polynomial.
    #[allow(clippy::indexing_slicing)] // at most 6 functions along an axis, `mo` <= 3, the points within `count`
    fn derivs(&self, b: Box3, max_order: usize) -> Option<Derivs> {
        let zero = Ivl::from(0.0);
        let mo = max_order.min(3);
        let bs = [
            self.axes[0].basis_over(b[0])?,
            self.axes[1].basis_over(b[1])?,
            self.axes[2].basis_over(b[2])?,
        ];
        let mut hull: Option<Derivs> = None;
        for px in &bs[0] {
            for py in &bs[1] {
                for pz in &bs[2] {
                    let ny = py.len();
                    // A[i][j][oz] = Σ_k Nz_k^(oz) D_ijk
                    // At most degree + 1 <= 6 basis functions per axis and span: stack arrays.
                    let mut a = [([[zero; 3]; 4], false); 36];
                    for (ii, &(i, _)) in px.iter().enumerate() {
                        for (jj, &(j, _)) in py.iter().enumerate() {
                            let cell = &mut a[ii * ny + jj];
                            for &(k, fz) in pz {
                                let d = self.disp[self.idx(i, j, k)];
                                if d == [0.0; 3] {
                                    continue;
                                }
                                cell.1 = true;
                                for (row, f) in cell.0.iter_mut().zip(fz).take(mo + 1) {
                                    for (c, x) in row.iter_mut().zip(d) {
                                        if x != 0.0 {
                                            *c = *c + f.mul_f64(x);
                                        }
                                    }
                                }
                            }
                        }
                    }
                    // B[i][oy][oz] = Σ_j Ny_j^(oy) A[i][j][oz]
                    let mut bsum = [[[[zero; 3]; 4]; 4]; 6];
                    for (ii, bi) in bsum.iter_mut().enumerate().take(px.len()) {
                        for (jj, &(_, fy)) in py.iter().enumerate() {
                            let (ac, nonzero) = &a[ii * ny + jj];
                            if !nonzero {
                                continue;
                            }
                            for oy in 0..=mo {
                                for oz in 0..=mo - oy {
                                    for r in 0..3 {
                                        bi[oy][oz][r] = bi[oy][oz][r] + fy[oy] * ac[oz][r];
                                    }
                                }
                            }
                        }
                    }
                    // C[ox][oy][oz] = Σ_i Nx_i^(ox) B[i][oy][oz]
                    let mut c: Derivs = [[zero; 3]; 20];
                    for (ii, &(_, fx)) in px.iter().enumerate() {
                        for (n, o) in ORDERS.iter().enumerate() {
                            if o[0] + o[1] + o[2] > mo {
                                continue;
                            }
                            for r in 0..3 {
                                c[n][r] = c[n][r] + fx[o[0]] * bsum[ii][o[1]][o[2]][r];
                            }
                        }
                    }
                    hull = Some(match hull {
                        None => c,
                        Some(h) => {
                            std::array::from_fn(|n| std::array::from_fn(|r| h[n][r].hull(c[n][r])))
                        }
                    });
                }
            }
        }
        let h = hull?;
        h.iter().flatten().all(|x| x.is_finite()).then_some(h)
    }

    #[allow(clippy::indexing_slicing)] // [`didx_of`] is below 20, the axes below 3
    fn jac_of(d: &Derivs) -> [[Ivl; 3]; 3] {
        std::array::from_fn(|r| std::array::from_fn(|c| d[didx_of(&[c])][r]))
    }
    #[allow(clippy::indexing_slicing)] // [`didx_of`] is below 20, the axes below 3
    fn hess_of(d: &Derivs) -> Ivl3 {
        std::array::from_fn(|r| {
            std::array::from_fn(|a| std::array::from_fn(|b| d[didx_of(&[a, b])][r]))
        })
    }
    #[allow(clippy::indexing_slicing)] // [`didx_of`] is below 20, the axes below 3
    fn third_of(d: &Derivs) -> Ivl4 {
        std::array::from_fn(|r| {
            std::array::from_fn(|a| {
                std::array::from_fn(|b| std::array::from_fn(|c| d[didx_of(&[a, b, c])][r]))
            })
        })
    }

    /// Interval enclosures of the displacement, its Jacobian and Hessian over `b`, the hull
    /// over the knot-span combinations `b` meets.
    #[allow(clippy::type_complexity)]
    fn enclose_all(
        &self,
        b: Box3,
        want_hess: bool,
    ) -> Option<([Ivl; 3], [[Ivl; 3]; 3], [[[Ivl; 3]; 3]; 3])> {
        let d = self.derivs(b, if want_hess { 2 } else { 1 })?;
        Some((d[0], Self::jac_of(&d), Self::hess_of(&d)))
    }

    /// One derivative of a net along `axis` (NURBS Book eq. 3.4 per axis, in interval
    /// arithmetic): `Q_i = p (P_{i+1} − P_i) / (U_{i+p+1} − U_{i+1}) / len`, knots `U[1..−1]`.
    #[allow(clippy::indexing_slicing)] // `axis` < 3; the net has `dims` points and `dims + degree + 1` knots, `degree` >= 1
    fn diff_net(&self, n: &DerivNet, axis: usize) -> DerivNet {
        let p = n.degree[axis];
        let u = &n.knots[axis];
        let mut dims = n.dims;
        dims[axis] -= 1;
        let len = Ivl::from(self.axes[axis].len);
        let at = |d: [usize; 3], i: usize, j: usize, k: usize| (i * d[1] + j) * d[2] + k;
        let mut pts = Vec::with_capacity(dims[0] * dims[1] * dims[2]);
        for i in 0..dims[0] {
            for j in 0..dims[1] {
                for k in 0..dims[2] {
                    let mut nx = [i, j, k];
                    let t = nx[axis];
                    nx[axis] += 1;
                    let a = n.pts[at(n.dims, i, j, k)];
                    let b = n.pts[at(n.dims, nx[0], nx[1], nx[2])];
                    let f = Ivl::from(p as f64)
                        / ((Ivl::from(u[t + p + 1]) - Ivl::from(u[t + 1])) * len);
                    pts.push(std::array::from_fn(|r| (b[r] - a[r]) * f));
                }
            }
        }
        let mut knots = n.knots.clone();
        knots[axis] = u[1..u.len() - 1].to_vec();
        let mut degree = n.degree;
        degree[axis] -= 1;
        let mut orders = n.orders;
        orders[axis] += 1;
        DerivNet {
            orders,
            dims,
            knots,
            degree,
            pts,
        }
    }

    /// The ten third-derivative nets (degree >= 3 on every axis).
    #[allow(clippy::indexing_slicing)] // the indices run over the 3 axes
    fn third_nets(&self) -> &[DerivNet] {
        self.nets3.get_or_init(|| {
            let base = DerivNet {
                orders: [0; 3],
                dims: self.count(),
                knots: std::array::from_fn(|a| self.axes[a].knots.clone()),
                degree: std::array::from_fn(|a| self.axes[a].degree),
                pts: self.disp.iter().map(|d| d.map(Ivl::from)).collect(),
            };
            let mut out = Vec::new();
            for ox in 0..=3usize {
                for oy in 0..=3 - ox {
                    let oz = 3 - ox - oy;
                    let mut n = base.clone();
                    for (axis, o) in [(0, ox), (1, oy), (2, oz)] {
                        for _ in 0..o {
                            n = self.diff_net(&n, axis);
                        }
                    }
                    out.push(n);
                }
            }
            out
        })
    }

    /// Third partials of the displacement over `b` by the convex hull property of each
    /// derivative net: the hull of the net entries whose basis support meets `b`. Unlike the
    /// sum of interval products in [`Self::enclose_third`], differencing keeps the B-splines'
    /// cancellation (a map linear along an axis has exactly zero third partials along it).
    /// `None` when `b` leaves the cage (the end spans are continued there) or a degree is < 3.
    #[allow(clippy::indexing_slicing)] // the ranges are cut to the net's `dims`; `i + q + 1` is a knot
    fn third_net_hull(&self, b: Box3) -> Option<Ivl4> {
        if !self.axes.iter().all(|a| a.degree >= 3) {
            return None;
        }
        let mut s = [(0.0, 0.0); 3];
        for a in 0..3 {
            let ax = &self.axes[a];
            let (s0, s1) = ((b[a].0 - ax.lo) / ax.len, (b[a].1 - ax.lo) / ax.len);
            if !(s0 >= 0.0 && s1 <= 1.0 && s0 <= s1) {
                return None;
            }
            // Outward by a hair: the support test below is a superset anyway.
            s[a] = (s0 - 1e-12, s1 + 1e-12);
        }
        let nets = self.third_nets();
        let mut by_orders: [Option<[Ivl; 3]>; 20] = [None; 20];
        for n in nets {
            let range = |a: usize| -> (usize, usize) {
                let (u, q) = (&n.knots[a], n.degree[a]);
                let lo = (0..n.dims[a])
                    .find(|&i| u[i + q + 1] >= s[a].0)
                    .unwrap_or(n.dims[a]);
                let hi = (0..n.dims[a]).rev().find(|&i| u[i] <= s[a].1).unwrap_or(0);
                (lo, hi)
            };
            let (rx, ry, rz) = (range(0), range(1), range(2));
            let mut h: Option<[Ivl; 3]> = None;
            for i in rx.0..=rx.1.min(n.dims[0] - 1) {
                for j in ry.0..=ry.1.min(n.dims[1] - 1) {
                    for k in rz.0..=rz.1.min(n.dims[2] - 1) {
                        let p = n.pts[(i * n.dims[1] + j) * n.dims[2] + k];
                        h = Some(match h {
                            None => p,
                            Some(q) => std::array::from_fn(|r| q[r].hull(p[r])),
                        });
                    }
                }
            }
            let h = h?;
            if !h.iter().all(|x| x.is_finite()) {
                return None;
            }
            by_orders[DIDX[n.orders[0]][n.orders[1]][n.orders[2]]] = Some(h);
        }
        // All ten third-order nets are there; one that were not would bound nothing.
        Some(Self::third_of(
            &by_orders.map(|h| h.unwrap_or([Ivl::whole(); 3])),
        ))
    }

    /// Hull over `b` of the displacement's third partials.
    #[allow(dead_code)]
    fn enclose_third(&self, b: Box3) -> Option<Ivl4> {
        self.derivs(b, 3).map(|d| Self::third_of(&d))
    }

    /// Jacobian and Hessian of the displacement over `b`, each the plain enclosure intersected
    /// with a centred form of one order more: `H(m) + T(b)·d` and `J(m) + H(m)·d + ½T(b)·d·d`
    /// (`d = b - m`). Needs the map C² (degree >= 3); `None` otherwise or if not finite.
    fn jet2_tight(&self, b: Box3) -> Option<([[Ivl; 3]; 3], Ivl3)> {
        if !self.axes.iter().all(|a| a.degree >= 3) {
            return None;
        }
        if let Some((v, mb, r)) = JET_MEMO.get() {
            if v == self.version && mb == b {
                return r;
            }
        }
        let r = self.jet2_tight_uncached(b);
        JET_MEMO.set(Some((self.version, b, r)));
        r
    }

    #[allow(clippy::indexing_slicing)] // the indices run over the 3 axes
    fn jet2_tight_uncached(&self, b: Box3) -> Option<([[Ivl; 3]; 3], Ivl3)> {
        let all = self.derivs(b, 3)?;
        let (jn, hn, mut t) = (
            Self::jac_of(&all),
            Self::hess_of(&all),
            Self::third_of(&all),
        );
        if let Some(tn) = self.third_net_hull(b) {
            // Both enclose the same values: keep their intersection.
            for (r, row) in t.iter_mut().enumerate() {
                for (a, m2) in row.iter_mut().enumerate() {
                    for (bb, m1) in m2.iter_mut().enumerate() {
                        for (c, x) in m1.iter_mut().enumerate() {
                            let y = tn[r][a][bb][c];
                            let (lo, hi) = (x.lo.max(y.lo), x.hi.min(y.hi));
                            if lo <= hi {
                                *x = Ivl::new(lo, hi);
                            }
                        }
                    }
                }
            }
        }
        let m = [
            0.5 * (b[0].0 + b[0].1),
            0.5 * (b[1].0 + b[1].1),
            0.5 * (b[2].0 + b[2].1),
        ];
        let (_, jm, hm) = self.enclose_all([(m[0], m[0]), (m[1], m[1]), (m[2], m[2])], true)?;
        let d: [Ivl; 3] = std::array::from_fn(|a| Ivl::checked(b[a].0, b[a].1) - Ivl::from(m[a]));
        let meet = |plain: Ivl, cen: Ivl| {
            let (lo, hi) = (plain.lo.max(cen.lo), plain.hi.min(cen.hi));
            if lo <= hi {
                Ivl::new(lo, hi)
            } else {
                plain
            }
        };
        let half = Ivl::from(0.5);
        let h: Ivl3 = std::array::from_fn(|r| {
            std::array::from_fn(|a| {
                std::array::from_fn(|bb| {
                    let mut c = hm[r][a][bb];
                    for e in 0..3 {
                        c = c + t[r][a][bb][e] * d[e];
                    }
                    meet(hn[r][a][bb], c)
                })
            })
        });
        let j = std::array::from_fn(|r| {
            std::array::from_fn(|a| {
                let mut c = jm[r][a];
                for e in 0..3 {
                    c = c + hm[r][a][e] * d[e];
                }
                let mut q = Ivl::from(0.0);
                for e in 0..3 {
                    for f in 0..3 {
                        // d_e·d_f for e == f is a square: use the tighter [0, d²] range.
                        let dd = if e == f {
                            let x = d[e].lo.abs().max(d[e].hi.abs());
                            Ivl::new(0.0, x) * Ivl::new(0.0, x)
                        } else {
                            d[e] * d[f]
                        };
                        q = q + t[r][a][e][f] * dd;
                    }
                }
                meet(jn[r][a], c + half * q)
            })
        });
        Some((j, h))
    }

    /// The displacement Jacobian over `b`, tightened by the centred (mean value) form
    /// `J(m) + H(b)·(b - m)` and intersected with the plain enclosure. The plain enclosure
    /// loses the B-splines' partition-of-unity cancellation (its width does not shrink to the
    /// true variation); the centred form's does. Only for maps that are C¹ (degree >= 2).
    #[allow(clippy::indexing_slicing)] // the indices run over the 3 axes
    fn jac_tight(&self, b: Box3) -> Option<[[Ivl; 3]; 3]> {
        let c1 = self.axes.iter().all(|a| a.degree >= 2);
        let (_, jn, h) = self.enclose_all(b, c1)?;
        if !c1 {
            return Some(jn);
        }
        let m = [
            0.5 * (b[0].0 + b[0].1),
            0.5 * (b[1].0 + b[1].1),
            0.5 * (b[2].0 + b[2].1),
        ];
        let (_, jm, _) = self.enclose_all([(m[0], m[0]), (m[1], m[1]), (m[2], m[2])], false)?;
        let d: [Ivl; 3] = std::array::from_fn(|a| Ivl::checked(b[a].0, b[a].1) - Ivl::from(m[a]));
        Some(std::array::from_fn(|r| {
            std::array::from_fn(|c| {
                let mut cen = jm[r][c];
                for a in 0..3 {
                    cen = cen + h[r][c][a] * d[a];
                }
                let lo = jn[r][c].lo.max(cen.lo);
                let hi = jn[r][c].hi.min(cen.hi);
                if lo <= hi {
                    Ivl::new(lo, hi)
                } else {
                    // Disjoint only through rounding: keep the sound plain one.
                    jn[r][c]
                }
            })
        }))
    }

    #[allow(clippy::indexing_slicing)] // the indices run over the 3 axes
    fn jacobian3(jd: [[Ivl; 3]; 3], widen: f64) -> Jacobian3 {
        std::array::from_fn(|r| {
            std::array::from_fn(|c| {
                let id = if r == c { 1.0 } else { 0.0 };
                let x = jd[r][c] + Ivl::from(id);
                (x.lo - widen, x.hi + widen)
            })
        })
    }

    /// Proves `det J > 0` over `region` by bisection (at most `max_boxes` boxes inspected).
    #[must_use]
    #[allow(clippy::indexing_slicing)] // the indices run over the 3 axes
    pub fn certify_no_fold(&self, region: Box3, max_boxes: usize) -> FoldCheck {
        // Look for a counterexample first: a grid sample with det <= 0 proves a fold (up to
        // float rounding) at once, where bisection would close in on the zero surface of det J
        // and run out of budget there.
        let n = 16usize;
        let at =
            |a: usize, i: usize| region[a].0 + (region[a].1 - region[a].0) * i as f64 / n as f64;
        for i in 0..=n {
            for j in 0..=n {
                for k in 0..=n {
                    let p = [at(0, i), at(1, j), at(2, k)];
                    if self.det_at(p) <= 0.0 {
                        let h: [f64; 3] =
                            std::array::from_fn(|a| 0.5 * (region[a].1 - region[a].0) / n as f64);
                        return FoldCheck::Folds {
                            at: std::array::from_fn(|a| (p[a] - h[a], p[a] + h[a])),
                        };
                    }
                }
            }
        }
        let mut stack = vec![region];
        let mut seen = 0usize;
        let mut min_lb = f64::INFINITY;
        while let Some(b) = stack.pop() {
            seen += 1;
            if seen > max_boxes {
                return FoldCheck::Undecided { at: b };
            }
            let Some(jd) = self
                .jet2_tight(b)
                .map(|(j, _)| j)
                .or_else(|| self.jac_tight(b))
            else {
                return FoldCheck::Undecided { at: b };
            };
            let m: [[Ivl; 3]; 3] = std::array::from_fn(|r| {
                std::array::from_fn(|c| jd[r][c] + Ivl::from(if r == c { 1.0 } else { 0.0 }))
            });
            if let Some(lb) = det_positive_lower_bound(&m) {
                min_lb = min_lb.min(lb);
                continue;
            }
            // A point evaluation with det <= 0 proves a fold (up to float rounding).
            let mid = [
                0.5 * (b[0].0 + b[0].1),
                0.5 * (b[1].0 + b[1].1),
                0.5 * (b[2].0 + b[2].1),
            ];
            if self.det_at(mid) <= 0.0 {
                return FoldCheck::Folds { at: b };
            }
            for c in 0..8 {
                let p: [f64; 3] =
                    std::array::from_fn(|a| if c >> a & 1 == 0 { b[a].0 } else { b[a].1 });
                if self.det_at(p) <= 0.0 {
                    return FoldCheck::Folds { at: b };
                }
            }
            // Split the longest side.
            let a = (0..3)
                .max_by(|&p, &q| (b[p].1 - b[p].0).total_cmp(&(b[q].1 - b[q].0)))
                .unwrap_or(0);
            let m = 0.5 * (b[a].0 + b[a].1);
            let mut lo = b;
            let mut hi = b;
            lo[a].1 = m;
            hi[a].0 = m;
            stack.push(lo);
            stack.push(hi);
        }
        FoldCheck::Proved {
            min_det_lower_bound: min_lb,
            boxes: seen,
        }
    }

    /// `det J` at a point (float).
    #[must_use]
    pub fn det_at(&self, p: [f64; 3]) -> f64 {
        let j = self.jacobian_at(p);
        j[0][0] * (j[1][1] * j[2][2] - j[1][2] * j[2][1])
            - j[0][1] * (j[1][0] * j[2][2] - j[1][2] * j[2][0])
            + j[0][2] * (j[1][0] * j[2][1] - j[1][1] * j[2][0])
    }

    /// `J = ∂Φ/∂x` at a point (float).
    #[must_use]
    #[allow(clippy::indexing_slicing)] // `basis_at` gives points within `count`; the rest runs over the 3 axes
    pub fn jacobian_at(&self, p: [f64; 3]) -> [[f64; 3]; 3] {
        let bx = self.axes[0].basis_at(p[0]);
        let by = self.axes[1].basis_at(p[1]);
        let bz = self.axes[2].basis_at(p[2]);
        let mut j = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        for &(i, nx, dx, _) in &bx {
            for &(jj, ny, dy, _) in &by {
                for &(k, nz, dz, _) in &bz {
                    let d = self.disp[self.idx(i, jj, k)];
                    let g = [dx * ny * nz, nx * dy * nz, nx * ny * dz];
                    for r in 0..3 {
                        for c in 0..3 {
                            j[r][c] += g[c] * d[r];
                        }
                    }
                }
            }
        }
        j
    }

    /// `Φ(p)` (float).
    #[must_use]
    #[allow(clippy::indexing_slicing)] // `basis_at` gives points within `count`; the rest runs over the 3 axes
    pub fn eval(&self, p: [f64; 3]) -> [f64; 3] {
        let bx = self.axes[0].basis_at(p[0]);
        let by = self.axes[1].basis_at(p[1]);
        let bz = self.axes[2].basis_at(p[2]);
        let mut out = p;
        for &(i, nx, _, _) in &bx {
            for &(j, ny, _, _) in &by {
                for &(k, nz, _, _) in &bz {
                    let d = self.disp[self.idx(i, j, k)];
                    let w = nx * ny * nz;
                    for r in 0..3 {
                        out[r] += w * d[r];
                    }
                }
            }
        }
        out
    }
}

/// The inverse of a small square matrix (Gauss-Jordan with pivoting).
#[allow(clippy::indexing_slicing)] // `m` is square with as many columns again; `p`, `c` < `n`
fn inverse(mut m: Vec<Vec<f64>>) -> Option<Vec<Vec<f64>>> {
    let n = m.len();
    for (i, r) in m.iter_mut().enumerate() {
        r.extend((0..n).map(|j| f64::from(u8::from(i == j))));
    }
    for c in 0..n {
        let p = (c..n).max_by(|&a, &b| m[a][c].abs().total_cmp(&m[b][c].abs()))?;
        if m[p][c].abs() < 1e-12 {
            return None;
        }
        m.swap(c, p);
        let d = m[c][c];
        m[c].iter_mut().for_each(|v| *v /= d);
        let pivot = m[c].clone();
        for (i, r) in m.iter_mut().enumerate().filter(|(i, _)| *i != c) {
            let _ = i;
            let f = r[c];
            r.iter_mut().zip(&pivot).for_each(|(v, p)| *v -= f * p);
        }
    }
    Some(m.into_iter().map(|r| r[n..].to_vec()).collect())
}

fn det3(m: &[[Ivl; 3]; 3]) -> Ivl {
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
}

/// A proved lower bound `> 0` of `det M` over an interval matrix `M`, or `None`.
///
/// The plain interval determinant multiplies the entries' widths together. Preconditioning
/// avoids that: for any float matrix `C`, `det M = det(C·M) / det C`. With `C ≈ mid(M)⁻¹`,
/// `C·M` is near the identity with narrow entries, so its interval determinant is tight;
/// `det C` is evaluated in rounded intervals too, so the sign is rigorous.
#[allow(clippy::indexing_slicing)] // the indices run over the 3 axes
pub(crate) fn det_positive_lower_bound(m: &[[Ivl; 3]; 3]) -> Option<f64> {
    let plain = det3(m);
    let mut best = if plain.lo > 0.0 { Some(plain.lo) } else { None };
    let a: [[f64; 3]; 3] =
        std::array::from_fn(|r| std::array::from_fn(|c| 0.5 * (m[r][c].lo + m[r][c].hi)));
    let d = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
        - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
        + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    if !(d.is_finite() && d.abs() > 1e-300) {
        return best;
    }
    // Float inverse (adjugate / det): any C will do, exactness is not needed.
    let cf = |r: usize, c: usize| {
        let (r1, r2) = ((c + 1) % 3, (c + 2) % 3);
        let (c1, c2) = ((r + 1) % 3, (r + 2) % 3);
        (a[r1][c1] * a[r2][c2] - a[r1][c2] * a[r2][c1]) / d
    };
    let cm: [[Ivl; 3]; 3] = std::array::from_fn(|r| std::array::from_fn(|c| Ivl::from(cf(r, c))));
    let cmm: [[Ivl; 3]; 3] = std::array::from_fn(|r| {
        std::array::from_fn(|c| cm[r][0] * m[0][c] + cm[r][1] * m[1][c] + cm[r][2] * m[2][c])
    });
    let (dc, dcm) = (det3(&cm), det3(&cmm));
    // det M = det(CM) / det C: positive when both have the same proved sign.
    if !(dc.lo > 0.0 && dcm.lo > 0.0 || dc.hi < 0.0 && dcm.hi < 0.0) {
        return best;
    }
    let q = dcm / dc;
    if q.lo > 0.0 {
        best = Some(best.map_or(q.lo, |b: f64| b.max(q.lo)));
    }
    best
}

#[allow(clippy::indexing_slicing)] // the indices run over the 3 axes
fn to_box3(v: [Ivl; 3], widen: f64) -> Box3 {
    std::array::from_fn(|r| (v[r].lo - widen, v[r].hi + widen))
}

impl SpaceMap for LatticeMap {
    fn map_point(&self, _k: &Kernel, p: Point3) -> Result<Point3> {
        let q = self.eval([p.x, p.y, p.z]);
        if q.iter().all(|x| x.is_finite()) {
            Ok(Point3::new(q[0], q[1], q[2]))
        } else {
            Err(SolidError::invalid_input(
                OP,
                "lattice map produced a non-finite point",
            ))
        }
    }

    #[allow(clippy::indexing_slicing)] // the indices run over the 3 axes
    fn enclose_box(&self, _k: &Kernel, p_box: Box3) -> Result<Option<Box3>> {
        let Some(d) = self.derivs(p_box, 0) else {
            return Ok(None);
        };
        let v = d[0];
        let s = self.slack();
        let out: [Ivl; 3] = std::array::from_fn(|r| Ivl::checked(p_box[r].0, p_box[r].1) + v[r]);
        Ok(Some(to_box3(out, s)))
    }

    fn enclose_jet(&self, _k: &Kernel, p_box: Box3) -> Result<Option<JetEnclosure>> {
        // Mean value theorem on the convex box: Φ(P) - Φ(m) ∈ J(box) · (P - m).
        let Some(jd) = self
            .jet2_tight(p_box)
            .map(|(j, _)| j)
            .or_else(|| self.jac_tight(p_box))
        else {
            return Ok(None);
        };
        let s = self.slack();
        let slack: Box3 = [(-s, s); 3];
        Ok(Some((Self::jacobian3(jd, 0.0), slack)))
    }

    fn as_sync(&self) -> Option<&(dyn SpaceMap + Sync)> {
        Some(self)
    }

    #[allow(clippy::indexing_slicing)] // the indices run over the 3 axes
    fn enclose_second_jet(&self, _k: &Kernel, p_box: Box3) -> Result<Option<SecondJetEnclosure>> {
        // Φ must be C¹ on the box: true everywhere for degree >= 2; for degree 1 only inside
        // one knot span per axis.
        for (a, ax) in self.axes.iter().enumerate() {
            if ax.degree < 2 {
                let s0 = (p_box[a].0 - ax.lo) / ax.len;
                let s1 = (p_box[a].1 - ax.lo) / ax.len;
                if !std::ptr::eq(ax.span_of(s0), ax.span_of(s1)) {
                    return Ok(None);
                }
            }
        }
        let (jd, hd) = if let Some(jh) = self.jet2_tight(p_box) {
            jh
        } else {
            let Some((_, _, hd)) = self.enclose_all(p_box, true) else {
                return Ok(None);
            };
            let Some(jd) = self.jac_tight(p_box) else {
                return Ok(None);
            };
            (jd, hd)
        };
        let hess: solidcore::deform::Hessian3 = std::array::from_fn(|r| {
            std::array::from_fn(|a| std::array::from_fn(|b| (hd[r][a][b].lo, hd[r][a][b].hi)))
        });
        Ok(Some((Self::jacobian3(jd, 0.0), hess)))
    }
}

// ---------------------------------------------------------------------------------------------
// Body-level entry point
// ---------------------------------------------------------------------------------------------

/// How [`lattice_deform`] produced its result.
#[derive(Clone, Debug, PartialEq)]
pub enum Route {
    /// The lattice is exactly affine: the body was transformed, analytic geometry kept.
    Affine,
    /// General lattice: refitted and certified by [`solidcore::deform::deform_brep`].
    Refit,
}

/// Deforms `brep` by `lattice`.
///
/// 1. An exactly affine lattice transforms the body (analytic surfaces stay exact).
/// 2. Otherwise `det J > 0` is proved over the lattice box (no fold), then
///    [`solidcore::deform::deform_brep`] refits and certifies every face and edge.
///
/// # Errors
/// [`SolidError::InvalidInput`] when the lattice folds or its fold check is undecided, and
/// every error of [`solidcore::deform::deform_brep`].
pub fn lattice_deform(
    k: &mut Kernel,
    brep: &Brep,
    lattice: &LatticeMap,
    options: &DeformOptions,
) -> Result<(Brep, Route)> {
    lattice_deform_naming(k, brep, lattice, options).map_err(|e| e.error)
}

/// [`lattice_deform`], naming the face or edge it fails on, with a point of it.
///
/// # Errors
///
/// [`lattice_deform`]'s.
#[allow(clippy::indexing_slicing)] // the rows and columns of 4 by 4 matrices
pub fn lattice_deform_naming(
    k: &mut Kernel,
    brep: &Brep,
    lattice: &LatticeMap,
    options: &DeformOptions,
) -> std::result::Result<(Brep, Route), DeformFailure> {
    let whole = |error| DeformFailure {
        error,
        on: None,
        at: None,
    };
    if let Some(m) = lattice.affine_matrix() {
        let mut out = brep_copy(k, brep).map_err(whole)?;
        let identity = (0..4).all(|r| (0..4).all(|c| m[r][c] == if r == c { 1.0 } else { 0.0 }));
        if !identity {
            // solidcore's matrices are row-vector (`p' = p·A + t`: rows 0-2 the images of the
            // axes, row 3 the translation); `affine_matrix` is column-vector: transpose.
            let mut km = [[0.0; 4]; 4];
            for r in 0..3 {
                for c in 0..3 {
                    km[r][c] = m[c][r];
                }
                km[3][r] = m[r][3];
            }
            km[3][3] = 1.0;
            transform_matrix(k, &mut out, &km, true).map_err(whole)?;
        }
        out.refresh_cached_topology();
        return Ok((out, Route::Affine));
    }
    match lattice.certify_no_fold(lattice.bounds(), 200_000) {
        FoldCheck::Proved { .. } => {}
        FoldCheck::Folds { .. } => {
            return Err(whole(SolidError::invalid_input(
                OP,
                "the lattice folds space (det J <= 0)",
            )))
        }
        FoldCheck::Undecided { .. } => {
            return Err(whole(SolidError::invalid_input(
                OP,
                "could not prove the lattice free of folds (det J > 0)",
            )))
        }
    }
    let out = deform_brep_naming(k, brep, lattice, options)?;
    Ok((out, Route::Refit))
}

#[cfg(test)]
mod tests;

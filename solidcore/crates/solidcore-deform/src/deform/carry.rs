//! Carrying a body through a deformation without deforming it (Rigid).
//!
//! A rigid body rides along with a [`SpaceMap`]: it is moved and turned as the map moves and
//! turns space at one point of it, its anchor, and keeps its shape and size. The turn is the
//! rotation nearest to the map's Jacobian there (its polar decomposition), so a stretch or a
//! taper's scaling is left out. With a direction at the anchor (a seat face's normal), the turn
//! is then tilted the least way that takes that direction exactly where the map takes the
//! surface it is the normal of, so the body stays seated on the deformed surface.

use super::{Jacobian3, SpaceMap};
use crate::error::{Result, SolidError};
use crate::kernel::Kernel;
use crate::math::{Point3, Transform};

const OP: &str = "deform::carry";

/// A 3×3 matrix acting on column vectors: `m[row][col]`.
type Mat3 = [[f64; 3]; 3];

/// The most Newton steps the polar decomposition takes; it converges quadratically, so a
/// Jacobian that is not near singular settles in well under ten.
const POLAR_STEPS: usize = 64;

/// The rigid motion that carries a body through `map` at `anchor`: the body's points `p` go to
/// `R (p - anchor) + Φ(anchor)`, with `R` the rotation nearest to the map's Jacobian at the
/// anchor. With `normal`, a direction at the anchor (a face's outward normal), `R` is then
/// tilted the least way that takes `normal` onto the map's image of it, the normal of the
/// deformed surface (`J⁻ᵀ n`).
///
/// # Errors
///
/// An invalid-input error when the anchor or the normal is not finite or the normal has no
/// length, when the map cannot give its Jacobian at the anchor, or when the Jacobian there is
/// singular or turns space inside out; the map's own errors.
pub fn rigid_carry(
    map: &dyn SpaceMap,
    k: &Kernel,
    anchor: Point3,
    normal: Option<[f64; 3]>,
) -> Result<Transform> {
    let a = [anchor.x, anchor.y, anchor.z];
    if !a.iter().all(|c| c.is_finite()) {
        return Err(SolidError::invalid_input(
            OP,
            "the anchor is not a finite point",
        ));
    }
    let to = map.map_point(k, anchor)?;
    let jet = map.enclose_jet(k, [(a[0], a[0]), (a[1], a[1]), (a[2], a[2])])?;
    let Some((jac, _)) = jet else {
        return Err(SolidError::invalid_input(
            OP,
            "the deformation cannot give how it turns space at the anchor",
        ));
    };
    let j = midpoint(&jac);
    let mut r = nearest_rotation(&j)?;
    if let Some(n) = normal {
        let n = unit(n)
            .ok_or_else(|| SolidError::invalid_input(OP, "the anchor's direction has no length"))?;
        // The deformed surface's normal: the inverse transpose of J takes normals.
        let inv_t = transpose(&inverse(&j)?);
        let want = unit(apply(&inv_t, n))
            .ok_or_else(|| SolidError::invalid_input(OP, "the deformed normal has no length"))?;
        let have = apply(&r, n);
        r = mul(&least_turn(have, want)?, &r);
    }
    Ok(motion(&r, a, [to.x, to.y, to.z]))
}

/// The midpoint of each entry of an interval Jacobian.
fn midpoint(j: &Jacobian3) -> Mat3 {
    let mut m = [[0.0; 3]; 3];
    for (row, out) in j.iter().zip(m.iter_mut()) {
        for ((lo, hi), o) in row.iter().zip(out.iter_mut()) {
            *o = 0.5 * (lo + hi);
        }
    }
    m
}

/// The rotation nearest to `j` (the orthogonal factor of its polar decomposition), by Newton's
/// iteration `R ← (R + R⁻ᵀ) / 2` from `R = J`.
///
/// # Errors
///
/// An invalid-input error for a `j` that is not finite, is singular or turns space inside out
/// (a negative determinant), or whose iteration does not settle.
pub fn nearest_rotation(j: &Mat3) -> Result<Mat3> {
    if !j.iter().flatten().all(|v| v.is_finite()) {
        return Err(SolidError::invalid_input(
            OP,
            "the deformation's Jacobian is not finite",
        ));
    }
    let d = det(j);
    if d.is_nan() || d <= 0.0 {
        return Err(SolidError::invalid_input(
            OP,
            "the deformation squashes space flat or turns it inside out at the anchor",
        ));
    }
    let mut r = *j;
    for _ in 0..POLAR_STEPS {
        let inv_t = transpose(&inverse(&r)?);
        let mut next = [[0.0; 3]; 3];
        let mut change = 0.0_f64;
        for i in 0..3 {
            for c in 0..3 {
                let v = 0.5 * (cell(&r, i, c) + cell(&inv_t, i, c));
                change = change.max((v - cell(&r, i, c)).abs());
                set(&mut next, i, c, v);
            }
        }
        r = next;
        if change <= 1e-15 {
            return Ok(r);
        }
    }
    Err(SolidError::invalid_input(
        OP,
        "the turn nearest to the deformation at the anchor does not settle",
    ))
}

/// The rotation that takes unit `from` onto unit `to` about the axis square to both: the
/// identity when they are already the same way.
///
/// # Errors
///
/// An invalid-input error when they point opposite ways (no least turn).
fn least_turn(from: [f64; 3], to: [f64; 3]) -> Result<Mat3> {
    let c = dot(from, to);
    let v = cross(from, to);
    if c <= -1.0 + 1e-9 {
        return Err(SolidError::invalid_input(
            OP,
            "the deformation turns the anchor's direction right round",
        ));
    }
    // Rodrigues' formula in the form R = I + [v]× + [v]×² / (1 + c).
    let vx = [[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]];
    let vx2 = mul(&vx, &vx);
    let mut r = [[0.0; 3]; 3];
    for i in 0..3 {
        for col in 0..3 {
            let id = if i == col { 1.0 } else { 0.0 };
            set(
                &mut r,
                i,
                col,
                id + cell(&vx, i, col) + cell(&vx2, i, col) / (1.0 + c),
            );
        }
    }
    Ok(r)
}

/// The motion `p ↦ R (p - from) + to`, as the kernel's row-vector transform.
fn motion(r: &Mat3, from: [f64; 3], to: [f64; 3]) -> Transform {
    let moved = apply(r, from);
    let t = [to[0] - moved[0], to[1] - moved[1], to[2] - moved[2]];
    // Row i of the row-vector matrix is the image of axis i: column i of R.
    let mut m = [[0.0; 4]; 4];
    for (i, row) in m.iter_mut().take(3).enumerate() {
        for (c, v) in row.iter_mut().take(3).enumerate() {
            *v = cell(r, c, i);
        }
    }
    m[3] = [t[0], t[1], t[2], 1.0];
    Transform { m }
}

fn cell(m: &Mat3, i: usize, c: usize) -> f64 {
    m.get(i).and_then(|r| r.get(c)).copied().unwrap_or(0.0)
}

fn set(m: &mut Mat3, i: usize, c: usize, v: f64) {
    if let Some(x) = m.get_mut(i).and_then(|r| r.get_mut(c)) {
        *x = v;
    }
}

fn apply(m: &Mat3, v: [f64; 3]) -> [f64; 3] {
    let [x, y, z] = v;
    let row = |i: usize| cell(m, i, 0) * x + cell(m, i, 1) * y + cell(m, i, 2) * z;
    [row(0), row(1), row(2)]
}

fn mul(a: &Mat3, b: &Mat3) -> Mat3 {
    let mut m = [[0.0; 3]; 3];
    for i in 0..3 {
        for c in 0..3 {
            let v = (0..3).map(|k| cell(a, i, k) * cell(b, k, c)).sum();
            set(&mut m, i, c, v);
        }
    }
    m
}

fn transpose(m: &Mat3) -> Mat3 {
    let mut t = [[0.0; 3]; 3];
    for i in 0..3 {
        for c in 0..3 {
            set(&mut t, c, i, cell(m, i, c));
        }
    }
    t
}

fn det(m: &Mat3) -> f64 {
    let [[a, b, c], [d, e, f], [g, h, i]] = *m;
    a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
}

/// `m`'s inverse by its adjugate.
///
/// # Errors
///
/// An invalid-input error for a singular `m`.
fn inverse(m: &Mat3) -> Result<Mat3> {
    let d = det(m);
    if !d.is_finite() || d.abs() <= f64::MIN_POSITIVE {
        return Err(SolidError::invalid_input(
            OP,
            "a singular matrix has no inverse",
        ));
    }
    let [[a, b, c], [e, f, g], [h, i, j]] = *m;
    let adj = [
        [f * j - g * i, c * i - b * j, b * g - c * f],
        [g * h - e * j, a * j - c * h, c * e - a * g],
        [e * i - f * h, b * h - a * i, a * f - b * e],
    ];
    let mut out = [[0.0; 3]; 3];
    for r in 0..3 {
        for col in 0..3 {
            set(&mut out, r, col, cell(&adj, r, col) / d);
        }
    }
    Ok(out)
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn unit(v: [f64; 3]) -> Option<[f64; 3]> {
    let l = dot(v, v).sqrt();
    (l.is_finite() && l > 1e-300).then(|| [v[0] / l, v[1] / l, v[2] / l])
}

#[cfg(test)]
#[path = "carry_tests.rs"]
mod tests;

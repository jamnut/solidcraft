//! Round faces and edges made smooth in their parameters before a deform refits them.
//!
//! The kernel's round surfaces are rational quadratics: their quarters meet with only the
//! tangent agreeing in the parameter, although the shape itself is as smooth as can be. A fit
//! that keeps those parameters can only be C¹ there, and a fillet along the refitted face stops
//! at each joint. Here such a face, and every circular edge, is given the same shape running
//! evenly by angle, as a C⁴ quintic spline, with its trims taken along; the refit then has no
//! joint to keep.
//!
//! A circle `(cos θ, sin θ)` is approached by the quintic spline on knots `h` apart whose control
//! points lie at `e^{ikh} / λ`: it meets the circle at every knot, and differs from it by at most
//! `4.1 / (2π/h - 1)⁶` of the radius (the other terms of its Fourier series). The spacing is
//! chosen for [`MISS`] millimetres.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::TAU;

use super::brep::{basis_row, solve_dense_rows};
use crate::blend::fillet_section::certificate::NurbsCurve;
use crate::blend::fillet_section::station::{as_b_spline, Nurbs};
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::Result;
use crate::geom::extent1d::Extent1d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::math::det;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::math::{CPoint, NOW};
use crate::surface::surface::p2::{Surface, SurfaceKind};
use crate::topology::brep::mirror::apply_deformed_geometry_with;
use crate::topology::edge as topo_edge;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId};

/// How far, in millimetres, a smoothed face or edge may lie from the round one it stands for.
const MISS: f64 = 1e-8;
/// The spline's degree along the round direction.
const DEG: usize = 5;
/// A trim's largest miss, as a share of its face's parameter range.
const TRIM_MISS: f64 = 1e-8;

/// One arc of a rational quadratic: its parameter range, the angle it starts at and half the
/// angle it turns.
#[derive(Clone, Copy)]
struct Arc {
    lo: f64,
    hi: f64,
    from: f64,
    half: f64,
}

/// A chain of arcs run through evenly by angle instead, over the same parameter range.
#[derive(Clone)]
pub(crate) struct Even {
    arcs: Vec<Arc>,
    turn: f64,
}

impl Even {
    fn range(&self) -> (f64, f64) {
        (
            self.arcs.first().map_or(0.0, |a| a.lo),
            self.arcs.last().map_or(0.0, |a| a.hi),
        )
    }

    /// The even parameter of the arcs' own parameter `t`.
    fn even_of(&self, t: f64) -> f64 {
        let (lo, hi) = self.range();
        let Some(a) = self
            .arcs
            .iter()
            .rev()
            .find(|a| t >= a.lo)
            .or_else(|| self.arcs.first())
        else {
            return t;
        };
        let x = (t - a.lo) / (a.hi - a.lo);
        let (s, c) = (det::sin(a.half), det::cos(a.half));
        let angle = a.from + 2.0 * det::atan2(x * s, 1.0 - x + x * c);
        lo + (hi - lo) * angle / self.turn
    }

    /// The arcs' own parameter at the even parameter `s`.
    fn own_of(&self, s: f64) -> f64 {
        let (lo, hi) = self.range();
        let angle = (s - lo) / (hi - lo) * self.turn;
        let Some(a) = self
            .arcs
            .iter()
            .rev()
            .find(|a| angle >= a.from)
            .or_else(|| self.arcs.first())
        else {
            return s;
        };
        let psi = 0.5 * (angle - a.from);
        let (n, m) = (det::sin(psi), det::sin(a.half - psi));
        a.lo + (a.hi - a.lo) * n / (m + n)
    }

    fn closed(&self) -> bool {
        (self.turn - TAU).abs() < 1e-9
    }
}

/// The arcs that every one of `lines` (homogeneous control points, `x w, y w, z w, w`) runs
/// through on the quadratic `knots`, with the largest radius; `None` where they are not arcs
/// or do not all turn alike.
fn arcs_of(knots: &[f64], deg: usize, lines: &[Vec<[f64; 4]>]) -> Option<(Even, f64)> {
    let n = lines.first()?.len();
    if deg != 2 || n < 3 || n % 2 == 0 || knots.len() != n + 3 {
        return None;
    }
    let count = (n - 1) / 2;
    let mut arcs: Vec<Arc> = Vec::with_capacity(count);
    let mut from = 0.0;
    for i in 0..count {
        let (lo, lo2) = (*knots.get(2 * i + 1)?, *knots.get(2 * i + 2)?);
        let (hi, hi2) = (*knots.get(2 * i + 3)?, *knots.get(2 * i + 4)?);
        if lo != lo2 || hi != hi2 || hi.is_nan() || lo.is_nan() || hi <= lo {
            return None;
        }
        let mut cos = None;
        for l in lines {
            let (w0, w1, w2) = (
                l.first()?[3],
                l.get(2 * i + 1)?[3] / l.first()?[3],
                l.get(2 * i + 2)?[3] / l.first()?[3],
            );
            if w0.is_nan()
                || w0 <= 0.0
                || (w2 - 1.0).abs() > 1e-9
                || w1.is_nan()
                || w1 <= 1e-3
                || w1 >= 1.0 - 1e-9
            {
                return None;
            }
            if (w1 - *cos.get_or_insert(w1)).abs() > 1e-9 {
                return None;
            }
        }
        let half = det::acos(cos?);
        arcs.push(Arc { lo, hi, from, half });
        from += 2.0 * half;
    }
    if from > TAU + 1e-9 {
        return None;
    }
    let mut even = Even { arcs, turn: from };
    if even.closed() {
        even.turn = TAU;
    }
    // Every control point where the arcs would have it.
    let mut largest = 0.0_f64;
    for l in lines {
        let (c, x, y) = axes(&even, l)?;
        let radius = x.length();
        largest = largest.max(radius);
        let slack = 1e-9 * (1.0 + radius + c.length());
        if (y.length() - radius).abs() > slack || x.dot(y).abs() > slack * radius.max(1.0) {
            return None;
        }
        for (i, a) in even.arcs.iter().enumerate() {
            for (j, angle, r) in [
                (2 * i + 1, a.from + a.half, 1.0 / det::cos(a.half)),
                (2 * i + 2, a.from + 2.0 * a.half, 1.0),
            ] {
                let want = c + x * (r * det::cos(angle)) + y * (r * det::sin(angle));
                if (point(l, j)? - want).length() > slack {
                    return None;
                }
            }
        }
    }
    Some((even, largest))
}

fn point(l: &[[f64; 4]], i: usize) -> Option<Vec3> {
    let &[x, y, z, w] = l.get(i)?;
    Some(Vec3::new(x / w, y / w, z / w))
}

/// The centre and the two axes of the circle a line's first arc lies on.
fn axes(even: &Even, l: &[[f64; 4]]) -> Option<(Vec3, Vec3, Vec3)> {
    let half = even.arcs.first()?.half;
    let (p0, p1, p2) = (point(l, 0)?, point(l, 1)?, point(l, 2)?);
    let (s, c) = (det::sin(half), det::cos(half));
    let centre = ((p0 + p2) * 0.5 - p1 * (c * c)) * (1.0 / (s * s));
    Some((centre, p0 - centre, (p1 - p0) * (c / s)))
}

/// The control points `(cos, sin)` of the smooth spline over `even`'s turn, and its knots.
struct Ring {
    knots: Vec<f64>,
    points: Vec<[f64; 2]>,
}

impl Ring {
    fn new(even: &Even, radius: f64) -> Option<Self> {
        let whole = det::powf(4.1 * radius.max(1e-6) / MISS, 1.0 / 6.0) + 1.0;
        // A whole number of spans to each quarter, so that the quarter lines stay knots.
        let spans = ((whole * even.turn / TAU / 4.0).ceil().max(2.0) * 4.0) as usize;
        if spans > 256 {
            return None;
        }
        let h = even.turn / spans as f64;
        let (lo, hi) = even.range();
        let at = |i: usize| {
            if i == spans {
                hi
            } else {
                lo + (hi - lo) * i as f64 / spans as f64
            }
        };
        let mut knots = vec![lo; DEG + 1];
        knots.extend((1..spans).map(at));
        knots.extend([hi; DEG + 1]);
        let n = spans + DEG;
        let level = (66.0 + 52.0 * det::cos(h) + 2.0 * det::cos(2.0 * h)) / 120.0;
        // The unclamped spline read at the clamped one's own places gives its control points.
        let far = 3 * DEG;
        let loose: Vec<f64> = (0..=spans + 2 * far)
            .map(|i| i as f64 - far as f64)
            .collect();
        let loose_n = loose.len() - DEG - 1;
        let mut rows = Vec::with_capacity(n);
        let mut want = Vec::with_capacity(n);
        for i in 0..n {
            let t = knots.get(i + 1..=i + DEG)?.iter().sum::<f64>() / DEG as f64;
            rows.push(basis_row(&knots, DEG, t, n));
            let x = (t - lo) / (hi - lo) * spans as f64;
            let b = basis_row(&loose, DEG, x, loose_n);
            let (mut c, mut s) = (0.0, 0.0);
            for (k, w) in b.iter().enumerate().filter(|(_, w)| **w != 0.0) {
                // The spline's place: its middle knot.
                let angle = loose.get(k + 3)? * h;
                c += w * det::cos(angle);
                s += w * det::sin(angle);
            }
            want.push(vec![c / level, s / level]);
        }
        let mut points: Vec<[f64; 2]> = solve_dense_rows(rows, want)?
            .iter()
            .map(|r| Some([*r.first()?, *r.get(1)?]))
            .collect::<Option<_>>()?;
        if let Some(p) = points.first_mut() {
            *p = [1.0, 0.0];
        }
        if let (true, Some(p)) = (even.closed(), points.last_mut()) {
            *p = [1.0, 0.0];
        }
        Some(Self { knots, points })
    }

    /// The control points of the smooth stand-in for the arcs of `l`, all of its weight.
    fn along(&self, even: &Even, l: &[[f64; 4]]) -> Option<Vec<[f64; 4]>> {
        let (c, x, y) = axes(even, l)?;
        let w = l.first()?[3];
        Some(
            self.points
                .iter()
                .map(|&[a, b]| {
                    let p = c + x * a + y * b;
                    [p.x * w, p.y * w, p.z * w, w]
                })
                .collect(),
        )
    }
}

fn cpoint([x, y, z, w]: [f64; 4], plain: bool) -> CPoint {
    if plain {
        CPoint {
            x: x / w,
            y: y / w,
            z: z / w,
            w: NOW,
        }
    } else {
        CPoint { x, y, z, w }
    }
}

fn turned<T: Copy>(m: &[Vec<T>]) -> Vec<Vec<T>> {
    let n = m.first().map_or(0, Vec::len);
    (0..n)
        .map(|j| m.iter().filter_map(|r| r.get(j).copied()).collect())
        .collect()
}

struct SmoothFace {
    surface: Surface,
    u: Option<Even>,
    v: Option<Even>,
}

/// `surface` with its round directions running evenly by angle; `None` where it has none made
/// of more than one arc.
fn smooth_surface(k: &Kernel, surface: &Surface) -> Result<Option<SmoothFace>> {
    if matches!(surface.kind(), SurfaceKind::Plane(_)) || surface.procedural_sweep().is_some() {
        return Ok(None);
    }
    let Some(form) = as_b_spline(k, surface)? else {
        return Ok(None);
    };
    let Ok(n) = Nurbs::of(&form) else {
        return Ok(None);
    };
    let Some(made) = smooth_net(&n) else {
        return Ok(None);
    };
    // The same surface where the kernel evaluates it, whatever form it keeps.
    let (ur, vr) = (ends(&n.u), ends(&n.v));
    let (Some((u0, u1)), Some((v0, v1))) = (ur, vr) else {
        return Ok(None);
    };
    for i in 0..=12 {
        for j in 0..=12 {
            let (u, v) = (
                u0 + (u1 - u0) * f64::from(i) / 12.0,
                v0 + (v1 - v0) * f64::from(j) / 12.0,
            );
            let to = Point2::new(
                made.u.as_ref().map_or(u, |e| e.even_of(u)),
                made.v.as_ref().map_or(v, |e| e.even_of(v)),
            );
            let (a, b) = (
                surface.evaluate_point(k, Point2::new(u, v))?,
                made.surface.evaluate_point(k, to)?,
            );
            if (a - b).length() > 5.0 * MISS {
                return Ok(None);
            }
        }
    }
    Ok(Some(made))
}

fn ends(knots: &[f64]) -> Option<(f64, f64)> {
    Some((*knots.first()?, *knots.last()?))
}

fn smooth_net(n: &Nurbs) -> Option<SmoothFace> {
    // Rows run along v, one for each control point along u.
    let rows: Vec<Vec<[f64; 4]>> =
        n.pw.chunks_exact(4 * n.nv)
            .map(|r| {
                r.chunks_exact(4)
                    .filter_map(|c| <[f64; 4]>::try_from(c).ok())
                    .collect()
            })
            .collect();
    let cols = turned(&rows);
    let u = arcs_of(&n.u, n.p, &cols).filter(|(e, _)| e.arcs.len() > 1);
    let v = arcs_of(&n.v, n.q, &rows).filter(|(e, _)| e.arcs.len() > 1);
    if u.is_none() && v.is_none() {
        return None;
    }
    let (mut net, mut p, mut q, mut ku, mut kv) = (rows, n.p, n.q, n.u.clone(), n.v.clone());
    if let Some((e, r)) = &u {
        let ring = Ring::new(e, *r)?;
        net = turned(
            &cols
                .iter()
                .map(|l| ring.along(e, l))
                .collect::<Option<Vec<_>>>()?,
        );
        (p, ku) = (DEG, ring.knots);
    }
    if let Some((e, r)) = &v {
        let ring = Ring::new(e, *r)?;
        net = net
            .iter()
            .map(|l| ring.along(e, l))
            .collect::<Option<_>>()?;
        (q, kv) = (DEG, ring.knots);
    }
    let w = net.first()?.first()?[3];
    let plain = net.iter().flatten().all(|c| (c[3] - w).abs() <= 1e-14 * w);
    let net = net
        .into_iter()
        .map(|r| r.into_iter().map(|c| cpoint(c, plain)).collect())
        .collect();
    let nurb = crate::nurbs::srf_basic::Surface::new(net, p, q, ku, kv).ok()?;
    let surface = Surface::new(SurfaceKind::BSpline(BSplineSurface::from_nurb(nurb, false)));
    Some(SmoothFace {
        surface,
        u: u.map(|x| x.0),
        v: v.map(|x| x.0),
    })
}

struct SmoothEdge {
    curve: Curve,
    even: Even,
    interval: Extent1d,
    knots: Vec<f64>,
}

/// `curve` running evenly by angle, where it is a circle's arc and `interval` lies on it.
fn smooth_curve(k: &Kernel, curve: &Curve, interval: Extent1d) -> Result<Option<SmoothEdge>> {
    let Some(Ok(n)) = curve.b_spline_base().map(NurbsCurve::of) else {
        return Ok(None);
    };
    let line: Vec<[f64; 4]> =
        n.pw.chunks_exact(4)
            .filter_map(|c| <[f64; 4]>::try_from(c).ok())
            .collect();
    let lines = [line];
    let Some((even, radius)) = arcs_of(&n.u, n.p, &lines) else {
        return Ok(None);
    };
    let (lo, hi) = even.range();
    let (a, b) = (interval.min(), interval.max());
    if a < lo - 1e-12 || b > hi + 1e-12 {
        return Ok(None);
    }
    let Some(ring) = Ring::new(&even, radius) else {
        return Ok(None);
    };
    let Some(points) = lines.first().and_then(|l| ring.along(&even, l)) else {
        return Ok(None);
    };
    let nurb = NurbCurve::new(
        points.into_iter().map(|c| cpoint(c, true)).collect(),
        DEG,
        ring.knots.clone(),
    )?;
    let made = Curve::new(CurveKind::BSpline(BSplineCurve::from_nurb(nurb, 3, false)));
    for i in 0..=16 {
        let t = a + (b - a) * f64::from(i) / 16.0;
        if (curve.evaluate_point(k, t)? - made.evaluate_point(k, even.even_of(t))?).length()
            > 5.0 * MISS
        {
            return Ok(None);
        }
    }
    let snap = |t: f64, s: f64| {
        if (t - lo).abs() < 1e-12 {
            lo
        } else if (t - hi).abs() < 1e-12 {
            hi
        } else {
            s
        }
    };
    let interval = Extent1d::from_min_max(snap(a, even.even_of(a)), snap(b, even.even_of(b)));
    Ok(Some(SmoothEdge {
        curve: made,
        even,
        interval,
        knots: ring.knots,
    }))
}

/// The trim that runs over `edge`'s interval where `trim` ran, on `face`'s smoothed parameters.
fn smooth_trim(
    k: &Kernel,
    trim: &Curve,
    face: Option<&SmoothFace>,
    edge: Option<&SmoothEdge>,
    interval: Extent1d,
    joints: &[f64],
    size: [f64; 2],
) -> Result<Option<Curve>> {
    let over = edge.map_or(interval, |e| e.interval);
    let (a, b) = (over.min(), over.max());
    let at = |s: f64| -> Result<[f64; 2]> {
        let t = edge
            .map_or(s, |e| e.even.own_of(s))
            .clamp(interval.min(), interval.max());
        let p = trim.evaluate_point(k, t)?;
        let even = |e: Option<&Even>, x: f64| {
            e.map_or(x, |e| {
                let (lo, hi) = e.range();
                e.even_of(x.clamp(lo, hi))
            })
        };
        Ok([
            even(face.and_then(|f| f.u.as_ref()), p.x),
            even(face.and_then(|f| f.v.as_ref()), p.y),
        ])
    };
    let make = |deg: usize, knots: Vec<f64>| -> Result<Option<Curve>> {
        let n = knots.len() - deg - 1;
        let (mut rows, mut want) = (Vec::with_capacity(n), Vec::with_capacity(n));
        for i in 0..n {
            let t = knots
                .get(i + 1..=i + deg)
                .map_or(a, |w| w.iter().sum::<f64>() / deg as f64)
                .clamp(a, b);
            rows.push(basis_row(&knots, deg, t, n));
            want.push(at(t)?.to_vec());
        }
        let Some(x) = solve_dense_rows(rows, want) else {
            return Ok(None);
        };
        let points = x
            .iter()
            .filter_map(|r| Some(CPoint::new(*r.first()?, *r.get(1)?, 0.0, NOW)))
            .collect();
        let made = Curve::new(CurveKind::BSpline(BSplineCurve::from_nurb(
            NurbCurve::new(points, deg, knots)?,
            2,
            false,
        )));
        for i in 0..=200 {
            let s = a + (b - a) * f64::from(i) / 200.0;
            let (p, q) = (at(s)?, made.evaluate_point(k, s)?);
            if (p[0] - q.x).abs() > TRIM_MISS * size[0] || (p[1] - q.y).abs() > TRIM_MISS * size[1]
            {
                return Ok(None);
            }
        }
        Ok(Some(made))
    };
    let clamped = |deg: usize, inner: &[f64]| {
        let mut u = vec![a; deg + 1];
        u.extend_from_slice(inner);
        u.extend(vec![b; deg + 1]);
        u
    };
    // Straight, the edge's own spline (every trim on a plane), then finer and finer.
    if let Some(c) = make(1, clamped(1, &[]))? {
        return Ok(Some(c));
    }
    let gap = 1e-6 * (b - a);
    if let Some(e) = edge {
        let inner: Vec<f64> = e
            .knots
            .iter()
            .copied()
            .filter(|&t| t > a + gap && t < b - gap)
            .collect();
        if let Some(c) = make(DEG, clamped(DEG, &inner))? {
            return Ok(Some(c));
        }
    }
    // An edge kept as its own arcs beside a smoothed face: its trim is C¹ at their joints.
    let mut ends = vec![a];
    if edge.is_none() {
        ends.extend(
            joints
                .iter()
                .copied()
                .filter(|&t| t > a + gap && t < b - gap),
        );
    }
    ends.push(b);
    for spans in [8, 32, 128] {
        let mut inner: Vec<f64> = Vec::new();
        for (i, w) in ends.windows(2).enumerate() {
            let &[p, q] = w else { continue };
            if i > 0 {
                inner.extend([p; DEG - 1]);
            }
            let n = (spans / (ends.len() - 1)).max(4);
            inner.extend((1..n).map(|j| p + (q - p) * j as f64 / n as f64));
        }
        if let Some(c) = make(DEG, clamped(DEG, &inner))? {
            return Ok(Some(c));
        }
    }
    Ok(None)
}

/// Where the arcs of a circular edge meet, in its own parameter.
fn joints(curve: Option<&Curve>) -> Vec<f64> {
    let Some(Ok(n)) = curve.and_then(|c| c.b_spline_base()).map(NurbsCurve::of) else {
        return Vec::new();
    };
    let line = [n
        .pw
        .chunks_exact(4)
        .filter_map(|c| <[f64; 4]>::try_from(c).ok())
        .collect()];
    arcs_of(&n.u, n.p, &line).map_or_else(Vec::new, |(e, _)| {
        e.arcs.iter().skip(1).map(|a| a.lo).collect()
    })
}

fn uses(b: &Brep, f: FaceId) -> Result<Vec<(EdgeuseId, EdgeId)>> {
    let mut out = Vec::new();
    for l in crate::topology::face::p2::loops(b, f, false, None)? {
        let Some(lu) = b.loop_(l)?.loopuse else {
            continue;
        };
        for eu in crate::topology::loopuse::edgeuses(b, lu, None, None)? {
            if let Some(e) = b.edgeuse(eu)?.edge {
                out.push((eu, e));
            }
        }
    }
    Ok(out)
}

/// Smooths the round ones of `faces` and the circular ones of `edges` in place, the trims of
/// every face they bound with them. What cannot be taken along stays as it was. The faces changed.
pub(crate) fn smooth_rounds(
    k: &mut Kernel,
    b: &mut Brep,
    faces: &BTreeSet<FaceId>,
    edges: &BTreeSet<EdgeId>,
) -> Result<BTreeSet<FaceId>> {
    let mut round: BTreeMap<FaceId, SmoothFace> = BTreeMap::new();
    for &f in faces {
        if let Some(s) = b.face(f)?.surface.as_ref() {
            if let Some(s) = smooth_surface(k, s)? {
                round.insert(f, s);
            }
        }
    }
    let mut circles: BTreeMap<EdgeId, SmoothEdge> = BTreeMap::new();
    let mut bounded: BTreeSet<FaceId> = round.keys().copied().collect();
    for &e in edges {
        let Some(c) = topo_edge::curve(b, e)? else {
            continue;
        };
        if let Some(s) = smooth_curve(k, c, topo_edge::interval(b, e)?)? {
            circles.insert(e, s);
            bounded.extend(topo_edge::faces(b, e, None)?);
        }
    }
    // A face one of whose trims cannot follow is left as it was, with its edges, and so then
    // are the faces beside it judged again.
    let trims = loop {
        let mut trims: Vec<(EdgeuseId, Curve)> = Vec::new();
        let mut failed = None;
        'faces: for &f in &bounded {
            let face = round.get(&f);
            let Some(surface) = b.face(f)?.surface.as_ref() else {
                continue;
            };
            let dom = surface.natural_uv_domain_with_nurb(k)?;
            let span = |x: f64| if x.is_finite() && x > 0.0 { x } else { 1.0 };
            let size = [
                span(dom.u_max() - dom.u_min()),
                span(dom.v_max() - dom.v_min()),
            ];
            for (eu, e) in uses(b, f)? {
                let edge = circles.get(&e);
                if face.is_none() && edge.is_none() {
                    continue;
                }
                let made = match eu1::uv_trim_curve(b, eu)? {
                    (Some(c), _) => smooth_trim(
                        k,
                        c,
                        face,
                        edge,
                        topo_edge::interval(b, e)?,
                        &joints(topo_edge::curve(b, e)?),
                        size,
                    )?,
                    _ => None,
                };
                let Some(c) = made else {
                    failed = Some(f);
                    break 'faces;
                };
                trims.push((eu, c));
            }
        }
        let Some(f) = failed else { break trims };
        round.remove(&f);
        for (_, e) in uses(b, f)? {
            circles.remove(&e);
        }
        bounded.remove(&f);
        if round.is_empty() && circles.is_empty() {
            return Ok(BTreeSet::new());
        }
        // It may still bound a smoothed edge's other face; its own trims then stay put.
    };
    if round.is_empty() && circles.is_empty() {
        return Ok(BTreeSet::new());
    }
    let changed: BTreeSet<FaceId> = round.keys().copied().collect();
    for (&e, c) in &circles {
        topo_edge::set_interval(b, e, &c.interval)?;
    }
    apply_deformed_geometry_with(
        k,
        b,
        &BTreeMap::new(),
        circles.into_iter().map(|(e, c)| (e, c.curve)).collect(),
        round.into_iter().map(|(f, s)| (f, s.surface)).collect(),
        &bounded,
        Some((&trims, &BTreeSet::new())),
    )?;
    Ok(changed)
}

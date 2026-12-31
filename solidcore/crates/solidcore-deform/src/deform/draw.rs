//! A body's display mesh moved by a map, fast enough to follow a drag: before (and, where the
//! map cannot move the body, instead of) the exact body. Nothing here is certified.
//!
//! A bend, twist or taper moves every slice square to its line as one flat piece, so a
//! [`Drawn`] cuts each triangle and line at slices close enough together and moves only the
//! corners. A lattice has no such slices; `solidcore-lattice` draws its own [`Shape`]s.
//! Every corner lands where the map puts it; between them the drawing is flat where the body is
//! curved.

use crate::blend::fillet_section::interval::Ivl;
use crate::math::{det, Point3, Vec3};

use super::bend_map::BendMap;
use super::taper_map::TaperMap;
use super::twist_map::TwistMap;

/// The bend between two slices (radians): about 4 degrees.
const BEND_STEP: f64 = 0.07;
/// The twist between two slices (radians): a flat strip across a wide body shows it more.
const TWIST_STEP: f64 = 0.025;
/// The change of a slice's scale between two slices.
const SCALE_STEP: f64 = 1.0 / 48.0;
/// The most slices a body is cut into, whatever the map.
const MOST_SLICES: f64 = 400.0;
/// How many steps of a law are worked out ([`Table`]).
const LAW_STEPS: u32 = 512;

/// A display mesh: corners with their normals, the triangles between them and the lines drawn
/// along its edges.
#[derive(Debug, Clone)]
pub struct Shape<'a, P> {
    /// The corners' places.
    pub points: &'a [P],
    /// The unit normal at each corner.
    pub normals: &'a [P],
    /// The corners of each triangle.
    pub triangles: &'a [[u32; 3]],
    /// The lines, each through its points in order.
    pub lines: Vec<&'a [P]>,
}

impl<P: Copy + Into<[f64; 3]>> Shape<'_, P> {
    fn corner(&self, k: u32) -> Option<End> {
        let k = usize::try_from(k).ok()?;
        Some((
            Vec3::from_array((*self.points.get(k)?).into()),
            Vec3::from_array((*self.normals.get(k)?).into()),
        ))
    }

    /// The triangles by their corners; one with a corner that is not there is left out.
    pub fn triangles(&self) -> impl Iterator<Item = [End; 3]> + '_ {
        self.triangles
            .iter()
            .filter_map(|&[a, b, c]| Some([self.corner(a)?, self.corner(b)?, self.corner(c)?]))
    }

    /// The straight pieces of the lines.
    pub fn pieces(&self) -> impl Iterator<Item = [Vec3; 2]> + '_ {
        self.lines.iter().flat_map(|l| {
            l.iter()
                .zip(l.iter().skip(1))
                .map(|(a, b)| [Vec3::from_array((*a).into()), Vec3::from_array((*b).into())])
        })
    }
}

/// A place and the normal there.
pub type End = (Vec3, Vec3);

fn unit(v: Vec3) -> Vec3 {
    let l = v.length();
    if l > 1e-12 {
        v * (1.0 / l)
    } else {
        v
    }
}

/// Values and their rates at even steps over a length. A law works each one out with proven
/// bounds, too slow for every corner of a mesh; between the steps the cubic through their values
/// and rates stands in for it.
#[derive(Debug, Clone)]
struct Table {
    length: f64,
    at: Vec<[f64; 2]>,
}

impl Table {
    /// The table of `f`, an enclosure of the value and the rate at a place from 0 to `length`;
    /// `None` where it has none.
    fn of(length: f64, f: impl Fn(Ivl) -> Option<[Ivl; 2]>) -> Option<Self> {
        let at = (0..=LAW_STEPS)
            .map(|i| {
                let z = length * f64::from(i) / f64::from(LAW_STEPS);
                f(Ivl::from(z)).map(|v| v.map(Ivl::mid))
            })
            .collect::<Option<Vec<_>>>()?;
        Some(Self { length, at })
    }

    /// The value and the rate at `z`, held at the ends.
    fn at(&self, z: f64) -> [f64; 2] {
        let step = self.length / f64::from(LAW_STEPS);
        let x = (z / step).clamp(0.0, f64::from(LAW_STEPS));
        let i = (x as usize).min(self.at.len().saturating_sub(2));
        let (Some(&[a, da]), Some(&[b, db])) = (self.at.get(i), self.at.get(i + 1)) else {
            return [f64::NAN; 2];
        };
        let t = x - i as f64;
        let (da, db) = (da * step, db * step);
        let (c2, c3) = (3.0 * (b - a) - 2.0 * da - db, 2.0 * (a - b) + da + db);
        [
            a + t * (da + t * (c2 + t * c3)),
            (da + t * (2.0 * c2 + 3.0 * t * c3)) / step,
        ]
    }

    fn fastest(&self) -> f64 {
        self.at.iter().fold(0.0, |most, [_, d]| most.max(d.abs()))
    }
}

/// What a map does to its slices.
#[derive(Debug, Clone)]
enum How {
    /// Bends them round an axis this far towards the second direction, between two places.
    Bend { radius: f64, run: (f64, f64) },
    /// Turns them.
    Turn(Table),
    /// Scales them, each way across by its own.
    Scale([Table; 2]),
}

/// A corner while it is cut, its place and normal in the map's own directions.
#[derive(Clone, Copy)]
struct Corner {
    p: [f64; 3],
    n: [f64; 3],
}

/// The point the share `f` of the way from `a` to `b`.
fn mixed([a0, a1, a2]: [f64; 3], [b0, b1, b2]: [f64; 3], f: f64) -> [f64; 3] {
    [a0 + (b0 - a0) * f, a1 + (b1 - a1) * f, a2 + (b2 - a2) * f]
}

/// The part of the convex polygon `poly` whose first coordinate is at least (`above`) or at most
/// `at`.
fn clip(poly: &[Corner], at: f64, above: bool, out: &mut Vec<Corner>) {
    out.clear();
    let inside = |c: &Corner| if above { c.p[0] >= at } else { c.p[0] <= at };
    for (&a, &b) in poly.iter().zip(poly.iter().cycle().skip(1)) {
        if inside(&a) {
            out.push(a);
        }
        if inside(&a) != inside(&b) && a.p[0] != at && b.p[0] != at {
            let f = (at - a.p[0]) / (b.p[0] - a.p[0]);
            let [_, y, z] = mixed(a.p, b.p, f);
            out.push(Corner {
                p: [at, y, z],
                n: mixed(a.n, b.n, f),
            });
        }
    }
}

/// A bend, twist or taper made ready to draw ([`BendMap::drawn`], [`TwistMap::drawn`],
/// [`TaperMap::drawn`]).
#[derive(Debug, Clone)]
pub struct Drawn {
    origin: Vec3,
    /// Along the line the slices are square to, and the two directions in a slice; right-handed.
    ways: [Vec3; 3],
    how: How,
}

impl BendMap {
    /// This bend made ready to draw. Unlike the map it draws material on or past the bend axis,
    /// stopped at the axis.
    #[must_use]
    pub fn drawn(&self) -> Drawn {
        let (start, end) = self.span();
        let (n, a) = (
            Vec3::from_array(self.normal()),
            Vec3::from_array(self.axis()),
        );
        Drawn {
            origin: Vec3::from_array(self.origin()),
            ways: [n.cross(a), n, a],
            how: How::Bend {
                radius: self.radius(),
                run: (
                    start.unwrap_or(f64::NEG_INFINITY),
                    end.unwrap_or(f64::INFINITY),
                ),
            },
        }
    }
}

impl TwistMap {
    /// This twist made ready to draw; `None` where its law is not defined.
    #[must_use]
    pub fn drawn(&self) -> Option<Drawn> {
        let [e1, e2, a] = self.frame();
        Some(Drawn {
            origin: Vec3::from_array(self.origin()),
            ways: [a, e1, e2].map(Vec3::from_array),
            how: How::Turn(Table::of(self.length(), |z| self.angle_near(z))?),
        })
    }
}

impl TaperMap {
    /// This taper made ready to draw; `None` where its law is not defined.
    #[must_use]
    pub fn drawn(&self) -> Option<Drawn> {
        let [e1, e2, a] = self.frame();
        let way = |w: usize| Table::of(self.length(), |z| self.scales_near(z)?.get(w).copied());
        Some(Drawn {
            origin: Vec3::from_array(self.origin()),
            ways: [a, e1, e2].map(Vec3::from_array),
            how: How::Scale([way(0)?, way(1)?]),
        })
    }
}

impl Drawn {
    fn local(&self, v: Vec3) -> [f64; 3] {
        self.ways.map(|w| v.dot(w))
    }

    fn world(&self, [s, a, b]: [f64; 3]) -> Vec3 {
        let [along, first, second] = self.ways;
        along * s + first * a + second * b
    }

    /// Where the drawing puts `p`.
    #[must_use]
    pub fn point(&self, p: Point3) -> Point3 {
        self.moved(self.local(p - self.origin))
    }

    /// Where to cut a body that runs from `lo` to `hi`, in order.
    fn cuts(&self, lo: f64, hi: f64) -> Vec<f64> {
        let within = |s: &f64| *s > lo && *s < hi;
        let evenly = |length: f64, n: f64| -> Vec<f64> {
            let n = n.ceil().clamp(1.0, MOST_SLICES) as u32;
            (0..=n)
                .map(|i| length * f64::from(i) / f64::from(n))
                .filter(within)
                .collect()
        };
        match &self.how {
            How::Bend { radius, run } => {
                let (from, to) = (lo.max(run.0), hi.min(run.1));
                if from >= to {
                    return [run.0, run.1].into_iter().filter(within).collect();
                }
                let step = (radius * BEND_STEP).max((hi - lo) / MOST_SLICES).max(1e-9);
                // Whole steps from the point that stays put, so the slices stand still in a drag.
                let (mut out, mut k) = (Vec::new(), (from / step).floor());
                out.extend(Some(run.0).filter(within));
                loop {
                    k += 1.0;
                    let s = k * step;
                    if s.is_nan() || s >= to {
                        break;
                    }
                    if s > from {
                        out.push(s);
                    }
                }
                out.extend(Some(run.1).filter(within));
                out
            }
            How::Turn(t) => evenly(t.length, t.fastest() * t.length / TWIST_STEP),
            How::Scale([a, b]) => evenly(
                a.length,
                a.fastest().max(b.fastest()) * a.length / SCALE_STEP,
            ),
        }
    }

    fn moved(&self, [s, a, b]: [f64; 3]) -> Vec3 {
        self.origin
            + self.world(match &self.how {
                How::Bend { radius, run } => {
                    let turning = s.max(run.0).min(run.1);
                    let (sin, cos) = det::sin_cos(turning / radius);
                    // Past the bend the slice there goes straight on.
                    let (rho, on) = ((radius - a).max(0.0), s - turning);
                    [rho * sin + on * cos, radius - rho * cos + on * sin, b]
                }
                How::Turn(t) => {
                    let (sin, cos) = det::sin_cos(t.at(s)[0]);
                    [s, a * cos - b * sin, a * sin + b * cos]
                }
                How::Scale([x, y]) => [s, a * x.at(s)[0], b * y.at(s)[0]],
            })
    }

    /// The moved surface's normal at a corner of the slice round `mid`: by the inverse transpose of
    /// the map's slope.
    fn normal(&self, c: &Corner, mid: f64) -> Vec3 {
        let ([s, a, b], [n, na, nb]) = (c.p, c.n);
        let rate = |t: &Table, rate: f64| {
            if mid > 0.0 && mid < t.length {
                rate
            } else {
                0.0
            }
        };
        unit(self.world(match &self.how {
            How::Bend { radius, run } => {
                // The slice is squeezed along the bend, then turned.
                let k = if mid > run.0 && mid < run.1 {
                    (radius / (radius - a).max(1e-3 * radius)).min(1e3)
                } else {
                    1.0
                };
                let (sin, cos) = det::sin_cos(s.max(run.0).min(run.1) / radius);
                [n * k * cos - na * sin, n * k * sin + na * cos, nb]
            }
            How::Turn(t) => {
                let [turn, slope] = t.at(s);
                let (sin, cos) = det::sin_cos(turn);
                [
                    n - rate(t, slope) * (a * nb - b * na),
                    na * cos - nb * sin,
                    na * sin + nb * cos,
                ]
            }
            How::Scale([x, y]) => {
                let ([k1, d1], [k2, d2]) = (x.at(s), y.at(s));
                let (na, nb) = (na / k1.max(1e-6), nb / k2.max(1e-6));
                [n - rate(x, d1) * a * na - rate(y, d2) * b * nb, na, nb]
            }
        }))
    }

    /// Draws `shape` moved: every triangle's corners with their normals to `tri`, every straight
    /// piece of its lines to `line`.
    pub fn draw<P: Copy + Into<[f64; 3]>>(
        &self,
        shape: &Shape<'_, P>,
        mut tri: impl FnMut([(Point3, Vec3); 3]),
        mut line: impl FnMut(Point3, Point3),
    ) {
        let place = |p: Vec3| self.local(p - self.origin);
        let (lo, hi) = shape
            .points
            .iter()
            .map(|p| place(Vec3::from_array((*p).into()))[0])
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), s| {
                (lo.min(s), hi.max(s))
            });
        if !(lo.is_finite() && hi.is_finite()) {
            return;
        }
        let cuts = self.cuts(lo, hi);
        let (mut poly, mut part) = (Vec::with_capacity(8), Vec::with_capacity(8));
        for t in shape.triangles() {
            let t = t.map(|(p, n)| Corner {
                p: place(p),
                n: self.local(n),
            });
            let (min, max) = t.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |m, c| {
                (m.0.min(c.p[0]), m.1.max(c.p[0]))
            });
            // The slice between the cuts before and after `k`, from the one the triangle starts in.
            let mut k = cuts.partition_point(|s| *s <= min);
            loop {
                let from = k.checked_sub(1).and_then(|i| cuts.get(i)).copied();
                let to = cuts.get(k).copied();
                clip(&t, from.unwrap_or(f64::NEG_INFINITY), true, &mut part);
                clip(&part, to.unwrap_or(f64::INFINITY), false, &mut poly);
                if let [first, rest @ ..] = poly.as_slice() {
                    let mid = 0.5 * (from.unwrap_or(min).max(min) + to.unwrap_or(max).min(max));
                    let at = |c: &Corner| (self.moved(c.p), self.normal(c, mid));
                    for (b, c) in rest.iter().zip(rest.iter().skip(1)) {
                        tri([at(first), at(b), at(c)]);
                    }
                }
                k += 1;
                if to.is_none_or(|s| s >= max) {
                    break;
                }
            }
        }
        for ends in shape.pieces() {
            let [mut a, mut b] = ends.map(place);
            if a[0] > b[0] {
                core::mem::swap(&mut a, &mut b);
            }
            let within = cuts.partition_point(|s| *s <= a[0])..cuts.partition_point(|s| *s < b[0]);
            let mut last = self.moved(a);
            for s in cuts.get(within).unwrap_or_default() {
                let next = self.moved(mixed(a, b, (s - a[0]) / (b[0] - a[0])));
                line(last, next);
                last = next;
            }
            line(last, self.moved(b));
        }
    }
}

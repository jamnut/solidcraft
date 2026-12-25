//! Guide curves: a tree of curves through a body, bent at pivots, that carry the space round them.
//!
//! A pivot turns the part of its curve past it, and each cross-section turns with it, rigidly. A
//! curl's turn grows evenly to the curve's end; a hinge's is done within a width. The turn is
//! towards the pivot's direction, an angle round the curve from the plane's normal, so a curve may
//! bend up, sideways or anything between, differently at each pivot. Turns add up along the curve
//! in the frames of its sections, like a chain's joints. A curve attached to another rides on that
//! one's section where it starts. A point follows the curves nearest to it.
//!
//! A pivot may also twist its part round the curve and scale it, growing along the curve as the turn
//! does. Scales of several pivots multiply; scaled along the curve, the part gets longer or shorter.
//! An attached curve is twisted and scaled with the section it rides on.
use cad_geom::det;
use solidcore::error::{Result, SolidError};

type V3 = [f64; 3];
type M3 = [V3; 3];

/// Pieces a curve is cut into, all of one length.
const PIECES: usize = 512;

/// A place where a guide bends.
#[derive(Clone, Debug, PartialEq)]
pub struct Pivot {
    /// Its place along the curve, 0 at the start and 1 at the end.
    pub at: f64,
    /// The whole turn, in radians.
    pub amount: f64,
    /// How far the part is twisted round the curve in all, in radians, right-handed seen away from
    /// the pivot.
    pub twist: f64,
    /// The scale it reaches along the curve, sideways in the plane and along the normal.
    pub scale: V3,
    /// Which way it bends, in radians: 0 along the plane's normal, a quarter turn sideways in the
    /// plane, to the left seen along the curve.
    pub direction: f64,
    /// A hinge's width in millimetres; `None` for a curl.
    pub hinge: Option<f64>,
    /// It turns the part towards the curve's start. Only on a curve attached to none.
    pub to_start: bool,
}

impl Pivot {
    /// Whether it leaves everything where it is.
    pub fn idle(&self) -> bool {
        self.amount == 0.0 && self.twist == 0.0 && self.scale == [1.0; 3]
    }
}

/// A curve in a plane with its pivots.
#[derive(Clone, Debug, PartialEq)]
pub struct Guide {
    /// The curve as a fine polyline, in its plane.
    pub points: Vec<V3>,
    /// The plane's normal, of length 1.
    pub up: V3,
    /// The guide it is attached to. It then starts at the end nearer to that one.
    pub parent: Option<usize>,
    /// The points that bend, twist and scale what follows them along the curve.
    pub pivots: Vec<Pivot>,
}

fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn scale(a: V3, s: f64) -> V3 {
    a.map(|v| v * s)
}
fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn len(a: V3) -> f64 {
    dot(a, a).sqrt()
}
fn unit(a: V3) -> Option<V3> {
    let l = len(a);
    (l > 1e-12 && l.is_finite()).then(|| scale(a, 1.0 / l))
}
fn turn(m: &M3, v: V3) -> V3 {
    m.map(|row| dot(row, v))
}
#[allow(clippy::indexing_slicing)] // the indices run over the 3 axes
fn times(a: &M3, b: &M3) -> M3 {
    a.map(|row| std::array::from_fn(|c| (0..3).map(|k| row[k] * b[k][c]).sum()))
}
const STAY: M3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

/// The turn by the vector's length round its direction.
fn rotation(w: V3) -> M3 {
    let a = len(w);
    let Some(k) = unit(w) else { return STAY };
    let (s, c) = det::sin_cos(a);
    let v = 1.0 - c;
    [
        [
            c + k[0] * k[0] * v,
            k[0] * k[1] * v - k[2] * s,
            k[0] * k[2] * v + k[1] * s,
        ],
        [
            k[1] * k[0] * v + k[2] * s,
            c + k[1] * k[1] * v,
            k[1] * k[2] * v - k[0] * s,
        ],
        [
            k[2] * k[0] * v - k[1] * s,
            k[2] * k[1] * v + k[0] * s,
            c + k[2] * k[2] * v,
        ],
    ]
}

/// What a pivot does along its side of the curve.
struct Part {
    /// Its place and the length its turn takes.
    from: f64,
    over: f64,
    amount: f64,
    twist: f64,
    scale: V3,
    hinge: bool,
    /// The direction's sine and cosine.
    way: [f64; 2],
}

/// The pivots of one side: how each turns the curve past the first of them.
struct Chain {
    /// +1 towards the end, -1 towards the start.
    side: f64,
    parts: Vec<Part>,
    /// Where the curve's samples go, and the turn of the sections there.
    at: Vec<(V3, M3)>,
}

impl Chain {
    /// How much of what pivot `p` does is done at `u` along the curve, 0 to 1.
    fn done(&self, p: &Part, u: f64) -> f64 {
        let r = ((u - p.from) * self.side / p.over).clamp(0.0, 1.0);
        if p.hinge {
            r * r * (3.0 - 2.0 * r)
        } else {
            r
        }
    }

    /// The section's scale at `u`: along the curve, sideways and along the normal.
    #[allow(clippy::indexing_slicing)] // the indices run over the 3 axes
    fn scale(&self, u: f64) -> V3 {
        self.parts.iter().fold([1.0; 3], |s, p| {
            let r = self.done(p, u);
            std::array::from_fn(|i| s[i] * (1.0 + (p.scale[i] - 1.0) * r))
        })
    }
}

struct Curve {
    /// Samples at even steps, with the unit tangent at each.
    c: Vec<V3>,
    t: Vec<V3>,
    up: V3,
    step: f64,
    chains: Vec<Chain>,
    /// The guide it rides on and where along that one it starts.
    on: Option<(usize, f64)>,
    ignored: Vec<bool>,
}

impl Curve {
    #[allow(clippy::indexing_slicing)] // `far` is as long as the points, at least 2 once checked; `c` has `PIECES + 1`
    fn new(g: &Guide) -> Result<Self> {
        let bad = |why: &'static str| SolidError::invalid_input("guide curve", why);
        let up = unit(g.up).ok_or_else(|| bad("its plane has no normal"))?;
        let mut far = vec![0.0];
        for w in g.points.windows(2) {
            far.push(far[far.len() - 1] + len(sub(w[1], w[0])));
        }
        let total = far[far.len() - 1];
        if g.points.len() < 2 || !total.is_finite() || total < 1e-6 {
            return Err(bad("it has no length"));
        }
        if len(sub(g.points[0], g.points[g.points.len() - 1])) < 1e-6 * total {
            return Err(bad("it is closed"));
        }
        let mut k = 0;
        let c: Vec<V3> = (0..=PIECES)
            .map(|i| {
                let s = total * i as f64 / PIECES as f64;
                while k + 2 < far.len() && far[k + 1] < s {
                    k += 1;
                }
                let l = far[k + 1] - far[k];
                let r = if l > 0.0 {
                    ((s - far[k]) / l).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                add(g.points[k], scale(sub(g.points[k + 1], g.points[k]), r))
            })
            .collect();
        let t = (0..=PIECES)
            .map(|i| {
                let d = sub(c[(i + 1).min(PIECES)], c[i.saturating_sub(1)]);
                unit(sub(d, scale(up, dot(d, up)))).ok_or_else(|| bad("it turns back on itself"))
            })
            .collect::<Result<Vec<_>>>()?;
        Ok(Self {
            c,
            t,
            up,
            step: total / PIECES as f64,
            chains: Vec::new(),
            on: None,
            ignored: Vec::new(),
        })
    }

    fn reverse(&mut self) {
        self.c.reverse();
        self.t.reverse();
        self.t.iter_mut().for_each(|t| *t = scale(*t, -1.0));
    }

    fn length(&self) -> f64 {
        self.step * PIECES as f64
    }

    /// The sample before `u` and how far past it `u` lies, in steps.
    fn split(&self, u: f64) -> (usize, f64) {
        let s = (u / self.step).clamp(0.0, PIECES as f64);
        let k = (s as usize).min(PIECES - 1);
        (k, s - k as f64)
    }

    #[allow(clippy::indexing_slicing)] // [`Curve::split`] stays below `PIECES`, and there are `PIECES + 1` samples
    fn point(&self, u: f64) -> V3 {
        let (k, r) = self.split(u);
        add(self.c[k], scale(sub(self.c[k + 1], self.c[k]), r))
    }

    #[allow(clippy::indexing_slicing)] // [`Curve::split`] stays below `PIECES`, and there are `PIECES + 1` samples
    fn tangent(&self, u: f64) -> V3 {
        let (k, r) = self.split(u);
        let t = add(scale(self.t[k], 1.0 - r), scale(self.t[k + 1], r));
        unit(t).unwrap_or(self.t[k])
    }

    /// The turn vector of a chain between two places a step or less apart, in the rest frame.
    fn turning(&self, chain: &Chain, from: f64, to: f64) -> V3 {
        let t = self.tangent(0.5 * (from + to));
        let left = cross(self.up, t);
        let mut w = [0.0; 3];
        for p in &chain.parts {
            let by = chain.done(p, to) - chain.done(p, from);
            if by != 0.0 {
                let (way, out) = (
                    add(scale(self.up, p.way[1]), scale(left, p.way[0])),
                    scale(t, chain.side),
                );
                w = add(
                    w,
                    add(
                        scale(cross(out, way), by * p.amount),
                        scale(out, by * p.twist),
                    ),
                );
            }
        }
        w
    }

    /// One step along a chain: where `to` goes, `from` having gone to `at`.
    fn walk(&self, chain: &Chain, at: &(V3, M3), from: f64, to: f64) -> (V3, M3) {
        let w = self.turning(chain, from, to);
        let half = times(&at.1, &rotation(scale(w, 0.5)));
        let along = chain.scale(0.5 * (from + to))[0];
        (
            add(
                at.0,
                turn(&half, scale(sub(self.point(to), self.point(from)), along)),
            ),
            times(&at.1, &rotation(w)),
        )
    }

    #[allow(clippy::indexing_slicing)] // `from` and `to` are at most `PIECES`, and there are `PIECES + 1` samples
    fn bend(&mut self, pivots: &[Pivot], root: bool) {
        let l = self.length();
        let place = |p: &Pivot| p.at.clamp(0.0, 1.0) * l;
        let to_start = |p: &Pivot| root && p.to_start;
        // What lies between the last pivot to the start and the first to the end stays: one to the
        // start past that contradicts it.
        let first = pivots
            .iter()
            .filter(|p| !to_start(p) && !p.idle())
            .map(place)
            .fold(f64::INFINITY, f64::min);
        self.ignored = pivots
            .iter()
            .map(|p| to_start(p) && place(p) > first)
            .collect();
        for side in [1.0, -1.0] {
            let parts: Vec<_> = pivots
                .iter()
                .zip(&self.ignored)
                .filter(|(p, no)| !**no && !p.idle() && to_start(p) == (side < 0.0))
                .map(|(p, _)| {
                    let left = (if side > 0.0 { l - place(p) } else { place(p) }).max(self.step);
                    let (s, c) = det::sin_cos(p.direction);
                    Part {
                        from: place(p).min(l - self.step).max(if side < 0.0 {
                            self.step
                        } else {
                            0.0
                        }),
                        // Never wider than what is left of the curve, so the turn is always made whole.
                        over: p.hinge.map_or(left, |w| w.clamp(1e-6, left)),
                        amount: p.amount,
                        twist: p.twist,
                        scale: p.scale,
                        hinge: p.hinge.is_some(),
                        way: [s, c],
                    }
                })
                .collect();
            if parts.is_empty() {
                continue;
            }
            let mut chain = Chain {
                side,
                parts,
                at: self.c.iter().map(|c| (*c, STAY)).collect(),
            };
            let u = |k: usize| k as f64 * self.step;
            for i in 0..PIECES {
                let (from, to) = if side > 0.0 {
                    (i, i + 1)
                } else {
                    (PIECES - i, PIECES - i - 1)
                };
                let next = self.walk(&chain, &chain.at[from], u(from), u(to));
                chain.at[to] = next;
            }
            self.chains.push(chain);
        }
    }

    /// Where the section at `u` goes: the place of its middle, its turn, and its scale along the
    /// curve, sideways and along the normal.
    #[allow(clippy::indexing_slicing)] // [`Curve::split`] stays below `PIECES`, and there are `PIECES + 1` samples
    fn section(&self, u: f64) -> (V3, M3, V3) {
        let (k, r) = self.split(u);
        // The two sides have nothing in common.
        if let Some(chain) = self
            .chains
            .iter()
            .find(|c| c.parts.iter().any(|p| (u - p.from) * c.side > 0.0))
        {
            // From the nearer sample on the side the chain comes from.
            let from = if chain.side > 0.0 { k } else { k + 1 };
            let to = (k as f64 + r) * self.step;
            let (at, m) = self.walk(chain, &chain.at[from], from as f64 * self.step, to);
            return (at, m, chain.scale(to));
        }
        (self.point(u), STAY, [1.0; 3])
    }

    /// `v`, a way at rest from the curve's place `u`, as the section there takes it.
    fn take(&self, (_, m, size): &(V3, M3, V3), v: V3, u: f64) -> V3 {
        if *size == [1.0; 3] {
            return turn(m, v);
        }
        let t = self.tangent(u);
        let axes = [t, cross(self.up, t), self.up];
        turn(
            m,
            axes.iter()
                .zip(size)
                .fold(v, |out, (a, s)| add(out, scale(*a, (s - 1.0) * dot(v, *a)))),
        )
    }

    /// `p` carried by the section at `u`.
    fn carry(&self, p: V3, u: f64) -> V3 {
        let section = self.section(u);
        add(section.0, self.take(&section, sub(p, self.point(u)), u))
    }

    /// The places along the curve nearest to `p` seen along the plane's normal, each nearer than
    /// what is next to it, with their distances squared.
    #[allow(clippy::indexing_slicing)] // there are `PIECES + 1` samples
    fn feet(&self, p: V3) -> Vec<(f64, f64)> {
        let flat = |u: f64| {
            let d = sub(p, self.point(u));
            let h = dot(d, self.up);
            (dot(d, d) - h * h).max(0.0)
        };
        let ahead: Vec<f64> = (0..=PIECES)
            .map(|k| dot(sub(p, self.c[k]), self.t[k]))
            .collect();
        let mut out = Vec::new();
        if ahead[0] <= 0.0 {
            out.push((0.0, flat(0.0)));
        }
        for (k, w) in ahead.windows(2).enumerate() {
            if w[0] > 0.0 && w[1] <= 0.0 {
                let u = (k as f64 + w[0] / (w[0] - w[1])) * self.step;
                out.push((u, flat(u)));
            }
        }
        if ahead[PIECES] > 0.0 {
            out.push((self.length(), flat(self.length())));
        }
        out
    }
}

/// Guides made ready to carry points.
pub struct Guides {
    curves: Vec<Curve>,
    blend: f64,
}

impl Guides {
    /// `blend` is how gradually, in millimetres, a point's lead passes from one curve to another.
    ///
    /// # Errors
    /// A curve that is closed, has no length or is attached to itself, or a value that is not finite.
    #[allow(clippy::indexing_slicing)] // one curve per guide, `j` found among them; each has `PIECES + 1` samples
    pub fn new(guides: &[Guide], blend: f64) -> Result<Self> {
        let bad = |why: &'static str| SolidError::invalid_input("guide curve", why);
        let mut curves = guides.iter().map(Curve::new).collect::<Result<Vec<_>>>()?;
        for (i, g) in guides.iter().enumerate() {
            let finite = |p: &Pivot| {
                [p.at, p.amount, p.twist, p.direction, p.hinge.unwrap_or(1.0)]
                    .iter()
                    .chain(&p.scale)
                    .all(|v| v.is_finite())
            };
            if !g.pivots.iter().all(finite) {
                return Err(bad("a pivot's value is not a number"));
            }
            if g.pivots.iter().flat_map(|p| p.scale).any(|s| s <= 0.0) {
                return Err(bad("a pivot's scale is not above zero"));
            }
            let mut up = g.parent;
            for _ in 0..guides.len() {
                let Some(j) = up else { break };
                up = guides
                    .get(j)
                    .ok_or_else(|| bad("it is attached to one that is not there"))?
                    .parent;
            }
            if up.is_some() {
                return Err(bad("it is attached to itself"));
            }
            if let Some(j) = g.parent {
                let near = |p: V3| {
                    curves[j]
                        .feet(p)
                        .into_iter()
                        .min_by(|a, b| a.1.total_cmp(&b.1))
                        .unwrap_or((0.0, 0.0))
                };
                let (a, b) = (near(curves[i].c[0]), near(curves[i].c[PIECES]));
                if b.1 < a.1 {
                    curves[i].reverse();
                }
                curves[i].on = Some((j, if b.1 < a.1 { b.0 } else { a.0 }));
            }
        }
        // Only now: the attached ones may have been turned round.
        for (c, g) in curves.iter_mut().zip(guides) {
            c.bend(&g.pivots, g.parent.is_none());
        }
        Ok(Self {
            curves,
            blend: blend.max(1e-6),
        })
    }

    /// [`Guides::new`] with `share` of the diagonal of the box from `min` to `max` as the blend.
    ///
    /// # Errors
    /// As [`Guides::new`].
    pub fn in_box(guides: &[Guide], min: V3, max: V3, share: f64) -> Result<Self> {
        Self::new(guides, share * len(sub(max, min)))
    }

    /// Whether anything bends.
    pub fn bends(&self) -> bool {
        self.curves.iter().any(|c| !c.chains.is_empty())
    }

    /// Carries `p` with everything curve `i` is attached to.
    #[allow(clippy::indexing_slicing)] // `i` is a curve, and `on` names one ([`Guides::new`])
    fn ride(&self, i: usize, mut p: V3) -> V3 {
        let mut on = self.curves[i].on;
        while let Some((j, u)) = on {
            p = self.curves[j].carry(p, u);
            on = self.curves[j].on;
        }
        p
    }

    /// Where the guides take `p`.
    #[allow(clippy::indexing_slicing)] // `i` counts the curves
    pub fn carry(&self, p: V3) -> V3 {
        if !self.bends() {
            return p;
        }
        let feet: Vec<(usize, f64, f64)> = self
            .curves
            .iter()
            .enumerate()
            .flat_map(|(i, c)| c.feet(p).into_iter().map(move |(u, d)| (i, u, d)))
            .collect();
        let least = feet.iter().map(|f| f.2).fold(f64::INFINITY, f64::min);
        let (mut sum, mut all) = ([0.0; 3], 0.0);
        for (i, u, d) in feet {
            let w = det::exp(-(d - least) / (self.blend * self.blend));
            if w > 1e-9 {
                // What moves is blended, so a point that stays does so exactly.
                sum = add(
                    sum,
                    scale(sub(self.ride(i, self.curves[i].carry(p, u)), p), w),
                );
                all += w;
            }
        }
        add(p, scale(sum, 1.0 / all.max(1e-300)))
    }

    /// The place at rest `s` (0 to 1) along curve `i`, from where it is attached or as drawn; the
    /// origin for a curve that is not there.
    pub fn at(&self, i: usize, s: f64) -> V3 {
        self.curves
            .get(i)
            .map_or([0.0; 3], |c| c.point(s * c.length()))
    }

    /// Curve `i`'s length, 0 for one that is not there.
    pub fn length(&self, i: usize) -> f64 {
        self.curves.get(i).map_or(0.0, Curve::length)
    }

    /// The way along curve `i`, to the left of it in the plane and up from the plane, as they are
    /// turned at `s` (0 to 1): of length 1 and square to each other, whatever is scaled.
    pub fn frame(&self, i: usize, s: f64) -> [V3; 3] {
        let Some(c) = self.curves.get(i) else {
            return STAY;
        };
        let u = s * c.length();
        let t = c.tangent(u);
        let m = c.section(u).1;
        let from = self.ride(i, [0.0; 3]);
        let [along, left, up] =
            [t, cross(c.up, t), c.up].map(|v| sub(self.ride(i, turn(&m, v)), from));
        let along = unit(along).unwrap_or(t);
        let left = unit(sub(left, scale(along, dot(left, along)))).unwrap_or(left);
        let square = cross(along, left);
        [
            along,
            left,
            if dot(square, up) < 0.0 {
                scale(square, -1.0)
            } else {
                square
            },
        ]
    }

    /// Whether pivot `j` of curve `i` does nothing: it turns the part towards the start, but lies
    /// past one that turns the part towards the end.
    pub fn ignored(&self, i: usize, j: usize) -> bool {
        self.curves
            .get(i)
            .and_then(|c| c.ignored.get(j))
            .copied()
            .unwrap_or(false)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, PI};

    fn pivot(at: f64, degrees: f64) -> Pivot {
        Pivot {
            at,
            amount: degrees.to_radians(),
            twist: 0.0,
            scale: [1.0; 3],
            direction: 0.0,
            hinge: None,
            to_start: false,
        }
    }

    fn guide(points: &[V3], parent: Option<usize>, pivots: Vec<Pivot>) -> Guide {
        Guide {
            points: points.to_vec(),
            up: [0.0, 0.0, 1.0],
            parent,
            pivots,
        }
    }

    fn line(pivots: Vec<Pivot>) -> Guide {
        guide(&[[0.0; 3], [100.0, 0.0, 0.0]], None, pivots)
    }

    fn near(a: V3, b: V3, by: f64) {
        assert!(len(sub(a, b)) < by, "{a:?} is not {b:?}");
    }

    #[test]
    fn a_curl_is_an_arc() {
        // The half past the pivot becomes a quarter circle of its length; the rest stays.
        let g = Guides::new(&[line(vec![pivot(0.5, 90.0)])], 5.0).unwrap();
        let r = 50.0 / FRAC_PI_2;
        near(g.carry([100.0, 0.0, 0.0]), [50.0 + r, 0.0, r], 1e-3);
        near(g.carry([100.0, 3.0, 2.0]), [50.0 + r - 2.0, 3.0, r], 1e-3);
        near(
            g.carry([75.0, 0.0, 0.0]),
            [
                50.0 + r * det::sin(PI / 4.0),
                0.0,
                r * (1.0 - det::cos(PI / 4.0)),
            ],
            1e-3,
        );
        assert_eq!(g.carry([30.0, 4.0, 5.0]), [30.0, 4.0, 5.0]);
        // Past the end it goes straight on.
        near(g.carry([110.0, 0.0, 0.0]), [50.0 + r, 0.0, r + 10.0], 1e-3);
    }

    #[test]
    fn the_direction_turns_the_bend() {
        let r = 50.0 / FRAC_PI_2;
        for (degrees, to) in [
            (0.0, [0.0, 1.0]),
            (90.0, [1.0, 0.0]),
            (180.0, [0.0, -1.0]),
            (45.0, [0.5f64.sqrt(), 0.5f64.sqrt()]),
        ] {
            let p = Pivot {
                direction: f64::to_radians(degrees),
                ..pivot(0.5, 90.0)
            };
            let g = Guides::new(&[line(vec![p])], 5.0).unwrap();
            near(
                g.carry([100.0, 0.0, 0.0]),
                [50.0 + r, r * to[0], r * to[1]],
                1e-3,
            );
        }
        let (down, minus) = (
            Pivot {
                direction: PI,
                ..pivot(0.5, 40.0)
            },
            pivot(0.5, -40.0),
        );
        let [a, b] = [down, minus].map(|p| {
            Guides::new(&[line(vec![p])], 5.0)
                .unwrap()
                .carry([90.0, 5.0, 3.0])
        });
        near(a, b, 1e-9);
    }

    #[test]
    fn a_hinge_turns_within_its_width() {
        let g = Guides::new(
            &[line(vec![Pivot {
                hinge: Some(4.0),
                ..pivot(0.5, 90.0)
            }])],
            5.0,
        )
        .unwrap();
        let (a, b) = (g.carry([60.0, 0.0, 0.0]), g.carry([90.0, 0.0, 0.0]));
        near(sub(b, a), [0.0, 0.0, 30.0], 1e-6);
        // At the very end there is no room left, and the turn is still whole.
        let g = Guides::new(
            &[line(vec![Pivot {
                hinge: Some(4.0),
                ..pivot(1.0, 90.0)
            }])],
            5.0,
        )
        .unwrap();
        near(
            sub(g.carry([110.0, 0.0, 0.0]), g.carry([100.0, 0.0, 0.0])),
            [0.0, 0.0, 10.0],
            1e-6,
        );
    }

    #[test]
    fn pivots_add_up_and_turn_either_side() {
        // Up and back down: the tip runs level again, higher.
        let hinge = |at, d| Pivot {
            hinge: Some(2.0),
            ..pivot(at, d)
        };
        let g = Guides::new(&[line(vec![hinge(0.3, 60.0), hinge(0.6, -60.0)])], 5.0).unwrap();
        near(
            sub(g.carry([100.0, 0.0, 0.0]), g.carry([80.0, 0.0, 0.0])),
            [20.0, 0.0, 0.0],
            1e-6,
        );
        assert!(g.carry([100.0, 0.0, 0.0])[2] > 25.0);
        // One to each side bends the ends up alike and leaves the middle.
        let back = |at| Pivot {
            to_start: true,
            ..pivot(at, 50.0)
        };
        let g = Guides::new(&[line(vec![pivot(0.6, 50.0), back(0.4)])], 5.0).unwrap();
        let (a, b) = (g.carry([0.0, 2.0, 1.0]), g.carry([100.0, 2.0, 1.0]));
        near([100.0 - a[0], a[1], a[2]], b, 1e-9);
        assert!(b[2] > 5.0 && g.carry([50.0, 1.0, 1.0]) == [50.0, 1.0, 1.0]);
        assert!(!g.ignored(0, 1));
        let g = Guides::new(&[line(vec![pivot(0.4, 50.0), back(0.6)])], 5.0).unwrap();
        assert!(g.ignored(0, 1) && g.carry([0.0; 3]) == [0.0; 3]);
    }

    #[test]
    fn a_curved_guide_keeps_its_sections() {
        // A quarter circle of radius 50 bent up: its length and every section stay as they were.
        let arc: Vec<V3> = (0..=200)
            .map(|i| f64::from(i) / 200.0 * FRAC_PI_2)
            .map(|a| [50.0 * det::sin(a), 50.0 - 50.0 * det::cos(a), 0.0])
            .collect();
        let g = Guides::new(
            &[guide(
                &arc,
                None,
                vec![
                    pivot(0.2, 80.0),
                    Pivot {
                        direction: 1.0,
                        ..pivot(0.5, 30.0)
                    },
                ],
            )],
            5.0,
        )
        .unwrap();
        let l: f64 = (0..200)
            .map(|i| {
                len(sub(
                    g.carry(g.at(0, f64::from(i + 1) / 200.0)),
                    g.carry(g.at(0, f64::from(i) / 200.0)),
                ))
            })
            .sum();
        assert!((l - g.length(0)).abs() < 0.01, "{l}");
        let [t, left, up] = g.frame(0, 0.8);
        let at = g.carry(g.at(0, 0.8));
        let rest = Guides::new(&[guide(&arc, None, vec![])], 5.0).unwrap();
        let [_, side, _] = rest.frame(0, 0.8);
        let off = add(add(g.at(0, 0.8), scale(side, 4.0)), [0.0, 0.0, 3.0]);
        near(
            g.carry(off),
            add(at, add(scale(left, 4.0), scale(up, 3.0))),
            1e-3,
        );
        assert!(dot(t, left).abs() < 1e-9 && (len(t) - 1.0).abs() < 1e-9 && up[2] < 0.9);
        assert_eq!(rest.carry(off), off);
    }

    #[test]
    fn a_twist_turns_round_the_curve() {
        let g = |p| Guides::new(&[line(vec![p])], 5.0).unwrap();
        let full = Pivot {
            twist: FRAC_PI_2,
            ..pivot(0.5, 0.0)
        };
        let a = g(full.clone());
        // Half done half way, whole at the end and past it; the curve itself stays.
        near(
            a.carry([75.0, 2.0, 0.0]),
            [75.0, 2.0 * 0.5f64.sqrt(), 2.0 * 0.5f64.sqrt()],
            1e-6,
        );
        near(a.carry([100.0, 2.0, 0.0]), [100.0, 0.0, 2.0], 1e-6);
        near(a.carry([110.0, 2.0, 0.0]), [110.0, 0.0, 2.0], 1e-6);
        near(a.carry([80.0, 0.0, 0.0]), [80.0, 0.0, 0.0], 1e-9);
        assert_eq!(a.carry([30.0, 2.0, 1.0]), [30.0, 2.0, 1.0]);
        // Towards the start the other way round, so the two ends mirror each other.
        near(
            g(Pivot {
                to_start: true,
                ..full.clone()
            })
            .carry([0.0, 2.0, 0.0]),
            [0.0, 0.0, -2.0],
            1e-6,
        );
        // With a hinge all of it within the width.
        near(
            g(Pivot {
                hinge: Some(4.0),
                ..full
            })
            .carry([60.0, 2.0, 0.0]),
            [60.0, 0.0, 2.0],
            1e-6,
        );
        // Twist and bend together leave the plane.
        let b = g(Pivot {
            twist: PI,
            ..pivot(0.0, 180.0)
        });
        assert!(b.carry([100.0, 0.0, 0.0])[1].abs() > 5.0);
    }

    #[test]
    fn a_scale_tapers_and_stretches() {
        let g = |p: Vec<Pivot>| Guides::new(&[line(p)], 5.0).unwrap();
        let to = |scale| Pivot {
            scale,
            ..pivot(0.5, 0.0)
        };
        let a = g(vec![to([1.0, 0.5, 1.0])]);
        near(a.carry([75.0, 4.0, 2.0]), [75.0, 3.0, 2.0], 1e-9);
        near(a.carry([100.0, 4.0, 2.0]), [100.0, 2.0, 2.0], 1e-9);
        assert_eq!(a.carry([40.0, 4.0, 2.0]), [40.0, 4.0, 2.0]);
        // Two multiply.
        near(
            g(vec![to([1.0, 0.5, 1.0]), to([1.0, 0.5, 3.0])]).carry([100.0, 4.0, 2.0]),
            [100.0, 1.0, 6.0],
            1e-9,
        );
        // Along the curve the part grows by the average, and goes on at the end's scale.
        let a = g(vec![to([2.0, 1.0, 1.0])]);
        near(a.carry([100.0, 4.0, 2.0]), [125.0, 4.0, 2.0], 1e-6);
        near(a.carry([110.0, 0.0, 0.0]), [145.0, 0.0, 0.0], 1e-6);
        // A bend keeps its angle, and the section is scaled before it is turned.
        let a = g(vec![Pivot {
            scale: [1.0, 1.0, 0.5],
            ..pivot(0.5, 90.0)
        }]);
        let r = 50.0 / FRAC_PI_2;
        near(a.carry([100.0, 3.0, 2.0]), [50.0 + r - 1.0, 3.0, r], 1e-3);
    }

    #[test]
    fn a_branch_shrinks_with_its_parent() {
        let branch = guide(&[[80.0, 0.0, 0.0], [80.0, 60.0, 0.0]], Some(0), vec![]);
        let g = Guides::new(
            &[
                line(vec![Pivot {
                    scale: [1.0, 0.5, 0.5],
                    ..pivot(0.0, 0.0)
                }]),
                branch,
            ],
            5.0,
        )
        .unwrap();
        near(
            sub(g.carry([80.0, 50.0, 0.0]), g.carry([80.0, 30.0, 0.0])),
            [0.0, 12.0, 0.0],
            1e-6,
        );
        let f = g.frame(1, 0.5);
        for (i, a) in f.iter().enumerate() {
            assert!(
                (len(*a) - 1.0).abs() < 1e-9 && dot(*a, f[(i + 1) % 3]).abs() < 1e-9,
                "{f:?}"
            );
        }
    }

    #[test]
    fn a_branch_rides_on_its_parent() {
        // Drawn towards the trunk; it is turned round to start there.
        let branch = |p| guide(&[[80.0, 60.0, 0.0], [80.0, 1.0, 0.0]], Some(0), p);
        let g = Guides::new(&[line(vec![pivot(0.5, 90.0)]), branch(vec![])], 5.0).unwrap();
        near(g.at(1, 0.0), [80.0, 1.0, 0.0], 1e-9);
        // Rigidly, wherever the trunk's section went.
        near(
            sub(g.carry([80.0, 50.0, 0.0]), g.carry([80.0, 30.0, 0.0])),
            [0.0, 20.0, 0.0],
            1e-9,
        );
        near(
            g.carry([80.0, 50.0, 0.0]),
            add(g.carry([80.0, 0.0, 0.0]), [0.0, 50.0, 0.0]),
            1e-3,
        );
        // Its own bend comes on top, in the turned frame.
        let g = Guides::new(
            &[
                line(vec![pivot(0.5, 90.0)]),
                branch(vec![Pivot {
                    hinge: Some(1.0),
                    ..pivot(0.5, 90.0)
                }]),
            ],
            5.0,
        )
        .unwrap();
        let up = g.frame(0, 0.8)[2];
        near(
            sub(g.carry([80.0, 60.0, 0.0]), g.carry([80.0, 40.0, 0.0])),
            scale(up, 20.0),
            1e-3,
        );
    }

    #[test]
    fn what_makes_no_guide_is_refused() {
        let arc = |parent| guide(&[[0.0; 3], [10.0, 0.0, 0.0]], parent, vec![]);
        for g in [
            vec![guide(
                &[[0.0; 3], [5.0, 0.0, 0.0], [5.0, 5.0, 0.0], [0.0; 3]],
                None,
                vec![],
            )],
            vec![guide(&[[1.0; 3], [1.0; 3]], None, vec![])],
            vec![arc(Some(0))],
            vec![arc(Some(1)), arc(Some(0))],
            vec![arc(Some(7))],
            vec![line(vec![pivot(f64::NAN, 1.0)])],
            vec![line(vec![Pivot {
                scale: [1.0, 0.0, 1.0],
                ..pivot(0.5, 1.0)
            }])],
        ] {
            assert!(Guides::new(&g, 1.0).is_err());
        }
    }
}

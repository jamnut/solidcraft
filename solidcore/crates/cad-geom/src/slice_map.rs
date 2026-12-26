//! A bend, twist or taper of a display mesh, fast enough to follow a drag.
//!
//! All three move every slice square to the centre line or axis as one flat piece (turned, scaled
//! or squeezed): a straight line within a slice stays straight. So each triangle and edge is cut
//! at slices close enough together, and only the corners are mapped. Every corner lands where the
//! exact map of the deform puts it (`solidcore-deform`'s `bend_map`, `twist_map` and `taper_map`);
//! between the slices the mesh is flat where the solid is curved.

use cad_mesh::Mesh;
use cad_values::Vec3;

use crate::deform_place::ring_across;
use crate::det::DetMath;
use crate::vec_geom::Vec3Geom as _;

/// The bend between two slices (radians): about 4°.
const STEP: f64 = 0.07;
/// The twist between two slices (radians): a flat strip across a wide body shows it more.
const TWIST_STEP: f64 = 0.025;
/// The most slices a body is cut into, whatever the deform.
const MOST_SLICES: f64 = 400.0;

/// A deform the preview can show: slices square to one direction, each kept flat.
pub trait SliceMap {
    /// A point in the map's own directions, the first one across the slices.
    fn local(&self, p: Vec3) -> [f64; 3];
    /// A normal in the same directions.
    fn local_dir(&self, n: Vec3) -> [f64; 3];
    /// Where to cut a body that runs from `lo` to `hi`, in order.
    fn cuts(&self, lo: f64, hi: f64) -> Vec<f64>;
    /// Where a point goes.
    fn point(&self, p: [f64; 3]) -> Vec3;
    /// The deformed surface's normal at a corner of the slice round `mid`.
    fn normal(&self, c: &Corner, mid: f64) -> Vec3;
}

/// A corner while it is cut: its place and normal in the map's own directions.
#[derive(Clone, Copy)]
pub struct Corner {
    p: [f64; 3],
    n: [f64; 3],
}

/// The point the share `f` of the way from `a` to `b`.
fn mixed(a: [f64; 3], b: [f64; 3], f: f64) -> [f64; 3] {
    let ([a0, a1, a2], [b0, b1, b2]) = (a, b);
    [a0 + (b0 - a0) * f, a1 + (b1 - a1) * f, a2 + (b2 - a2) * f]
}

fn between(a: Corner, b: Corner, s: f64) -> Corner {
    let f = (s - a.p[0]) / (b.p[0] - a.p[0]);
    let mut p = mixed(a.p, b.p, f);
    p[0] = s;
    Corner {
        p,
        n: mixed(a.n, b.n, f),
    }
}

/// The part of the convex polygon `poly` with `s` at least (`keep_above`) or at most `at`.
fn clip(poly: &[Corner], at: f64, keep_above: bool, out: &mut Vec<Corner>) {
    out.clear();
    let inside = |c: &Corner| {
        if keep_above {
            c.p[0] >= at
        } else {
            c.p[0] <= at
        }
    };
    for (&a, &b) in poly.iter().zip(poly.iter().cycle().skip(1)) {
        if inside(&a) {
            out.push(a);
        }
        if inside(&a) != inside(&b) && a.p[0] != at && b.p[0] != at {
            out.push(between(a, b, at));
        }
    }
}

fn normalized(v: Vec3) -> Vec3 {
    let l = v.length();
    if l > 1e-12 { v * (1.0 / l) } else { v }
}

/// A bend: a point of the neutral plane that stays put, the directions along the part, towards the
/// bend axis and along that axis (right-handed in that order), and the neutral radius.
#[derive(Clone, Copy, Debug)]
pub struct BendFrame {
    /// The point that stays put.
    pub origin: Vec3,
    /// Along the part, unit.
    pub along: Vec3,
    /// Towards the bend axis, unit.
    pub towards: Vec3,
    /// Along the bend axis, unit.
    pub axis: Vec3,
    /// The axis's distance from the neutral plane.
    pub radius: f64,
    /// Where along the part the bend starts and ends, from `origin`; it runs on straight past them.
    pub run: (f64, f64),
}

impl BendFrame {
    /// The bend round the axis through `o` along the unit `d` that keeps lengths on the plane through
    /// `c` with the unit normal `n`, with no ends. `None` where the axis is not parallel to the plane
    /// or lies in it.
    #[must_use]
    pub fn round_axis((o, d): (Vec3, Vec3), (c, n): (Vec3, Vec3)) -> Option<BendFrame> {
        let far = (o - c).dot(n);
        if d.dot(n).abs() > 1e-6 || far.abs() < 1e-6 {
            return None;
        }
        let towards = if far < 0.0 { n * -1.0 } else { n };
        Some(BendFrame {
            origin: o - towards * far.abs(),
            along: bend_along(towards, d),
            towards,
            axis: d,
            radius: far.abs(),
            run: (f64::NEG_INFINITY, f64::INFINITY),
        })
    }
}

/// The way a bend runs along the part: square to the neutral plane's normal and the bend axis.
#[must_use]
pub fn bend_along(normal: Vec3, axis: Vec3) -> Vec3 {
    normal.cross(axis)
}

impl BendFrame {
    fn dir(&self, v: [f64; 3]) -> Vec3 {
        self.along * v[0] + self.towards * v[1] + self.axis * v[2]
    }
}

impl SliceMap for BendFrame {
    fn local(&self, p: Vec3) -> [f64; 3] {
        let q = p - self.origin;
        [q.dot(self.along), q.dot(self.towards), q.dot(self.axis)]
    }

    fn local_dir(&self, n: Vec3) -> [f64; 3] {
        [n.dot(self.along), n.dot(self.towards), n.dot(self.axis)]
    }

    fn cuts(&self, lo: f64, hi: f64) -> Vec<f64> {
        let step = (self.radius * STEP).max((hi - lo) / MOST_SLICES).max(1e-9);
        let (first, last) = ((lo / step).floor() as i64 + 1, (hi / step).ceil() as i64);
        let turning = (first..last)
            .map(|i| i as f64 * step)
            .filter(|s| *s > self.run.0 && *s < self.run.1);
        let limit = |s: f64| (s > lo && s < hi).then_some(s);
        limit(self.run.0)
            .into_iter()
            .chain(turning)
            .chain(limit(self.run.1))
            .collect()
    }

    /// Where the bend puts a point. Material on or past the axis, which the kernel refuses, stops
    /// at the axis.
    fn point(&self, [s, d, w]: [f64; 3]) -> Vec3 {
        let turning = s.max(self.run.0).min(self.run.1);
        // Past the bend the slice there goes straight on.
        let (rho, (sin, cos), on) = (
            (self.radius - d).max(0.0),
            (turning / self.radius).det_sin_cos(),
            s - turning,
        );
        self.origin + self.dir([rho * sin + on * cos, self.radius - rho * cos + on * sin, w])
    }

    /// The normal of the bent surface: the slice is squeezed by `rho / radius` along the bend, so
    /// the normal's share along it grows by the inverse; then it turns with the slice.
    fn normal(&self, c: &Corner, mid: f64) -> Vec3 {
        let turns = mid > self.run.0 && mid < self.run.1;
        let k = if turns {
            (self.radius / (self.radius - c.p[1]).max(1e-3 * self.radius)).min(1e3)
        } else {
            1.0
        };
        let (t, n) = (c.n[0] * k, c.n[1]);
        let (sin, cos) = (c.p[0].max(self.run.0).min(self.run.1) / self.radius).det_sin_cos();
        normalized(self.dir([t * cos - n * sin, t * sin + n * cos, c.n[2]]))
    }
}

/// What a twist or taper does to a slice at its end.
#[derive(Clone, Copy, Debug)]
pub enum SliceEnd {
    /// Turns it by this angle (radians).
    Turn(f64),
    /// Scales it to this, both ways across the axis or only the first.
    Scale(f64, bool),
}

/// A twist or taper: from `origin` along `along` over `length`, the share `profile` gives of its
/// `end` (with its rate); before and past that the body follows its ends rigidly. `across` and
/// `side` are square to `along` and each other, right-handed in that order.
pub struct AxisMap {
    origin: Vec3,
    along: Vec3,
    across: Vec3,
    side: Vec3,
    length: f64,
    end: SliceEnd,
    profile: Profile,
}

/// A profile's values and rates at even steps from 0 to 1. The kernel's law works each one out
/// with proven bounds, far too slow for every corner of a mesh; between the steps the cubic
/// through their values and rates stands in for it.
#[derive(Clone, Debug)]
pub struct Profile(Vec<[f64; 2]>);

impl Profile {
    const STEPS: usize = 512;

    /// The profile `law` gives (its value and rate at a share from 0 to 1); `None` where it gives none.
    pub fn of(law: impl Fn(f64) -> Option<[f64; 2]>) -> Option<Self> {
        (0..=Self::STEPS)
            .map(|i| law(i as f64 / Self::STEPS as f64))
            .collect::<Option<Vec<_>>>()
            .map(Self)
    }

    /// The profile with `by` taken off its values all along.
    #[must_use]
    pub fn less(mut self, by: f64) -> Self {
        for [value, _] in &mut self.0 {
            *value -= by;
        }
        self
    }

    /// The value and the rate at `u`, held at the ends.
    fn at(&self, u: f64) -> [f64; 2] {
        let n = Self::STEPS as f64;
        let x = u.clamp(0.0, 1.0) * n;
        let i = (x.floor() as usize).min(Self::STEPS - 1);
        let (Some(&[a, da]), Some(&[b, db])) = (self.0.get(i), self.0.get(i + 1)) else {
            return [0.0, 0.0];
        };
        let (t, da, db) = (x - i as f64, da / n, db / n);
        let (c2, c3) = (3.0 * (b - a) - 2.0 * da - db, 2.0 * (a - b) + da + db);
        [
            a + t * (da + t * (c2 + t * c3)),
            (da + t * (2.0 * c2 + 3.0 * t * c3)) * n,
        ]
    }
}

impl AxisMap {
    /// The twist or taper along the axis `(origin, dir)` (`dir` unit) from `start` over `length`, by
    /// `profile`'s share of `end`. A taper one way scales along `across`; without it the directions
    /// across are [`ring_across`]'s. `None` for no length, or an `across` not square to the axis.
    #[must_use]
    pub fn new(
        (origin, dir): (Vec3, Vec3),
        (start, length): (f64, f64),
        across: Option<Vec3>,
        end: SliceEnd,
        profile: Profile,
    ) -> Option<Self> {
        if length <= 1e-9 || across.is_some_and(|w| w.dot(dir).abs() > 1e-6) {
            return None;
        }
        let across = across.unwrap_or_else(|| ring_across(dir).0);
        Some(Self {
            origin: origin + dir * start,
            along: dir,
            across,
            side: dir.cross(across),
            length,
            end,
            profile,
        })
    }

    fn share(&self, s: f64) -> [f64; 2] {
        self.profile.at(s / self.length)
    }

    fn dir(&self, v: [f64; 3]) -> Vec3 {
        self.along * v[0] + self.across * v[1] + self.side * v[2]
    }
}

impl SliceMap for AxisMap {
    fn local(&self, p: Vec3) -> [f64; 3] {
        self.local_dir(p - self.origin)
    }

    fn local_dir(&self, n: Vec3) -> [f64; 3] {
        [n.dot(self.along), n.dot(self.across), n.dot(self.side)]
    }

    /// Evenly over the range, close enough for where it changes fastest, and at both its ends.
    fn cuts(&self, lo: f64, hi: f64) -> Vec<f64> {
        let fastest = (0..=64).fold(0.0_f64, |most, i| {
            most.max(self.share(self.length * f64::from(i) / 64.0)[1].abs())
        });
        let n = match self.end {
            SliceEnd::Turn(angle) => fastest * angle.abs() / TWIST_STEP,
            SliceEnd::Scale(..) => 24.0 * fastest,
        };
        let n = n.ceil().clamp(1.0, MOST_SLICES) as i64;
        (0..=n)
            .map(|i| self.length * i as f64 / n as f64)
            .filter(|s| *s > lo && *s < hi)
            .collect()
    }

    fn point(&self, [s, a, b]: [f64; 3]) -> Vec3 {
        let f = self.share(s)[0];
        self.origin
            + self.dir(match self.end {
                SliceEnd::Turn(angle) => {
                    let (sin, cos) = (f * angle).det_sin_cos();
                    [s, a * cos - b * sin, a * sin + b * cos]
                }
                SliceEnd::Scale(scale, both) => {
                    let k = 1.0 + (scale - 1.0) * f;
                    [s, a * k, if both { b * k } else { b }]
                }
            })
    }

    /// By the inverse transpose of the map's slope: turned or scaled with the slice, and leaning by
    /// how fast that changes along the axis (nothing outside the range).
    fn normal(&self, c: &Corner, mid: f64) -> Vec3 {
        let [f, rate] = self.share(c.p[0]);
        let rate = if mid > 0.0 && mid < self.length {
            rate / self.length
        } else {
            0.0
        };
        let ([_, a, b], [n, na, nb]) = (c.p, c.n);
        normalized(self.dir(match self.end {
            SliceEnd::Turn(angle) => {
                let (sin, cos) = (f * angle).det_sin_cos();
                [
                    n - rate * angle * (a * nb - b * na),
                    na * cos - nb * sin,
                    na * sin + nb * cos,
                ]
            }
            SliceEnd::Scale(scale, both) => {
                let k = (1.0 + (scale - 1.0) * f).max(1e-6);
                let slope = (scale - 1.0) * rate;
                let (na, nb) = (na / k, if both { nb / k } else { nb });
                [
                    n - slope * (a * na + if both { b * nb } else { 0.0 }),
                    na,
                    nb,
                ]
            }
        }))
    }
}

/// `mesh` deformed: hands every triangle's corners with their normals to `tri`, every visible
/// edge's segments to `line`.
pub fn deform_mesh(
    map: &impl SliceMap,
    mesh: &Mesh,
    mut tri: impl FnMut([(Vec3, Vec3); 3]),
    mut line: impl FnMut(Vec3, Vec3),
) {
    let local: Vec<[f64; 3]> = mesh.positions.iter().map(|p| map.local(*p)).collect();
    let (lo, hi) = local
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
            (lo.min(p[0]), hi.max(p[0]))
        });
    if !(lo.is_finite() && hi.is_finite()) {
        return;
    }
    let cuts = map.cuts(lo, hi);
    let (mut poly, mut part) = (Vec::with_capacity(8), Vec::with_capacity(8));
    for t in &mesh.triangles {
        let corner = |k: u32| {
            let i = k as usize;
            Some(Corner {
                p: *local.get(i)?,
                n: map.local_dir(*mesh.normals.get(i)?),
            })
        };
        let (Some(a), Some(b), Some(c)) = (corner(t[0]), corner(t[1]), corner(t[2])) else {
            continue;
        };
        let (min, max) = (
            a.p[0].min(b.p[0]).min(c.p[0]),
            a.p[0].max(b.p[0]).max(c.p[0]),
        );
        // The slice between the cuts before and after `k`, from the one the triangle starts in.
        let mut k = cuts.partition_point(|s| *s <= min);
        loop {
            let (from, to) = (
                k.checked_sub(1).and_then(|i| cuts.get(i)).copied(),
                cuts.get(k).copied(),
            );
            clip(
                &[a, b, c],
                from.unwrap_or(f64::NEG_INFINITY),
                true,
                &mut part,
            );
            clip(&part, to.unwrap_or(f64::INFINITY), false, &mut poly);
            if let [first, rest @ ..] = poly.as_slice() {
                let mid = 0.5 * (from.unwrap_or(min).max(min) + to.unwrap_or(max).min(max));
                let at = |c: &Corner| (map.point(c.p), map.normal(c, mid));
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
    for (ei, e) in mesh.edges.iter().enumerate() {
        if !mesh.shaded_edge_visible(ei) {
            continue;
        }
        for (from, to) in e.iter().zip(e.iter().skip(1)) {
            let (a, b) = (map.local(*from), map.local(*to));
            let (min, max) = (a[0].min(b[0]), a[0].max(b[0]));
            let within = cuts.partition_point(|s| *s <= min)..cuts.partition_point(|s| *s < max);
            let mut last = map.point(if a[0] <= b[0] { a } else { b });
            for s in cuts.get(within).unwrap_or_default() {
                let f = (s - a[0]) / (b[0] - a[0]);
                let next = map.point(mixed(a, b, f));
                line(last, next);
                last = next;
            }
            line(last, map.point(if a[0] <= b[0] { b } else { a }));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn linear() -> Profile {
        Profile::of(|u| Some([u, 1.0])).unwrap()
    }

    /// A quarter turn over 10 mm along Z: half of it half way, held past the ends, and the outward
    /// normal leans by the twist's slope there.
    #[test]
    fn a_twist_turns_its_slices() {
        let turn = std::f64::consts::FRAC_PI_2;
        let map = AxisMap::new(
            (Vec3::ZERO, Vec3::Z),
            (0.0, 10.0),
            None,
            SliceEnd::Turn(turn),
            linear(),
        )
        .unwrap();
        let at = |z: f64| map.point(map.local(Vec3::new(1.0, 0.0, z)));
        let half = 0.5f64.sqrt();
        for (z, x, y) in [(-3.0, 1.0, 0.0), (5.0, half, half), (12.0, 0.0, 1.0)] {
            assert!((at(z) - Vec3::new(x, y, z)).length() < 1e-9, "{z}");
        }
        let n = map.normal(
            &Corner {
                p: [0.0, 1.0, 0.0],
                n: [0.0, 0.0, 1.0],
            },
            5.0,
        );
        let slope = turn / 10.0;
        assert!((n - normalized(Vec3::new(0.0, 1.0, -slope))).length() < 1e-9);
        // Its zero moved to the end, the start turns back instead.
        let less = linear().less(1.0);
        let map = AxisMap::new(
            (Vec3::ZERO, Vec3::Z),
            (0.0, 10.0),
            None,
            SliceEnd::Turn(turn),
            less,
        )
        .unwrap();
        assert!((map.point([0.0, 1.0, 0.0]) - Vec3::new(0.0, -1.0, 0.0)).length() < 1e-9);
    }

    /// One way, only `across` scales; a way that is not square to the axis makes no map.
    #[test]
    fn a_taper_scales_one_way_or_both() {
        let axis = (Vec3::ZERO, Vec3::Z);
        let map = |across, both| {
            AxisMap::new(
                axis,
                (0.0, 10.0),
                across,
                SliceEnd::Scale(0.5, both),
                linear(),
            )
        };
        let p = Vec3::new(2.0, 4.0, 10.0);
        let one = map(Some(Vec3::X), false).unwrap();
        assert!((one.point(one.local(p)) - Vec3::new(1.0, 4.0, 10.0)).length() < 1e-9);
        let both = map(None, true).unwrap();
        assert!((both.point(both.local(p)) - Vec3::new(1.0, 2.0, 10.0)).length() < 1e-9);
        assert!(map(Some(Vec3::Z), false).is_none());
    }

    /// Round an axis along Y at height 10 over the plane z = 0: a quarter of the circle on, a point
    /// of the plane is level with the axis; an axis in the plane, or across it, bends nothing.
    #[test]
    fn a_bend_goes_round_its_axis() {
        let axis = (Vec3::new(0.0, 0.0, 10.0), Vec3::Y);
        let f = BendFrame::round_axis(axis, (Vec3::ZERO, Vec3::Z)).unwrap();
        assert_eq!((f.origin, f.towards, f.radius), (Vec3::ZERO, Vec3::Z, 10.0));
        assert!((f.along.cross(f.towards) - f.axis).length() < 1e-12);
        let s = 5.0 * std::f64::consts::PI;
        assert!(
            (f.point([s, 0.0, 3.0]) - (f.along * 10.0 + Vec3::new(0.0, 3.0, 10.0))).length() < 1e-9
        );
        assert!(BendFrame::round_axis((Vec3::ZERO, Vec3::Y), (Vec3::ZERO, Vec3::Z)).is_none());
        assert!(BendFrame::round_axis(axis, (Vec3::ZERO, Vec3::Y)).is_none());
    }

    /// A triangle is cut at the slices and every piece's corners are mapped; its area under a map
    /// that moves nothing stays.
    #[test]
    fn a_mesh_is_cut_at_the_slices() {
        let map = AxisMap::new(
            (Vec3::ZERO, Vec3::Z),
            (0.0, 10.0),
            None,
            SliceEnd::Scale(1.0, true),
            linear(),
        )
        .unwrap();
        let mesh = Mesh {
            positions: vec![
                Vec3::ZERO,
                Vec3::new(4.0, 0.0, 0.0),
                Vec3::new(0.0, 0.0, 10.0),
            ],
            normals: vec![Vec3::Y; 3],
            triangles: vec![[0, 1, 2]],
            ..Mesh::default()
        };
        let (mut area, mut n) = (0.0, 0);
        deform_mesh(
            &map,
            &mesh,
            |[a, b, c]| {
                area += 0.5 * (b.0 - a.0).cross(c.0 - a.0).length();
                n += 1;
            },
            |_, _| {},
        );
        assert!(n > 24 && (area - 20.0).abs() < 1e-9, "{n} {area}");
    }
}

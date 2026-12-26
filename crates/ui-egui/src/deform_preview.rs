//! The fast preview of Twist, Taper and Bend Body: the display mesh of the
//! picked bodies deformed in the frame a handle is dragged, before (and, where the kernel refuses, instead of) the solid
//! the kernel builds.
//!
//! All three move every slice square to the centre line or axis as one flat piece (turned, scaled
//! or squeezed): a straight line within a slice stays straight. So each triangle and edge is cut
//! at slices close enough together, and only the corners are mapped. Every corner lands where the
//! kernel's map (`solidcore_deform`'s `bend_map`, `twist_map` and `taper_map`) puts it; between
//! the slices the preview is flat where the solid is curved.
use std::sync::Arc;

use cad_geom::det::DetMath;
use cad_values::Vec3;
use solidcraft_engine::geom::{Aabb3, Mesh, prelude::*};

use serde_json::{Map, Value};

use crate::{
    SolveApp,
    dialogs::Kind,
    dialogs_deform_body::{BendFrame, DeformBody, Op, amount, bend_frame, picked_bodies, profile, range},
    gpu::GpuScene,
    preview::{Built, Colors},
    selection::SelInput,
};

/// How long the inputs stand still before the kernel builds the solid: a drag shows only the
/// fast preview, a pause in it or its end the solid.
pub(crate) const SETTLE_MS: f64 = 200.0;

/// The bend between two slices (radians): about 4°.
const STEP: f64 = 0.07;
/// The twist between two slices (radians): a flat strip across a wide body shows it more.
const TWIST_STEP: f64 = 0.025;
/// The most slices a body is cut into, whatever the deform.
const MOST_SLICES: f64 = 400.0;

/// A deform the preview can show: slices square to one direction, each kept flat.
pub(crate) trait SliceMap {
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
pub(crate) struct Corner {
    p: [f64; 3],
    n: [f64; 3],
}

fn between(a: Corner, b: Corner, s: f64) -> Corner {
    let f = (s - a.p[0]) / (b.p[0] - a.p[0]);
    let mix = |x: [f64; 3], y: [f64; 3]| std::array::from_fn(|i| x[i] + (y[i] - x[i]) * f);
    let mut p: [f64; 3] = mix(a.p, b.p);
    p[0] = s;
    Corner { p, n: mix(a.n, b.n) }
}

/// The part of the convex polygon `poly` with `s` at least (`keep_above`) or at most `at`.
fn clip(poly: &[Corner], at: f64, keep_above: bool, out: &mut Vec<Corner>) {
    out.clear();
    let inside = |c: &Corner| if keep_above { c.p[0] >= at } else { c.p[0] <= at };
    for (i, &a) in poly.iter().enumerate() {
        let b = poly[(i + 1) % poly.len()];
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
        let turning = (first..last).map(|i| i as f64 * step).filter(|s| *s > self.run.0 && *s < self.run.1);
        let limit = |s: f64| (s > lo && s < hi).then_some(s);
        limit(self.run.0).into_iter().chain(turning).chain(limit(self.run.1)).collect()
    }

    /// Where the bend puts a point. Material on or past the axis, which the kernel refuses, stops
    /// at the axis.
    fn point(&self, [s, d, w]: [f64; 3]) -> Vec3 {
        let turning = s.max(self.run.0).min(self.run.1);
        // Past the bend the slice there goes straight on.
        let (rho, (sin, cos), on) = ((self.radius - d).max(0.0), (turning / self.radius).det_sin_cos(), s - turning);
        self.origin + self.dir([rho * sin + on * cos, self.radius - rho * cos + on * sin, w])
    }

    /// The normal of the bent surface: the slice is squeezed by `rho / radius` along the bend, so
    /// the normal's share along it grows by the inverse; then it turns with the slice.
    fn normal(&self, c: &Corner, mid: f64) -> Vec3 {
        let turns = mid > self.run.0 && mid < self.run.1;
        let k = if turns { (self.radius / (self.radius - c.p[1]).max(1e-3 * self.radius)).min(1e3) } else { 1.0 };
        let (t, n) = (c.n[0] * k, c.n[1]);
        let (sin, cos) = (c.p[0].max(self.run.0).min(self.run.1) / self.radius).det_sin_cos();
        normalized(self.dir([t * cos - n * sin, t * sin + n * cos, c.n[2]]))
    }
}

/// What a twist or taper does to a slice at its end.
#[derive(Clone, Copy)]
enum End {
    /// Turns it by this angle (radians).
    Turn(f64),
    /// Scales it to this, both ways across the axis or only the first.
    Scale(f64, bool),
}

/// A twist or taper: from `origin` along `along` over `length`, the share `profile` gives of its
/// `end` (with its rate); before and past that the body follows its ends rigidly. `across` and
/// `side` are square to `along` and each other, right-handed in that order.
pub(crate) struct AxisMap {
    origin: Vec3,
    along: Vec3,
    across: Vec3,
    side: Vec3,
    length: f64,
    end: End,
    profile: Profile,
}

/// A profile's values and rates at even steps from 0 to 1. The kernel's law works each one out
/// with proven bounds, far too slow for every corner of a mesh; between the steps the cubic
/// through their values and rates stands in for it.
struct Profile(Vec<[f64; 2]>);

impl Profile {
    const STEPS: usize = 512;

    fn of(law: impl Fn(f64) -> Option<[f64; 2]>) -> Option<Self> {
        (0..=Self::STEPS).map(|i| law(i as f64 / Self::STEPS as f64)).collect::<Option<Vec<_>>>().map(Self)
    }

    /// The value and the rate at `u`, held at the ends.
    fn at(&self, u: f64) -> [f64; 2] {
        let n = Self::STEPS as f64;
        let x = u.clamp(0.0, 1.0) * n;
        let i = (x.floor() as usize).min(Self::STEPS - 1);
        let (Some(&[a, da]), Some(&[b, db])) = (self.0.get(i), self.0.get(i + 1)) else { return [0.0, 0.0] };
        let (t, da, db) = (x - i as f64, da / n, db / n);
        let (c2, c3) = (3.0 * (b - a) - 2.0 * da - db, 2.0 * (a - b) + da + db);
        [a + t * (da + t * (c2 + t * c3)), (da + t * (2.0 * c2 + 3.0 * t * c3)) * n]
    }
}

impl AxisMap {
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
        let fastest = (0..=64).fold(0.0_f64, |most, i| most.max(self.share(self.length * f64::from(i) / 64.0)[1].abs()));
        let n = match self.end {
            End::Turn(angle) => fastest * angle.abs() / TWIST_STEP,
            End::Scale(..) => 24.0 * fastest,
        };
        let n = n.ceil().clamp(1.0, MOST_SLICES) as i64;
        (0..=n).map(|i| self.length * i as f64 / n as f64).filter(|s| *s > lo && *s < hi).collect()
    }

    fn point(&self, [s, a, b]: [f64; 3]) -> Vec3 {
        let f = self.share(s)[0];
        self.origin
            + self.dir(match self.end {
                End::Turn(angle) => {
                    let (sin, cos) = (f * angle).det_sin_cos();
                    [s, a * cos - b * sin, a * sin + b * cos]
                }
                End::Scale(scale, both) => {
                    let k = 1.0 + (scale - 1.0) * f;
                    [s, a * k, if both { b * k } else { b }]
                }
            })
    }

    /// By the inverse transpose of the map's slope: turned or scaled with the slice, and leaning by
    /// how fast that changes along the axis (nothing outside the range).
    fn normal(&self, c: &Corner, mid: f64) -> Vec3 {
        let [f, rate] = self.share(c.p[0]);
        let rate = if mid > 0.0 && mid < self.length { rate / self.length } else { 0.0 };
        let ([_, a, b], [n, na, nb]) = (c.p, c.n);
        normalized(self.dir(match self.end {
            End::Turn(angle) => {
                let (sin, cos) = (f * angle).det_sin_cos();
                [n - rate * angle * (a * nb - b * na), na * cos - nb * sin, na * sin + nb * cos]
            }
            End::Scale(scale, both) => {
                let k = (1.0 + (scale - 1.0) * f).max(1e-6);
                let slope = (scale - 1.0) * rate;
                let (na, nb) = (na / k, if both { nb / k } else { nb });
                [n - slope * (a * na + if both { b * nb } else { 0.0 }), na, nb]
            }
        }))
    }
}

/// The twist or taper the dialog's values make, if they make one.
pub(crate) fn axis_map(app: &SolveApp, k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> Option<AxisMap> {
    let g = range(app, k, inputs, extra)?;
    // The way a wedge scales must be square to the axis; the kernel's answer says so.
    if g.length <= 1e-9 || g.across.is_some_and(|w| w.dot(g.dir).abs() > 1e-6) {
        return None;
    }
    let across = g.across.unwrap_or_else(|| solidcraft_engine::doc::ring_across(g.dir).0);
    let mut profile = Profile::of(profile(app, k)?)?;
    let end = if k.op == Op::Twist {
        let twist = g.twist?;
        for share in &mut profile.0 {
            share[0] -= twist.there;
        }
        End::Turn(twist.whole)
    } else {
        End::Scale(amount(app, k)?, g.across.is_none())
    };
    Some(AxisMap { origin: g.origin + g.dir * g.start, along: g.dir, across, side: g.dir.cross(across), length: g.length, end, profile })
}

/// `mesh` deformed: hands every triangle's corners with their normals to `tri`, every visible
/// edge's segments to `line`.
pub(crate) fn deform_mesh(map: &impl SliceMap, mesh: &Mesh, mut tri: impl FnMut([(Vec3, Vec3); 3]), mut line: impl FnMut(Vec3, Vec3)) {
    let local: Vec<[f64; 3]> = mesh.positions.iter().map(|p| map.local(*p)).collect();
    let (lo, hi) = local.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| (lo.min(p[0]), hi.max(p[0])));
    if !(lo.is_finite() && hi.is_finite()) {
        return;
    }
    let cuts = map.cuts(lo, hi);
    let (mut poly, mut part) = (Vec::with_capacity(8), Vec::with_capacity(8));
    for t in &mesh.triangles {
        let corner = |k: u32| {
            let i = k as usize;
            Some(Corner { p: *local.get(i)?, n: map.local_dir(*mesh.normals.get(i)?) })
        };
        let (Some(a), Some(b), Some(c)) = (corner(t[0]), corner(t[1]), corner(t[2])) else { continue };
        let (min, max) = (a.p[0].min(b.p[0]).min(c.p[0]), a.p[0].max(b.p[0]).max(c.p[0]));
        // The slice between the cuts before and after `k`, from the one the triangle starts in.
        let mut k = cuts.partition_point(|s| *s <= min);
        loop {
            let (from, to) = (k.checked_sub(1).and_then(|i| cuts.get(i)).copied(), cuts.get(k).copied());
            clip(&[a, b, c], from.unwrap_or(f64::NEG_INFINITY), true, &mut part);
            clip(&part, to.unwrap_or(f64::INFINITY), false, &mut poly);
            if poly.len() >= 3 {
                let mid = 0.5 * (from.unwrap_or(min).max(min) + to.unwrap_or(max).min(max));
                let at = |c: &Corner| (map.point(c.p), map.normal(c, mid));
                for i in 1..poly.len() - 1 {
                    tri([at(&poly[0]), at(&poly[i]), at(&poly[i + 1])]);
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
        for w in e.windows(2) {
            let (a, b) = (map.local(w[0]), map.local(w[1]));
            let (min, max) = (a[0].min(b[0]), a[0].max(b[0]));
            let within = cuts.partition_point(|s| *s <= min)..cuts.partition_point(|s| *s < max);
            let mut last = map.point(if a[0] <= b[0] { a } else { b });
            for s in cuts.get(within).unwrap_or_default() {
                let f = (s - a[0]) / (b[0] - a[0]);
                let next = map.point(std::array::from_fn(|k| a[k] + (b[k] - a[k]) * f));
                line(last, next);
                last = next;
            }
            line(last, map.point(if a[0] <= b[0] { b } else { a }));
        }
    }
}

/// The fast preview of the open dialog, or `None` where it does not apply (another dialog, no
/// deform yet, a component placed away from the origin) and the kernel's preview serves alone.
pub(crate) fn compute(app: &SolveApp, colors: Colors) -> Option<Built> {
    let d = app.dialog.as_ref()?;
    if matches!(d.kind, Kind::LatticeBody(_)) {
        return crate::lattice_preview::compute(app, colors);
    }
    let Kind::DeformBody(k) = &d.kind else { return None };
    if let Some(path) = app.session.active_occurrence_path.as_ref() {
        // The view draws a placed component's bodies elsewhere than the model holds them.
        if app.session.occurrence_placement(path).ok()?.world != solidcraft_engine::doc::IDENTITY {
            return None;
        }
    }
    let bodies = picked_bodies(&d.inputs);
    match k.op {
        Op::Bend => built(app, &bend_frame(app, k, &d.inputs, &d.extra)?, bodies, colors),
        _ => built(app, &axis_map(app, k, &d.inputs, &d.extra)?, bodies, colors),
    }
}

fn built(app: &SolveApp, map: &impl SliceMap, bodies: Vec<String>, colors: Colors) -> Option<Built> {
    let state = app.session.model.state();
    let mut scene = GpuScene::default();
    let (fill, edge) = (scene.color(colors.body), scene.color(colors.edge));
    let mut bounds = Aabb3::EMPTY;
    for name in &bodies {
        let mesh: Arc<Mesh> = state.body(name)?.mesh();
        let mut lines = Vec::new();
        deform_mesh(
            map,
            &mesh,
            |corners| {
                for (p, n) in corners {
                    let (a, b) = (bounds.min, bounds.max);
                    bounds.min = Vec3::new(a.x.min(p.x), a.y.min(p.y), a.z.min(p.z));
                    bounds.max = Vec3::new(b.x.max(p.x), b.y.max(p.y), b.z.max(p.z));
                    scene.tri(p.to_f32(), n.to_f32(), fill);
                }
            },
            |a, b| lines.push((a, b)),
        );
        for (a, b) in lines {
            scene.line(a.to_f32(), b.to_f32(), edge, 1.3, false);
        }
    }
    let mut built = Built::of_scene(scene, bounds);
    built.replaced = bodies;
    Some(built)
}

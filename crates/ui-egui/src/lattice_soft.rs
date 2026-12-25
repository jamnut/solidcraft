//! Soft selection for Curve/Lattice Deform: the points round the picked ones follow a drag in
//! part, less the farther they lie. A follower takes its share of the move, of the angle and of the
//! scale itself, so a turn stays a turn.
use std::collections::BTreeSet;

use cad_values::Vec3;
use solidcraft_engine::geom::prelude::*;

/// How the influence is measured.
pub(crate) const STEPS: usize = 0;
pub(crate) const DISTANCE: usize = 1;
/// The most steps the influence reaches.
pub(crate) const MOST_STEPS: f64 = 10.0;

/// The points that may follow, by the choice in the dialog: all, those on the same side of the
/// lattice, or those of the same layer across X, Y or Z.
const SAME_SIDE: usize = 1;
const LAYER: usize = 2;

/// Falloffs, by the choice in the dialog.
const LINEAR: usize = 1;
const EVEN: usize = 2;

#[derive(Clone, Debug, PartialEq)]
pub struct Soft {
    pub on: bool,
    /// [`STEPS`] or [`DISTANCE`].
    pub measure: usize,
    /// The influence in lattice steps.
    pub steps: f64,
    /// The influence in millimetres; 0 until it is first shown.
    pub reach: f64,
    /// Smooth, [`LINEAR`] or [`EVEN`].
    pub falloff: usize,
    /// Everywhere, [`SAME_SIDE`], or [`LAYER`] and up.
    pub limit: usize,
}

impl Default for Soft {
    fn default() -> Self {
        Self { on: false, measure: STEPS, steps: 2.0, reach: 0.0, falloff: 0, limit: 0 }
    }
}

impl Soft {
    /// Takes up a change of the measure, `now`: the influence keeps about the same reach. `step` is
    /// the mean distance between points.
    pub fn measure_by(&mut self, now: usize, step: f64) {
        if now == DISTANCE {
            self.reach = (self.steps + 1.0) * step;
        } else if self.measure == DISTANCE {
            self.steps = (self.reach / step - 1.0).round().clamp(0.0, MOST_STEPS);
        }
        self.measure = now;
    }

    /// Whether the point at `p` may follow the picked one at `q`.
    fn may_follow(&self, q: [usize; 3], p: [usize; 3], counts: [usize; 3]) -> bool {
        match self.limit {
            0 => true,
            SAME_SIDE => {
                let mut sides = (0..3).filter(|a| q[*a] == 0 || q[*a] + 1 == counts[*a]).peekable();
                // A picked point inside has no side to keep to.
                sides.peek().is_none() || sides.any(|a| p[a] == q[a])
            }
            n => {
                let a = (n - LAYER).min(2);
                p[a] == q[a]
            }
        }
    }

    /// How far each point follows: 1 the picked ones, 0 those out of reach. `rest` are the points at
    /// rest, `place` a point's place along each direction.
    pub fn weights(&self, picked: &BTreeSet<usize>, rest: &[Vec3], counts: [usize; 3], place: impl Fn(usize) -> [usize; 3]) -> Vec<f64> {
        let full = |i: &usize| if picked.contains(i) { 1.0 } else { 0.0 };
        if !self.on || picked.is_empty() {
            return (0..rest.len()).map(|i| full(&i)).collect();
        }
        let from: Vec<([usize; 3], Vec3)> = picked.iter().filter_map(|i| Some((place(*i), *rest.get(*i)?))).collect();
        (0..rest.len())
            .map(|i| {
                if picked.contains(&i) {
                    return 1.0;
                }
                let p = place(i);
                let least = from
                    .iter()
                    .filter(|(q, _)| self.may_follow(*q, p, counts))
                    .map(|(q, at)| -> f64 {
                        if self.measure == DISTANCE {
                            let d = rest[i] - *at;
                            d.dot(d)
                        } else {
                            (0..3).map(|a| p[a] as f64 - q[a] as f64).map(|d| d * d).sum()
                        }
                    })
                    .fold(f64::INFINITY, f64::min)
                    .sqrt();
                // One step reaches the next points but not the ones after: the falloff ends there.
                let (reach, end) = if self.measure == DISTANCE { (self.reach, self.reach) } else { (self.steps, self.steps + 1.0) };
                if reach <= 0.0 || !least.is_finite() {
                    return 0.0;
                }
                let t = (1.0 - least / end).max(0.0);
                match self.falloff {
                    EVEN => f64::from(u8::from(least <= reach + 1e-9)),
                    LINEAR => t,
                    _ => t * t * (3.0 - 2.0 * t),
                }
            })
            .collect()
    }
}

/// The points of `new` places per direction that stand where `picked` ones stood among `old`: a side
/// stays a side, and a layer inside stays inside.
pub(crate) fn carried(picked: &BTreeSet<usize>, old: [usize; 3], new: [usize; 3]) -> BTreeSet<usize> {
    let map = |i: usize, from: usize, to: usize| {
        if i == 0 {
            0
        } else if i + 1 >= from {
            to - 1
        } else {
            let t = i as f64 / (from - 1) as f64 * (to - 1) as f64;
            (t.round() as usize).clamp(1, to - 2)
        }
    };
    let index = |p: [usize; 3], n: [usize; 3]| (p[0] * n[1] + p[1]) * n[2] + p[2];
    let place = |i: usize, n: [usize; 3]| [i / (n[1] * n[2]), i / n[2] % n[1], i % n[2]];
    let all = |i: usize, from: [usize; 3], to: [usize; 3]| {
        let p = place(i, from);
        index([map(p[0], from[0], to[0]), map(p[1], from[1], to[1]), map(p[2], from[2], to[2])], to)
    };
    let mut out: BTreeSet<usize> = (0..new.iter().product()).filter(|i| picked.contains(&all(*i, new, old))).collect();
    // Among fewer points one of them may have been skipped: then the nearest stands for it.
    if out.is_empty() {
        out = picked.iter().map(|i| all(*i, old, new)).collect();
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    const N: [usize; 3] = [5, 5, 5];

    fn place(i: usize) -> [usize; 3] {
        [i / 25, i / 5 % 5, i % 5]
    }

    fn at(x: usize, y: usize, z: usize) -> usize {
        (x * 5 + y) * 5 + z
    }

    fn weights(s: &Soft, picked: &[usize]) -> Vec<f64> {
        let rest: Vec<Vec3> = (0..125).map(|i| place(i).map(|v| v as f64 * 10.0)).map(|p| Vec3::new(p[0], p[1], p[2])).collect();
        s.weights(&picked.iter().copied().collect(), &rest, N, place)
    }

    #[test]
    fn the_influence_falls_off() {
        let soft = Soft { on: true, ..Soft::default() };
        let c = at(2, 2, 2);
        let off = weights(&Soft::default(), &[c]);
        assert_eq!((off[c], off.iter().sum::<f64>()), (1.0, 1.0));
        let w = weights(&soft, &[c]);
        assert_eq!(w[c], 1.0);
        assert!(w[at(3, 2, 2)] > w[at(4, 2, 2)] && w[at(4, 2, 2)] > 0.0 && w[at(4, 4, 2)] < w[at(4, 2, 2)]);
        let linear = weights(&Soft { falloff: LINEAR, ..soft.clone() }, &[c]);
        assert!((linear[at(3, 2, 2)] - 2.0 / 3.0).abs() < 1e-12);
        let even = weights(&Soft { falloff: EVEN, ..soft.clone() }, &[c]);
        assert_eq!((even[at(4, 2, 2)], even[at(4, 4, 2)]), (1.0, 0.0));
        // The same reach in millimetres is the same influence on an even lattice, and back.
        let mut mm = soft.clone();
        mm.measure_by(DISTANCE, 10.0);
        assert_eq!(mm.reach, 30.0);
        weights(&mm, &[c]).iter().zip(&w).for_each(|(a, b)| assert!((a - b).abs() < 1e-12));
        mm.measure_by(STEPS, 10.0);
        assert_eq!(mm.steps, 2.0);
    }

    #[test]
    fn the_influence_keeps_to_its_limit() {
        let soft = |limit| Soft { on: true, limit, ..Soft::default() };
        let top = at(2, 2, 4);
        let side = weights(&soft(SAME_SIDE), &[top]);
        assert!(side[at(3, 2, 4)] > 0.0 && side[at(2, 2, 3)] == 0.0);
        let inside = weights(&soft(SAME_SIDE), &[at(2, 2, 2)]);
        assert!(inside[at(2, 2, 3)] > 0.0);
        for a in 0..3 {
            let w = weights(&soft(LAYER + a), &[at(2, 2, 2)]);
            let mut p = [2, 2, 2];
            p[a] = 3;
            assert_eq!(w[at(p[0], p[1], p[2])], 0.0);
            p = [2, 2, 2];
            p[(a + 1) % 3] = 3;
            assert!(w[at(p[0], p[1], p[2])] > 0.0);
        }
    }

    #[test]
    fn a_selection_is_carried_to_another_lattice() {
        let top = |n: [usize; 3]| -> BTreeSet<usize> { (0..n.iter().product()).filter(|i| i % n[2] == n[2] - 1).collect() };
        for n in [[4, 4, 4], [5, 5, 5], [9, 7, 11]] {
            assert_eq!(carried(&top(N), N, n), top(n), "{n:?}");
        }
        assert_eq!(carried(&[at(3, 2, 1)].into(), N, [4, 4, 4]).len(), 1);
    }
}

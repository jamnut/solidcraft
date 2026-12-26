//! Where a dimension drawn over the model puts its marks: the line in the model, and its handle
//! and grips on the screen. Points in the model are `[x, y, z]`; points on the screen `[x, y]`.

use crate::vector::{EFF_ZERO_SQ, dot, non_negative_sqrt, scaled, sub, unit};

/// The unit direction from `inner` out to `outer`, across the plane whose normal is `normal`
/// (unit): the way a dimension line stands off a profile. `None` when the two are one point
/// across that plane.
#[must_use]
pub fn outward(inner: [f64; 3], outer: [f64; 3], normal: [f64; 3]) -> Option<[f64; 3]> {
    let out = sub(outer, inner);
    unit(sub(out, scaled(normal, dot(out, normal))))
}

/// The distance between two screen points.
#[must_use]
pub fn screen_distance(a: [f64; 2], b: [f64; 2]) -> f64 {
    let (x, y) = (b[0] - a[0], b[1] - a[1]);
    non_negative_sqrt(x * x + y * y)
}

/// `v` on the screen made unit; `None` for no length or a value that is not finite.
#[must_use]
pub fn screen_unit(v: [f64; 2]) -> Option<[f64; 2]> {
    let len_sq = v[0] * v[0] + v[1] * v[1];
    if !len_sq.is_finite() || len_sq < EFF_ZERO_SQ {
        return None;
    }
    let len = non_negative_sqrt(len_sq);
    Some([v[0] / len, v[1] / len])
}

/// The end of a dimension's handle on the screen: `end` when it lies at least `least` from
/// `start`, else `least` from `start` along `toward` (unit), so a short dimension still has a
/// handle to grab.
#[must_use]
pub fn handle_end(start: [f64; 2], end: [f64; 2], toward: [f64; 2], least: f64) -> [f64; 2] {
    if screen_distance(start, end) >= least {
        end
    } else {
        [start[0] + toward[0] * least, start[1] + toward[1] * least]
    }
}

/// The point `back` before `tip` against `toward` (unit): where an arrowhead at `tip` is grabbed,
/// or where its back lies.
#[must_use]
pub fn behind(tip: [f64; 2], toward: [f64; 2], back: f64) -> [f64; 2] {
    [tip[0] - toward[0] * back, tip[1] - toward[1] * back]
}

/// Of `points`, the one nearest `at` within `radius`, by its place in the list.
#[must_use]
pub fn nearest_within(
    points: impl IntoIterator<Item = [f64; 2]>,
    at: [f64; 2],
    radius: f64,
) -> Option<usize> {
    points
        .into_iter()
        .enumerate()
        .map(|(i, p)| (i, screen_distance(p, at)))
        .filter(|(_, d)| *d <= radius)
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(i, _)| i)
}

/// How far the screen point `at` lies from `from` along `toward` (unit).
#[must_use]
pub fn screen_along(from: [f64; 2], at: [f64; 2], toward: [f64; 2]) -> f64 {
    (at[0] - from[0]) * toward[0] + (at[1] - from[1]) * toward[1]
}

/// The point of the line through the screen points `line` nearest to `at`: how far along the line it
/// is, from 0 at its first point to 1 at its last with every piece counting the same, and its distance
/// from `at`. An infinite distance for a line of fewer than two points.
#[must_use]
pub fn screen_line_share(line: &[[f64; 2]], at: [f64; 2]) -> (f64, f64) {
    let pieces = line.len().saturating_sub(1) as f64;
    let mut best = (0.0, f64::INFINITY);
    for (n, (a, b)) in line.iter().zip(line.iter().skip(1)).enumerate() {
        let d = [b[0] - a[0], b[1] - a[1]];
        let r = (screen_along(*a, at, d) / (d[0] * d[0] + d[1] * d[1]).max(1e-9)).clamp(0.0, 1.0);
        let far = screen_distance(at, [a[0] + d[0] * r, a[1] + d[1] * r]);
        if far < best.1 {
            best = ((n as f64 + r) / pieces, far);
        }
    }
    best
}

/// Whether the screen point `at` lies in the convex outline `corners` (in order, either way round) or
/// on its edge.
#[must_use]
pub fn in_convex_outline(corners: &[[f64; 2]], at: [f64; 2]) -> bool {
    let next = corners.iter().cycle().skip(1);
    let sides = corners
        .iter()
        .zip(next)
        .map(|(a, b)| (b[0] - a[0]) * (at[1] - a[1]) - (b[1] - a[1]) * (at[0] - a[0]));
    sides.clone().all(|s| s >= 0.0) || sides.clone().all(|s| s <= 0.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn outward_drops_the_normal() {
        let out = outward([0.0; 3], [3.0, 0.0, 9.0], [0.0, 0.0, 1.0]);
        assert_eq!(out, Some([1.0, 0.0, 0.0]));
        assert_eq!(
            outward([0.0; 3], [0.0, 0.0, 5.0], [0.0, 0.0, 1.0]),
            None,
            "straight up: no way across"
        );
    }

    #[test]
    fn a_short_handle_still_reaches_its_least_length() {
        assert_eq!(
            handle_end([0.0, 0.0], [0.0, 40.0], [0.0, 1.0], 30.0),
            [0.0, 40.0]
        );
        assert_eq!(
            handle_end([0.0, 0.0], [0.0, 10.0], [0.0, 1.0], 30.0),
            [0.0, 30.0]
        );
        assert_eq!(behind([0.0, 30.0], [0.0, 1.0], 9.0), [0.0, 21.0]);
    }

    #[test]
    fn the_nearest_grip_within_reach_is_taken() {
        let grips = [[0.0, 0.0], [10.0, 0.0], [4.0, 0.0]];
        assert_eq!(nearest_within(grips, [5.0, 0.0], 3.0), Some(2));
        assert_eq!(nearest_within(grips, [50.0, 0.0], 3.0), None);
        assert_eq!(screen_unit([3.0, 4.0]), Some([0.6, 0.8]));
        assert_eq!(screen_unit([0.0, 0.0]), None);
        assert!((screen_distance([0.0, 0.0], [3.0, 4.0]) - 5.0).abs() < 1e-12);
    }

    /// Along a line of two pieces the share counts each piece as half, whatever its length.
    #[test]
    fn a_place_on_a_line_is_a_share_of_its_pieces() {
        let line = [[0.0, 0.0], [10.0, 0.0], [10.0, 2.0]];
        assert_eq!(screen_line_share(&line, [5.0, 3.0]), (0.25, 3.0));
        assert_eq!(screen_line_share(&line, [13.0, 1.0]), (0.75, 3.0));
        assert_eq!(screen_line_share(&line, [-4.0, -3.0]), (0.0, 5.0));
        assert_eq!(
            screen_line_share(&line[..1], [0.0, 0.0]),
            (0.0, f64::INFINITY)
        );
        assert_eq!(screen_along([1.0, 1.0], [4.0, 9.0], [1.0, 0.0]), 3.0);
    }

    #[test]
    fn an_outline_holds_its_inside_either_way_round() {
        let mut quad = [[0.0, 0.0], [4.0, 1.0], [5.0, 5.0], [0.0, 4.0]];
        for _ in 0..2 {
            assert!(in_convex_outline(&quad, [2.0, 2.0]) && in_convex_outline(&quad, [0.0, 2.0]));
            assert!(!in_convex_outline(&quad, [2.0, 0.0]) && !in_convex_outline(&quad, [6.0, 3.0]));
            quad.reverse();
        }
    }
}

//! Where a deform's axis or plane lies on bodies: the directions across a line that it is moved and
//! tilted by, the axis or plane they give, and how far a box reaches along it.
//!
//! Boxes are `(min, max)`. Directions named unit are taken as unit, not made so.

use crate::det::{self, DetMath};
use crate::vec_geom::Vec3Geom as _;
use cad_values::Vec3;

/// The two directions an axis along the unit `u` is moved and tilted by: square to `u` and each
/// other, right-handed in the order first, second, `u`. For an axis along X, Y or Z they are the
/// other two, the positive way.
#[must_use]
pub fn place_across(u: Vec3) -> (Vec3, Vec3) {
    let seed = if u.x.abs() > 0.9 {
        Vec3::Y
    } else if u.y.abs() > 0.9 {
        Vec3::Z
    } else {
        Vec3::X
    };
    let v = seed - u * seed.dot(u);
    let first = v * (1.0 / v.length());
    (first, u.cross(first))
}

/// Two directions square to the unit direction `u` and to each other, fixed by `u` alone, so a turn
/// measured from the first towards the second keeps its meaning while bodies change.
#[must_use]
pub fn ring_across(u: Vec3) -> (Vec3, Vec3) {
    let seed = if u.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let v = seed - u * seed.dot(u);
    let e1 = v * (1.0 / v.length());
    (e1, u.cross(e1))
}

/// The direction square to the unit `u` that is turned by `turn` (radians) from the first of
/// [`ring_across`] towards the second, and `u` x that direction.
#[must_use]
pub fn ring_ways(u: Vec3, turn: f64) -> (Vec3, Vec3) {
    let (e1, e2) = ring_across(u);
    let (sin, cos) = det::sin_cos(turn);
    let towards = e1 * cos + e2 * sin;
    (towards, u.cross(towards))
}

/// The part of `way` square to the unit `dir`, made unit; `None` where it is shorter than a
/// millionth: `way` then runs along `dir`.
#[must_use]
pub fn square_across(way: Vec3, dir: Vec3) -> Option<Vec3> {
    let square = way - dir * way.dot(dir);
    let l = square.length();
    (l > 1e-6).then(|| square * (1.0 / l))
}

/// Two directions square to the unit `dir` and each other, right-handed in the order first, second,
/// `dir`: the first along `way` where there is one across `dir` ([`square_across`]), else turned by
/// `turn` (radians) from [`ring_across`]'s.
#[must_use]
pub fn across_from(dir: Vec3, way: Option<Vec3>, turn: f64) -> (Vec3, Vec3) {
    if let Some(e1) = way.and_then(|w| square_across(w, dir)) {
        return (e1, dir.cross(e1));
    }
    let (a, b) = ring_across(dir);
    let (sin, cos) = turn.det_sin_cos();
    (a * cos + b * sin, b * cos - a * sin)
}

/// The parts of `v` along each of the unit directions `ways`.
#[must_use]
pub fn components<const N: usize>(v: Vec3, ways: [Vec3; N]) -> [f64; N] {
    ways.map(|way| way.dot(v))
}

/// An axis along the unit `u` moved by `offset` along the two directions across it
/// ([`place_across`]) and `u`, and tilted by `tilt` (radians) about the first and then the second:
/// how far the point it tilts about has moved, and its unit direction.
#[must_use]
pub fn tilted_axis(u: Vec3, offset: [f64; 3], tilt: [f64; 2]) -> (Vec3, Vec3) {
    let (a, b) = place_across(u);
    let ((s1, c1), (s2, c2)) = (tilt[0].det_sin_cos(), tilt[1].det_sin_cos());
    (
        a * offset[0] + b * offset[1] + u * offset[2],
        a * s2 + (u * c1 - b * s1) * c2,
    )
}

/// The two directions across `u` and `u` itself ([`place_across`]) turned by `tilt` (radians): about
/// `u` first, then the second, then the first, which is [`tilted_axis`]'s order with the turn about
/// the axis itself before it.
#[must_use]
pub fn plane_turned(u: Vec3, tilt: [f64; 3]) -> [Vec3; 3] {
    let (a, b) = place_across(u);
    let ((s1, c1), (s2, c2), (s3, c3)) = (
        tilt[0].det_sin_cos(),
        tilt[1].det_sin_cos(),
        tilt[2].det_sin_cos(),
    );
    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]].map(|[x, y, z]| {
        let (x, y) = (x * c3 - y * s3, x * s3 + y * c3);
        let (x, z) = (x * c2 + z * s2, z * c2 - x * s2);
        let (y, z) = (y * c1 - z * s1, y * s1 + z * c1);
        a * x + b * y + u * z
    })
}

/// A plane on a box, as [`turned_plane`] places it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TurnedPlane {
    /// The point it was moved to and turned about.
    pub origin: Vec3,
    /// Its own direction in the plane, unit.
    pub along: Vec3,
    /// Square to the plane, unit.
    pub normal: Vec3,
    /// The other direction in the plane, `along` x `normal`.
    pub axis: Vec3,
    /// Where the box starts and ends along `along`, from `origin`.
    pub ends: (f64, f64),
}

/// The plane through the middle of the box `(min, max)` along the unit `u`, facing the first of the
/// two directions across `u` ([`place_across`]) or the second (`faces_second`), moved by `offset`
/// along those two and `u`, and turned by `tilt` ([`plane_turned`]).
#[must_use]
pub fn turned_plane(
    (min, max): (Vec3, Vec3),
    u: Vec3,
    faces_second: bool,
    offset: [f64; 3],
    tilt: [f64; 3],
) -> TurnedPlane {
    let (a, b) = place_across(u);
    let [first, second, along] = plane_turned(u, tilt);
    let normal = if faces_second { second } else { first };
    let origin = (min + max) * 0.5 + a * offset[0] + b * offset[1] + u * offset[2];
    TurnedPlane {
        origin,
        along,
        normal,
        axis: along.cross(normal),
        ends: box_along((min, max), origin, along),
    }
}

/// Where the corners of the box `(min, max)` start and end along the line through `origin` in the
/// unit direction `dir`, from `origin`.
#[must_use]
pub fn box_along((min, max): (Vec3, Vec3), origin: Vec3, dir: Vec3) -> (f64, f64) {
    let mid = ((min + max) * 0.5 - origin).dot(dir);
    let size = max - min;
    let half = 0.5 * ((size.x * dir.x).abs() + (size.y * dir.y).abs() + (size.z * dir.z).abs());
    (mid - half, mid + half)
}

/// How far the farthest corner of the box `(min, max)` lies from the line through `origin` along the
/// unit `dir`.
#[must_use]
pub fn box_reach((min, max): (Vec3, Vec3), origin: Vec3, dir: Vec3) -> f64 {
    let mut far = 0.0_f64;
    for x in [min.x, max.x] {
        for y in [min.y, max.y] {
            for z in [min.z, max.z] {
                let to = Vec3::new(x, y, z) - origin;
                far = far.max((to - dir * to.dot(dir)).length());
            }
        }
    }
    far
}

/// Whether a box of `size` is thinnest along the second of the two directions across `u`
/// ([`place_across`]). As thin both ways, the one nearer Z.
#[must_use]
pub fn thinnest_is_second(size: Vec3, u: Vec3) -> bool {
    let (a, b) = place_across(u);
    let thick = |d: Vec3| (size.x * d.x).abs() + (size.y * d.y).abs() + (size.z * d.z).abs();
    let (first, second) = (thick(a), thick(b));
    if (first - second).abs() <= 1e-9 * first.max(second) {
        b.z.abs() > a.z.abs() + 1e-9
    } else {
        second < first
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(a: Vec3, b: Vec3) -> bool {
        (a - b).length() < 1e-12
    }

    /// Along X, Y and Z the directions across are the other two, the positive way; along any line
    /// they are unit, square and right-handed, and so are the turned ones.
    #[test]
    fn directions_across_a_line_are_a_right_handed_frame() {
        assert_eq!(place_across(Vec3::Z), (Vec3::X, Vec3::Y));
        assert_eq!(place_across(Vec3::X), (Vec3::Y, Vec3::Z));
        assert_eq!(place_across(Vec3::Y), (Vec3::Z, Vec3::X));
        let u = Vec3::new(2.0, -3.0, 6.0) * (1.0 / 7.0);
        let [a, b, c] = plane_turned(u, [0.3, -0.7, 1.9]);
        for (a, b, u) in [
            (place_across(u).0, place_across(u).1, u),
            (ring_across(u).0, ring_across(u).1, u),
            (a, b, c),
        ] {
            assert!(near(a.cross(b), u) && near(b.cross(u), a) && (a.length() - 1.0).abs() < 1e-12);
        }
    }

    /// The first direction follows a given way's share across the axis; a way along the axis, or
    /// none, leaves the turned default.
    #[test]
    fn a_way_across_leads_the_frame() {
        let (a, b) = across_from(Vec3::Z, Some(Vec3::new(0.0, 3.0, 5.0)), 0.4);
        assert_eq!((a, b), (Vec3::Y, Vec3::X * -1.0));
        let plain = across_from(Vec3::Z, None, 0.4);
        assert_eq!(across_from(Vec3::Z, Some(Vec3::Z), 0.4), plain);
        let [x, y] = components(plain.0, [Vec3::X, Vec3::Y]);
        assert!((det::atan2(y, x) - 0.4).abs() < 1e-12);
        assert_eq!(square_across(Vec3::Z * 4.0, Vec3::Z), None);
        assert_eq!(ring_ways(Vec3::Z, 0.0), (Vec3::X, Vec3::Y));
    }

    /// The box 0..2 by 0..4 by 0..6: its spans, its reach and its thinnest way.
    #[test]
    fn a_box_reaches_along_and_from_a_line() {
        let b = (Vec3::ZERO, Vec3::new(2.0, 4.0, 6.0));
        assert_eq!(box_along(b, Vec3::new(0.0, 0.0, 1.0), Vec3::Z), (-1.0, 5.0));
        assert!((box_reach(b, Vec3::ZERO, Vec3::Z) - 20f64.sqrt()).abs() < 1e-12);
        assert!((box_reach(b, Vec3::new(1.0, 2.0, 9.0), Vec3::Z) - 5f64.sqrt()).abs() < 1e-12);
        assert!(!thinnest_is_second(b.1, Vec3::Z) && thinnest_is_second(b.1, Vec3::Y));
        // As thin both ways: the one nearer Z.
        assert!(thinnest_is_second(Vec3::new(9.0, 1.0, 1.0), Vec3::X));
    }

    /// An axis tilted about the first direction and a plane tilted the same run the same way, and a
    /// plane moved along its three directions measures the box from there.
    #[test]
    fn a_tilted_plane_runs_as_the_tilted_axis() {
        let (by, dir) = tilted_axis(Vec3::Z, [1.0, 2.0, 3.0], [0.2, 0.5]);
        assert_eq!(by, Vec3::new(1.0, 2.0, 3.0));
        assert!(near(dir, plane_turned(Vec3::Z, [0.2, 0.5, 0.0])[2]));
        let b = (Vec3::ZERO, Vec3::new(2.0, 4.0, 6.0));
        let p = turned_plane(b, Vec3::Z, true, [0.0, 0.0, 1.0], [0.0; 3]);
        assert_eq!(
            (p.origin, p.along, p.normal),
            (Vec3::new(1.0, 2.0, 4.0), Vec3::Z, Vec3::Y)
        );
        assert_eq!((p.axis, p.ends), (Vec3::X * -1.0, (-4.0, 2.0)));
    }
}

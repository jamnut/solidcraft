//! Where a deform's axis or plane lies on bodies: the directions across a line that it is moved and
//! tilted by, the axis or plane they give, and how far a box reaches along it.
//!
//! Boxes are `(min, max)`. Directions named unit are taken as unit, not made so.

use crate::det::{self, DetMath};
use crate::vec_geom::Vec3Geom as _;
use cad_values::{Vec2, Vec3};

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

/// The two ways across the axis along the unit `u` a taper scales by: `first` (unit, square to it),
/// else [`place_across`]'s, and the one square to both.
#[must_use]
pub fn ways_across(u: Vec3, first: Option<Vec3>) -> [Vec3; 2] {
    let first = first.unwrap_or_else(|| place_across(u).0);
    [first, u.cross(first)]
}

/// The turn (column-major) that brings the units `a` and `b`, square to each other, to X and Y.
#[must_use]
pub fn turn_to_xy([a, b]: [Vec3; 2]) -> [[f64; 4]; 4] {
    let c = a.cross(b);
    [
        [a.x, b.x, c.x, 0.0],
        [a.y, b.y, c.y, 0.0],
        [a.z, b.z, c.z, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

/// The unit `way` as it runs in the plane of the units `x` and `y`: its direction there, and how
/// much of a length along that direction lies along `way`. `None` where it is square to the plane.
#[must_use]
pub fn way_in_plane(way: Vec3, x: Vec3, y: Vec3) -> Option<(Vec2, f64)> {
    let (a, b) = (way.dot(x), way.dot(y));
    let share = det::hypot(a, b);
    (share > 1e-9).then(|| (Vec2::new(a / share, b / share), share))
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

/// The tilts [`plane_turned`] takes that bring `u` onto the line along the unit `to` by the smallest
/// turn, whichever way round the line is given.
#[must_use]
pub fn tilt_along(u: Vec3, to: Vec3) -> [f64; 3] {
    let (a, b) = place_across(u);
    let [x, y, z] = components(to, [a, b, u]);
    // Square to `u`, as far either way: the positive way.
    let back = if z.abs() > 1e-9 { z } else { x + y } < 0.0;
    let [x, y, z] = if back { [-x, -y, -z] } else { [x, y, z] };
    // The turn that takes the third of three directions to `x, y, z`, as turns about each of them.
    let part = 1.0 / (1.0 + z.max(0.0));
    let across = det::hypot(y, z);
    if across < 1e-9 {
        return [0.0, det::atan2(x, across), 0.0];
    }
    [
        det::atan2(-y, z),
        det::atan2(x, across),
        det::atan2(x * y * part, 1.0 - x * x * part),
    ]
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

/// The plane through `point` with the unit normal `normal` as a bend runs on it, for the box
/// `(min, max)`: along the unit `u` as seen in it, from the point under the middle of the box. It
/// faces the first of the two directions across `u` ([`place_across`]) or the second
/// (`faces_second`), whichever way round its normal was given.
#[must_use]
pub fn picked_plane(
    (min, max): (Vec3, Vec3),
    u: Vec3,
    faces_second: bool,
    (point, normal): (Vec3, Vec3),
) -> TurnedPlane {
    let (a, b) = place_across(u);
    let (facing, other) = if faces_second { (b, a) } else { (a, b) };
    // The first of these the normal is not square to says which way round it is.
    let side = [facing, other, u]
        .into_iter()
        .map(|way| normal.dot(way))
        .find(|part| part.abs() > 1e-6);
    let normal = if side.is_some_and(|part| part < 0.0) {
        normal * -1.0
    } else {
        normal
    };
    // Square to the plane, `u` says nothing: then the way the plane was to face.
    let along = square_across(u, normal)
        .or_else(|| square_across(facing, normal))
        .unwrap_or(other);
    let mid = (min + max) * 0.5;
    let origin = mid - normal * (mid - point).dot(normal);
    TurnedPlane {
        origin,
        along,
        normal,
        axis: along.cross(normal),
        ends: box_along((min, max), origin, along),
    }
}

/// Whether the directions `a` and `b` run more against each other than square to each other.
#[must_use]
pub fn opposed(a: Vec3, b: Vec3) -> bool {
    a.dot(b) < -1e-9
}

/// Whether a plane along the unit `u` that bends round the unit `axis` faces the second of the two
/// directions across `u`: as `set`, else the one a box of `size` is thinnest along
/// ([`thinnest_is_second`]), unless only the other is square to `axis`.
#[must_use]
pub fn faces_round(size: Vec3, u: Vec3, axis: Vec3, set: Option<bool>) -> bool {
    let (a, b) = place_across(u);
    match [a, b].map(|way| way.dot(axis).abs() < 1e-6) {
        [true, false] => false,
        [false, true] => true,
        _ => set.unwrap_or_else(|| thinnest_is_second(size, u)),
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

/// The way a bend runs along the part: square to the neutral plane's normal and the bend axis.
#[must_use]
pub fn bend_along(normal: Vec3, axis: Vec3) -> Vec3 {
    normal.cross(axis)
}

/// A neutral plane as it bends round an axis ([`round_axis`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Foot {
    /// The point of the plane nearest the axis's point: it stays put.
    pub origin: Vec3,
    /// Along the part, unit.
    pub along: Vec3,
    /// Towards the axis, unit.
    pub towards: Vec3,
    /// Along the axis, unit.
    pub axis: Vec3,
    /// The axis's distance from the plane.
    pub radius: f64,
}

/// The bend round the axis through `o` along the unit `d` that keeps lengths on the plane through
/// `c` with the unit normal `n`. `None` where the axis is not parallel to the plane or lies in it.
/// It takes a slightly slanted axis that the kernel's bend refuses, to have something to show while
/// one is picked.
#[must_use]
pub fn round_axis((o, d): (Vec3, Vec3), (c, n): (Vec3, Vec3)) -> Option<Foot> {
    let far = (o - c).dot(n);
    if d.dot(n).abs() > 1e-6 || far.abs() < 1e-6 {
        return None;
    }
    let towards = if far < 0.0 { n * -1.0 } else { n };
    Some(Foot {
        origin: o - towards * far.abs(),
        along: bend_along(towards, d),
        towards,
        axis: d,
        radius: far.abs(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Round an axis along Y at height 10 over the plane z = 0; one in the plane, or across it,
    /// bends nothing.
    #[test]
    fn a_plane_bends_round_its_axis() {
        let axis = (Vec3::new(0.0, 0.0, 10.0), Vec3::Y);
        let f = round_axis(axis, (Vec3::ZERO, Vec3::Z)).unwrap();
        assert_eq!((f.origin, f.towards, f.radius), (Vec3::ZERO, Vec3::Z, 10.0));
        assert!((f.along.cross(f.towards) - f.axis).length() < 1e-12);
        assert!(round_axis((Vec3::ZERO, Vec3::Y), (Vec3::ZERO, Vec3::Z)).is_none());
        assert!(round_axis(axis, (Vec3::ZERO, Vec3::Y)).is_none());
    }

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

    /// A plane turned onto a line runs along it, whichever way round the line is, having turned about
    /// the direction square to both: that one stays.
    #[test]
    fn a_plane_turns_onto_a_line_the_short_way() {
        for u in [Vec3::X, Vec3::Y, Vec3::Z] {
            for to in [
                Vec3::X,
                Vec3::Y,
                Vec3::Z,
                Vec3::new(0.6, 0.8, 0.0),
                Vec3::new(0.0, -0.6, 0.8),
                Vec3::new(2.0, -3.0, 6.0) * (1.0 / 7.0),
                Vec3::new(-6.0, 2.0, 3.0) * (1.0 / 7.0),
            ] {
                let tilt = tilt_along(u, to);
                let turned = plane_turned(u, tilt);
                let from = plane_turned(u, [0.0; 3]);
                assert!(
                    (turned[2].dot(to).abs() - 1.0).abs() < 1e-12,
                    "{u:?} {to:?}"
                );
                assert!(turned[2].dot(u) > -1e-12, "at most a quarter: {u:?} {to:?}");
                let about = u.cross(turned[2]);
                for (was, now) in from.into_iter().zip(turned) {
                    assert!(
                        (was.dot(about) - now.dot(about)).abs() < 1e-12,
                        "{u:?} {to:?}"
                    );
                }
                assert!(near(
                    turned[2],
                    plane_turned(u, tilt_along(u, to * -1.0))[2]
                ));
            }
            assert_eq!(tilt_along(u, u), [0.0; 3]);
        }
    }

    /// The ways a taper scales by, turned to X and Y, and seen in a plane at a slant.
    #[test]
    fn ways_across_an_axis() {
        assert_eq!(ways_across(Vec3::X, None), [Vec3::Y, Vec3::Z]);
        assert_eq!(ways_across(Vec3::Z, Some(Vec3::Y)), [Vec3::Y, -Vec3::X]);
        let turn = turn_to_xy([Vec3::Y, Vec3::Z]);
        // Y goes to X, Z to Y and X to Z.
        assert_eq!(turn[0], [0.0, 0.0, 1.0, 0.0]);
        assert_eq!(turn[1], [1.0, 0.0, 0.0, 0.0]);
        assert_eq!(turn[2], [0.0, 1.0, 0.0, 0.0]);
        assert_eq!(way_in_plane(Vec3::Z, Vec3::X, Vec3::Y), None);
        let slanted = Vec3::new(0.6, 0.0, 0.8);
        let (d, share) = way_in_plane(slanted, Vec3::X, Vec3::Y).unwrap();
        assert!((d.x - 1.0).abs() < 1e-12 && d.y == 0.0 && (share - 0.6).abs() < 1e-12);
    }

    /// A bend on a picked plane runs along the direction as seen in it, from under the box's middle,
    /// and faces the same way whichever way round the plane was given.
    #[test]
    fn a_picked_plane_is_run_along_from_under_the_middle() {
        let b = (Vec3::ZERO, Vec3::new(80.0, 16.0, 12.0));
        for normal in [Vec3::Z, -Vec3::Z] {
            let p = picked_plane(b, Vec3::X, true, (Vec3::new(5.0, 5.0, 0.0), normal));
            assert_eq!((p.origin, p.along), (Vec3::new(40.0, 8.0, 0.0), Vec3::X));
            assert_eq!(
                (p.normal, p.axis, p.ends),
                (Vec3::Z, -Vec3::Y, (-40.0, 40.0))
            );
        }
        // Square to the direction, it runs the way it was to face.
        let end = picked_plane(b, Vec3::X, true, (Vec3::ZERO, Vec3::X));
        assert_eq!((end.along, end.normal), (Vec3::Z, Vec3::X));
    }

    #[test]
    fn directions_square_to_each_other_are_not_opposed() {
        let slant = Vec3::new(-0.6, 0.8, 0.0);
        assert!(opposed(Vec3::X, slant) && !opposed(Vec3::Y, slant) && !opposed(Vec3::Z, slant));
    }

    /// Round an axis along the thinnest way across, the plane faces the other one.
    #[test]
    fn a_plane_faces_square_to_the_axis_it_bends_round() {
        let size = Vec3::new(80.0, 16.0, 12.0);
        let faces = |axis, set| faces_round(size, Vec3::X, axis, set);
        assert!(faces(Vec3::Y, Some(false)) && !faces(Vec3::Z, Some(true)));
        assert!(faces(Vec3::X, None) && !faces(Vec3::X, Some(false)));
    }
}

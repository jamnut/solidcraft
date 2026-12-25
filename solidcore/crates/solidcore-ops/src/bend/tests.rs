//! Bend Body limited to a stretch of the part, against closed forms: between the limits it bends
//! as a whole bend does, and past them the part runs on straight, tangent to the bend, keeping
//! its shape and volume.
#![allow(
    clippy::disallowed_methods,
    clippy::unwrap_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use super::*;
use crate::make_box;
use crate::test_corpus::{rel, valid};

const TOL: f64 = 0.005;
const R: f64 = 30.0;

/// The bend of radius 30 round the axis through (0, 30) along z, keeping lengths on y = 0.
fn options(limits: Vec<Limit>) -> BendOptions {
    let mut o = BendOptions::round_axis(
        [0.0, R, 0.0],
        [0.0, 0.0, 1.0],
        Neutral::Plane {
            origin: [0.0; 3],
            normal: [0.0, 1.0, 0.0],
        },
        TOL,
    )
    .unwrap();
    o.limits = limits;
    o
}

fn bent(b: &Body, options: &BendOptions) -> (Body, Record) {
    let (rec, _) = b.to_record().unwrap();
    let out = bend_body(&rec, options, Contract::Proved).unwrap();
    let (body, _) = Body::from_record(&out, true).unwrap();
    (body, out)
}

fn has_vertex(r: &Record, p: [f64; 3]) -> bool {
    r.vertices.iter().any(|v| {
        let q = v.point;
        (q[0] - p[0]).abs() < 1e-9 && (q[1] - p[1]).abs() < 1e-9 && (q[2] - p[2]).abs() < 1e-9
    })
}

/// Where the straight run past the limit at `e` takes the point `s` along the part at depth `d`
/// (towards the axis) and height `z`: `u = s - e` along the bend's direction at `e / R`.
fn straight(e: f64, s: f64, d: f64, z: f64) -> [f64; 3] {
    let (phi, u, rho) = (e / R, s - e, R - d);
    [
        rho * phi.sin() + u * phi.cos(),
        R - rho * phi.cos() + u * phi.sin(),
        z,
    ]
}

/// A 30 x 1.2 x 8 plate on the neutral plane (x from -10 to 20, y from -1.2 to 0), bent from
/// x = -5 to x = 10. The 15 mm between the limits bends as a whole bend does, to the volume
/// `15 * 8 * 1.2 * (1 + 0.6 / R)` (the mean radius over the neutral one), and the 15 mm past
/// them keeps its flat volume. The four long sides are split at both planes, and the corners of
/// the ends are where the straight runs take them.
#[test]
fn a_plate_bends_between_two_limits_and_runs_on_straight() {
    let plate = make_box([-10.0, -1.2, -4.0], [30.0, 1.2, 8.0]).unwrap();
    let limits = vec![
        Limit::Point {
            at: [-5.0, 0.0, 0.0],
        },
        Limit::Plane {
            origin: [10.0, 0.0, 0.0],
            normal: [1.0, 0.0, 0.0],
        },
    ];
    let (r, rec) = bent(&plate, &options(limits));
    valid("limited bend", &r);
    let want = 15.0 * 8.0 * 1.2 * (1.0 + 0.6 / R) + 15.0 * 8.0 * 1.2;
    assert!(
        rel(r.volume(1e-8).unwrap(), want) < 1e-5,
        "{}",
        r.volume(1e-8).unwrap()
    );
    // 4 sides in three each, and the two ends
    assert_eq!(rec.faces.len(), 14);
    for z in [-4.0, 4.0] {
        for d in [0.0, -1.2] {
            assert!(
                has_vertex(&rec, straight(-5.0, -10.0, d, z)),
                "start end, depth {d}"
            );
            assert!(
                has_vertex(&rec, straight(10.0, 20.0, d, z)),
                "far end, depth {d}"
            );
        }
    }
}

/// A single limit bends from it towards the line that stays put and on past it: limited at
/// x = 10, the plate above bends all the way to x = -10, so its near end is where a whole bend
/// takes it, and its far end runs on straight from x = 10. A bend given no limits splits
/// nothing.
#[test]
fn a_plate_bends_up_to_one_limit() {
    let plate = make_box([-10.0, -1.2, -4.0], [30.0, 1.2, 8.0]).unwrap();
    let one = vec![Limit::Point {
        at: [10.0, 5.0, 0.0],
    }];
    let (r, rec) = bent(&plate, &options(one));
    valid("one limit", &r);
    let want = 20.0 * 8.0 * 1.2 * (1.0 + 0.6 / R) + 10.0 * 8.0 * 1.2;
    assert!(rel(r.volume(1e-8).unwrap(), want) < 1e-5);
    assert_eq!(rec.faces.len(), 10);
    let phi = -10.0 / R;
    assert!(has_vertex(&rec, [R * phi.sin(), R - R * phi.cos(), 4.0]));
    assert!(has_vertex(&rec, straight(10.0, 20.0, 0.0, 4.0)));
    let (_, rec) = bent(&plate, &options(Vec::new()));
    assert_eq!(rec.faces.len(), 6);
}

/// A face picked crosswise is refused as a limit: the plane must be square to the part.
#[test]
fn a_slanted_limit_is_refused() {
    let plate = make_box([-10.0, -1.2, -4.0], [30.0, 1.2, 8.0]).unwrap();
    let (rec, _) = plate.to_record().unwrap();
    let slanted = vec![Limit::Plane {
        origin: [5.0, 0.0, 0.0],
        normal: [1.0, 0.0, 0.1],
    }];
    assert!(bend_body(&rec, &options(slanted), Contract::Proved).is_err());
}

/// The plate of [`a_plate_bends_between_two_limits_and_runs_on_straight`] bent about an axis
/// tilted 10 degrees within the neutral plane, so the limits' planes cut its two wide sides at a
/// slant: those sides' boxes in the body's frame reach over the cuts, and each piece must still
/// take the map of its own part of the bend. Between the planes each line along x still holds
/// 15 mm of the plate, so the volume is the untilted one.
#[test]
fn a_plate_bends_about_a_tilted_axis_between_slanted_limits() {
    let plate = make_box([-10.0, -1.2, -4.0], [30.0, 1.2, 8.0]).unwrap();
    let (s, c) = 10_f64.to_radians().sin_cos();
    let mut o = BendOptions::round_axis(
        [0.0, R, 0.0],
        [s, 0.0, c],
        Neutral::Plane {
            origin: [0.0; 3],
            normal: [0.0, 1.0, 0.0],
        },
        TOL,
    )
    .unwrap();
    o.limits = vec![
        Limit::Point {
            at: [-5.0, 0.0, 0.0],
        },
        Limit::Point {
            at: [10.0, 0.0, 0.0],
        },
    ];
    let (r, rec) = bent(&plate, &o);
    valid("tilted limited bend", &r);
    assert_eq!(rec.faces.len(), 14);
    let want = 15.0 * 8.0 * 1.2 * (1.0 + 0.6 / R) + 15.0 * 8.0 * 1.2;
    assert!(
        rel(r.volume(1e-8).unwrap(), want) < 1e-5,
        "{} vs {want}",
        r.volume(1e-8).unwrap()
    );
}

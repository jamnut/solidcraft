//! Twist Body against closed forms: a twist keeps volume (its Jacobian determinant is 1), leaves
//! what lies before its start where it is, turns what lies past its end rigidly, and keeps a
//! round bar on its axis exactly.
#![allow(
    clippy::disallowed_methods,
    clippy::unwrap_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use super::*;
use crate::test_corpus::{rel, valid};
use crate::{make_box, make_cylinder};
use solidcore_record::brep::Surface as S;

const TOL: f64 = 0.005;

fn quarter_turn_over_10() -> TwistOptions {
    TwistOptions {
        origin: [0.0; 3],
        axis: [0.0, 0.0, 1.0],
        length: 10.0,
        angle: std::f64::consts::FRAC_PI_2,
        profile: Law::even(),
        tolerance: TOL,
        zero: None,
        limits: Vec::new(),
    }
}

fn twisted(b: &Body, options: &TwistOptions) -> (Body, Record) {
    let (rec, _) = b.to_record().unwrap();
    let out = twist_body(&rec, options, Contract::Proved).unwrap();
    let (body, _) = Body::from_record(&out, true).unwrap();
    (body, out)
}

fn has_vertex(r: &Record, p: [f64; 3]) -> bool {
    r.vertices.iter().any(|v| {
        let q = v.point;
        (q[0] - p[0]).abs() < 1e-9 && (q[1] - p[1]).abs() < 1e-9 && (q[2] - p[2]).abs() < 1e-9
    })
}

/// A side along X lines up with a line by its least turn about Z, either way along the line, at the
/// height where the line passes the axis; one that runs along the axis cannot.
#[test]
fn a_side_lines_up_by_the_least_turn() {
    let up = [0.0, 0.0, 1.0];
    let to = |deg: f64, rise: f64| {
        let a = deg.to_radians();
        // From a point 3 along the line past where it passes the axis, 7 up.
        let d = [a.cos(), a.sin(), rise];
        let from = [
            2.0 * -a.sin() + 3.0 * d[0],
            2.0 * a.cos() + 3.0 * d[1],
            7.0 + 3.0 * rise,
        ];
        twist_align([0.0; 3], up, [5.0, 0.0, 1.0], (from, d)).unwrap()
    };
    for (line, turn) in [
        (0.0, 0.0),
        (30.0, 30.0),
        (100.0, -80.0),
        (180.0, 0.0),
        (210.0, 30.0),
        (90.0, 90.0),
        (-90.0, 90.0),
    ] {
        for rise in [0.0, 0.5] {
            let got = to(line, rise);
            assert!(
                (got.turn.to_degrees() - turn).abs() < 1e-6,
                "{line}: {got:?}"
            );
            assert!(
                (got.at - 7.0).abs() < 1e-9 && got.side == [1.0, 0.0, 0.0],
                "{got:?}"
            );
        }
    }
    assert_eq!(to(30.0, 0.0).quarter, [0.0, 1.0, 0.0]);
    assert!(twist_align([0.0; 3], up, [1.0, 0.0, 0.0], ([1.0, 0.0, 0.0], up)).is_err());
    assert!(twist_align([0.0; 3], up, up, ([0.0; 3], [1.0, 0.0, 0.0])).is_err());
    assert_eq!(
        widest_across([1.0, 0.0, 0.0], [120.0, 20.0, 4.0]),
        Some([0.0, 1.0, 0.0])
    );
    assert_eq!(widest_across(up, [4.0, 4.0, 90.0]), Some([1.0, 0.0, 0.0]));
    assert_eq!(widest_across(up, [0.0, 0.0, 90.0]), None);
}

/// A 4 x 4 bar along z from -5 to 15, twisted a quarter turn between z = 0 and 10: its sides
/// split at both planes, its volume kept, its bottom where it was, its top turned a quarter
/// (onto itself, as a square), and halfway up its corners turned an eighth, out to 2√2.
#[test]
fn a_square_bar_twists_a_quarter_turn() {
    let bar = make_box([-2.0, -2.0, -5.0], [4.0, 4.0, 20.0]).unwrap();
    let (r, rec) = twisted(&bar, &quarter_turn_over_10());
    valid("square bar", &r);
    // Each twisted side is fitted to within a quarter of the tolerance (the 160 mm² of them
    // could move the volume by 0.2 mm³); the fits land far closer.
    assert!(rel(r.volume(1e-8).unwrap(), 320.0) < 1e-5);
    // 4 sides in three each, and the two ends
    assert_eq!(rec.faces.len(), 14);
    // the bottom stays, the top turns (2, 2) to (-2, 2), the end plane's corners turn too
    assert!(has_vertex(&rec, [2.0, -2.0, -5.0]));
    assert!(has_vertex(&rec, [2.0, -2.0, 0.0]));
    assert!(has_vertex(&rec, [-2.0, 2.0, 10.0]) && has_vertex(&rec, [2.0, 2.0, 10.0]));
    // the corner (2, 2) at the top is now where (2, -2) turned to: (2, 2)
    assert!(has_vertex(&rec, [2.0, 2.0, 15.0]));
    let (lo, hi) = r.bounds().unwrap();
    let diag = 2.0 * std::f64::consts::SQRT_2;
    for (got, want) in lo
        .iter()
        .zip([-diag, -diag, -5.0])
        .chain(hi.iter().zip([diag, diag, 15.0]))
    {
        assert!((got - want).abs() < 2.0 * TOL, "bounds {lo:?} {hi:?}");
    }
}

/// The twisted bar's history: every face is a face of the bar mapped (its ends) or a piece of
/// one (each side, split at both planes into three), so a name or attachment on the bar carries
/// over; every edge but the eight the planes cut across the sides is one of the bar's, or a piece
/// of one.
#[test]
fn a_twisted_bar_keeps_the_history_of_its_faces() {
    use crate::history::{Change, FaceOrigin};
    let bar = make_box([-2.0, -2.0, -5.0], [4.0, 4.0, 20.0]).unwrap();
    let (rec, _) = bar.to_record().unwrap();
    let (out, history) =
        twist_body_with_history(&rec, &quarter_turn_over_10(), Contract::Proved).unwrap();
    assert_eq!(history.faces.len(), out.faces.len());
    assert_eq!(history.edges.len(), out.edges.len());
    let mut pieces = vec![0usize; rec.faces.len()];
    for f in &history.faces {
        let [FaceOrigin::Face(i)] = f.origins.as_slice() else {
            panic!("{f:?}")
        };
        pieces[*i] += 1;
    }
    for (i, n) in pieces.iter().enumerate() {
        let change = history
            .faces
            .iter()
            .find(|f| f.origins == [FaceOrigin::Face(i)])
            .unwrap()
            .change;
        match n {
            1 => assert_eq!(change, Change::Modified, "face {i}"),
            3 => assert_eq!(change, Change::Split, "face {i}"),
            _ => panic!("face {i} became {n} faces"),
        }
    }
    assert_eq!(pieces.iter().filter(|n| **n == 3).count(), 4, "{pieces:?}");
    let made = history.edges.iter().filter(|e| e.is_empty()).count();
    assert_eq!(
        made, 8,
        "the two planes cut the four sides in eight new edges"
    );
}

/// A round bar on the axis twists onto itself: its volume is the bar's (within what the refit
/// of the round face, whose seam twists into a helix, may move it), and before the start and
/// past the end its faces stay cylinders and planes, exactly.
#[test]
fn a_round_bar_on_the_axis_twists_onto_itself() {
    let bar = make_cylinder([0.0, 0.0, -5.0], 3.0, 20.0).unwrap();
    let (r, rec) = twisted(&bar, &quarter_turn_over_10());
    valid("round bar", &r);
    let v = std::f64::consts::PI * 9.0 * 20.0;
    assert!(rel(r.volume(1e-8).unwrap(), v) < 1e-5);
    let exact = rec
        .faces
        .iter()
        .filter(|f| matches!(f.surface, S::Cylinder { .. } | S::Plane { .. }))
        .count();
    // the two ends and the round faces before and after
    assert!(exact >= 4, "{exact} exact faces of {}", rec.faces.len());
    let (lo, hi) = r.bounds().unwrap();
    assert!((hi[0] - 3.0).abs() < 2.0 * TOL && (lo[1] + 3.0).abs() < 2.0 * TOL);
}

/// A square bar with its corners rounded about the axis: its round faces stay cylinders,
/// exactly, before the start, within the twist and past the end, and the volume is kept. Each
/// corner face spans about 7 degrees, and once twisted a quarter turn about 97, so the twist
/// leaves room for a seam and the cylinder about the axis is its own image.
#[test]
fn a_rounded_square_bar_keeps_its_round_faces() {
    let square = make_box([-3.0, -3.0, -5.0], [6.0, 6.0, 20.0]).unwrap();
    let round = make_cylinder([0.0, 0.0, -5.0], 4.0, 20.0).unwrap();
    let bar = crate::boolean::intersect_copies(&square, &round)
        .unwrap()
        .unwrap();
    let before = bar.volume(1e-8).unwrap();
    let (r, rec) = twisted(&bar, &quarter_turn_over_10());
    valid("rounded square bar", &r);
    assert!(rel(r.volume(1e-8).unwrap(), before) < 1e-5);
    let round_faces = rec
        .faces
        .iter()
        .filter(|f| matches!(f.surface, S::Cylinder { .. }))
        .count();
    // four round corners, each before, within and after the twist
    assert_eq!(round_faces, 12, "of {} faces", rec.faces.len());
}

/// A half round bar on the axis, a quarter turn over 10: its round face goes half way round,
/// and once twisted reaches three quarters of the way round, so within the twist too it stays
/// a cylinder of radius 3 about the axis, exactly (the twist turns each circle within itself),
/// as before and past it: one round face in each piece. The flat face across the axis twists
/// into a helicoid, which is fitted, so the volume is the bar's (pi 9 20 / 2) to the fit's
/// share.
#[test]
fn a_half_round_bar_keeps_its_round_face_a_cylinder() {
    let round = make_cylinder([0.0, 0.0, -5.0], 3.0, 20.0).unwrap();
    let half = make_box([-4.0, 0.0, -6.0], [8.0, 4.0, 22.0]).unwrap();
    let bar = crate::boolean::intersect_copies(&round, &half)
        .unwrap()
        .unwrap();
    let v = std::f64::consts::PI * 9.0 * 20.0 / 2.0;
    assert!(rel(bar.volume(1e-8).unwrap(), v) < 1e-9);
    let (r, rec) = twisted(&bar, &quarter_turn_over_10());
    valid("half round bar", &r);
    assert!(rel(r.volume(1e-8).unwrap(), v) < 1e-5);
    let round_faces: Vec<f64> = rec
        .faces
        .iter()
        .filter_map(|f| match f.surface {
            S::Cylinder { radius, .. } => Some(radius),
            _ => None,
        })
        .collect();
    assert_eq!(round_faces.len(), 3, "of {} faces", rec.faces.len());
    assert!(round_faces.iter().all(|r| (r - 3.0).abs() < 1e-12));
}

/// A twist that starts at the bar's end and runs past its other end splits nothing.
#[test]
fn a_twist_past_both_ends_splits_nothing() {
    let bar = make_box([-2.0, -2.0, 0.0], [4.0, 4.0, 10.0]).unwrap();
    let options = TwistOptions {
        length: 20.0,
        ..quarter_turn_over_10()
    };
    let (r, rec) = twisted(&bar, &options);
    valid("whole bar", &r);
    assert_eq!(rec.faces.len(), 6);
    assert!(rel(r.volume(1e-8).unwrap(), 160.0) < 1e-6);
    // the top turned an eighth of a turn: (2, 2) to (0, 2√2)
    assert!(has_vertex(
        &rec,
        [0.0, 2.0 * std::f64::consts::SQRT_2, 10.0]
    ));
}

#[test]
fn refuses_bad_options() {
    let bar = make_box([0.0; 3], [1.0; 3]).unwrap();
    let (rec, _) = bar.to_record().unwrap();
    for options in [
        TwistOptions {
            tolerance: 0.0,
            ..quarter_turn_over_10()
        },
        TwistOptions {
            length: -1.0,
            ..quarter_turn_over_10()
        },
        TwistOptions {
            axis: [0.0; 3],
            ..quarter_turn_over_10()
        },
    ] {
        assert!(twist_body(&rec, &options, Contract::Proved).is_err());
    }
}

/// A round bar twisted hard, half a turn over 10 mm at radius 3: its round face, which closes
/// on itself, comes out valid, its seam a helix on the fitted surface's own seam, and the
/// volume is the bar's.
#[test]
fn a_round_bar_twists_half_a_turn() {
    let bar = make_cylinder([0.0, 0.0, -5.0], 3.0, 20.0).unwrap();
    let options = TwistOptions {
        angle: std::f64::consts::PI,
        ..quarter_turn_over_10()
    };
    let (r, _) = twisted(&bar, &options);
    valid("half turn", &r);
    let v = std::f64::consts::PI * 9.0 * 20.0;
    assert!(rel(r.volume(1e-8).unwrap(), v) < 1e-5);
}

/// An eased twist (curvature-continuous at both ends) of a 4 x 4 bar, a quarter turn over its
/// middle 10 mm: valid, its volume kept, and its top turned a quarter turn like an even twist's.
#[test]
fn an_eased_bar_keeps_its_volume_and_turns_its_end() {
    let bar = make_box([-2.0, -2.0, -10.0], [4.0, 4.0, 30.0]).unwrap();
    let options = TwistOptions {
        profile: Law::eased(Continuity::Curvature, Continuity::Curvature),
        ..quarter_turn_over_10()
    };
    let (r, rec) = twisted(&bar, &options);
    valid("eased bar", &r);
    assert!(rel(r.volume(1e-8).unwrap(), 480.0) < 1e-5);
    // a quarter turn takes (2, 2) to (-2, 2); the bottom has not moved
    assert!(has_vertex(&rec, [-2.0, 2.0, 20.0]));
    assert!(has_vertex(&rec, [2.0, 2.0, -10.0]));
}

/// The cuff: `(2u - 1)³` times an eighth of a turn. No twist in the middle; before the start
/// the bar has turned an eighth of a turn back, past the end an eighth forward, each rigidly.
#[test]
fn a_cuff_formula_turns_its_ends_opposite_ways() {
    let bar = make_box([-2.0, -2.0, -10.0], [4.0, 4.0, 30.0]).unwrap();
    let cuff = Law::var()
        .times(Law::constant(2.0))
        .minus(Law::constant(1.0))
        .powi(3);
    let options = TwistOptions {
        angle: std::f64::consts::FRAC_PI_4,
        profile: cuff,
        ..quarter_turn_over_10()
    };
    let (r, rec) = twisted(&bar, &options);
    valid("cuff", &r);
    assert!(rel(r.volume(1e-8).unwrap(), 480.0) < 1e-5);
    let d = 2.0 * std::f64::consts::SQRT_2;
    // (2, 2) turned back an eighth of a turn is (2√2, 0); forward, (0, 2√2)
    assert!(has_vertex(&rec, [d, 0.0, -10.0]));
    assert!(has_vertex(&rec, [0.0, d, 20.0]));
}

/// A round bar eased at both ends (tangent-continuous), half a turn over 10 mm: its round face
/// that closes on itself comes out valid with the volume kept.
#[test]
fn an_eased_round_bar_twists_half_a_turn() {
    let bar = make_cylinder([0.0, 0.0, -5.0], 3.0, 20.0).unwrap();
    let options = TwistOptions {
        angle: std::f64::consts::PI,
        profile: Law::eased(Continuity::Tangent, Continuity::Tangent),
        ..quarter_turn_over_10()
    };
    let (r, _) = twisted(&bar, &options);
    valid("eased round bar", &r);
    let v = std::f64::consts::PI * 9.0 * 20.0;
    assert!(rel(r.volume(1e-8).unwrap(), v) < 1e-5);
}

/// A formula that is not smooth all along the twist is refused.
#[test]
fn refuses_a_rough_formula() {
    let bar = make_box([0.0; 3], [1.0; 3]).unwrap();
    let (rec, _) = bar.to_record().unwrap();
    let options = TwistOptions {
        profile: Law::var().apply("sqrt").unwrap(),
        ..quarter_turn_over_10()
    };
    assert!(twist_body(&rec, &options, Contract::Proved).is_err());
}

/// A deformation that names the face or edge it failed on, with a point of it, fails with
/// [`Error::DeformFailedAt`] at that point, its own refusal kept as the cause and read in the
/// message; one that names nothing fails with its refusal alone.
#[test]
fn a_deformation_failure_names_its_face_or_edge_by_a_point() {
    use solidcore::deform::DeformFailure;
    use solidcore::error::{EntityRef, SolidError};
    use solidcore::geom::vector3d::Point3;
    let bar = make_box([-2.0, -2.0, -5.0], [4.0, 4.0, 20.0]).unwrap();
    let (rec, _) = bar.to_record().unwrap();
    let refusal = || SolidError::invalid_input("deform::brep::deform_brep", "a test refusal");
    for edge in [false, true] {
        let failed = deformed("twist::body", &rec, &[], Contract::Proved, |_, b| {
            let on = if edge {
                EntityRef::Edge(solidcore::topology::brep::p1::edges(b, None).unwrap()[0])
            } else {
                EntityRef::Face(solidcore::topology::brep::p1::faces(b, None).unwrap()[0])
            };
            Err(DeformFailure {
                error: refusal(),
                on: Some(on),
                at: Some(Point3::new(2.0, 0.5, 15.0)),
            })
        })
        .unwrap_err();
        let Error::DeformFailedAt { part, at, cause } = &failed else {
            panic!("{failed:?}");
        };
        let want = if edge {
            crate::Deformed::Edge
        } else {
            crate::Deformed::Face
        };
        assert_eq!((*part, *at), (want, [2.0, 0.5, 15.0]));
        assert!(matches!(
            **cause,
            Error::Refused {
                reason: "a test refusal",
                ..
            }
        ));
        let part = if edge { "edge" } else { "face" };
        assert_eq!(
            failed.to_string(),
            format!("the deformation failed on the {part} at (2.000, 0.500, 15.000): {cause}")
        );
    }
    let failed = deformed("twist::body", &rec, &[], Contract::Proved, |_, _| {
        Err(DeformFailure {
            error: refusal(),
            on: None,
            at: None,
        })
    })
    .unwrap_err();
    assert!(matches!(failed, Error::Refused { .. }), "{failed:?}");
}

/// A 20 x 20 x 40 bar twisted 40 degrees about an axis tilted against its sides, between planes
/// that cut the sides at a slant: each side splits in three, whose trims' boxes in the side's
/// parameters reach over the slanted cuts, and each piece takes the map of its own part of the
/// twist. The volume is kept.
#[test]
fn a_bar_twists_about_a_tilted_axis_between_slanted_planes() {
    let bar = make_box([-10.0, -10.0, 0.0], [20.0, 20.0, 40.0]).unwrap();
    let (s, c) = 10_f64.to_radians().sin_cos();
    let options = TwistOptions {
        // on the axis through the bar's middle, 12 mm below it
        origin: [0.0, 12.0 * s, 20.0 - 12.0 * c],
        axis: [0.0, -s, c],
        length: 24.0,
        angle: 40_f64.to_radians(),
        profile: Law::even(),
        tolerance: TOL,
        zero: None,
        limits: Vec::new(),
    };
    let (r, rec) = twisted(&bar, &options);
    valid("tilted bar", &r);
    assert_eq!(rec.faces.len(), 14);
    assert!(rel(r.volume(1e-8).unwrap(), 16000.0) < 1e-5);
}

/// A steady twist about a zero: a 4 x 4 bar along z from -5 to 15, turned a quarter turn for
/// every 20 mm from the plane z = 5, where it turns by nothing. Its sides are not split (the
/// twist runs past both ends), its volume is kept, and its ends turn by the rate times their
/// distance from the zero: the top an eighth of a turn one way (its corner (2, 2) to
/// (0, 2√2)), the bottom an eighth the other way (its corner (2, 2) to (2√2, 0)). Limits at
/// z = 0 and 10 stop it there, a sixteenth of a turn either way, and past them the bar turns
/// rigidly by that.
#[test]
fn a_steady_twist_turns_by_nothing_at_its_zero() {
    let bar = make_box([-2.0, -2.0, -5.0], [4.0, 4.0, 20.0]).unwrap();
    let steady = TwistOptions {
        origin: [0.0; 3],
        zero: Some(Limit::Plane {
            origin: [7.0, -3.0, 5.0],
            normal: [0.0, 0.0, -2.0],
        }),
        length: 20.0,
        ..quarter_turn_over_10()
    };
    let (r, rec) = twisted(&bar, &steady);
    valid("steady bar", &r);
    assert!(rel(r.volume(1e-8).unwrap(), 320.0) < 1e-5);
    assert_eq!(rec.faces.len(), 6);
    let d = 2.0 * std::f64::consts::SQRT_2;
    assert!(has_vertex(&rec, [0.0, d, 15.0]), "top");
    assert!(has_vertex(&rec, [d, 0.0, -5.0]), "bottom");

    // A point on the zero plane names the same zero; a point and a line square to the axis
    // name the limits.
    let limited = TwistOptions {
        zero: Some(Limit::Point {
            at: [1.0, 1.0, 5.0],
        }),
        limits: vec![
            Limit::Point {
                at: [0.0, 0.0, 10.0],
            },
            Limit::Line {
                origin: [3.0, 0.0, 0.0],
                dir: [0.0, 1.0, 0.0],
            },
        ],
        ..steady
    };
    let (r, rec) = twisted(&bar, &limited);
    valid("limited steady bar", &r);
    assert_eq!(rec.faces.len(), 14);
    let at = |deg: f64, z: f64| [d * deg.to_radians().cos(), d * deg.to_radians().sin(), z];
    for z in [10.0, 15.0] {
        assert!(has_vertex(&rec, at(67.5, z)), "turned on at {z}");
    }
    for z in [-5.0, 0.0] {
        assert!(has_vertex(&rec, at(22.5, z)), "turned back at {z}");
    }
}

/// A steady twist refuses a zero plane not square to its axis, a single limit at its zero, a
/// formula, and limits without a zero.
#[test]
fn a_steady_twist_refuses_bad_places() {
    let bar = make_box([-2.0, -2.0, -5.0], [4.0, 4.0, 20.0]).unwrap();
    let (rec, _) = bar.to_record().unwrap();
    let zero = Some(Limit::Point {
        at: [0.0, 0.0, 5.0],
    });
    for options in [
        TwistOptions {
            zero: Some(Limit::Plane {
                origin: [0.0, 0.0, 5.0],
                normal: [0.0, 1.0, 1.0],
            }),
            ..quarter_turn_over_10()
        },
        TwistOptions {
            zero,
            limits: vec![Limit::Point {
                at: [4.0, 0.0, 5.0],
            }],
            ..quarter_turn_over_10()
        },
        TwistOptions {
            zero,
            profile: Law::eased(Continuity::Tangent, Continuity::Position),
            ..quarter_turn_over_10()
        },
        TwistOptions {
            limits: vec![Limit::Point {
                at: [0.0, 0.0, 5.0],
            }],
            ..quarter_turn_over_10()
        },
    ] {
        assert!(twist_body(&rec, &options, Contract::Proved).is_err());
    }
}

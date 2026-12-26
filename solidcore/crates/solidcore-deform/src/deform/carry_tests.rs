use super::*;
use crate::deform::{BendMap, TaperMap, TwistMap};

fn rot_z(t: f64) -> Mat3 {
    let (s, c) = crate::math::det::sin_cos(t);
    [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
}

fn near(a: [f64; 3], b: [f64; 3], tol: f64) -> bool {
    (0..3).all(|i| {
        (a.get(i).copied().unwrap_or(f64::NAN) - b.get(i).copied().unwrap_or(f64::NAN)).abs() < tol
    })
}

/// The linear part of a row-vector transform, applied to a column vector.
fn turn(t: &Transform, v: [f64; 3]) -> [f64; 3] {
    let m = &t.m;
    [
        v[0] * m[0][0] + v[1] * m[1][0] + v[2] * m[2][0],
        v[0] * m[0][1] + v[1] * m[1][1] + v[2] * m[2][1],
        v[0] * m[0][2] + v[1] * m[1][2] + v[2] * m[2][2],
    ]
}

fn place(t: &Transform, p: [f64; 3]) -> [f64; 3] {
    let q = t.transform_point(Point3::new(p[0], p[1], p[2]));
    [q.x, q.y, q.z]
}

/// The polar decomposition takes a stretch off and leaves the turn.
#[test]
fn nearest_rotation_drops_a_stretch() {
    let r = rot_z(0.7);
    let j = mul(&r, &[[2.0, 0.0, 0.0], [0.0, 1.0, 0.3], [0.0, 0.0, 0.5]]);
    let got = nearest_rotation(&j).unwrap();
    // A rotation: orthonormal, determinant one.
    let rtr = mul(&transpose(&got), &got);
    for (i, row) in rtr.iter().enumerate() {
        for (c, v) in row.iter().enumerate() {
            let id = if i == c { 1.0 } else { 0.0 };
            assert!((v - id).abs() < 1e-12);
        }
    }
    assert!((det(&got) - 1.0).abs() < 1e-12);
    // A pure stretch along the axes comes back as the turn itself.
    let plain = mul(&r, &[[2.0, 0.0, 0.0], [0.0, 1.5, 0.0], [0.0, 0.0, 0.5]]);
    let back = nearest_rotation(&plain).unwrap();
    for i in 0..3 {
        for c in 0..3 {
            assert!((back[i][c] - r[i][c]).abs() < 1e-12);
        }
    }
}

/// A Jacobian that turns space inside out or squashes it flat has no rigid turn.
#[test]
fn nearest_rotation_refuses_a_mirror_or_a_flat() {
    assert!(nearest_rotation(&[[-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]).is_err());
    assert!(nearest_rotation(&[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 0.0]]).is_err());
    assert!(nearest_rotation(&[[f64::NAN, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]).is_err());
}

/// On a twist's axis halfway along a quarter turn over 10, a rigid body turns an eighth of a
/// turn about the axis and its anchor stays put.
#[test]
fn twist_carries_an_anchor_on_the_axis_round_it() {
    let k = Kernel::default();
    let m = TwistMap::new([0.0; 3], [0.0, 0.0, 1.0], 10.0, std::f64::consts::FRAC_PI_2).unwrap();
    let t = rigid_carry(&m, &k, Point3::new(0.0, 0.0, 5.0), None).unwrap();
    let h = std::f64::consts::FRAC_1_SQRT_2;
    assert!(near(place(&t, [0.0, 0.0, 5.0]), [0.0, 0.0, 5.0], 1e-12));
    assert!(near(place(&t, [1.0, 0.0, 5.0]), [h, h, 5.0], 1e-9));
    assert!(near(place(&t, [0.0, 0.0, 6.0]), [0.0, 0.0, 6.0], 1e-9));
}

/// Off the axis, with the surface's normal: the anchor lands where the twist takes it and the
/// body's normal is the twisted surface's, still pointing out from the axis.
#[test]
fn twist_keeps_a_seated_body_on_its_surface() {
    let k = Kernel::default();
    let m = TwistMap::new([0.0; 3], [0.0, 0.0, 1.0], 10.0, std::f64::consts::FRAC_PI_2).unwrap();
    let t = rigid_carry(&m, &k, Point3::new(2.0, 0.0, 5.0), Some([1.0, 0.0, 0.0])).unwrap();
    let h = std::f64::consts::FRAC_1_SQRT_2;
    assert!(near(
        place(&t, [2.0, 0.0, 5.0]),
        [2.0 * h, 2.0 * h, 5.0],
        1e-12
    ));
    assert!(near(turn(&t, [1.0, 0.0, 0.0]), [h, h, 0.0], 1e-12));
    // Rigid: lengths are kept.
    let a = place(&t, [2.0, 0.0, 5.0]);
    let b = place(&t, [3.0, 1.0, 6.5]);
    let sq = |v: f64| v * v;
    let d = (sq(b[0] - a[0]) + sq(b[1] - a[1]) + sq(b[2] - a[2])).sqrt();
    assert!((d - (1.0_f64 + 1.0 + 2.25).sqrt()).abs() < 1e-12);
}

/// On a bend's neutral plane, with the plane's normal: the body turns to face the axis from
/// the bent surface, as far round as the arc it sits at.
#[test]
fn bend_turns_a_seated_body_to_the_bent_surface() {
    let k = Kernel::default();
    let radius = 20.0;
    let m = BendMap::new([0.0; 3], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0], radius).unwrap();
    for s in [-7.0, 0.0, 5.0, 12.0] {
        let t = rigid_carry(&m, &k, Point3::new(s, 0.0, 0.0), Some([0.0, 0.0, 1.0])).unwrap();
        let q = place(&t, [s, 0.0, 0.0]);
        // The neutral plane keeps its lengths: the point stays `radius` from the axis.
        let to_axis = [0.0 - q[0], 0.0, radius - q[2]];
        let r = (to_axis[0] * to_axis[0] + to_axis[2] * to_axis[2]).sqrt();
        assert!((r - radius).abs() < 1e-9, "radius {r} at {s}");
        let want = [to_axis[0] / r, 0.0, to_axis[2] / r];
        assert!(near(turn(&t, [0.0, 0.0, 1.0]), want, 1e-9), "normal at {s}");
        // The axis direction is untouched.
        assert!(near(turn(&t, [0.0, 1.0, 0.0]), [0.0, 1.0, 0.0], 1e-9));
    }
}

/// A taper scales across its axis; on the axis that is no turn, so a rigid body there keeps
/// its way and its size (it only rides along).
#[test]
fn taper_leaves_a_body_on_the_axis_unturned() {
    let k = Kernel::default();
    let m = TaperMap::new([0.0; 3], [0.0, 0.0, 1.0], 10.0, 0.5).unwrap();
    let t = rigid_carry(&m, &k, Point3::new(0.0, 0.0, 4.0), None).unwrap();
    assert!(near(place(&t, [0.0, 0.0, 4.0]), [0.0, 0.0, 4.0], 1e-12));
    assert!(near(place(&t, [1.0, 0.0, 4.0]), [1.0, 0.0, 4.0], 1e-9));
}

/// Bad anchors are refused, never carried somewhere arbitrary.
#[test]
fn bad_anchors_are_refused() {
    let k = Kernel::default();
    let m = TwistMap::new([0.0; 3], [0.0, 0.0, 1.0], 10.0, 1.0).unwrap();
    assert!(rigid_carry(&m, &k, Point3::new(f64::NAN, 0.0, 0.0), None).is_err());
    assert!(rigid_carry(&m, &k, Point3::new(1.0, 0.0, 5.0), Some([0.0; 3])).is_err());
}

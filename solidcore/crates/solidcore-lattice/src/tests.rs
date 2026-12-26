//! Unit tests of the lattice map alone (no B-rep).

use super::*;
use cad_geom::det;
use solidcore::kernel::KernelOptions;

/// Small deterministic PRNG (xorshift), so the tests need no dependency.
struct Rng(u64);
impl Rng {
    fn next(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    fn range(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.next()
    }
}

fn kernel() -> Kernel {
    Kernel::new(&KernelOptions::default())
}

/// Twist by `deg_per_unit_z` degrees per mm about the z axis through `(cx, cy)`.
fn twist(cx: f64, cy: f64, z0: f64, rate: f64) -> impl Fn([f64; 3]) -> [f64; 3] {
    move |p| {
        let a = (p[2] - z0) * rate.to_radians();
        let (s, c) = det::sin_cos(a);
        let (x, y) = (p[0] - cx, p[1] - cy);
        [cx + c * x - s * y, cy + s * x + c * y, p[2]]
    }
}

fn twisted(degree: usize, count: usize) -> LatticeMap {
    let mut l = LatticeMap::around(
        [-10.0, -10.0, 0.0],
        [10.0, 10.0, 40.0],
        0.02,
        [degree; 3],
        [count; 3],
    )
    .unwrap();
    l.apply(twist(0.0, 0.0, 0.0, 90.0 / 40.0));
    l
}

fn contains(b: (f64, f64), x: f64) -> bool {
    b.0 <= x && x <= b.1
}

#[test]
fn identity_lattice_is_identity() {
    for (deg, cnt) in [(1, 2), (2, 5), (3, 4), (3, 7)] {
        let l = LatticeMap::new([0.0; 3], [10.0, 20.0, 30.0], [deg; 3], [cnt; 3]).unwrap();
        let mut r = Rng(7);
        for _ in 0..100 {
            let p = [
                r.range(-2.0, 12.0),
                r.range(-2.0, 22.0),
                r.range(-2.0, 32.0),
            ];
            assert_eq!(l.eval(p), p);
        }
        let m = l.affine_matrix().unwrap();
        for (i, row) in m.iter().enumerate() {
            for (j, &x) in row.iter().enumerate() {
                assert_eq!(x, if i == j { 1.0 } else { 0.0 });
            }
        }
    }
}

#[test]
fn affine_lattice_reproduces_affine_map_and_is_detected() {
    let (s, c) = det::sin_cos(0.3);
    let f = move |p: [f64; 3]| {
        [
            1.2 * (c * p[0] - s * p[1]) + 3.0,
            0.9 * (s * p[0] + c * p[1]) - 1.0,
            p[2] + 0.1 * p[0] + 2.0,
        ]
    };
    for (deg, cnt) in [(2, 4), (3, 4), (3, 6)] {
        let mut l = LatticeMap::new([-5.0; 3], [5.0; 3], [deg; 3], [cnt; 3]).unwrap();
        l.apply(f);
        let mut r = Rng(11);
        for _ in 0..200 {
            let p = [r.range(-5.0, 5.0), r.range(-5.0, 5.0), r.range(-5.0, 5.0)];
            let (a, b) = (l.eval(p), f(p));
            for i in 0..3 {
                assert!(
                    (a[i] - b[i]).abs() < 1e-11,
                    "linear precision: {a:?} vs {b:?}"
                );
            }
        }
        let m = l.affine_matrix().expect("affine lattice detected");
        let p = [1.0, 2.0, 3.0];
        let q = f(p);
        for i in 0..3 {
            let mp = m[i][0] * p[0] + m[i][1] * p[1] + m[i][2] * p[2] + m[i][3];
            assert!((mp - q[i]).abs() < 1e-11);
        }
    }
    let t = twisted(3, 4);
    assert!(t.affine_matrix().is_none(), "a twist is not affine");
}

#[test]
fn twist_lattice_approximates_twist() {
    // A cubic 4x4x4 lattice can only approximate a 90° twist; a finer one does better.
    let f = twist(0.0, 0.0, 0.0, 90.0 / 40.0);
    let mut r = Rng(3);
    let mut errs = Vec::new();
    for cnt in [4, 6, 10] {
        let l = twisted(3, cnt);
        let mut worst = 0.0_f64;
        for _ in 0..500 {
            let p = [
                r.range(-10.0, 10.0),
                r.range(-10.0, 10.0),
                r.range(0.0, 40.0),
            ];
            let (a, b) = (l.eval(p), f(p));
            worst = worst.max(
                a.iter()
                    .zip(b)
                    .map(|(a, b)| (a - b) * (a - b))
                    .sum::<f64>()
                    .sqrt(),
            );
        }
        errs.push(worst);
    }
    assert!(
        errs[0] > errs[1] && errs[1] > errs[2],
        "refinement converges: {errs:?}"
    );
    assert!(
        errs[2] < 0.2,
        "10^3 cubic lattice within 0.2 mm of the twist: {errs:?}"
    );
    eprintln!("cubic lattice vs exact 90° twist, max error for 4³/6³/10³: {errs:?}");
}

#[test]
fn enclosures_contain_samples() {
    let k = kernel();
    for (deg, cnt) in [(1, 3), (2, 5), (3, 4), (3, 7)] {
        let l = twisted(deg, cnt);
        let mut r = Rng(1234 + cnt as u64);
        for _ in 0..300 {
            // Random box, sometimes straddling knots or poking outside the cage.
            let w = r.range(0.01, 8.0);
            let lo = [
                r.range(-12.0, 10.0),
                r.range(-12.0, 10.0),
                r.range(-2.0, 40.0),
            ];
            let b: Box3 = [
                (lo[0], lo[0] + w),
                (lo[1], lo[1] + w * 0.7),
                (lo[2], lo[2] + w * 1.3),
            ];
            let eb = l.enclose_box(&k, b).unwrap().expect("box enclosure");
            let (jac, slack) = l.enclose_jet(&k, b).unwrap().expect("jet");
            let second = l.enclose_second_jet(&k, b).unwrap();
            let m = [
                0.5 * (b[0].0 + b[0].1),
                0.5 * (b[1].0 + b[1].1),
                0.5 * (b[2].0 + b[2].1),
            ];
            let fm = l.eval(m);
            for _ in 0..40 {
                let p = [
                    r.range(b[0].0, b[0].1),
                    r.range(b[1].0, b[1].1),
                    r.range(b[2].0, b[2].1),
                ];
                let fp = l.eval(p);
                let jp = l.jacobian_at(p);
                for row in 0..3 {
                    assert!(contains(eb[row], fp[row]), "Φ in box: {fp:?} not in {eb:?}");
                    for c in 0..3 {
                        assert!(contains(jac[row][c], jp[row][c]), "J in enclosure");
                        if let Some((j2, _)) = second {
                            assert!(
                                contains(j2[row][c], jp[row][c]),
                                "J in second-jet enclosure"
                            );
                        }
                    }
                    // Mean value form: Φ(p) - Φ(m) ∈ J·(p - m) + slack (with float tolerance).
                    let mut lo = slack[row].0;
                    let mut hi = slack[row].1;
                    for c in 0..3 {
                        let d = p[c] - m[c];
                        let (a, bb) = (jac[row][c].0 * d, jac[row][c].1 * d);
                        lo += a.min(bb);
                        hi += a.max(bb);
                    }
                    let diff = fp[row] - fm[row];
                    assert!(
                        diff >= lo - 1e-9 && diff <= hi + 1e-9,
                        "jet: {diff} not in [{lo}, {hi}]"
                    );
                }
            }
        }
    }
}

#[test]
fn hessian_enclosure_contains_finite_differences() {
    let k = kernel();
    let l = twisted(3, 5);
    let mut r = Rng(99);
    for _ in 0..100 {
        let w = r.range(0.5, 6.0);
        let lo = [r.range(-10.0, 4.0), r.range(-10.0, 4.0), r.range(0.0, 34.0)];
        let b: Box3 = [(lo[0], lo[0] + w), (lo[1], lo[1] + w), (lo[2], lo[2] + w)];
        let (_, h) = l.enclose_second_jet(&k, b).unwrap().expect("second jet");
        let p = [
            r.range(b[0].0 + 0.01, b[0].1 - 0.01),
            r.range(b[1].0 + 0.01, b[1].1 - 0.01),
            r.range(b[2].0 + 0.01, b[2].1 - 0.01),
        ];
        let e = 1e-4;
        for a in 0..3 {
            let mut pp = p;
            let mut pm = p;
            pp[a] += e;
            pm[a] -= e;
            let (jp, jm) = (l.jacobian_at(pp), l.jacobian_at(pm));
            for row in 0..3 {
                for c in 0..3 {
                    let fd = (jp[row][c] - jm[row][c]) / (2.0 * e);
                    assert!(
                        fd >= h[row][c][a].0 - 1e-5 && fd <= h[row][c][a].1 + 1e-5,
                        "H[{row}][{c}][{a}] = {fd} not in {:?}",
                        h[row][c][a]
                    );
                }
            }
        }
    }
}

#[test]
fn fold_check_proves_twist_and_catches_a_fold() {
    let l = twisted(3, 5);
    match l.certify_no_fold(l.bounds(), 100_000) {
        FoldCheck::Proved {
            min_det_lower_bound,
            boxes,
        } => {
            assert!(min_det_lower_bound > 0.0);
            eprintln!("twist: det J > 0 proved with {boxes} boxes, min lower bound {min_det_lower_bound:.3}");
        }
        other => panic!("twist should be fold-free: {other:?}"),
    }
    // Pushing one interior control point 12 mm past its neighbours (spacing ~2.5 mm) does
    // NOT fold space: one point carries at most ~1/3 of the basis weight. The checker must
    // prove that (sampled min det J ≈ 0.18).
    let mut f = LatticeMap::new([0.0; 3], [10.0; 3], [3; 3], [6; 3]).unwrap();
    let p = f.control_point(2, 2, 2);
    f.set_control_point(2, 2, 2, [p[0] + 12.0, p[1], p[2]]);
    assert!(matches!(
        f.certify_no_fold(f.bounds(), 100_000),
        FoldCheck::Proved { .. }
    ));
    // Pushed 40 mm it does fold: confirm by sampling, then the checker must say so.
    f.set_control_point(2, 2, 2, [p[0] + 40.0, p[1], p[2]]);
    let mut min_det = f64::INFINITY;
    for i in 0..=20 {
        for j in 0..=20 {
            for kk in 0..=20 {
                min_det = min_det.min(f.det_at([
                    f64::from(i) / 2.0,
                    f64::from(j) / 2.0,
                    f64::from(kk) / 2.0,
                ]));
            }
        }
    }
    assert!(
        min_det < 0.0,
        "sampled min det J {min_det} should be negative"
    );
    assert!(matches!(
        f.certify_no_fold(f.bounds(), 100_000),
        FoldCheck::Folds { .. }
    ));
}

#[test]
fn invalid_lattices_are_refused() {
    assert!(LatticeMap::new([0.0; 3], [0.0, 1.0, 1.0], [3; 3], [4; 3]).is_err());
    assert!(LatticeMap::new([0.0; 3], [1.0; 3], [3; 3], [3; 3]).is_err());
    assert!(LatticeMap::new([0.0; 3], [1.0; 3], [0; 3], [3; 3]).is_err());
}

#[test]
#[ignore = "prints how tight the fold bounds are"]
fn diag_det_widths() {
    let l = twisted(3, 5);
    let b = l.bounds();
    let mut min_det = f64::INFINITY;
    let mut at = [0.0; 3];
    let n = 40;
    for i in 0..=n {
        for j in 0..=n {
            for kk in 0..=n {
                let p = [
                    b[0].0 + (b[0].1 - b[0].0) * f64::from(i) / f64::from(n),
                    b[1].0 + (b[1].1 - b[1].0) * f64::from(j) / f64::from(n),
                    b[2].0 + (b[2].1 - b[2].0) * f64::from(kk) / f64::from(n),
                ];
                let d = l.det_at(p);
                if d < min_det {
                    min_det = d;
                    at = p;
                }
            }
        }
    }
    eprintln!("sampled min det J = {min_det:.4} at {at:?}");
    for w in [8.0, 4.0, 2.0, 1.0, 0.5, 0.25] {
        let bx: Box3 = [
            (at[0] - w / 2.0, at[0] + w / 2.0),
            (at[1] - w / 2.0, at[1] + w / 2.0),
            (at[2] - w / 2.0, at[2] + w / 2.0),
        ];
        let (_, jn, _) = l.enclose_all(bx, false).unwrap();
        let jt = l.jac_tight(bx).unwrap();
        let wn = jn.iter().flatten().map(|x| x.hi - x.lo).fold(0.0, f64::max);
        let wt = jt.iter().flatten().map(|x| x.hi - x.lo).fold(0.0, f64::max);
        eprintln!("w={w}: max J width plain {wn:.4}  tight {wt:.4}");
    }
}

#[test]
#[ignore = "prints the bounds of one folded lattice"]
fn diag_fold_case() {
    let mut f = LatticeMap::new([0.0; 3], [10.0; 3], [3; 3], [6; 3]).unwrap();
    let p = f.control_point(2, 2, 2);
    f.set_control_point(2, 2, 2, [p[0] + 12.0, p[1], p[2]]);
    let mut min_det = f64::INFINITY;
    for i in 0..=50 {
        for j in 0..=50 {
            for k in 0..=50 {
                let q = [f64::from(i) / 5.0, f64::from(j) / 5.0, f64::from(k) / 5.0];
                min_det = min_det.min(f.det_at(q));
            }
        }
    }
    eprintln!("fold case: sampled min det = {min_det}");
    eprintln!("{:?}", f.certify_no_fold(f.bounds(), 100_000));
}

#[test]
fn third_net_hull_encloses_and_keeps_cancellation() {
    // A random lattice: the net hull over a box must hold the exact third partials at points
    // inside it (enclose_third over a point box is exact up to rounding).
    let mut l = LatticeMap::new([-10.0, -10.0, 0.0], [10.0, 10.0, 40.0], [3; 3], [6; 3]).unwrap();
    let mut seed = 12345u64;
    let mut rnd = move || {
        seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((seed >> 11) as f64 / (1u64 << 53) as f64) * 2.0 - 1.0
    };
    for i in 0..6 {
        for j in 0..6 {
            for k in 0..6 {
                let r = l.rest_point(i, j, k);
                l.set_control_point(i, j, k, [r[0] + rnd(), r[1] + rnd(), r[2] + 2.0 * rnd()]);
            }
        }
    }
    for _ in 0..40 {
        let c = [4.0 * rnd(), 4.0 * rnd(), 20.0 + 10.0 * rnd()];
        let h = [
            1.0 + rnd().abs() * 4.0,
            1.0 + rnd().abs() * 4.0,
            1.0 + rnd().abs() * 8.0,
        ];
        let b = [
            (c[0] - h[0], c[0] + h[0]),
            (c[1] - h[1], c[1] + h[1]),
            (c[2] - h[2], c[2] + h[2]),
        ];
        let tn = l.third_net_hull(b).expect("inside the cage");
        for _ in 0..8 {
            let p = [
                c[0] + h[0] * rnd(),
                c[1] + h[1] * rnd(),
                c[2] + h[2] * rnd(),
            ];
            let t = l
                .enclose_third([(p[0], p[0]), (p[1], p[1]), (p[2], p[2])])
                .unwrap();
            for r in 0..3 {
                for a in 0..3 {
                    for bb in 0..3 {
                        for cc in 0..3 {
                            let (x, y) = (t[r][a][bb][cc], tn[r][a][bb][cc]);
                            let eps = 1e-12 * (1.0 + x.lo.abs().max(x.hi.abs()));
                            assert!(
                                y.lo <= x.hi + eps && x.lo - eps <= y.hi,
                                "T[{r}][{a}][{bb}][{cc}] at {p:?}: {x:?} not in {y:?}"
                            );
                        }
                    }
                }
            }
        }
    }
    // A twist is linear in x and y: its third partials with two x's are exactly 0, which the
    // plain interval sum cannot show.
    let tw = twisted(3, 5);
    let b = [(6.0, 6.6), (5.0, 5.6), (20.0, 20.6)];
    let tn = tw.third_net_hull(b).unwrap();
    for x in tn.iter().flat_map(|r| r[0][0]) {
        assert!(x.lo.abs() < 1e-14 && x.hi.abs() < 1e-14, "{x:?}");
    }
    assert!(tw.enclose_third(b).unwrap()[0][0][0][0].hi > 1e-3);
}

#[test]
fn preconditioned_det_bound_is_sound() {
    let mut seed = 777u64;
    let mut rnd = move || {
        seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((seed >> 11) as f64 / (1u64 << 53) as f64) * 2.0 - 1.0
    };
    let mut proved = 0;
    for _ in 0..2000 {
        let w = 0.3 * rnd().abs();
        let c: [[f64; 3]; 3] = std::array::from_fn(|r| {
            std::array::from_fn(|k| if r == k { 1.0 } else { 0.0 } + 0.8 * rnd())
        });
        let m: [[Ivl; 3]; 3] = std::array::from_fn(|r| {
            std::array::from_fn(|k| Ivl::new(c[r][k] - w * rnd().abs(), c[r][k] + w * rnd().abs()))
        });
        let Some(lb) = det_positive_lower_bound(&m) else {
            continue;
        };
        proved += 1;
        for _ in 0..50 {
            let p: [[f64; 3]; 3] = std::array::from_fn(|r| {
                std::array::from_fn(|k| {
                    let t = 0.5 + 0.5 * rnd();
                    m[r][k].lo + t * (m[r][k].hi - m[r][k].lo)
                })
            });
            let d = p[0][0] * (p[1][1] * p[2][2] - p[1][2] * p[2][1])
                - p[0][1] * (p[1][0] * p[2][2] - p[1][2] * p[2][0])
                + p[0][2] * (p[1][0] * p[2][1] - p[1][1] * p[2][0]);
            assert!(d >= lb - 1e-12, "det {d} below proved bound {lb}");
        }
    }
    assert!(proved > 200, "proved only {proved}");
}

#[test]
fn uniform_knots_equidistant_identity_and_sound() {
    use crate::Knots;
    let mut l = LatticeMap::with_knots(
        [0.0; 3],
        [10.0, 20.0, 30.0],
        [3; 3],
        [6, 6, 7],
        Knots::Uniform,
    )
    .unwrap();
    // Equidistant rest points, the outer layer one cell outside.
    let z: Vec<f64> = (0..7).map(|k| l.rest_point(0, 0, k)[2]).collect();
    for k in 0..7 {
        assert!((z[k] - (k as f64 - 1.0) * 7.5).abs() < 1e-12, "{z:?}");
    }
    // Moving every point by its rest position plus an affine map is that affine map.
    for i in 0..6 {
        for j in 0..6 {
            for k in 0..7 {
                let r = l.rest_point(i, j, k);
                l.set_control_point(i, j, k, [r[0] + 0.1 * r[2], r[1] * 1.2, r[2] - 0.05 * r[0]]);
            }
        }
    }
    for p in [[1.0, 2.0, 3.0], [9.9, 0.1, 29.0], [5.0, 10.0, 15.0]] {
        let q = l.eval(p);
        let e = [p[0] + 0.1 * p[2], p[1] * 1.2, p[2] - 0.05 * p[0]];
        for a in 0..3 {
            assert!((q[a] - e[a]).abs() < 1e-9, "{p:?} -> {q:?} vs {e:?}");
        }
    }
    assert!(matches!(
        l.certify_no_fold(l.bounds(), 10_000),
        FoldCheck::Proved { .. }
    ));
}

/// The expanded tensor sum `Σ_ijk (Nx Ny Nz)^(o) · D_ijk` per span combination: the reference
/// the axis-by-axis contraction in [`LatticeMap::derivs`] replaced.
fn derivs_expanded(l: &LatticeMap, b: Box3) -> Option<Derivs> {
    let zero = Ivl::from(0.0);
    let bs = [
        l.axes[0].basis_over(b[0])?,
        l.axes[1].basis_over(b[1])?,
        l.axes[2].basis_over(b[2])?,
    ];
    let mut hull: Option<Derivs> = None;
    for px in &bs[0] {
        for py in &bs[1] {
            for pz in &bs[2] {
                let mut c: Derivs = [[zero; 3]; 20];
                for &(i, fx) in px {
                    for &(j, fy) in py {
                        for &(k, fz) in pz {
                            let d = l.disp[l.idx(i, j, k)];
                            for (n, o) in ORDERS.iter().enumerate() {
                                let w = fx[o[0]] * fy[o[1]] * fz[o[2]];
                                for r in 0..3 {
                                    c[n][r] = c[n][r] + w * Ivl::from(d[r]);
                                }
                            }
                        }
                    }
                }
                hull = Some(match hull {
                    None => c,
                    Some(h) => {
                        std::array::from_fn(|n| std::array::from_fn(|r| h[n][r].hull(c[n][r])))
                    }
                });
            }
        }
    }
    hull
}

#[test]
fn contracted_derivs_enclose_and_are_no_wider() {
    let mut rng = Rng(0x9e3779b97f4a7c15);
    for (count, knots) in [
        (4, Knots::Clamped),
        (5, Knots::Clamped),
        (7, Knots::Uniform),
        (6, Knots::Clamped),
    ] {
        let mut l = LatticeMap::with_knots(
            [-20.0, -6.0, 0.0],
            [20.0, 6.0, 40.0],
            [3; 3],
            [count; 3],
            knots,
        )
        .unwrap();
        for i in 0..count {
            for j in 0..count {
                for k in 0..count {
                    let r = l.rest_point(i, j, k);
                    // Sparse: a third of the points stay put (exercises the zero skips).
                    if rng.next() < 0.33 {
                        continue;
                    }
                    l.set_control_point(
                        i,
                        j,
                        k,
                        [
                            r[0] + rng.range(-5.0, 5.0),
                            r[1] + rng.range(-5.0, 5.0),
                            r[2] + rng.range(-5.0, 5.0),
                        ],
                    );
                }
            }
        }
        for _ in 0..300 {
            let mut b = [(0.0, 0.0); 3];
            let (lo, hi) = ([-21.0, -6.5, -1.0], [21.0, 6.5, 41.0]);
            for a in 0..3 {
                let w = (hi[a] - lo[a]) * rng.range(0.0, 0.4) * rng.next();
                let x = rng.range(lo[a], hi[a] - w);
                b[a] = (x, x + w);
            }
            let new = l.derivs(b, 3).unwrap();
            let old = derivs_expanded(&l, b).unwrap();
            for n in 0..20 {
                for r in 0..3 {
                    let (x, y) = (new[n][r], old[n][r]);
                    let scale = 1e-12 * (1.0 + y.lo.abs().max(y.hi.abs()));
                    assert!(
                        x.hi - x.lo <= (y.hi - y.lo) * (1.0 + 1e-9) + scale,
                        "wider: order {:?} {x:?} vs {y:?}",
                        ORDERS[n]
                    );
                }
            }
            // Point values inside the box (each a near-point enclosure) must lie in the box's.
            for _ in 0..4 {
                let p: [f64; 3] = std::array::from_fn(|a| rng.range(b[a].0, b[a].1));
                let pv = derivs_expanded(&l, [(p[0], p[0]), (p[1], p[1]), (p[2], p[2])]).unwrap();
                for n in 0..20 {
                    for r in 0..3 {
                        let m = pv[n][r].mid();
                        assert!(
                            new[n][r].lo <= m && m <= new[n][r].hi,
                            "miss: order {:?} {m} not in {:?}",
                            ORDERS[n],
                            new[n][r]
                        );
                    }
                }
            }
            // Lower max_order leaves the orders it asks for unchanged.
            let two = l.derivs(b, 2).unwrap();
            for (n, o) in ORDERS.iter().enumerate() {
                if o.iter().sum::<usize>() <= 2 {
                    assert_eq!(two[n], new[n]);
                }
            }
        }
    }
}

/// Another number of points keeps the shape: the same number exactly, a finer lattice closely, and
/// a uniform stretch exactly on any.
#[test]
fn a_resampled_lattice_keeps_its_shape() {
    let mut l = LatticeMap::new([0.0; 3], [30.0, 20.0, 10.0], [3; 3], [6, 5, 4]).unwrap();
    l.set_control_point(2, 2, 3, [l.rest_point(2, 2, 3)[0] + 1.0, 9.0, 14.0]);
    let probes = [
        [3.0, 4.0, 5.0],
        [11.0, 9.0, 8.0],
        [15.0, 12.0, 10.0],
        [27.0, 19.0, 1.0],
    ];
    let far = |a: &LatticeMap, b: &LatticeMap| {
        probes
            .iter()
            .map(|p| {
                (0..3)
                    .map(|c| (a.eval(*p)[c] - b.eval(*p)[c]).abs())
                    .fold(0.0, f64::max)
            })
            .fold(0.0, f64::max)
    };
    assert!(far(&l, &l.resampled([6, 5, 4]).unwrap()) < 1e-12);
    let fine = far(&l, &l.resampled([11, 9, 7]).unwrap());
    assert!(fine < 0.15, "{fine}");
    let mut s = LatticeMap::new([0.0; 3], [30.0, 20.0, 10.0], [3; 3], [6, 5, 4]).unwrap();
    s.apply(|p| [p[0] * 1.5, p[1], p[2] + 0.1 * p[0]]);
    assert!(far(&s, &s.resampled([4, 7, 9]).unwrap()) < 1e-10);
}

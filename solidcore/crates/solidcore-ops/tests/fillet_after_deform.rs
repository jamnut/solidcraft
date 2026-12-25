//! Fillets on bodies a deform has rebuilt: a plate with a round boss, twisted, tapered, bent or
//! moved by a lattice, then rounded at the boss's foot.
#![allow(
    clippy::disallowed_methods, // angles in degrees, not ops geometry
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)] // test

use std::fmt::Write as _;

use solidcore_ops::bend::{bend_body, BendOptions};
use solidcore_ops::blend::{blend_ordered, tangent_chain_with, Blend, BlendOptions, Corners};
use solidcore_ops::body::Contract;
use solidcore_ops::boolean::boolean;
use solidcore_ops::lattice::{lattice_body_with_history, LatticeOptions};
use solidcore_ops::tangent::ChainAngles;
use solidcore_ops::taper::{taper_body, TaperOptions};
use solidcore_ops::twist::{twist_body, TwistOptions};
use solidcore_ops::{make_box, make_cylinder, Body, BooleanOp, Order};
use solidcore_record::brep::Brep as Record;

const TOL: f64 = 0.01;

/// An 80 x 50 x 8 plate with a boss of radius 12 rising 8 above it.
fn plate() -> Record {
    let p = make_box([-40.0, -25.0, 0.0], [80.0, 50.0, 8.0]).unwrap();
    let b = make_cylinder([0.0, 0.0, 0.0], 12.0, 16.0).unwrap();
    boolean(p, b, BooleanOp::Union)
        .unwrap()
        .unwrap()
        .to_record()
        .unwrap()
        .0
}

fn law() -> solidcore::deform::Law {
    solidcore::deform::Law::even()
}

fn twist(r: &Record, deg: f64) -> Record {
    let o = TwistOptions {
        origin: [0.0, 0.0, 0.0],
        axis: [0.0, 0.0, 1.0],
        length: 16.0,
        angle: deg.to_radians(),
        profile: law(),
        tolerance: TOL,
        zero: None,
        limits: Vec::new(),
    };
    twist_body(r, &o, Contract::Closed).unwrap()
}
fn twist_x(r: &Record, deg: f64) -> Record {
    let o = TwistOptions {
        origin: [-40.0, 0.0, 4.0],
        axis: [1.0, 0.0, 0.0],
        length: 80.0,
        angle: deg.to_radians(),
        profile: law(),
        tolerance: TOL,
        zero: None,
        limits: Vec::new(),
    };
    twist_body(r, &o, Contract::Closed).unwrap()
}
fn taper(r: &Record, scale: f64) -> Record {
    let o = TaperOptions {
        origin: [0.0, 0.0, 0.0],
        axis: [0.0, 0.0, 1.0],
        direction: None,
        length: 16.0,
        scale,
        profile: law(),
        tolerance: TOL,
    };
    taper_body(r, &o, Contract::Closed).unwrap()
}
fn bend(r: &Record, radius: f64) -> Record {
    let o = BendOptions {
        origin: [0.0, 0.0, 4.0],
        normal: [0.0, 0.0, 1.0],
        axis: [0.0, 1.0, 0.0],
        radius,
        limits: Vec::new(),
        tolerance: TOL,
    };
    bend_body(r, &o, Contract::Closed).unwrap()
}
fn corner(r: &Record) -> Record {
    let o = LatticeOptions {
        min: [-40.0, -25.0, 0.0],
        max: [40.0, 25.0, 16.0],
        counts: [6, 5, 4],
        moves: vec![([5, 4, 3], [0.0, 0.0, 2.0])],
        guides: Vec::new(),
        tolerance: TOL,
    };
    lattice_body_with_history(r, &o, Contract::Closed)
        .unwrap()
        .0
}

/// The edge whose middle is nearest `p`.
fn edge_near(body: &Body, order: &Order, count: usize, p: [f64; 3]) -> usize {
    let gap = |e: usize| {
        let m = body.edge_middle(order, e).unwrap();
        (0..3).map(|a| (m[a] - p[a]) * (m[a] - p[a])).sum::<f64>()
    };
    (0..count)
        .min_by(|&a, &b| gap(a).total_cmp(&gap(b)))
        .unwrap()
}

/// `r` with the edge nearest `p`, and those that carry on from it smoothly (as the app picks them),
/// blended at `size`, a checked solid.
fn blended(r: &Record, kind: Blend, p: [f64; 3], size: f64) -> Result<Record, String> {
    let (body, order) = Body::from_record(r, true).unwrap();
    let e = edge_near(&body, &order, r.edges.len(), p);
    let angles = ChainAngles {
        join: 2_f64.to_radians(),
        smooth: 0.5_f64.to_radians(),
        stop_where_creases_close: true,
    };
    let chain = tangent_chain_with(&body, Some(&order), &[e], &[], angles)
        .map_err(|e| format!("chain {e:?}"))?
        .members;
    let sizes = vec![size; chain.len()];
    blend_ordered(
        &body,
        &order,
        kind,
        &chain,
        &sizes,
        &[],
        Corners::Filled,
        BlendOptions::default(),
    )
    .map_err(|e| format!("{e:?}"))?;
    body.check_solid().map_err(|e| format!("check {e:?}"))?;
    Ok(body.to_record().unwrap().0)
}

fn volume(r: &Record) -> f64 {
    Body::from_record(r, true).unwrap().0.volume(1e-6).unwrap()
}

fn all_fixes() {
    solidcore_ops::session::set_thread_fixes(
        solidcore::kernel::UpstreamFixes::NAMES.iter().copied(),
    )
    .unwrap();
}

type Deform = (&'static str, fn(&Record) -> Record);
const DEFORMS: [Deform; 8] = [
    ("twist 1", |r| twist(r, 1.0)),
    ("twist 20", |r| twist(r, 20.0)),
    ("twist x 20", |r| twist_x(r, 20.0)),
    ("taper .98", |r| taper(r, 0.98)),
    ("taper .8", |r| taper(r, 0.8)),
    ("bend 400", |r| bend(r, 400.0)),
    ("bend 100", |r| bend(r, 100.0)),
    ("corner", corner),
];

/// The foot of the boss rounds after every deform, at small and large radii, by about as much
/// as on the plate as it was.
#[test]
fn a_boss_rounds_at_its_foot_after_every_deform() {
    all_fixes();
    let p = plate();
    let foot = [-12.0, 0.0, 8.0];
    for radius in [0.2, 3.0, 6.0] {
        let plain = volume(&blended(&p, Blend::Round, foot, radius).unwrap()) - volume(&p);
        for (name, deform) in DEFORMS {
            let d = deform(&p);
            let made = blended(&d, Blend::Round, foot, radius)
                .unwrap_or_else(|e| panic!("{name} R{radius}: {e}"));
            let added = volume(&made) - volume(&d);
            assert!(
                (added / plain - 1.0).abs() < 0.5,
                "{name} R{radius}: {added} against {plain}"
            );
        }
    }
}

/// The same for a hole's rim, a chamfer, and a boss whose foot is rounded already.
#[test]
fn a_hole_and_a_rounded_boss_blend_after_every_deform() {
    all_fixes();
    let p = plate();
    let hole = joined(
        make_box([-40.0, -25.0, 0.0], [80.0, 50.0, 8.0]).unwrap(),
        make_cylinder([20.0, 8.0, -1.0], 9.0, 10.0).unwrap(),
        BooleanOp::Subtract,
    );
    let rounded = blended(&p, Blend::Round, [-12.0, 0.0, 8.0], 3.0).unwrap();
    for (name, deform) in DEFORMS {
        let d = deform(&hole);
        for (kind, size) in [(Blend::Round, 2.0), (Blend::Chamfer, 1.0)] {
            blended(&d, kind, [11.0, 8.0, 8.0], size)
                .unwrap_or_else(|e| panic!("hole {name} {kind:?}: {e}"));
        }
        blended(&deform(&rounded), Blend::Round, [-12.0, 0.0, 16.0], 2.0)
            .unwrap_or_else(|e| panic!("rounded {name}: {e}"));
    }
}

fn joined(a: Body, b: Body, op: BooleanOp) -> Record {
    boolean(a, b, op).unwrap().unwrap().to_record().unwrap().0
}

#[test]
#[ignore = "prints which operations work after each deform"]
fn matrix() {
    all_fixes();
    let base = || make_box([-40.0, -25.0, 0.0], [80.0, 50.0, 8.0]).unwrap();
    let foot = [-12.0, 0.0, 8.0];
    let p = plate();
    let shapes: Vec<(&str, Record, [f64; 3], [f64; 3])> = vec![
        ("boss", p.clone(), foot, [-12.0, 0.0, 16.0]),
        (
            "hole",
            joined(
                base(),
                make_cylinder([0.0, 0.0, -1.0], 12.0, 10.0).unwrap(),
                BooleanOp::Subtract,
            ),
            foot,
            [-12.0, 0.0, 0.0],
        ),
        (
            "off hole",
            joined(
                base(),
                make_cylinder([20.0, 8.0, -1.0], 9.0, 10.0).unwrap(),
                BooleanOp::Subtract,
            ),
            [11.0, 8.0, 8.0],
            [11.0, 8.0, 0.0],
        ),
        (
            "cone",
            joined(
                base(),
                solidcore_ops::make_cone([0.0, 0.0, 4.0], 14.0, 10.0, 12.0).unwrap(),
                BooleanOp::Union,
            ),
            [-12.67, 0.0, 8.0],
            [-10.0, 0.0, 16.0],
        ),
        (
            "filleted boss",
            blended(&p, Blend::Round, foot, 3.0).unwrap(),
            [-12.0, 0.0, 16.0],
            [-12.0, 0.0, 16.0],
        ),
        (
            "half boss",
            joined(
                base(),
                make_cylinder([0.0, -25.0, 0.0], 12.0, 16.0).unwrap(),
                BooleanOp::Union,
            ),
            [0.0, -13.0, 8.0],
            [0.0, -13.0, 16.0],
        ),
        (
            "end boss",
            joined(
                base(),
                make_cylinder([-40.0, 0.0, 0.0], 12.0, 16.0).unwrap(),
                BooleanOp::Union,
            ),
            [-28.72, 4.1, 8.0],
            [-28.72, 4.1, 16.0],
        ),
        (
            "side boss",
            joined(
                base(),
                make_cylinder([10.0, -21.0, 0.0], 12.0, 16.0).unwrap(),
                BooleanOp::Union,
            ),
            [10.0, -9.0, 8.0],
            [10.0, -9.0, 16.0],
        ),
        (
            "rounded plate",
            blended(
                &joined(
                    base(),
                    make_box([-10.0, -10.0, 0.0], [20.0, 20.0, 16.0]).unwrap(),
                    BooleanOp::Union,
                ),
                Blend::Round,
                [-10.0, -10.0, 12.0],
                4.0,
            )
            .unwrap(),
            [0.0, -10.0, 8.0],
            [0.0, -10.0, 16.0],
        ),
    ];
    let only = std::env::var("ONLY").unwrap_or_default();
    std::thread::scope(|scope| {
        for (shape, r, a, b) in &shapes {
            if !shape.contains(&only) {
                continue;
            }
            scope.spawn(move || {
                all_fixes();
                let mut out = String::new();
                let plain: Deform = ("plain", Clone::clone);
                for (name, deform) in std::iter::once(plain).chain(DEFORMS) {
                    let t = std::time::Instant::now();
                    let Ok(d) = std::panic::catch_unwind(|| deform(r)) else {
                        writeln!(out, "{shape:14} {name:10} DEFORM FAILED").unwrap();
                        continue;
                    };
                    write!(
                        out,
                        "{shape:14} {name:10} {:4.1}s",
                        t.elapsed().as_secs_f64()
                    )
                    .unwrap();
                    let show = |x: Result<Record, String>| {
                        x.map_or_else(
                            |e| {
                                format!(
                                    "NO({})",
                                    e.replace("BlendFailed { class: ", "")
                                        .replace("OffsetRefused { ", "")
                                        .replace("NotSolidBecause", "")
                                        .chars()
                                        .take_while(|c| *c != ',')
                                        .filter(|c| !" (){}".contains(*c))
                                        .take(18)
                                        .collect::<String>()
                                )
                            },
                            |_| "ok".into(),
                        )
                    };
                    for radius in [0.5, 2.0, 6.0] {
                        write!(
                            out,
                            " A{radius}:{}",
                            show(blended(&d, Blend::Round, *a, radius))
                        )
                        .unwrap();
                    }
                    for radius in [0.5, 2.0] {
                        write!(
                            out,
                            " B{radius}:{}",
                            show(blended(&d, Blend::Round, *b, radius))
                        )
                        .unwrap();
                    }
                    write!(out, " cham:{}", show(blended(&d, Blend::Chamfer, *a, 1.0))).unwrap();
                    let cut = || -> Result<Record, String> {
                        let tool = make_cylinder([5.0, 3.0, -5.0], 3.0, 40.0).unwrap();
                        let c = boolean(
                            Body::from_record(&d, true).unwrap().0,
                            tool,
                            BooleanOp::Subtract,
                        )
                        .map_err(|e| format!("{e:?}"))?
                        .ok_or("empty")?;
                        c.check_solid().map_err(|e| format!("{e:?}"))?;
                        Ok(c.to_record().unwrap().0)
                    };
                    write!(out, " cut:{}", show(cut())).unwrap();
                    let shell = || -> Result<Record, String> {
                        let (body, order) = Body::from_record(&d, true).unwrap();
                        let open = d
                            .faces
                            .iter()
                            .position(|f| {
                                matches!(f.surface, solidcore_record::brep::Surface::Plane { .. })
                            })
                            .unwrap_or(0);
                        solidcore_ops::offset::shell(&body, &order, &[open], 1.0)
                            .map_err(|e| format!("{e:?}"))?;
                        Ok(body.to_record().unwrap().0)
                    };
                    writeln!(out, " shell:{}", show(shell())).unwrap();
                }
                print!("{out}");
            });
        }
    });
}

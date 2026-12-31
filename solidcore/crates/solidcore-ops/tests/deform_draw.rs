//! A mesh drawn moved by a map ([`solidcore_ops::deform_draw`]): its corners against the map itself,
//! its normals against the triangles, and lines that end where they should.
#![allow(clippy::unwrap_used, clippy::indexing_slicing)]
#![allow(clippy::disallowed_methods)] // the checks measure the drawing themselves

use solidcore::deform::SpaceMap;
use solidcore::geom::vector3d::{Point3, Vec3};
use solidcore::kernel::Kernel;
use solidcore_ops::bend::{BendMap, Limit};
use solidcore_ops::deform_draw::{Drawn, Shape};
use solidcore_ops::lattice::LatticeMap;
use solidcore_ops::taper::TaperMap;
use solidcore_ops::twist::{Continuity, Law, TwistMap};

const SIZE: [f64; 3] = [8.0, 6.0, 40.0];

/// A box from the origin, two triangles a side, facing out, and its four long edges.
struct Bar {
    points: Vec<[f64; 3]>,
    normals: Vec<[f64; 3]>,
    triangles: Vec<[u32; 3]>,
    edges: Vec<[[f64; 3]; 2]>,
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn bar() -> Bar {
    let [x, y, z] = SIZE;
    let ways = [
        Vec3::new(x, 0.0, 0.0),
        Vec3::new(0.0, y, 0.0),
        Vec3::new(0.0, 0.0, z),
    ];
    let (mut points, mut normals, mut triangles) = (vec![], vec![], vec![]);
    for w in 0..3 {
        let (n, u, v) = (ways[w], ways[(w + 1) % 3], ways[(w + 2) % 3]);
        let out = n * (1.0 / n.length());
        for (from, facing, [u, v]) in [(n, out, [u, v]), (Vec3::ZERO, out * -1.0, [v, u])] {
            let k = u32::try_from(points.len()).unwrap();
            points.extend([from, from + u, from + u + v, from + v].map(xyz));
            normals.extend([xyz(facing); 4]);
            triangles.extend([[k, k + 1, k + 2], [k, k + 2, k + 3]]);
        }
    }
    let feet = [Vec3::ZERO, ways[0], ways[1], ways[0] + ways[1]];
    let edges = feet.map(|p| [p, p + ways[2]].map(xyz)).to_vec();
    Bar {
        points,
        normals,
        triangles,
        edges,
    }
}

impl Bar {
    fn shape(&self) -> Shape<'_, [f64; 3]> {
        Shape {
            points: &self.points,
            normals: &self.normals,
            triangles: &self.triangles,
            lines: self.edges.iter().map(AsRef::as_ref).collect(),
        }
    }
}

fn near(a: Point3, b: Point3, by: f64, what: &str) {
    assert!((a - b).length() < by, "{what}: {a:?} against {b:?}");
}

/// The drawing's corners are the map's images, its triangles face the way their normals say and
/// close up round the volume, and each long edge ends at the images of its ends.
fn drawn_as_mapped(name: &str, map: &dyn SpaceMap, drawn: &Drawn, volume: f64) {
    let k = Kernel::default();
    for i in 0..200_u32 {
        let f = |k: f64| (f64::from(i) * k).fract();
        let [x, y, z] = SIZE;
        // Past the bar at both ends too.
        let p = Point3::new(f(0.618) * x, f(0.755) * y, f(0.57) * 1.5 * z - 0.25 * z);
        near(drawn.point(p), map.map_point(&k, p).unwrap(), 1e-7, name);
    }
    let (bar, mut six, mut lines, mut n) = (bar(), 0.0, vec![], 0);
    drawn.draw(
        &bar.shape(),
        |t| {
            let [a, b, c] = t.map(|(p, _)| p);
            let flat = (b - a).cross(c - a);
            six += a.dot(b.cross(c));
            n += 1;
            if flat.length() > 1e-9 {
                for (_, normal) in t {
                    assert!((normal.length() - 1.0).abs() < 1e-9, "{name}");
                    let cos = normal.dot(flat) / flat.length();
                    assert!(cos > 0.9, "{name}: a normal {cos} off its triangle");
                }
            }
        },
        |a, b| lines.push([a, b]),
    );
    let v = six / 6.0;
    assert!(
        (v - volume).abs() < 4e-3 * volume,
        "{name}: {v} against {volume}, {n} triangles"
    );
    for [from, to] in &bar.edges {
        for end in [from, to] {
            let q = map
                .map_point(&k, Point3::new(end[0], end[1], end[2]))
                .unwrap();
            assert!(
                lines.iter().flatten().any(|p| (*p - q).length() < 1e-7),
                "{name}: no line ends at {q:?}"
            );
        }
    }
}

#[test]
fn slices_are_drawn_where_the_map_puts_them() {
    let [x, y, z] = SIZE;
    let whole = x * y * z;
    let (o, up) = ([x / 2.0, y / 2.0, 5.0], [0.0, 0.0, 1.0]);
    let eased = || Law::eased(Continuity::Curvature, Continuity::Tangent);
    for (name, law) in [("even", Law::even()), ("eased", eased())] {
        let twist = TwistMap::with_law(o, up, 25.0, 1.2, law).unwrap();
        drawn_as_mapped(
            &format!("{name} twist"),
            &twist,
            &twist.drawn().unwrap(),
            whole,
        );
    }
    // Even from size 1 to `k` over the 25 mm: a prismatoid between two prisms.
    let k = 0.5;
    let taper = TaperMap::new(o, up, 25.0, k).unwrap();
    let volume = x * y * (5.0 + 25.0 * (1.0 + k + k * k) / 3.0 + (z - 30.0) * k * k);
    drawn_as_mapped("taper", &taper, &taper.drawn().unwrap(), volume);
    let (one, other) = (0.6, 1.5);
    let both = TaperMap::with_law(o, up, Some([1.0, 0.0, 0.0]), 25.0, one, eased())
        .and_then(|t| t.scaled_across(other))
        .unwrap();
    let drawn = both.drawn().unwrap();
    near(
        drawn.point(Point3::new(x, y, z)),
        Point3::new(x / 2.0 * (1.0 + one), y / 2.0 * (1.0 + other), z),
        1e-9,
        "scaled each way",
    );
    // Round an axis along X, lengths kept in the bar's middle plane, so the volume stays.
    let bend = BendMap::new([0.0, y / 2.0, 20.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0], 15.0).unwrap();
    drawn_as_mapped("bend", &bend, &bend.drawn(), whole);
    let ends = [8.0, 30.0].map(|at| Limit::Point { at: [0.0, 0.0, at] });
    let bend = bend.limited(&ends).unwrap();
    drawn_as_mapped("bend between limits", &bend, &bend.drawn(), whole);
}

/// Too tight a bend, which the map refuses, is drawn with the material past the axis on it.
#[test]
fn material_past_the_bend_axis_stops_there() {
    let k = Kernel::default();
    let bend = BendMap::new([0.0; 3], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0], 4.0).unwrap();
    let p = Point3::new(1.0, 5.0, 3.0);
    assert!(bend.map_point(&k, p).is_err());
    near(
        bend.drawn().point(p),
        Point3::new(1.0, 4.0, 0.0),
        1e-9,
        "on the axis",
    );
}

/// Neighbours share their corners, each corner is the lattice's image of its place at rest, and a
/// point pushed past the others folds the material over.
#[test]
fn a_lattice_moves_the_corners_of_its_cut() {
    let k = Kernel::default();
    let bar = bar();
    let rest = LatticeMap::new([0.0; 3], SIZE, [3; 3], [4, 4, 6]).unwrap();
    let cut = rest.cut([bar.shape()], 4.0);
    let still = rest.moved(&cut);
    assert!(cut.triangles(&still).count() > 100);
    assert!(still.len() < 2 * cut.triangles(&still).count());
    let mut by = vec![[0.0; 3]; 4 * 4 * 6];
    by[(2 * 4 + 1) * 6 + 3] = [1.0, 3.0, -2.0];
    let moved = rest.displaced(&by).unwrap();
    for (from, to) in still.iter().zip(moved.moved(&cut)) {
        let p = from.point;
        near(to.point, moved.map_point(&k, p).unwrap(), 1e-9, "a corner");
        assert!(!to.folded && !from.folded);
    }
    assert!(rest.displaced(&by[1..]).is_none());
    by[0] = [60.0, 0.0, 0.0];
    let folded = rest.displaced(&by).unwrap().moved(&cut);
    assert!(folded.iter().any(|c| c.folded));
}

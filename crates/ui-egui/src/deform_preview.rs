//! The fast preview of Twist, Taper and Bend Body: the display mesh of the
//! picked bodies deformed in the frame a handle is dragged, before (and, where the kernel refuses, instead of) the solid
//! the kernel builds. The mesh is cut and mapped by the kernel
//! ([`deform_draw`](solidcraft_kernel::services::deform_draw)), by the maps it builds the solid with.
use std::sync::Arc;

use solidcraft_engine::geom::{Aabb3, Mesh};
use solidcraft_kernel::services::bend::{BendMap, BendOptions, Limit, bend_map};
use solidcraft_kernel::services::deform_draw::{Drawn, place, shape, way};
use solidcraft_kernel::services::taper::{TaperOptions, taper_map};
use solidcraft_kernel::services::twist::{Law, TwistMap};

use serde_json::{Map, Value};

use crate::{
    SolveApp,
    dialogs::Kind,
    dialogs_deform_body::{DeformBody, Op, bend_view, law, picked_bodies, range},
    gpu::GpuScene,
    preview::{Built, Colors},
    selection::SelInput,
};

/// How long the inputs stand still before the kernel builds the solid: a drag shows only the
/// fast preview, a pause in it or its end the solid.
pub(crate) const SETTLE_MS: f64 = 200.0;

/// The maps' options take a tolerance for the solid's faces; the preview fits none.
const TOLERANCE: f64 = 0.01;

/// The bend the dialog's values or picks make, if they make one.
pub(crate) fn bend(app: &SolveApp, k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> Option<BendMap> {
    let at = bend_view(app, k, inputs, extra)?.at;
    let (towards, radius) = at.axis_at()?;
    // As far as the bodies go the whole bend has no ends. Of a part of it both are given: one alone may
    // not lie on the line that stays put.
    let near = 1e-9 * (1.0 + at.ends.1 - at.ends.0);
    let whole = at.run.0 <= at.ends.0 + near && at.run.1 >= at.ends.1 - near;
    let limit = |s: f64| Limit::Point { at: (at.origin + at.along * s).into() };
    bend_map(&BendOptions {
        origin: at.origin.into(),
        normal: towards.into(),
        axis: (at.axis * at.curvature.signum()).into(),
        radius,
        limits: if whole { Vec::new() } else { vec![limit(at.run.0), limit(at.run.1)] },
        tolerance: TOLERANCE,
    })
    .ok()
}

/// The twist or taper the dialog's values make, if they make one.
pub(crate) fn drawn(app: &SolveApp, k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> Option<Drawn> {
    if k.op == Op::Bend {
        return Some(bend(app, k, inputs, extra)?.drawn());
    }
    let g = range(app, k, inputs, extra)?;
    let (origin, axis, profile) = ((g.origin + g.dir * g.start).into(), g.dir.into(), law(app, k)?);
    if k.op == Op::Twist {
        let twist = g.twist?;
        let profile = if twist.there == 0.0 { profile } else { profile.minus(Law::constant(twist.there)) };
        return TwistMap::with_law(origin, axis, g.length, twist.whole, profile).ok()?.drawn();
    }
    let [scale, other] = g.scales?;
    let direction = g.across.map(Into::into);
    let scale_across = direction.map(|_| other);
    taper_map(&TaperOptions { origin, axis, direction, scale_across, length: g.length, scale, profile, tolerance: TOLERANCE }).ok()?.drawn()
}

/// The fast preview of the open dialog, or `None` where it does not apply (another dialog, no
/// deform yet, a component placed away from the origin) and the kernel's preview serves alone.
pub(crate) fn compute(app: &SolveApp, colors: Colors) -> Option<Built> {
    let d = app.dialog.as_ref()?;
    if matches!(d.kind, Kind::LatticeBody(_)) {
        return crate::lattice_preview::compute(app, colors);
    }
    let Kind::DeformBody(k) = &d.kind else { return None };
    if let Some(path) = app.session.active_occurrence_path.as_ref() {
        // The view draws a placed component's bodies elsewhere than the model holds them.
        if app.session.occurrence_placement(path).ok()?.world != solidcraft_engine::doc::IDENTITY {
            return None;
        }
    }
    let bodies = picked_bodies(&d.inputs);
    built(app, &drawn(app, k, &d.inputs, &d.extra)?, bodies, colors)
}

fn built(app: &SolveApp, map: &Drawn, bodies: Vec<String>, colors: Colors) -> Option<Built> {
    let state = app.session.model.state();
    let mut scene = GpuScene::default();
    let (fill, edge) = (scene.color(colors.body), scene.color(colors.edge));
    let mut bounds = Aabb3::EMPTY;
    for name in &bodies {
        let mesh: Arc<Mesh> = state.body(name)?.mesh();
        let mut lines = Vec::new();
        map.draw(
            &shape(&mesh),
            |corners| {
                for (p, n) in corners.map(|(p, n)| (place(p), way(n))) {
                    bounds.add(p);
                    scene.tri(p.to_f32(), n.to_f32(), fill);
                }
            },
            |a, b| lines.push([a, b].map(place)),
        );
        for [a, b] in lines {
            scene.line(a.to_f32(), b.to_f32(), edge, 1.3, false);
        }
    }
    let mut built = Built::of_scene(scene, bounds);
    built.replaced = bodies;
    Some(built)
}

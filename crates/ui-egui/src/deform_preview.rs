//! The fast preview of Twist, Taper and Bend Body: the display mesh of the
//! picked bodies deformed in the frame a handle is dragged, before (and, where the kernel refuses, instead of) the solid
//! the kernel builds. The mesh is cut and mapped by [`cad_geom::slice_map`].
use std::sync::Arc;

use cad_geom::slice_map::{AxisMap, Profile, SliceEnd, SliceMap, deform_mesh};
use cad_values::Vec3;
use solidcraft_engine::geom::{Aabb3, Mesh};

use serde_json::{Map, Value};

use crate::{
    SolveApp,
    dialogs::Kind,
    dialogs_deform_body::{DeformBody, Op, amount, bend_frame, picked_bodies, profile, range},
    gpu::GpuScene,
    preview::{Built, Colors},
    selection::SelInput,
};

/// How long the inputs stand still before the kernel builds the solid: a drag shows only the
/// fast preview, a pause in it or its end the solid.
pub(crate) const SETTLE_MS: f64 = 200.0;

/// The twist or taper the dialog's values make, if they make one.
pub(crate) fn axis_map(app: &SolveApp, k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> Option<AxisMap> {
    let g = range(app, k, inputs, extra)?;
    let mut profile = Profile::of(profile(app, k)?)?;
    let end = if k.op == Op::Twist {
        let twist = g.twist?;
        profile = profile.less(twist.there);
        SliceEnd::Turn(twist.whole)
    } else {
        SliceEnd::Scale(amount(app, k)?, g.across.is_none())
    };
    // The way a wedge scales must be square to the axis, or there is no map; the kernel's answer says so.
    AxisMap::new((g.origin, g.dir), (g.start, g.length), g.across, end, profile)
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
    match k.op {
        Op::Bend => built(app, &bend_frame(app, k, &d.inputs, &d.extra)?, bodies, colors),
        _ => built(app, &axis_map(app, k, &d.inputs, &d.extra)?, bodies, colors),
    }
}

fn built(app: &SolveApp, map: &impl SliceMap, bodies: Vec<String>, colors: Colors) -> Option<Built> {
    let state = app.session.model.state();
    let mut scene = GpuScene::default();
    let (fill, edge) = (scene.color(colors.body), scene.color(colors.edge));
    let mut bounds = Aabb3::EMPTY;
    for name in &bodies {
        let mesh: Arc<Mesh> = state.body(name)?.mesh();
        let mut lines = Vec::new();
        deform_mesh(
            map,
            &mesh,
            |corners| {
                for (p, n) in corners {
                    let (a, b) = (bounds.min, bounds.max);
                    bounds.min = Vec3::new(a.x.min(p.x), a.y.min(p.y), a.z.min(p.z));
                    bounds.max = Vec3::new(b.x.max(p.x), b.y.max(p.y), b.z.max(p.z));
                    scene.tri(p.to_f32(), n.to_f32(), fill);
                }
            },
            |a, b| lines.push((a, b)),
        );
        for (a, b) in lines {
            scene.line(a.to_f32(), b.to_f32(), edge, 1.3, false);
        }
    }
    let mut built = Built::of_scene(scene, bounds);
    built.replaced = bodies;
    Some(built)
}

//! Twisting a solid or sheet body about an axis, between a start and an end along it.
//!
//! Ops validates the options, splits the body's faces at the planes square to the axis where
//! the twist starts and ends (the twist creases there, and each face must lie on one side:
//! [`solidcore::deform::TwistMap`]), converts through `solidcore-convert`, calls
//! [`solidcore::deform::deform_brep`] with the map, enforces the result contract via
//! [`crate::body::finish_under`] and converts the result back to a
//! [`solidcore_record::brep::Brep`]; all geometric computation lives in `solidcore`.

use solidcore::deform::twist_map::{align, station};
pub use solidcore::deform::twist_map::{box_cover, widest_across, Aligned};
use solidcore::deform::{deform_brep_naming, rigid_carry, DeformOptions};
pub use solidcore::deform::{Continuity, Law, Limit, TwistMap};
use solidcore_record::brep::Brep as Record;
use solidcore_record::brep::Surface as RecordSurface;

use crate::body::{Body, Contract};
use crate::deformed::deformed;
use crate::error::status;
use crate::history::History;
use crate::split::Tool;
use crate::{Error, Result};

/// Options for [`twist_body`].
///
/// Without `zero` the twist starts at `origin`, turns by nothing there and by `angle` at
/// `length` along the axis, as `profile` says. With `zero` it is steady: it turns by nothing at
/// `zero` and by `angle` more for each `length` along the axis (`profile` must be the even
/// law), over the whole body or between `limits` ([`TwistMap::steady`]).
#[derive(Clone, Debug, PartialEq)]
pub struct TwistOptions {
    /// The point on the axis where the twist starts; with `zero`, any point on the axis.
    pub origin: [f64; 3],
    /// The axis direction; the twist runs from `origin` this way.
    pub axis: [f64; 3],
    /// How far along the axis the twist runs, in millimetres; with `zero`, the length `angle`
    /// is turned over (the rate is `angle / length`).
    pub length: f64,
    /// The angle the end turns by, in radians, right-handed about `axis` (for the even and
    /// eased laws; a formula's angle at `u` is `angle` times its value there).
    pub angle: f64,
    /// Where a steady twist turns by nothing: a plane square to the axis, a line in such a
    /// plane, or a point it goes through. `None` for a twist that starts at `origin`.
    pub zero: Option<Limit>,
    /// Where a steady twist stops, at most two (each given as `zero` is); a side with none runs
    /// on past the body. Only with `zero`.
    pub limits: Vec<Limit>,
    /// How the angle grows along the twist: a smooth law over `u`, from 0 at the start to 1 at
    /// the end ([`Law::even`] for an even twist, [`Law::eased`] to ease either end, or a
    /// formula).
    pub profile: Law,
    /// Refitting tolerance in millimetres.
    pub tolerance: f64,
}

/// `target` (a solid or sheet B-rep record) twisted as `options` say: before the start it is
/// unchanged, between start and end each slice square to the axis turns by an angle growing
/// evenly to `angle`, and past the end it is turned rigidly by `angle`. Faces that cross the
/// start or end plane are split there.
///
/// [`Contract::Proved`] proves a closed target a valid solid facing out, and its result so too;
/// under [`Contract::Closed`] a closed target counts as a solid by its topology and the result is
/// given by the topology test alone, for a caller that checks the result itself.
///
/// # Errors
///
/// [`Error::Argument`] for invalid options, [`Error::Record`] if a record cannot be converted, the
/// split's errors, the kernel's refusal (a fit it cannot certify within the tolerance), or the
/// result contract's.
pub fn twist_body(target: &Record, options: &TwistOptions, contract: Contract) -> Result<Record> {
    twist_body_with_history(target, options, contract).map(|(record, _)| record)
}

/// [`twist_body`], with the result's history relative to `target`: each face modified from the
/// face it is, or split from it at the start or end plane, so names and attachments carry over ([`crate::deformed`]).
///
/// # Errors
/// As [`twist_body`].
pub fn twist_body_with_history(
    target: &Record,
    options: &TwistOptions,
    contract: Contract,
) -> Result<(Record, History)> {
    if !(options.tolerance.is_finite() && options.tolerance > 0.0) {
        return Err(Error::Argument);
    }
    let (body, _) = Body::from_record(target, true)?;
    let (lo, hi) = body.loose_bounds()?;
    let map = twist_map(options, box_cover(options.origin, options.axis, lo, hi))?;
    let tools = end_tools(lo, hi, &map);
    let deform_opts = DeformOptions {
        tolerance: options.tolerance,
        faces: None,
    };
    deformed("twist::body", target, &tools, contract, |k, brep| {
        deform_brep_naming(k, brep, &map, &deform_opts)
    })
}

/// The twist `options` say. A steady twist with a side unlimited runs on to `cover` there
/// (the stretch of the axis, from `options.origin`, the deformed material spans), padded so
/// its end planes stay clear of that material.
///
/// # Errors
///
/// [`Error::Argument`] for limits or an uneven law where none may be; the kernel's refusal.
#[allow(clippy::float_arithmetic)] // a pad past the material: how far it goes decides nothing
pub fn twist_map(options: &TwistOptions, cover: [f64; 2]) -> Result<TwistMap> {
    let Some(zero) = &options.zero else {
        if !options.limits.is_empty() {
            return Err(Error::Argument);
        }
        return TwistMap::with_law(
            options.origin,
            options.axis,
            options.length,
            options.angle,
            options.profile.clone(),
        )
        .map_err(status);
    };
    if options.profile != Law::even() {
        return Err(Error::Argument);
    }
    let pad = 1.0 + 1e-3 * (cover[1] - cover[0]).abs();
    TwistMap::steady(
        options.origin,
        options.axis,
        zero,
        options.angle,
        options.length,
        &options.limits,
        [cover[0] - pad, cover[1] + pad],
    )
    .map_err(status)
}

/// How far along the axis through `origin` along `axis` the plane square to it that `place` gives
/// lies: where a caller that works out a twist's own range finds a picked zero or end.
///
/// # Errors
///
/// [`Error::Refused`] for a place that is not finite or not square to the axis.
pub fn twist_station(origin: [f64; 3], axis: [f64; 3], place: &Limit) -> Result<f64> {
    station(origin, axis, place).map_err(|_| Error::Refused {
        operation: "twist",
        reason: "a picked place must be a plane or line square to the twist's axis, or a point",
    })
}

/// How far a twist about the axis through `origin` along `axis` must turn the direction `side` to
/// line it up with `line` (a point of it and its direction), and where along the axis.
///
/// # Errors
///
/// [`Error::Refused`] when one of them is not finite or runs along the axis.
pub fn twist_align(
    origin: [f64; 3],
    axis: [f64; 3],
    side: [f64; 3],
    line: ([f64; 3], [f64; 3]),
) -> Result<Aligned> {
    align(origin, axis, side, line).map_err(|_| Error::Refused {
        operation: "twist",
        reason: "the line to align to and the side aligned must not run along the twist's axis",
    })
}

/// The planes to split a body's faces at, inside the box `lo`..`hi`: the start and end planes
/// of the twist that the body reaches past on both sides ([`TwistMap::cut_planes`]); none when
/// it reaches past neither.
fn end_tools(lo: [f64; 3], hi: [f64; 3], map: &TwistMap) -> Vec<Tool> {
    map.cut_planes(lo, hi)
        .into_iter()
        .map(|p| Tool {
            surface: RecordSurface::Plane {
                origin: p.origin,
                u_axis: p.u_axis,
                v_axis: p.v_axis,
            },
            domain: [p.domain, p.domain],
        })
        .collect()
}

/// The rigid motion (a row-vector 4×4 matrix, `out = [x y z 1] · m`) that carries a body
/// through this twist without deforming it: the body is moved and turned as the twist moves
/// and turns space at `anchor`, and keeps its shape and size. With `normal` (a seat face's
/// outward normal at the anchor) the body is turned to stay seated on the deformed surface
/// ([`solidcore::deform::rigid_carry`]).
///
/// # Errors
///
/// [`Error::Argument`] for invalid options; the kernel's refusal of the anchor (not finite, a
/// normal with no length, a point where the twist squashes space flat).
pub fn twist_carry(
    options: &TwistOptions,
    anchor: [f64; 3],
    normal: Option<[f64; 3]>,
) -> Result<[[f64; 4]; 4]> {
    // A steady twist's unlimited sides run past the anchor.
    let at = options
        .zero
        .as_ref()
        .map(|_| station(options.origin, options.axis, &Limit::Point { at: anchor }))
        .transpose()
        .map_err(status)?
        .unwrap_or(0.0);
    let map = twist_map(options, [at, at])?;
    crate::session::run("twist::carry", |k| {
        rigid_carry(
            &map,
            k,
            solidcore::math::Point3::new(anchor[0], anchor[1], anchor[2]),
            normal,
        )
        .map(|t| t.m)
    })
}

#[cfg(test)]
#[path = "twist/tests.rs"]
mod tests;

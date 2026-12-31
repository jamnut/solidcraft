//! Tapering a solid or sheet body along an axis, between a start and an end along it.
//!
//! Ops validates the options, splits the body's faces at the planes square to the axis where
//! the taper starts and ends (the taper creases there, and each face must lie on one side:
//! [`solidcore::deform::TaperMap`]), converts through `solidcore-convert`, calls
//! [`solidcore::deform::deform_brep`] with the map, enforces the result contract via
//! [`crate::body::finish_under`] and converts the result back to a
//! [`solidcore_record::brep::Brep`]; all geometric computation lives in `solidcore`.

use solidcore::deform::{deform_brep_naming, rigid_carry, DeformOptions};
pub use solidcore::deform::{Continuity, Law, TaperMap};
use solidcore_record::brep::Brep as Record;
use solidcore_record::brep::Surface as RecordSurface;

use crate::body::{Body, Contract};
use crate::deformed::deformed;
use crate::error::status;
use crate::history::History;
use crate::split::Tool;
use crate::{Error, Result};

/// Options for [`taper_body`].
#[derive(Clone, Debug, PartialEq)]
pub struct TaperOptions {
    /// The point on the axis where the taper starts.
    pub origin: [f64; 3],
    /// The axis direction; the taper runs from `origin` this way.
    pub axis: [f64; 3],
    /// The one direction across the axis to scale (square to `axis`), for a wedge; `None` to
    /// scale both ways across it.
    pub direction: Option<[f64; 3]>,
    /// The end slice's size as a ratio of the start slice's the other way across the axis, square
    /// to `direction` (which it needs); `None` leaves that way as it is.
    pub scale_across: Option<f64>,
    /// How far along the axis the taper runs, in millimetres.
    pub length: f64,
    /// The end slice's size as a ratio of the start slice's (above zero; for the even and
    /// eased laws; a formula's scale at `u` is `1 + (scale - 1)` times its value there).
    pub scale: f64,
    /// How the scale changes along the taper: a smooth law over `u`, from 0 at the start to 1
    /// at the end ([`Law::even`] for an even taper, [`Law::eased`] to ease either end, or a
    /// formula).
    pub profile: Law,
    /// Refitting tolerance in millimetres.
    pub tolerance: f64,
}

/// `target` (a solid or sheet B-rep record) tapered as `options` say: before the start it is
/// unchanged, between start and end each slice square to the axis is scaled about it by a
/// factor changing from 1 to `scale`, and past the end it stays scaled by `scale`. Faces that
/// cross the start or end plane are split there.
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
pub fn taper_body(target: &Record, options: &TaperOptions, contract: Contract) -> Result<Record> {
    taper_body_with_history(target, options, contract).map(|(record, _)| record)
}

/// [`taper_body`], with the result's history relative to `target`: each face modified from the
/// face it is, or split from it at the start or end plane, so names and attachments carry over ([`crate::deformed`]).
///
/// # Errors
/// As [`taper_body`].
pub fn taper_body_with_history(
    target: &Record,
    options: &TaperOptions,
    contract: Contract,
) -> Result<(Record, History)> {
    if !(options.tolerance.is_finite() && options.tolerance > 0.0) {
        return Err(Error::Argument);
    }
    let map = taper_map(options)?;
    let tools = end_tools(target, &map)?;
    let deform_opts = DeformOptions {
        tolerance: options.tolerance,
        faces: None,
    };
    deformed("taper::body", target, &tools, contract, |k, brep| {
        deform_brep_naming(k, brep, &map, &deform_opts)
    })
}

/// The kernel's map for `options`.
///
/// # Errors
///
/// [`Error::Argument`] for a scale across without a direction; the kernel's refusal.
pub fn taper_map(options: &TaperOptions) -> Result<TaperMap> {
    let map = TaperMap::with_law(
        options.origin,
        options.axis,
        options.direction,
        options.length,
        options.scale,
        options.profile.clone(),
    )
    .map_err(status)?;
    match options.scale_across {
        None => Ok(map),
        Some(_) if options.direction.is_none() => Err(Error::Argument),
        Some(scale) => map.scaled_across(scale).map_err(status),
    }
}

/// The planes to split `target`'s faces at, the start and end planes of the taper that the
/// body reaches past on both sides ([`TaperMap::cut_planes`]); none when it reaches past
/// neither.
fn end_tools(target: &Record, map: &TaperMap) -> Result<Vec<Tool>> {
    let (body, _) = Body::from_record(target, true)?;
    let (lo, hi) = body.loose_bounds()?;
    let tools: Vec<Tool> = map
        .cut_planes(lo, hi)
        .into_iter()
        .map(|p| Tool {
            surface: RecordSurface::Plane {
                origin: p.origin,
                u_axis: p.u_axis,
                v_axis: p.v_axis,
            },
            domain: [p.domain, p.domain],
        })
        .collect();
    Ok(tools)
}

/// The rigid motion (a row-vector 4×4 matrix, `out = [x y z 1] · m`) that carries a body
/// through this taper without deforming it: the body is moved and turned as the taper moves
/// and turns space at `anchor`, and keeps its shape and size (the taper's scaling is left out).
/// With `normal` (a seat face's outward normal at the anchor) the body is turned to stay
/// seated on the tapered surface ([`solidcore::deform::rigid_carry`]).
///
/// # Errors
///
/// [`Error::Argument`] for invalid options; the kernel's refusal of the anchor (not finite, a
/// normal with no length, a point where the taper squashes space flat).
pub fn taper_carry(
    options: &TaperOptions,
    anchor: [f64; 3],
    normal: Option<[f64; 3]>,
) -> Result<[[f64; 4]; 4]> {
    let map = taper_map(options)?;
    crate::session::run("taper::carry", |k| {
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
#[path = "taper/tests.rs"]
mod tests;

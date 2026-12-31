//! Bending a solid or sheet body round an axis, keeping lengths on a neutral plane.
//!
//! Ops validates the options, splits the body's faces at the planes where a limited bend starts
//! and ends (its curvature jumps there, and each face must lie on one side:
//! [`solidcore::deform::BendMap::limited`]), converts through `solidcore-convert`, calls
//! [`solidcore::deform::bend_brep`] with a [`solidcore::deform::BendMap`], enforces the result
//! contract via [`crate::body::finish_under`] and converts the result back to a
//! [`solidcore_record::brep::Brep`]; all geometric computation lives in `solidcore`.

use solidcore::deform::{bend_brep_naming, rigid_carry, DeformOptions};
pub use solidcore::deform::{BendMap, Limit, Neutral};
use solidcore_record::brep::Brep as Record;
use solidcore_record::brep::Surface as RecordSurface;

use crate::body::{Body, Contract};
use crate::deformed::deformed;
use crate::error::status;
use crate::history::History;
use crate::split::Tool;
use crate::{Error, Result};

/// Options for [`bend_body`].
#[derive(Clone, Debug, PartialEq)]
pub struct BendOptions {
    /// A point on the neutral plane; the line through it along the axis stays put.
    pub origin: [f64; 3],
    /// The neutral plane's normal, pointing to the side the bend axis is on.
    pub normal: [f64; 3],
    /// The bend axis direction (projected into the neutral plane).
    pub axis: [f64; 3],
    /// The radius the neutral plane is wrapped to, in millimetres.
    pub radius: f64,
    /// Where the bend starts and ends along the part: none (it bends all the way), one or two
    /// ([`BendMap::limited`]). Past a limit the part runs on straight, tangent to the bend.
    pub limits: Vec<Limit>,
    /// Refitting tolerance in millimetres.
    pub tolerance: f64,
}

impl BendOptions {
    /// The options for the bend round the axis line through `axis_origin` along `axis_dir` that
    /// keeps lengths on `neutral`, refitting within `tolerance`: the radius is the axis's
    /// distance from the neutral plane and the bend goes towards the axis
    /// ([`BendMap::round_axis`]).
    ///
    /// # Errors
    ///
    /// The kernel's refusal of the axis and plane (not finite, not parallel to rounding, an axis
    /// in the plane, a neutral line along the axis).
    pub fn round_axis(
        axis_origin: [f64; 3],
        axis_dir: [f64; 3],
        neutral: Neutral,
        tolerance: f64,
    ) -> Result<Self> {
        let map = BendMap::round_axis(axis_origin, axis_dir, neutral).map_err(status)?;
        Ok(Self {
            origin: map.origin(),
            normal: map.normal(),
            axis: map.axis(),
            radius: map.radius(),
            limits: Vec::new(),
            tolerance,
        })
    }
}

/// The bend `options` say.
///
/// # Errors
///
/// The kernel's refusal of them.
pub fn bend_map(options: &BendOptions) -> Result<BendMap> {
    BendMap::new(options.origin, options.normal, options.axis, options.radius)
        .and_then(|m| m.limited(&options.limits))
        .map_err(status)
}

/// `target` (a solid or sheet B-rep record) bent as `options` say.
///
/// [`Contract::Proved`] proves a closed target a valid solid facing out, and its result so too;
/// under [`Contract::Closed`] a closed target counts as a solid by its topology and the result is
/// given by the topology test alone, for a caller that checks the result itself.
///
/// # Errors
///
/// [`Error::Argument`] for invalid options, [`Error::Record`] if a record cannot be converted, the
/// kernel's refusal (a bend tighter than the part, a part a full turn long, a fit it cannot
/// certify within the tolerance), or the result contract's.
pub fn bend_body(target: &Record, options: &BendOptions, contract: Contract) -> Result<Record> {
    bend_body_with_history(target, options, contract).map(|(record, _)| record)
}

/// [`bend_body`], with the result's history relative to `target`: each face modified from the
/// face it is, or split from it at a limit's plane, so names and attachments carry over
/// ([`crate::deformed`]).
///
/// # Errors
/// As [`bend_body`].
pub fn bend_body_with_history(
    target: &Record,
    options: &BendOptions,
    contract: Contract,
) -> Result<(Record, History)> {
    if !(options.tolerance.is_finite() && options.tolerance > 0.0) {
        return Err(Error::Argument);
    }
    let map = bend_map(options)?;
    let tools = end_tools(target, &map)?;
    let deform_opts = DeformOptions {
        tolerance: options.tolerance,
        faces: None,
    };
    deformed("bend::body", target, &tools, contract, |k, brep| {
        bend_brep_naming(k, brep, &map, &deform_opts)
    })
}

/// The planes to split `target`'s faces at: those of a limited bend's start and end that the
/// body reaches past on both sides ([`BendMap::cut_planes`]); none for a bend that bends all the
/// way.
fn end_tools(target: &Record, map: &BendMap) -> Result<Vec<Tool>> {
    if map.span() == (None, None) {
        return Ok(Vec::new());
    }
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
/// through this bend without deforming it: the body is moved and turned as the bend moves
/// and turns space at `anchor`, and keeps its shape and size. With `normal` (a seat face's
/// outward normal at the anchor) the body is turned to stay seated on the deformed surface
/// ([`solidcore::deform::rigid_carry`]).
///
/// # Errors
///
/// [`Error::Argument`] for invalid options; the kernel's refusal of the anchor (not finite, a
/// normal with no length, a point where the bend squashes space flat).
pub fn bend_carry(
    options: &BendOptions,
    anchor: [f64; 3],
    normal: Option<[f64; 3]>,
) -> Result<[[f64; 4]; 4]> {
    let map = bend_map(options)?;
    crate::session::run("bend::carry", |k| {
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
#[path = "bend/tests.rs"]
mod tests;

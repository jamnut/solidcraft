//! Bending a solid or sheet body round an axis, keeping lengths on a neutral plane.
//!
//! Ops validates the options, converts through `solidcore-convert`, calls
//! [`solidcore::deform::bend_brep`] with a [`solidcore::deform::BendMap`], enforces the result
//! contract via [`crate::body::finish_under`] and converts the result back to a
//! [`solidcore_record::brep::Brep`]; all geometric computation lives in `solidcore`.

pub use solidcore::deform::Neutral;
use solidcore::deform::{bend_brep_naming, BendMap, DeformOptions};
use solidcore_record::brep::Brep as Record;

use crate::body::Contract;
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
            tolerance,
        })
    }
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
/// face it is, so names and attachments carry over ([`crate::deformed`]).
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
    let map = BendMap::new(options.origin, options.normal, options.axis, options.radius)
        .map_err(status)?;
    let tools: Vec<Tool> = Vec::new();
    let deform_opts = DeformOptions {
        tolerance: options.tolerance,
        faces: None,
    };
    deformed("bend::body", target, &tools, contract, |k, brep| {
        bend_brep_naming(k, brep, &map, &deform_opts)
    })
}

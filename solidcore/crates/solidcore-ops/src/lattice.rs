//! Deforming a solid or sheet body by a lattice of control points round it.
//!
//! Ops builds the map ([`lattice_deform::LatticeMap`]), converts through `solidcore-convert`,
//! calls [`lattice_deform::lattice_deform_naming`], enforces the result contract and converts back; all
//! geometric computation lives in `solidcore` and `solidcore-lattice`.

pub use lattice_deform::guides::{Guide, Guides, Pivot};
use lattice_deform::lattice_deform_naming;
pub use lattice_deform::LatticeMap;
use solidcore::deform::DeformOptions;
use solidcore_record::brep::Brep as Record;

use crate::body::Contract;
use crate::deformed::deformed;
use crate::error::status;
use crate::history::History;
use crate::{Error, Result};

/// The lattice's degree along each axis: cubic, so the result bends smoothly.
pub const DEGREE: usize = 3;
/// The fewest and most points along an axis.
pub const COUNTS: std::ops::RangeInclusive<usize> = DEGREE + 1..=16;
/// How far the lattice reaches past the bodies' box on each side, as a share of its size.
const PADDING: f64 = 0.02;
/// How gradually a point's lead passes from one guide curve to another, as a share of the box's diagonal.
const BLEND: f64 = 0.03;

/// Options for [`lattice_body`].
#[derive(Clone, Debug, PartialEq)]
pub struct LatticeOptions {
    /// The least corner of the box the lattice is fitted round.
    pub min: [f64; 3],
    /// The box's greatest corner.
    pub max: [f64; 3],
    /// Points along X, Y and Z.
    pub counts: [usize; 3],
    /// The points moved from where they rest: their place in the lattice and by how much, in
    /// millimetres.
    pub moves: Vec<([usize; 3], [f64; 3])>,
    /// Curves that carry the points first; the moves then come on top.
    pub guides: Vec<Guide>,
    /// Refitting tolerance in millimetres.
    pub tolerance: f64,
}

/// The guide curves of `options`, made ready.
///
/// # Errors
/// [`Error::Argument`] for a curve that cannot guide.
pub fn lattice_guides(options: &LatticeOptions) -> Result<Guides> {
    Guides::in_box(&options.guides, options.min, options.max, BLEND).map_err(status)
}

/// The lattice `options` describe.
///
/// # Errors
/// [`Error::Argument`] for a count outside [`COUNTS`], a point outside the lattice or a move that
/// is not finite; the map's refusal.
pub fn lattice_map(options: &LatticeOptions) -> Result<LatticeMap> {
    let finite = |v: &[f64; 3]| v.iter().all(|x| x.is_finite());
    if options.counts.iter().any(|n| !COUNTS.contains(n))
        || !finite(&options.min)
        || !finite(&options.max)
    {
        return Err(Error::Argument);
    }
    let mut map = LatticeMap::around(
        options.min,
        options.max,
        PADDING,
        [DEGREE; 3],
        options.counts,
    )
    .map_err(status)?;
    if !options.guides.is_empty() {
        let guides = lattice_guides(options)?;
        map.apply(|p| guides.carry(p));
    }
    for ([i, j, k], by) in &options.moves {
        if *i >= options.counts[0]
            || *j >= options.counts[1]
            || *k >= options.counts[2]
            || !finite(by)
        {
            return Err(Error::Argument);
        }
        map.move_control_point(*i, *j, *k, *by);
    }
    Ok(map)
}

/// `target` (a solid or sheet B-rep record) deformed as the lattice's points are moved, with the
/// result's history relative to `target`: each face is the face it was.
///
/// # Errors
///
/// [`Error::Argument`] for invalid options, [`Error::Record`] if a record cannot be converted, the
/// kernel's refusal (a lattice that folds, a fit it cannot certify within the tolerance), or the
/// result contract's.
pub fn lattice_body_with_history(
    target: &Record,
    options: &LatticeOptions,
    contract: Contract,
) -> Result<(Record, History)> {
    if !(options.tolerance.is_finite() && options.tolerance > 0.0) {
        return Err(Error::Argument);
    }
    let map = lattice_map(options)?;
    let deform_opts = DeformOptions {
        tolerance: options.tolerance,
        faces: None,
    };
    deformed("lattice::body", target, &[], contract, |k, brep| {
        lattice_deform_naming(k, brep, &map, &deform_opts).map(|(b, _)| b)
    })
}

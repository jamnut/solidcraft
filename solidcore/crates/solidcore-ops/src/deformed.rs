//! A body deformed in space (bent, twisted, tapered) with the history of its faces and edges:
//! every face of the result is its operand face mapped, or a piece of one where the deformation
//! first split it at a plane, so names, attachments and picks made on the operand carry over.
//!
//! The history is read from the kernel's own identities ([`crate::history`]): the operand's
//! faces and edges are tagged, the split and the deformation's copy carry the tags, and the
//! result is read for them. Nothing is measured or sampled.

use solidcore::deform::DeformFailure;
use solidcore::error::EntityRef;
use solidcore::{Brep, Kernel};
use solidcore_record::brep::Brep as Record;

use crate::body::{finish_under, Body, Contract, Expect};
use crate::error::status;
use crate::error::Deformed;
use crate::history::{recorded_into, History, Made};
use crate::session::run_on;
use crate::split::{split_faces, Tool};
use crate::{Error, Result};

/// `target` with its faces split by `tools` (none: no split), deformed by `deform` (a kernel
/// call making the deformed copy of the B-rep it is given), the result held to `contract`, and
/// the result's history relative to `target`: each face modified from the operand face it is, or
/// split from it when the tools cut that face.
///
/// # Errors
/// [`Error::Record`] for a record that cannot be converted; the split's errors; `deform`'s
/// refusal (its status), as [`Error::DeformFailedAt`] with a point of the face or edge it names;
/// the contract's.
pub(crate) fn deformed(
    call: &'static str,
    target: &Record,
    tools: &[Tool],
    contract: Contract,
    deform: impl FnOnce(&mut Kernel, &Brep) -> std::result::Result<Brep, DeformFailure>,
) -> Result<(Record, History)> {
    let (body, order) = Body::from_record(target, true)?;
    let all: Vec<usize> = (0..order.faces.len()).collect();
    let (made, history) = recorded_into(&body, &order, Made::Local { moved: &all }, || {
        let split = if tools.is_empty() {
            None
        } else {
            split_faces(&body, &order, &all, tools)?
        };
        let source = split.as_ref().map_or(&body, |(b, _)| b);
        let mut refusal: Option<Error> = None;
        let out = run_on(call, &[("brep", source)], |k| {
            let mut brep = source.lock();
            let expect = Expect::of_under(k, &mut brep, contract)?;
            let changed = match deform(k, &brep) {
                Ok(b) => b,
                Err(DeformFailure { error, on, at }) => {
                    let failed = status(error);
                    let part = match on {
                        Some(EntityRef::Face(_)) => Some(Deformed::Face),
                        Some(EntityRef::Edge(_)) => Some(Deformed::Edge),
                        _ => None,
                    };
                    refusal = Some(match (part, at) {
                        (Some(part), Some(at)) => Error::DeformFailedAt {
                            part,
                            at: [at.x, at.y, at.z],
                            cause: Box::new(failed),
                        },
                        _ => failed,
                    });
                    return Ok(None);
                }
            };
            drop(brep);
            match finish_under(k, changed, expect, contract)? {
                Ok((b, _)) => Ok(Some(b)),
                Err(e) => {
                    refusal = Some(e);
                    Ok(None)
                }
            }
        })?;
        if let Some(e) = refusal {
            return Err(e);
        }
        out.map(Body::new).ok_or(Error::Argument)
    })?;
    let (record, _) = made.to_record()?;
    Ok((record, history))
}

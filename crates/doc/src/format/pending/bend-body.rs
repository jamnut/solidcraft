//! `FeatureKind::BendBody` (`body.bend`): bends bodies round an axis line, keeping lengths on a
//! neutral plane parallel to that axis. It saves the bodies, the axis (`axis`), the neutral plane
//! or the sketch line that sets it (`neutral`), the references where the bend stops along the
//! part (`first_limit` and `second_limit`: each a face, plane, line or point, left out when not
//! given) and the refitting tolerance. The radius is the
//! axis's distance from the neutral plane, so it is not saved.
//!
//! A bend set by a plane on the bodies (`placed`: `amount`, an angle or a radius, `faces_second`,
//! `offset_1`..`offset_3`, `tilt_1`..`tilt_3`) saves the way the plane runs in `axis` and no
//! `neutral`: the plane is worked out from the bodies on every evaluation. A bend that bends only a
//! part of the bodies' length saves how far inside their ends it starts and ends (`range`: `start`,
//! `end`). Test builds of the deform
//! fork saved a `ring` (`position`, `distance`, `offset`, `turn`) instead, which still reads and
//! bends as it did. A bend without either reads as before, also the oldest,
//! which kept its neutral plane under `plane`.
//!
//! Older designs do not contain `BendBody` features and open unchanged. The last release opens a
//! design carrying `BendBody` with a newer-format warning, reads what it knows, and preserves the
//! unknown feature record on save (`crates/doc/src/newer_file.rs`).

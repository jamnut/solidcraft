//! `FeatureKind::BendBody` (`body.bend`): bends bodies round an axis line, keeping lengths on a
//! neutral plane parallel to that axis. It saves the bodies, the axis (`axis`), the neutral plane
//! or the sketch line that sets it (`neutral`), the references where the bend stops along the
//! part (`first_limit` and `second_limit`: each a face, plane, line or point, left out when not
//! given) and the refitting tolerance. The radius is the
//! axis's distance from the neutral plane, so it is not saved.
//!
//! Older designs do not contain `BendBody` features and open unchanged. The last release opens a
//! design carrying `BendBody` with a newer-format warning, reads what it knows, and preserves the
//! unknown feature record on save (`crates/doc/src/newer_file.rs`).

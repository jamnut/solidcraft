//! `FeatureKind::LatticeBody` (`body.lattice`): deforms bodies by a lattice of control
//! points round them. It saves the bodies, `counts` (the points along X, Y and Z, 4 to 16 each),
//! `moves` (the points moved from where they rest or where the curves take them: `at`, a point's
//! place along each direction from 0, and `by`, its displacement in millimetres), `curves` (sketch
//! curves that bend the lattice first: each a `sketch` and `curve`, a `name` of its own, the `parent` it is attached to by
//! its place in the list, and `pivots` with `at` from 0 to 1 along it, `amount` and `direction` in
//! degrees, a `hinge`'s width in millimetres, `to_start`, and where they are used `twist` in degrees and
//! `scale` with `scaled`, whether it changes the length, width and height), `selections` (groups of points kept
//! under a `name`, their `points` given like `at`; they do not change the shape) and the refitting
//! tolerance. Empty lists are left out. The lattice's box is not saved: it is fitted round the bodies
//! on every evaluation.
//!
//! Older designs do not contain `LatticeBody` features and open unchanged. The last release opens a
//! design carrying one with a newer-format warning, reads what it knows, and preserves the unknown
//! feature record on save (`crates/doc/src/newer_file.rs`).

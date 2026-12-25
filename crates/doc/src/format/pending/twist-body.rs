//! `FeatureKind::TwistBody` (`body.twist`): twists bodies about an axis, the turn growing from a
//! start point along the axis over a length. It saves the bodies, the axis, the start (a
//! distance along the axis from its origin), the length, the end's angle and the refitting
//! tolerance; `continuity`, how smoothly the twist starts and ends (`["g0", "g0"]`, an even
//! twist, is left out); and `formula`, an expression in `u` for how the angle grows instead
//! (left out when there is none).
//!
//! A steady twist saves `zero` instead of `start`: where it turns by nothing, a picked plane,
//! face, line or point (a construction reference, as a bend's limits save them). The length and
//! angle are then its rate, the angle turned over each length, and it runs over the whole body;
//! `first_limit` and `second_limit`, each left out when not set, stop it. A twist with a
//! `start` saves none of the three.
//!
//! Older designs do not contain `TwistBody` features and open unchanged. The last release opens a
//! design carrying `TwistBody` with a newer-format warning, reads what it knows, and preserves the
//! unknown feature record on save (`crates/doc/src/newer_file.rs`).

//! `FeatureKind::TwistBody` (`body.twist`): twists bodies about an axis, the turn growing from a
//! start point along the axis over a length. It saves the bodies, the axis, the start (a
//! distance along the axis from its origin), the length, the end's angle and the refitting
//! tolerance; `continuity`, how smoothly the twist starts and ends (`["g0", "g0"]`, an even
//! twist, is left out); and `formula`, an expression in `u` for how the angle grows instead
//! (left out when there is none).
//!
//! With `range` (`centred`, `start`, `end`) the feature runs from `start` inside the bodies' first
//! end along the axis to `end` inside their last, worked out from the bodies on every evaluation,
//! and its own start and length are zero and unused; when `centred`, `axis` is only the direction
//! of a line through the middle of the bodies' box. `placement` (`offset_1`,
//! `offset_2`, `offset_3`, `tilt_1`, `tilt_2`; left out when there is none) moves that line off the
//! middle, the third offset along itself, and tilts it about the point moved to. A feature without `range` reads as before.
//!
//! A steady twist saves `zero` instead of `start`: where it turns by nothing, a picked plane,
//! face, line or point (a construction reference, as a bend's limits save them). The length and
//! angle are then its rate, the angle turned over each length, and it runs over the whole body;
//! `first_limit` and `second_limit`, each left out when not set, stop it. A twist with a
//! `start` or a `range` saves none of the three.
//!
//! A twist at a rate saves `rate` beside its `range`: `per`, the length `angle` is turned over, and
//! `zero_at`, where it turns by nothing in percent of the range (left out at 0, its start), and
//! `align` (left out when there is none), the axis references `to`, a line the twist turns the bodies
//! into line with instead of by `angle`, and `side`, the direction of them it lines up. It may
//! save `zero`, a picked place that goes before `zero_at`, and `first_limit` and `second_limit`,
//! which the range is then measured from instead of the bodies' ends. A feature without `rate`
//! reads as before.
//!
//! Older designs do not contain `TwistBody` features and open unchanged. The last release opens a
//! design carrying `TwistBody` with a newer-format warning, reads what it knows, and preserves the
//! unknown feature record on save (`crates/doc/src/newer_file.rs`).

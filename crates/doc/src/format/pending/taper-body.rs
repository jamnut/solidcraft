//! `FeatureKind::TaperBody` (`body.taper`): tapers bodies along an axis, each slice square to it
//! scaled about it by a factor changing from 1 at a start point along the axis to `scale` over a
//! length. It saves the bodies, the axis, the start (a distance along the axis from its origin),
//! the length, the end's scale and the refitting tolerance; `direction`, an axis whose direction
//! is the one way across the axis to scale (left out to scale both ways); `continuity`, how
//! smoothly the taper starts and ends (`["g0", "g0"]`, an even taper, is left out); and
//! `formula`, an expression in `u` for how the scale changes instead (left out when there is
//! none).
//!
//! With `range` (`centred`, `start`, `end`) the feature runs from `start` inside the bodies' first
//! end along the axis to `end` inside their last, worked out from the bodies on every evaluation,
//! and its own start and length are zero and unused; when `centred`, `axis` is only the direction
//! of a line through the middle of the bodies' box. `placement` (`offset_1`,
//! `offset_2`, `offset_3`, `tilt_1`, `tilt_2`; left out when there is none) moves that line off the
//! middle, the third offset along itself, and tilts it about the point moved to. A feature without `range` reads as before.
//!
//! Older designs do not contain `TaperBody` features and open unchanged. The last release opens a
//! design carrying `TaperBody` with a newer-format warning, reads what it knows, and preserves the
//! unknown feature record on save (`crates/doc/src/newer_file.rs`).

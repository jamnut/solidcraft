//! `rigid` on `FeatureKind::BendBody`, `TwistBody` and `TaperBody`: the bodies the deform
//! carries along without deforming them (`RigidBody`). Each is saved as `{body, anchor?}`: the
//! body's name and, when given, the frame it follows the deformation at (an `AlignFrame`, as an
//! Align's `from_frame`: a joint origin, or a sketch point or circle centre). Without an anchor
//! the body is followed at its centre of mass. The key is left out when no body is rigid.
//!
//! Designs saved before carry no `rigid` and open unchanged: every body of the feature is
//! deformed, as before. The last release reads such a feature without its rigid bodies (serde
//! ignores the unknown key), so they stay where they were instead of riding along.

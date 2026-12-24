//! Contract for `body.twist` in `cmd/body_twist.rs`. It returns `add_feature`'s reply, a
//! [`super::features::FeatureResult`].

use schemars::JsonSchema;
use serde::Deserialize;

use super::types::{AngleExpr, LengthExpr, RevolveAxis, StringList};

/// Twist bodies about an axis, the turn growing over a length: evenly, eased at either end, or
/// as a formula in `u` says.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct TwistBodyParams {
    /// The solid or sheet bodies to twist, by name.
    pub bodies: StringList,
    /// The twist axis, a line: X, Y or Z (through the origin), a construction axis by name,
    /// `{origin?, dir}`, a line of a sketch (`{sketch, curve}`), or a straight edge of the model
    /// (`{edge: [x, y, z]}`). The twist runs along its direction.
    pub axis: RevolveAxis,
    /// Where the twist starts: the distance along the axis from its origin (a sketch line's
    /// first point; default `0 mm`).
    #[serde(default)]
    pub start: Option<LengthExpr>,
    /// How far along the axis the twist runs.
    pub length: LengthExpr,
    /// The angle the end turns by, right-handed about the axis; past the end the body turns
    /// rigidly by it.
    pub angle: AngleExpr,
    /// Refitting tolerance (length, default `0.005 mm`).
    #[serde(default)]
    pub tolerance: Option<LengthExpr>,
    /// How smoothly the twist starts: `g0` (position: an even twist, with a crease; the
    /// default), `g1` (tangent: it grows from nothing) or `g2` (curvature). Set aside by `formula`.
    #[serde(default)]
    pub start_continuity: Option<TwistEnd>,
    /// How smoothly the twist ends, as `start_continuity`.
    #[serde(default)]
    pub end_continuity: Option<TwistEnd>,
    /// How the angle grows instead, as an expression in `u` (0 where the twist starts, 1 where it
    /// ends) giving the share of `angle` turned there: `u` is the even twist, `(2*u - 1)^3` a
    /// cuff whose middle holds still and whose ends turn opposite ways. It may read parameters;
    /// only smooth functions may take `u` (sin, cos, tan, exp, ln, log, sqrt, sinh, cosh, tanh,
    /// atan, asinh, pow and `^`), and a bare number in sin, cos or tan is in degrees.
    #[serde(default)]
    pub formula: Option<String>,
    /// Bodies carried along without being deformed (Rigid): each a body's name, or `{body,
    /// anchor?}`. Each is moved and turned as the deformation moves and turns space at its anchor
    /// (a frame as Align's `from_frame` takes one; default its centre of mass), keeping its shape
    /// and size. A body is either in `bodies` or here, never both.
    #[serde(default)]
    pub rigid: Option<Vec<super::align::RigidBodyParam>>,
    /// The feature's name in the timeline.
    #[serde(default)]
    pub name: Option<String>,
    /// Bodies taking part, recorded on the feature.
    #[serde(default)]
    pub participants: Option<StringList>,
}

/// How smoothly a twist starts or ends.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(rename_all = "lowercase")]
pub enum TwistEnd {
    /// Position: the twist starts at its full rate, with a crease.
    G0,
    /// Tangent: the twist grows from nothing.
    G1,
    /// Curvature: the twist grows from nothing at no rate either.
    G2,
}

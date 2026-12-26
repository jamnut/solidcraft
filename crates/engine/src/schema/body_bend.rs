//! Contract for `body.bend` in `cmd/body_bend.rs`. It returns `add_feature`'s reply, a
//! [`super::features::FeatureResult`].

use schemars::JsonSchema;
use serde::Deserialize;

use super::types::{AngleExpr, BendNeutral, GeoRefParam, LengthExpr, RevolveAxis, StringList};

/// A bend set by a neutral plane placed on the bodies themselves: through the middle of their box,
/// moved and turned from there, and worked out again whenever they change.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct BendPlaneParams {
    /// The way the plane runs along the bodies, as `axis` takes one (only its direction counts).
    /// Left out: the longest side of their box as it is now, kept as X, Y or Z.
    #[serde(default)]
    pub direction: Option<RevolveAxis>,
    /// Which of the two directions across `direction` the plane faces before it is turned; a bend
    /// above zero goes that way. For a direction along X they are Y and Z, along Y they are Z and X,
    /// along Z they are X and Y. Left out: the one the bodies are thinnest along.
    #[serde(default)]
    pub facing: Option<PlaneFacing>,
    /// The turn from where the bend starts to where it ends: 0 bends nothing, below zero bends the other
    /// way, and a full turn is refused. Give this or `radius`.
    #[serde(default)]
    pub angle: Option<AngleExpr>,
    /// Instead of `angle`: the plane's radius once bent; below zero bends the other way.
    #[serde(default)]
    pub radius: Option<LengthExpr>,
    /// The point of the plane that stays put, from the bodies' middle: how far along the first
    /// direction across (default 0).
    #[serde(default)]
    pub offset_1: Option<LengthExpr>,
    /// How far along the second (default 0).
    #[serde(default)]
    pub offset_2: Option<LengthExpr>,
    /// How far along `direction` (default 0).
    #[serde(default)]
    pub offset_3: Option<LengthExpr>,
    /// The plane's turn about the first direction at that point, made last (default 0).
    #[serde(default)]
    pub tilt_1: Option<AngleExpr>,
    /// Its turn about the second, made after `tilt_3` (default 0).
    #[serde(default)]
    pub tilt_2: Option<AngleExpr>,
    /// Its turn about `direction`, made first (default 0).
    #[serde(default)]
    pub tilt_3: Option<AngleExpr>,
}

/// The part of the bodies a bend bends; past its ends they run on straight, tangent to the bend.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct BendRangeParams {
    /// How far inside the bodies' first end along the neutral plane it starts (default `0 mm`).
    #[serde(default)]
    pub start: Option<LengthExpr>,
    /// How far inside the bodies' last end it ends (default `0 mm`).
    #[serde(default)]
    pub end: Option<LengthExpr>,
}

/// One of the two directions across a bend's own.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(rename_all = "lowercase")]
pub enum PlaneFacing {
    /// The first of the two.
    First,
    /// The second.
    Second,
}

/// Bend bodies round an axis line, keeping lengths on a neutral plane parallel to it. The radius
/// is the axis's distance from the neutral plane, and the bend goes towards the axis. Give either
/// `axis` and `neutral`, or `plane`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct BendBodyParams {
    /// The solid or sheet bodies to bend, by name.
    pub bodies: StringList,
    /// The bend axis line: X, Y or Z, a construction axis by name, `{origin, dir}`, an edge
    /// (`{edge: [x, y, z]}`, straight or round), a cylinder, cone or torus face
    /// (`{face: [x, y, z]}`), or a curve of a sketch (`{curve, sketch}`: a circle or arc gives
    /// its axis, its radius unused; a line gives itself).
    #[serde(default)]
    pub axis: Option<RevolveAxis>,
    /// The neutral plane, whose lengths are kept; it must be parallel to the axis: an origin
    /// plane, a construction plane, an explicit plane, a picked planar face (`{face: [x, y, z]}`),
    /// or a line of a sketch (`{curve, sketch}`: the plane through it along the axis).
    #[serde(default)]
    pub neutral: Option<BendNeutral>,
    /// The bend set by a plane on the bodies instead of by an axis and a neutral plane.
    #[serde(default)]
    pub plane: Option<BendPlaneParams>,
    /// Bends only a part of the bodies' length. With `axis` and `neutral`, the axis must lie over that
    /// part; with `plane`, the straight part its point is in stays put.
    #[serde(default)]
    pub range: Option<BendRangeParams>,
    /// Where the bend stops along the part, square to the way the part runs round the bend: a
    /// flat face or a plane, a line in such a plane (an edge, a sketch line or an axis), or a
    /// point it goes through (a vertex, a sketch point, a construction point or
    /// `{point: [x, y, z]}`). Past a limit the part runs on straight, tangent to the bend. With
    /// one limit (either one) the bend runs from it towards the line it leaves in place and on
    /// past it; with both, between them, in either order. Default: none, the bend runs all the
    /// way. Only with `axis` and `neutral`, and not with `range`.
    #[serde(default)]
    pub first_limit: Option<GeoRefParam>,
    /// The other place the bend stops, as `first_limit`.
    #[serde(default)]
    pub second_limit: Option<GeoRefParam>,
    /// Refitting tolerance (length, default `0.005 mm`).
    #[serde(default)]
    pub tolerance: Option<LengthExpr>,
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

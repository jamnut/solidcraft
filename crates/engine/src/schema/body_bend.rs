//! Contract for `body.bend` in `cmd/body_bend.rs`. It returns `add_feature`'s reply, a
//! [`super::features::FeatureResult`].

use schemars::JsonSchema;
use serde::Deserialize;

use super::types::{BendNeutral, GeoRefParam, LengthExpr, RevolveAxis, StringList};

/// Bend bodies round an axis line, keeping lengths on a neutral plane parallel to it. The radius
/// is the axis's distance from the neutral plane, and the bend goes towards the axis.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct BendBodyParams {
    /// The solid or sheet bodies to bend, by name.
    pub bodies: StringList,
    /// The bend axis line: X, Y or Z, a construction axis by name, `{origin, dir}`, an edge
    /// (`{edge: [x, y, z]}`, straight or round), a cylinder, cone or torus face
    /// (`{face: [x, y, z]}`), or a curve of a sketch (`{curve, sketch}`: a circle or arc gives
    /// its axis, its radius unused; a line gives itself).
    pub axis: RevolveAxis,
    /// The neutral plane, whose lengths are kept; it must be parallel to the axis: an origin
    /// plane, a construction plane, an explicit plane, a picked planar face (`{face: [x, y, z]}`),
    /// or a line of a sketch (`{curve, sketch}`: the plane through it along the axis).
    pub neutral: BendNeutral,
    /// Where the bend stops along the part, square to the way the part runs round the bend: a
    /// flat face or a plane, a line in such a plane (an edge, a sketch line or an axis), or a
    /// point it goes through (a vertex, a sketch point, a construction point or
    /// `{point: [x, y, z]}`). Past a limit the part runs on straight, tangent to the bend. With
    /// one limit (either one) the bend runs from it towards the line it leaves in place and on
    /// past it; with both, between them, in either order. Default: none, the bend runs all the
    /// way.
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

//! Contract for `body.lattice` in `cmd/body_lattice.rs`. It returns `add_feature`'s reply, a
//! [`super::features::FeatureResult`].

use schemars::JsonSchema;
use serde::Deserialize;

use super::types::{LengthExpr, SketchRef, StringList};

/// Deform bodies by moving points of a lattice fitted round them; the bodies follow smoothly.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct LatticeBodyParams {
    /// The solid or sheet bodies to deform, by name: one lattice round all of them.
    pub bodies: StringList,
    /// The lattice's points along X, Y and Z, 4 to 16 each. It is fitted round the bodies' box and
    /// follows it.
    pub counts: [u32; 3],
    /// The points moved from where they rest.
    #[serde(default)]
    pub moves: Vec<LatticeMoveParams>,
    /// Sketch curves that bend the lattice before its points are moved.
    #[serde(default)]
    pub curves: Vec<LatticeCurveParams>,
    /// Groups of points kept under a name, to pick again later. They do not change the shape.
    #[serde(default)]
    pub selections: Vec<LatticeSelectionParams>,
    /// Refitting tolerance (length, default `0.01 mm`).
    #[serde(default)]
    pub tolerance: Option<LengthExpr>,
    /// The feature's name in the timeline.
    #[serde(default)]
    pub name: Option<String>,
    /// Bodies taking part, recorded on the feature.
    #[serde(default)]
    pub participants: Option<StringList>,
}

/// An open sketch curve that bends what lies round it.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct LatticeCurveParams {
    /// The sketch, by name or id.
    pub sketch: SketchRef,
    /// The curve's id in it.
    pub curve: String,
    /// A name of its own, unlike the others'.
    #[serde(default)]
    pub name: Option<String>,
    /// The place in the list, from 0, of the curve it is attached to and rides on.
    #[serde(default)]
    pub parent: Option<u32>,
    #[serde(default)]
    pub pivots: Vec<LatticePivotParams>,
}

/// Where a guide curve bends.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct LatticePivotParams {
    /// Its place, 0 at the curve's start (where it is attached) and 1 at its end.
    pub at: f64,
    /// The whole turn, in degrees.
    pub amount: f64,
    /// How far the part is twisted round the curve in all, in degrees.
    #[serde(default)]
    pub twist: f64,
    /// The scale the part reaches, 0.05 to 20 (default 1). It grows along the curve as the turn does.
    #[serde(default)]
    pub scale: Option<f64>,
    /// Whether `scale` changes the length along the curve, the width sideways in the sketch plane and
    /// the height up from it (default `[false, true, true]`).
    #[serde(default)]
    pub scaled: Option<[bool; 3]>,
    /// Which way, in degrees: 0 up from the sketch plane, 90 sideways in it.
    #[serde(default)]
    pub direction: f64,
    /// The width a hinge turns in, in millimetres. Without it the turn grows to the curve's end.
    #[serde(default)]
    pub hinge: Option<f64>,
    /// Turn the part before the pivot, not the one after it.
    #[serde(default)]
    pub to_start: bool,
}

/// A named group of the lattice's points.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct LatticeSelectionParams {
    /// Its name, unlike the others'.
    pub name: String,
    /// The points' places along X, Y and Z, counted from 0.
    pub points: Vec<[u32; 3]>,
}

/// One moved point of the lattice.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct LatticeMoveParams {
    /// Its place along X, Y and Z, counted from 0.
    pub at: [u32; 3],
    /// By how much it is moved, in millimetres.
    pub by: [f64; 3],
}

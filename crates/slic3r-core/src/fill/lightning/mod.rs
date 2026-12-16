//! Port of libslic3r/Fill/Lightning/{Generator,Layer,TreeNode,DistanceField}.{hpp,cpp}
//! (OrcaSlicer v2.3.2), themselves derived from CuraEngine.
//!
//! Lightning infill is a whole-object algorithm, not a per-layer pattern. The
//! generator walks the object **top down**, and the shape of the forest at layer
//! *n* depends on every layer above it:
//!
//! | upstream | module |
//! |---|---|
//! | `TreeNode.{hpp,cpp}` | [`tree_node`] |
//! | `DistanceField.{hpp,cpp}` | [`distance_field`] |
//! | `Layer.{hpp,cpp}` | [`layer`] |
//! | `Generator.{hpp,cpp}` | [`generator`] |
//!
//! * [`generator::Generator`] computes the internal overhang each layer has to
//!   support (`generateInitialInternalOverhangs`) and grows the forest
//!   (`generateTrees`);
//! * [`distance_field::DistanceField`] is the supporting-radius field the trees
//!   are grown against, seeded by sampling that overhang;
//! * [`layer::Layer`] grows and reconnects one layer's trees and turns them into
//!   polylines for [`super::fill_lightning::Filler`].
//!
//! # Boundary with `PrintObject`
//!
//! `Generator`'s upstream constructor takes a `const PrintObject&`.
//! `PrintObject.cpp` is out of this module's scope, so the constructor is split
//! into [`generator::GeneratorParams::from_config`] (the config half) and
//! [`generator::Generator::new`] (the geometry half, taking the per-layer
//! `stInternal` + `stInternalVoid` fill surfaces). The exact call
//! `PrintObject::prepare_lightning_infill_data()` has to make is written out in
//! [`generator`]'s module doc. Until that call exists,
//! [`super::fill_lightning::Filler::generator`] is `None` and the pattern emits
//! nothing.
//!
//! # Not ported
//!
//! * `Generator::generateTreesforSupport` and its constructor: BBS's reuse of the
//!   generator for support material, reached only from `support/**`.
//! * `Node::draw_tree` and the `LIGHTNING_*_DEBUG_OUTPUT` SVG helpers.
//! * The `#if 0` `moveInside` in `Layer.cpp` and the `#if 0` second
//!   `DistanceField::update`.
//!
//! # Deviation
//!
//! `Node::convertToPolylines` picks the branch that continues the long line with
//! `rand()`. See [`tree_node`]'s module doc.

pub mod distance_field;
pub mod generator;
pub mod layer;
pub mod tree_node;

#[cfg(test)]
mod tests;

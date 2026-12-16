//! Port of `libslic3r/Support/**` (OrcaSlicer v2.3.2): the support material
//! generators.
//!
//! Upstream files and their Rust modules:
//!
//! | upstream | here |
//! |---|---|
//! | `Support/SupportParameters.hpp` | [`support_parameters`] |
//! | `Support/SupportLayer.hpp` | [`support_layer`] (the `SupportGeneratorLayer` scratch type; the printable `SupportLayer` lives in [`crate::layer`]) |
//! | `Support/SupportCommon.{hpp,cpp}` | [`support_common`] |
//! | `Support/SupportMaterial.{hpp,cpp}` | [`support_material`] |
//! | `Support/TreeModelVolumes.{hpp,cpp}` | [`tree_model_volumes`] |
//! | `Support/TreeSupportCommon.hpp` | [`tree_support_common`] |
//! | `Support/TreeSupport3D.{hpp,cpp}` | [`tree_support_3d`] |
//! | `Support/TreeSupport.{hpp,cpp}` | [`tree_support`] (the BBS non-organic tree styles) |
//! | `MinimumSpanningTree.{hpp,cpp}` | [`minimum_spanning_tree`] (a crate-root file upstream; only [`tree_support`] uses it) |
//! | `Support/SupportSpotsGenerator.{hpp,cpp}` | [`support_spots_generator`] (only `Params`, `ExtrusionLine` and `estimate_malformations` are live upstream; the rest of that file is commented out) |
//!
//! # Ownership model
//!
//! Upstream's support generators pass raw pointers around freely:
//! `SupportGeneratorLayer*` is allocated from a `deque` pool
//! (`SupportGeneratorLayerStorage`), the resulting `SupportGeneratorLayersPtr`
//! vectors alias into that pool, and layers cross-link each other.
//!
//! Here the same shape is expressed as an **index arena**:
//!
//! * [`support_layer::SupportGeneratorLayerStorage`] owns
//!   `Vec<SupportGeneratorLayer>` and hands out
//!   [`support_layer::SupportGeneratorLayerId`] (a newtype over `usize`).
//!   Allocation only appends, so an id stays valid for the whole generation run
//!   — exactly the guarantee upstream's `deque` gives.
//! * `SupportGeneratorLayersPtr` becomes
//!   [`support_layer::SupportGeneratorLayerIds`] = `Vec<Option<SupportGeneratorLayerId>>`
//!   where upstream stores `nullptr` holes (`bottom_contacts` slots, the
//!   `layer_support_areas` pairing), and a plain `Vec<SupportGeneratorLayerId>`
//!   where upstream compacts the nulls out.
//! * Sorting a `SupportGeneratorLayersPtr` by `print_z` (upstream
//!   `std::sort(..., [](auto *l1, auto *l2){ return l1->print_z < l2->print_z; })`)
//!   becomes a sort of the id vector with the storage passed in as the
//!   comparator's context; see [`support_layer::sort_layers_by_print_z`]. The
//!   comparator is a strict `<` on `print_z` only.
//! * Where such a sort is upstream's unstable `std::sort` *and* the tie can
//!   reach the output, it uses [`crate::algorithm::msvc_sort`] rather than
//!   Rust's stable `sort_by`, so the ties fall as in the Windows build of
//!   OrcaSlicer 2.3.2 that the corpus was captured from. That is the case for
//!   `merge_contact_layers` (SupportMaterial.cpp:1981), the `extremes` sort
//!   (SupportMaterial.cpp:2785), `contours_simplified`'s line starts
//!   (SupportMaterial.cpp:249) and [`support_layer::sort_layers_slot_order`]
//!   (SupportCommon.cpp:1345). Where upstream is `std::stable_sort`, a stable
//!   sort is the faithful choice and is what is used - see
//!   [`support_layer::stable_sort_layers_slot_order`]
//!   (SupportCommon.cpp:1808) and the layer-height sort in
//!   `generate_support_toolpaths` (SupportCommon.cpp:1536).
//!
//! The read-only context upstream reaches through `object->print()->config()`
//! and friends is bundled into [`support_parameters::SupportContext`], following
//! the same "no back-pointers, config arrives explicitly" rule that
//! [`crate::layer`] documents.
//!
//! # Not ported
//!
//! * All `#ifdef SLIC3R_DEBUG` / `export_*_to_svg` output.
//! * The GUI-only progress / `throw_if_canceled` plumbing.

pub mod agg_rasterizer;
pub mod minimum_spanning_tree;
pub mod support_common;
pub mod support_layer;
pub mod support_material;
pub mod support_parameters;
pub mod support_spots_generator;
pub mod tree_model_volumes;
pub mod tree_support;
pub mod tree_support_3d;
pub mod tree_support_common;

pub use support_layer::{
    SupportGeneratorLayer, SupportGeneratorLayerId, SupportGeneratorLayerStorage, SupportGeneratorLayerType,
};
pub use support_parameters::{SupportContext, SupportParameters};

#[cfg(test)]
mod tests;

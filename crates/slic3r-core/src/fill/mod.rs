//! Port of libslic3r/Fill/ (OrcaSlicer v2.3.2): the infill generators.
//!
//! One upstream file per module, named after it in snake_case. The upstream
//! `Fill/Fill.cpp` driver — the one that turns a [`crate::layer::Layer`]'s
//! surfaces into infill extrusions — therefore lives in [`fill`], i.e.
//! `crate::fill::fill`, mirroring `Fill/Fill.cpp`.
//!
//! # Map
//!
//! | upstream | module |
//! |---|---|
//! | `FillBase.{hpp,cpp}` | [`fill_base`] |
//! | `Fill.{hpp,cpp}` | [`fill`] |
//! | `FillRectilinear.{hpp,cpp}` | [`fill_rectilinear`] |
//! | `FillConcentric.{hpp,cpp}` | [`fill_concentric`] |
//! | `FillConcentricInternal.{hpp,cpp}` | [`fill_concentric_internal`] |
//! | `FillHoneycomb.{hpp,cpp}` | [`fill_honeycomb`] |
//! | `Fill3DHoneycomb.{hpp,cpp}` | [`fill_3d_honeycomb`] |
//! | `FillGyroid.{hpp,cpp}` | [`fill_gyroid`] |
//! | `FillPlanePath.{hpp,cpp}` | [`fill_plane_path`] |
//! | `FillLine.{hpp,cpp}` | [`fill_line`] |
//! | `FillCrossHatch.{hpp,cpp}` | [`fill_cross_hatch`] |
//! | `FillTpmsD.{hpp,cpp}` | [`fill_tpms_d`] |
//! | `FillTpmsFK.{hpp,cpp}` | [`fill_tpms_fk`] |
//! | `FillAdaptive.{hpp,cpp}` | [`fill_adaptive`] |
//! | `FillLightning.{hpp,cpp}` | [`fill_lightning`] |
//! | `Lightning/*` | [`lightning`] |
//!
//! `mt19937_64` is not an upstream file; it is the `std::mt19937_64` the
//! rectilinear jitter draws from, reproduced bit-for-bit so that the "random"
//! pattern shifts match OrcaSlicer's.
//!
//! # Lints
//!
//! Two clippy lints are switched off for this whole subtree, because obeying
//! them would mean rewriting index arithmetic that has to stay recognisable
//! against the C++:
//!
//! * `needless_range_loop` / `needless_range_loop`-adjacent index loops. The
//!   sweep and the connector walk `for (size_t i = seg1; i < seg2; ++ i)` over
//!   *wrapping* ranges, over two vectors at once, and over vectors they mutate
//!   as they go; `.iter().enumerate()` either does not express that or forces a
//!   borrow split that changes the order of the reads. Where the loop really is
//!   a plain iteration, it is written as one.
//! * `if_same_then_else`. `FillRectilinear`'s intersection walk has arms whose
//!   *bodies* coincide but whose *conditions* are the upstream decision tree
//!   (`ty != InnerHigh` vs "the next intersection is an InnerLow"). Collapsing
//!   them would delete the structure a reader needs in order to diff this
//!   against `FillRectilinear.cpp`.
#![allow(clippy::needless_range_loop)]
#![allow(clippy::if_same_then_else)]

pub mod fill_base;
pub mod mt19937_64;

pub mod fill_3d_honeycomb;
pub mod fill_adaptive;
pub mod fill_concentric;
pub mod fill_concentric_internal;
pub mod fill_cross_hatch;
pub mod fill_gyroid;
pub mod fill_honeycomb;
pub mod fill_lightning;
pub mod fill_line;
pub mod fill_plane_path;
pub mod fill_rectilinear;
pub mod fill_tpms_d;
pub mod fill_tpms_fk;
pub mod lightning;
pub mod marching_squares;
pub mod variable_width;

#[allow(clippy::module_inception)]
pub mod fill;

pub use fill::{group_fills, make_fill, FillContext, SurfaceFill, SurfaceFillParams};
pub use fill_base::{
    adjust_solid_spacing, new_from_type, use_bridge_flow, Fill, FillBase, FillParams, InfillFailedException,
    LockRegionParam,
};

#[cfg(test)]
pub(crate) mod test_util;
#[cfg(test)]
mod tests;
// Named `test_*` deliberately: `tools/coverage_diff.py` drops test functions
// by module-path segment (`tests?` / `test_*` / `proptest`), and a module
// called `tests_fill_base` slips through the filter and reads as a file the
// tests reach and no slice does -- which is exactly what that gate fails on.
#[cfg(test)]
mod test_fill_base;

//! Port of libslic3r/Algorithm/ (OrcaSlicer v2.3.2).
//!
//! One module per upstream file:
//! - [`region_expansion`] — `Algorithm/RegionExpansion.{hpp,cpp}`
//! - [`line_split`] — `Algorithm/LineSplit.{hpp,cpp}`
//! - [`msvc_sort`] — not a libslic3r file: `std::sort` as MSVC STL implements it,
//!   for sites whose tie order must match the Windows build of OrcaSlicer

pub mod line_split;
pub mod msvc_sort;
pub mod region_expansion;

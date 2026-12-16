//! Rust port of admesh (GPL-2.0-or-later) as vendored in
//! `deps_src/admesh/` of OrcaSlicer (third_party/OrcaSlicer at v2.3.2).
//!
//! One upstream file, one module:
//!
//! | upstream        | module      | contents                                                     |
//! |-----------------|-------------|--------------------------------------------------------------|
//! | `stl.h`         | [`stl`]     | data model (`Vertex`, `Facet`, `Neighbors`, `Stats`, `StlFile`, `IndexedTriangleSet`), inline helpers, `stl_transform` / `its_transform` |
//! | `stlinit.cpp`   | [`stlinit`] | `stl_open` (binary + ASCII), `stl_read`, `stl_allocate`, `stl_facet_stats` |
//! | `stl_io.cpp`    | [`stl_io`]  | `stl_stats_out`, `stl_write_ascii`, `stl_write_binary`, debug printers, quad/dxf writers |
//! | `connect.cpp`   | [`connect`] | edge hash table, `stl_check_facets_exact/nearby`, `stl_remove_unconnected_facets`, `stl_fill_holes`, `stl_add_facet` |
//! | `normals.cpp`   | [`normals`] | `stl_fix_normal_directions`, `stl_fix_normal_values`, `stl_reverse_all_facets` |
//! | `shared.cpp`    | [`shared`]  | `stl_generate_shared_vertices`, `its_write_obj/off/vrml`, `stl_validate` |
//! | `util.cpp`      | [`util`]    | `stl_verify_neighbors`, translate/scale/rotate/mirror, `stl_get_size`, volume, `stl_repair` |
//!
//! This is a leaf crate: it does not depend on `slic3r-core`. Everything upstream exposes as
//! a free `stl_*(stl_file*)` function is a method on [`StlFile`] here (the `stl_` prefix is
//! dropped); `its_*` functions are methods on [`IndexedTriangleSet`].
//!
//! Not ported: big-endian byte swapping (`stl_internal_reverse_quads`; the Rust reader and
//! writer are explicitly little-endian on every host), `stl_file::mw_data` and the MakerWorld
//! `MW` marker parsing of the ASCII `solid` line (Bambu network feature, only feeds the
//! progress callback), and `BOOST_LOG_TRIVIAL` diagnostics (dropped, or turned into
//! `Err` values where upstream also returns `false`).

pub mod connect;
pub mod normals;
pub mod shared;
pub mod stl;
pub mod stl_io;
pub mod stlinit;
pub mod util;

pub use stl::{
    stl_calculate_normal, stl_normalize_vector, FaceProperty, FaceType, Facet, IndexedTriangleSet,
    Matrix3x3d, Matrix4x4d, Neighbors, Normal, Quaternionf, Stats, StlFile, StlType, TriangleVertexIndices,
    Vertex, ASCII_LINES_PER_FACET, HEADER_SIZE, LABEL_SIZE, NUM_FACET_SIZE, SIZEOF_STL_FACET,
    STL_MIN_FILE_SIZE,
};
pub use stlinit::ProgressFn;
pub use util::{get_area, EdgeMismatch, RepairOptions};

/// Errors of the admesh port. Upstream reports these through `BOOST_LOG_TRIVIAL(error)`
/// and a `false` return value.
#[derive(Debug, thiserror::Error)]
pub enum AdmeshError {
    #[error("{0}")]
    Io(#[from] std::io::Error),
    /// `stl_open_count_facets: Couldn't open <file> for reading`.
    #[error("stl_open_count_facets: Couldn't open {0} for reading")]
    Open(String),
    /// `stl_open_count_facets: The input is an empty file`.
    #[error("stl_open_count_facets: The input is an empty file: {0}")]
    Empty(String),
    /// `stl_open_count_facets: The file has the wrong size`.
    #[error("stl_open_count_facets: The file {0} has the wrong size.")]
    WrongSize(String),
    /// Short read of a binary facet record.
    #[error("stl_read: unexpected end of binary STL data at facet {0}")]
    ShortRead(u32),
    /// `Something is syntactically very wrong with this ASCII STL!`
    #[error("Something is syntactically very wrong with this ASCII STL! (facet {0})")]
    Syntax(u32),
    /// The progress callback asked to cancel.
    #[error("stl_read: cancelled by progress callback")]
    Cancelled,
}

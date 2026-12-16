//! Port of `src/libslic3r/Format/` (OrcaSlicer v2.3.2): readers and writers for the
//! model file formats the headless pipeline accepts.
//!
//! One upstream file, one module — see each module's own doc comment for what it covers and
//! what it deliberately leaves out.
//!
//! | upstream                          | module   | status                                    |
//! |-----------------------------------|----------|-------------------------------------------|
//! | `objparser.hpp` / `objparser.cpp` | [`obj`]  | ported (OBJ/MTL tokenizer)                |
//! | `OBJ.hpp` / `OBJ.cpp`             | [`obj`]  | ported (geometry only, no `ObjInfo` colours) |
//! | `STL.hpp` / `STL.cpp`             | [`stl`]  | ported                                    |
//! | `3mf.hpp` / `3mf.cpp`             | [`threemf`] | partial: read-only, PrusaSlicer 3MFs only |
//! | `bbs_3mf.hpp` / `bbs_3mf.cpp`     | [`bbs_3mf`] | partial: read-only, the BBS project container |
//!
//! `Model::read_from_archive` (`Model.cpp:385-396`) routes a `.3mf` to [`threemf`] only when
//! `PrusaFileParser::check_3mf_from_prusa` says PrusaSlicer wrote it, and everything else —
//! i.e. every OrcaSlicer or Bambu Studio project — to [`bbs_3mf`]. `docs/PROJECT_3MF.md` is
//! the audit of what the two containers carry and what is read. That is the routing the
//! pipeline takes for a `.3mf` input, so an uploaded PrusaSlicer project is read by the
//! reader written for it.
//!
//! `archive` is the one module here that is **not** a port: it is the zip hardening both
//! 3MF readers go through, because this engine is fed files by strangers.
//!
//! Not ported yet:
//! * amf: `AMF.cpp`
//! * svg: `svg.cpp`
//! * `ZipperArchiveImport.cpp`
//!
//! Out of scope entirely: `SL1.cpp` (SLA), `STEP.cpp` (OpenCASCADE dependency) and
//! `ModelIO.mm` (macOS GUI import).

pub(crate) mod archive;

pub mod obj;

pub mod stl;

pub mod bbs_3mf;

pub mod threemf;

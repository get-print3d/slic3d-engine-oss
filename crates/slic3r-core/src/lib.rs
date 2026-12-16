//! `slic3r-core`: a Rust port of libslic3r as shipped in OrcaSlicer
//! (reference tree: `third_party/OrcaSlicer/src/libslic3r` at tag v2.3.2).
//!
//! # Layout
//!
//! Module names mirror the upstream file names one-to-one so that a reader can
//! diff a Rust module against its C++ origin. Each module's doc comment names
//! the upstream file(s) it was ported from. Only the headless FDM pipeline is
//! in scope (no SLA, GUI, arrangement, emboss, cut, measure, or MMU painting).
//!
//! Dependency order (lowest first):
//!
//! 1. `libslic3r`  constants and scaled-coordinate helpers
//! 2. geometry: `point`, `line`, `multipoint`, `polygon`, `polyline`,
//!    `expolygon`, `bounding_box`, `geometry`, `clipper_utils`, `edge_grid`
//! 3. print primitives: `surface`, `surface_collection`, `flow`,
//!    `extrusion_entity`, `extrusion_entity_collection`
//! 4. mesh: `triangle_mesh`, `triangle_mesh_slicer`, `slicing`
//! 5. config: `config`, `print_config`
//! 6. model and formats: `model`, `format`
//! 7. print objects: `print`, `print_object`, `print_region`, `layer`,
//!    `layer_region`
//! 8. toolpath generation: `perimeter_generator`, `arachne`, `fill`, `support`,
//!    `brim`, `elephant_foot_compensation`, `shortest_path`
//! 9. output: `gcode` (writer, export, processor/time estimation)
//! 10. `pipeline` glue equivalent to the C++ `LibSlic3rBackend`
//!
//! Port status per module is tracked in `docs/LEDGER.md`.

#![allow(clippy::too_many_arguments)]
#![allow(clippy::type_complexity)]
#![allow(dead_code)]

pub mod libslic3r;

// 2. geometry
pub mod aabb_tree_lines;
pub mod algorithm;
pub mod bounding_box;
pub mod clipper_utils;
pub mod edge_grid;
pub mod expolygon;
pub mod geometry;
pub mod line;
pub mod multipoint;
pub mod mutable_polygon;
pub mod point;
pub mod polygon;
pub mod polyline;

// 3. print primitives
pub mod extrusion_entity;
pub mod extrusion_entity_collection;
pub mod extrusion_role;
pub mod flow;
pub mod surface;
pub mod surface_collection;

// 4. mesh
pub mod slicing;
pub mod triangle_mesh;
pub mod triangle_mesh_slicer;
pub mod triangle_selector;

// 5. config
pub mod config;
pub mod print_config;

// 6. model and file formats
pub mod format;
pub mod material_type;
pub mod model;

// 7. print objects
pub mod bridge_detector;
pub mod layer;
pub mod layer_region;
pub mod print;
pub mod print_object;
pub mod print_region;

// 8. toolpath generation
pub mod arachne;
pub mod brim;
pub mod elephant_foot_compensation;
pub mod fill;
pub mod flush_vol_calc;
pub mod flush_vol_predictor;
pub mod perimeter_generator;
pub mod shortest_path;
pub mod support;

// 9. output
pub mod gcode;
pub mod placeholder_parser;

// 10. glue
pub mod pipeline;

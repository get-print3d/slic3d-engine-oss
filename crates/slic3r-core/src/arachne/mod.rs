//! Port of libslic3r/Arachne/ (OrcaSlicer v2.3.2): the variable-width wall
//! generator, "libArachne".
//!
//! Entry point: [`wall_tool_paths::WallToolPaths`]. Give it the region outline
//! and the bead widths, call `generate()`, and get back one
//! [`extrusion_line::VariableWidthLines`] per inset plus the inner contour that
//! the infill should be clipped to.
//!
//! # Graph representation
//!
//! This is the one deliberate structural departure from upstream and it runs
//! through the whole subsystem.
//!
//! Upstream's `SkeletalTrapezoidationGraph` is an intrusive half-edge graph:
//! `std::list<STHalfEdge> edges; std::list<STHalfEdgeNode> nodes;` with raw
//! pointers between them (`edge->twin`, `edge->next`, `edge->prev`,
//! `edge->from`, `edge->to`, `node->incident_edge`). Every traversal is a
//! pointer chase, and the code relies on `std::list` never invalidating a
//! pointer across `emplace_front`, `emplace_back` or `erase`.
//!
//! Rust cannot express that graph with references, so this port uses an arena:
//!
//! * [`graph::SkeletalTrapezoidationGraph`] owns a `ListArena<Edge>` and a
//!   `ListArena<Node>` (see [`list_arena`]).
//! * Pointers become [`graph::EdgeId`] / [`graph::NodeId`] newtypes over the
//!   arena index; a null pointer becomes `Option<EdgeId>` / `Option<NodeId>`.
//! * `edge->twin->next` becomes `graph.next(graph.twin(e))`, and the many
//!   `for (edge = edge->twin->next; edge != start; ...)` rotations around a node
//!   become manual loops that read the same fields in the same order.
//!
//! [`list_arena::ListArena`] is not a plain `Vec`: it keeps the `std::list`
//! order (which is *not* the allocation order, because upstream mixes
//! `emplace_front` and `emplace_back`) and it lets a forward traversal observe
//! elements appended during that traversal, both of which the algorithm depends
//! on. Erased slots are tombstoned and never reused, so an id stays meaningful.
//!
//! Because the borrow checker will not allow `&mut Edge` and `&mut Node` at the
//! same time out of one graph, the ported code reads scalar fields out of the
//! arena, computes, and writes them back, instead of holding long-lived
//! references. That is a mechanical change only; the sequence of reads and
//! writes is upstream's.
//!
//! The per-edge and per-node side tables that upstream hangs off
//! `std::shared_ptr`/`std::weak_ptr` (`transitions`, `transition_ends`,
//! `extrusion_junctions`, `beading`) become `Option<usize>` handles into
//! `Vec`s owned by [`skeletal_trapezoidation::SkeletalTrapezoidation`], which is
//! the same "the owner keeps the storage alive, the graph only refers to it"
//! arrangement upstream gets from `ptr_vector_t`.
//!
//! # Voronoi backend
//!
//! `SkeletalTrapezoidation::constructFromPolygons` needs a Voronoi diagram of
//! the input segments. Upstream uses `boost::polygon`; this crate uses the
//! `boostvoronoi` crate through [`crate::geometry::voronoi`], which is a port of
//! the same sweepline and produces the same topology and `source_index`
//! numbering. See that module for what is and is not carried over (the
//! CGAL-backed diagram repair pass is not).
//!
//! # Not ported
//!
//! * `utils/HalfEdge.hpp`, `utils/HalfEdgeNode.hpp`, `utils/HalfEdgeGraph.hpp`
//!   -- the generic base templates; their contents are folded into
//!   [`graph`] since the arena representation has no use for the indirection.
//! * `WallToolPaths::getRegionOrder` is ported, but the `ExtrusionLineSet`
//!   `boost::hash` specialisation becomes a `HashSet` of `(usize, usize)` index
//!   pairs, since Rust has no stable address to hash.
//! * The `ARACHNE_DEBUG` / `ARACHNE_DEBUG_VORONOI` /
//!   `ARACHNE_STITCH_PATCH_DEBUG` SVG dumps.
//! * The `extrusion_paths_append` helpers at the bottom of `ExtrusionLine.cpp`;
//!   they need `libslic3r/VariableWidth.cpp`, which is a separate module.

pub mod beading_strategy;
pub mod extrusion_junction;
pub mod extrusion_line;
pub mod graph;
pub mod linear_alg_2d;
pub mod list_arena;
pub mod polygons_point_index;
pub mod polyline_stitcher;
pub mod skeletal_trapezoidation;
pub mod sparse_grid;
pub mod wall_tool_paths;

pub use extrusion_junction::{ExtrusionJunction, ExtrusionJunctions, LineJunctions};
pub use extrusion_line::{ExtrusionLine, VariableWidthLines};
pub use skeletal_trapezoidation::SkeletalTrapezoidation;
pub use wall_tool_paths::{WallToolPaths, WallToolPathsParams};

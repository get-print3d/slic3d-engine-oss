//! Port of libslic3r/Geometry/VoronoiOffset.{hpp,cpp} (OrcaSlicer v2.3.2),
//! restricted to the inside/outside classification that
//! [`crate::geometry::medial_axis`] needs.
//!
//! # What is ported
//!
//! * `VertexCategory` / `EdgeCategory` / `CellCategory` and their accessors.
//! * `reset_inside_outside_annotations`.
//! * `annotate_inside_outside` -- the whole classification pass, including the
//!   two "on contour" pre-passes, the segment-site sweep, the one-round
//!   expansion over point-point edges and the final cell seed fill.
//! * `detail::vertex_equal_to_point`, `detail::dist_to_site`, `detail::on_site`,
//!   `contour_point`, `vertex_point`.
//! * `signed_vertex_distances`.
//!
//! # What is not ported, and why
//!
//! * `offset()` (both overloads, the `Polygons` extraction by traversing the
//!   diagram), `edge_offset_contour_intersections`, `skeleton_edges_rough` and
//!   the `detail::` helpers that only they use
//!   (`first_circle_segment_intersection_parameter`,
//!   `point_point_equal_distance_points`, `point_segment_equal_distance_points`,
//!   `line_point_equal_distance_points`, `try_to_reduce_dr_dl_range`). Nothing on
//!   the FDM toolpath path calls them: upstream reaches `offset()` only from
//!   `tests/libslic3r/test_voronoi.cpp` and from the (unported) SLA/GUI
//!   experiments, and `MedialAxis` uses only `annotate_inside_outside`. They are
//!   left for whoever ports Voronoi-based offsetting proper.
//! * `dump_voronoi_to_svg` and the whole `namespace debug` block --
//!   `VORONOI_DEBUG_OUT` / `SLIC3R_DEBUG` only. Its `assert`s are reproduced as
//!   `debug_assert!`s inline where they are cheap, and
//!   [`verify_twin_halfedges_successive`] is kept because the whole port depends
//!   on the invariant it checks.
//! * `VoronoiUtilsCgal::is_voronoi_diagram_planar_intersection` -- CGAL-only,
//!   already documented as skipped in [`crate::geometry::voronoi`].
//!
//! # Structural difference from upstream
//!
//! boost::polygon stores the classification in a mutable `color()` word on each
//! Voronoi vertex, edge and cell. The `boostvoronoi` crate has colors too, but
//! they are behind `&mut` accessors on the diagram, and
//! [`crate::geometry::voronoi::VoronoiDiagram`] hands out shared references only.
//! The annotations therefore live in a side table, [`Annotations`], indexed by
//! the same `usize` element ids. Reads that upstream spells
//! `vertex_category(v)` become `annotations.vertex_category(v)`; everything else
//! is unchanged.

use crate::geometry::voronoi::{CellIdx, EdgeIdx, VertexIdx, VoronoiDiagram};
use crate::line::Line;
use crate::point::{cross2, Point, Vec2d};

use boostvoronoi::diagram as bvd;

// ---------------------------------------------------------------------------
// Categories
// ---------------------------------------------------------------------------

/// `Voronoi::VertexCategory`: "color" stored inside the boost::polygon Voronoi
/// vertex.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VertexCategory {
    /// Voronoi vertex is on the input contour.
    OnContour,
    /// Vertex is inside the CCW input contour, holes are respected.
    Inside,
    /// Vertex is outside the CCW input contour, holes are respected.
    Outside,
    /// Not known yet.
    Unknown,
}

/// `Voronoi::EdgeCategory`: the Voronoi edge as represented by boost::polygon is
/// really a half-edge; the half-edges are classified by their target vertex
/// (`VD::edge_type::vertex1()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EdgeCategory {
    /// This half-edge points onto the contour, its `vertex1()` is `OnContour`.
    PointsToContour,
    /// This half-edge points inside, its `vertex1()` is `Inside`.
    PointsInside,
    /// This half-edge points outside, its `vertex1()` is `Outside`.
    PointsOutside,
    /// Not known yet.
    Unknown,
}

/// `Voronoi::CellCategory`: "color" stored inside the boost::polygon Voronoi
/// cell.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CellCategory {
    /// This Voronoi cell is split by an input segment into two halves, one
    /// inside, the other outside.
    Boundary,
    /// This Voronoi cell is completely inside.
    Inside,
    /// This Voronoi cell is completely outside.
    Outside,
    /// Not known yet.
    Unknown,
}

/// The side table replacing boost::polygon's mutable `color()` words; see the
/// module docs.
///
/// `reset_inside_outside_annotations(vd)` is [`Annotations::new`]: upstream's
/// reset writes `Unknown` everywhere, which is exactly this constructor.
#[derive(Debug, Clone)]
pub struct Annotations {
    vertices: Vec<VertexCategory>,
    edges: Vec<EdgeCategory>,
    cells: Vec<CellCategory>,
}

impl Annotations {
    /// `Voronoi::reset_inside_outside_annotations(vd)`.
    pub fn new(vd: &VoronoiDiagram) -> Self {
        Annotations {
            vertices: vec![VertexCategory::Unknown; vd.num_vertices()],
            edges: vec![EdgeCategory::Unknown; vd.num_edges()],
            cells: vec![CellCategory::Unknown; vd.num_cells()],
        }
    }

    /// `Voronoi::vertex_category(v)`.
    #[inline]
    pub fn vertex_category(&self, v: VertexIdx) -> VertexCategory {
        self.vertices[v]
    }

    /// `Voronoi::edge_category(e)`.
    #[inline]
    pub fn edge_category(&self, e: EdgeIdx) -> EdgeCategory {
        self.edges[e]
    }

    /// `Voronoi::cell_category(c)`.
    #[inline]
    pub fn cell_category(&self, c: CellIdx) -> CellCategory {
        self.cells[c]
    }

    /// `annotate_inside_outside`'s local `annotate_vertex` lambda, asserts
    /// included.
    fn annotate_vertex(&mut self, vertex: VertexIdx, new_vertex_category: VertexCategory) {
        debug_assert!(
            self.vertices[vertex] == VertexCategory::Unknown || self.vertices[vertex] == new_vertex_category
        );
        debug_assert!(new_vertex_category != VertexCategory::Unknown);
        self.vertices[vertex] = new_vertex_category;
    }

    /// `annotate_inside_outside`'s local `annotate_edge` lambda. The upstream
    /// `vertex0`/`vertex1` assertions are checked by the callers, which have the
    /// diagram at hand.
    fn annotate_edge(&mut self, edge: EdgeIdx, new_edge_category: EdgeCategory) {
        debug_assert!(self.edges[edge] == EdgeCategory::Unknown || self.edges[edge] == new_edge_category);
        debug_assert!(new_edge_category != EdgeCategory::Unknown);
        self.edges[edge] = new_edge_category;
    }

    /// `annotate_inside_outside`'s local `annotate_cell` lambda: the first time a
    /// cell is marked outside and the other time inside (or the reverse) it
    /// becomes `Boundary`. Returns true if the stored category changed.
    fn annotate_cell(&mut self, cell: CellIdx, new_cell_category: CellCategory) -> bool {
        let cc = self.cells[cell];
        debug_assert!(new_cell_category != CellCategory::Unknown);
        let mut new_cell_category = new_cell_category;
        match cc {
            // Old category unknown, just write the new category.
            CellCategory::Unknown => {}
            CellCategory::Outside => {
                if new_cell_category == CellCategory::Inside {
                    new_cell_category = CellCategory::Boundary;
                }
            }
            CellCategory::Inside => {
                if new_cell_category == CellCategory::Outside {
                    new_cell_category = CellCategory::Boundary;
                }
            }
            CellCategory::Boundary => return false,
        }
        if cc != new_cell_category {
            self.cells[cell] = new_cell_category;
            return true;
        }
        false
    }
}

// ---------------------------------------------------------------------------
// Small helpers (upstream: free functions in VoronoiOffset.hpp, detail:: in .cpp)
// ---------------------------------------------------------------------------

/// `Voronoi::contour_point(cell, line)`.
#[inline]
pub fn contour_point_of_line(vd: &VoronoiDiagram, cell: CellIdx, line: &Line) -> Point {
    if vd.cell_source_category(cell) == bvd::SourceCategory::SegmentStart {
        line.a
    } else {
        line.b
    }
}

/// `Voronoi::contour_point(cell, lines)`.
#[inline]
pub fn contour_point(vd: &VoronoiDiagram, cell: CellIdx, lines: &[Line]) -> Point {
    contour_point_of_line(vd, cell, &lines[vd.cell_source_index(cell)])
}

/// `Voronoi::vertex_point(v)`: the Voronoi vertex as a `Vec2d`, *without* any
/// rounding.
///
/// Deliberately distinct from `VoronoiDiagram::vertex_to_point`, which rounds to
/// the nearest integer (that is Arachne's `VoronoiUtils::to_point`).
#[inline]
pub fn vertex_point(vd: &VoronoiDiagram, v: VertexIdx) -> Vec2d {
    let (x, y) = vd.vertex_xy(v);
    Vec2d::new(x, y)
}

/// `boost::polygon::detail::ulp_comparison<double>` with
/// `voronoi_diagram_traits<double>::vertex_equality_predicate_type::ULPS` = 128,
/// the predicate boost uses to decide that two Voronoi vertices coincide.
///
/// Upstream quirk, preserved: `detail::vertex_equal_to_point` compares a
/// `double` Voronoi coordinate against an exact `coord_t` contour coordinate
/// with this 128-ULP window rather than with an absolute epsilon, because the
/// Voronoi generator itself merges vertices with the same predicate. An absolute
/// epsilon would classify differently near the origin and far from it.
fn ulp_equal(a: f64, b: f64, max_ulps: u64) -> bool {
    // Reinterpret double bits as a 64 bit "signed" integer, mapping -0.0 onto 0.
    let mut ll_a = a.to_bits();
    let mut ll_b = b.to_bits();
    if ll_a < 0x8000_0000_0000_0000u64 {
        ll_a = 0x8000_0000_0000_0000u64 - ll_a;
    }
    if ll_b < 0x8000_0000_0000_0000u64 {
        ll_b = 0x8000_0000_0000_0000u64 - ll_b;
    }
    if ll_a > ll_b {
        ll_a - ll_b <= max_ulps
    } else {
        ll_b - ll_a <= max_ulps
    }
}

/// `boost::polygon::voronoi_diagram_traits<double>::vertex_equality_predicate_type::ULPS`.
const VERTEX_EQUALITY_ULPS: u64 = 128;

/// `detail::vertex_equal_to_point(vertex, ipt)`: a `double` vertex equal to a
/// `coord_t` point after conversion to `double`.
#[inline]
pub fn vertex_equal_to_point(vertex: Vec2d, ipt: Point) -> bool {
    ulp_equal(vertex.x, ipt.x as f64, VERTEX_EQUALITY_ULPS)
        && ulp_equal(vertex.y, ipt.y as f64, VERTEX_EQUALITY_ULPS)
}

/// `detail::dist_to_site(lines, cell, point)`: distance from `point` to the
/// Voronoi site of `cell` -- the source point for a point cell, the foot point
/// on the source segment for a segment cell.
pub fn dist_to_site(vd: &VoronoiDiagram, cell: CellIdx, lines: &[Line], point: Vec2d) -> f64 {
    let line = &lines[vd.cell_source_index(cell)];
    if vd.cell_contains_point(cell) {
        let p = contour_point_of_line(vd, cell, line);
        (Vec2d::new(p.x as f64, p.y as f64) - point).norm()
    } else {
        // Geometry::foot_pt(line.a, line.b - line.a, point).
        let a = Vec2d::new(line.a.x as f64, line.a.y as f64);
        let v = Vec2d::new((line.b.x - line.a.x) as f64, (line.b.y - line.a.y) as f64);
        let l2 = v.squared_norm();
        let foot = if l2 == 0. {
            a
        } else {
            a + v * (v.dot(point - a) / l2)
        };
        (foot - point).norm()
    }
}

/// `detail::on_site(lines, cell, pt)`: is `pt` one of the end points of the
/// cell's source segment (or the cell's source point)?
pub fn on_site(vd: &VoronoiDiagram, cell: CellIdx, lines: &[Line], pt: Vec2d) -> bool {
    let line = &lines[vd.cell_source_index(cell)];
    if vd.cell_contains_point(cell) {
        vertex_equal_to_point(pt, contour_point_of_line(vd, cell, line))
    } else {
        debug_assert!(!(vertex_equal_to_point(pt, line.a) && vertex_equal_to_point(pt, line.b)));
        vertex_equal_to_point(pt, line.a) || vertex_equal_to_point(pt, line.b)
    }
}

/// `edge->is_linear()`.
///
/// The `boostvoronoi` wrapper does not expose the stored `is_linear` bit, but
/// boost::polygon derives it from the two sites when the edge is created:
/// `is_linear_edge(s1, s2) = ! is_primary_edge(s1, s2) || ! (s1.is_segment() ^
/// s2.is_segment())`, and both inputs of that expression are reachable through
/// the wrapper (`edge_is_primary`, `cell_contains_segment`). Recomputing it here
/// keeps `geometry/voronoi.rs` untouched.
#[inline]
pub fn edge_is_linear(vd: &VoronoiDiagram, edge: EdgeIdx) -> bool {
    !vd.edge_is_primary(edge)
        || vd.cell_contains_segment(vd.edge_cell(edge))
            == vd.cell_contains_segment(vd.edge_cell(vd.edge_twin(edge)))
}

/// `edge->is_curved()`: a parabolic arc, i.e. a primary point-segment bisector.
#[inline]
pub fn edge_is_curved(vd: &VoronoiDiagram, edge: EdgeIdx) -> bool {
    !edge_is_linear(vd, edge)
}

/// `edge->rot_next()`.
///
/// boost::polygon defines `rot_next() { return prev_->twin(); }`; the
/// `boostvoronoi` wrapper exposes `prev` and `twin` but not the composition, so
/// it is spelled out here. It walks the edges emanating from `edge->vertex0()`
/// in counter-clockwise order.
#[inline]
pub fn rot_next(vd: &VoronoiDiagram, edge: EdgeIdx) -> EdgeIdx {
    vd.edge_twin(vd.edge_prev(edge))
}

/// `edge->rot_prev()`, i.e. boost's `twin_->next()`.
#[inline]
pub fn rot_prev(vd: &VoronoiDiagram, edge: EdgeIdx) -> EdgeIdx {
    vd.edge_next(vd.edge_twin(edge))
}

/// `debug::verify_twin_halfedges_successive(vd, lines)`, kept out of the debug
/// block because two whole modules depend on the invariant.
///
/// boost::polygon allocates Voronoi half-edges in twin pairs and never
/// reorders them, so `twin(2k) == 2k + 1` and `twin(2k + 1) == 2k`.
/// `MedialAxis` relies on it twice: it indexes its per-edge annotations by
/// `edge_id / 2` and it iterates the undirected edges with `edge += 2`. The
/// `boostvoronoi` crate keeps the same allocation scheme -- its `finish()`
/// compacts degenerate edges two at a time and re-links the twins -- so the
/// invariant carries over, but it is worth an assertion.
pub fn verify_twin_halfedges_successive(vd: &VoronoiDiagram) -> bool {
    if vd.num_edges() % 2 != 0 {
        return false;
    }
    (0..vd.num_edges()).all(|e| vd.edge_twin(e) == e ^ 1)
}

// ---------------------------------------------------------------------------
// annotate_inside_outside
// ---------------------------------------------------------------------------

/// `Voronoi::annotate_inside_outside(vd, lines)`.
///
/// Assigns a category to every Voronoi vertex, edge and cell, saying whether it
/// is inside or outside the (counter-clockwise, holes clockwise) input polygons
/// given by `lines`.
///
/// Returns the side table instead of colouring `vd` in place; see the module
/// docs.
pub fn annotate_inside_outside(vd: &VoronoiDiagram, lines: &[Line]) -> Annotations {
    debug_assert!(verify_twin_halfedges_successive(vd));

    let mut ann = Annotations::new(vd);

    // The next loop is supposed to annotate the "on input contour" vertices, but
    // due to merging very close Voronoi vertices together by the boost::polygon
    // Voronoi generator the condition may not always be met. It should be safe
    // to mark all Voronoi vertices very close to the input contour as on
    // contour.
    for edge in 0..vd.num_edges() {
        if let Some(v) = vd.edge_vertex0(edge) {
            let on_contour = on_site(vd, vd.edge_cell(edge), lines, vertex_point(vd, v));
            debug_assert_eq!(
                on_contour,
                on_site(vd, vd.edge_cell(vd.edge_twin(edge)), lines, vertex_point(vd, v))
            );
            if on_contour {
                ann.annotate_vertex(v, VertexCategory::OnContour);
            }
        }
    }

    // One side of a secondary edge is always on the source contour. Mark these
    // vertices as OnContour. See the comment at the loop before, the condition
    // may not always be met.
    for edge in 0..vd.num_edges() {
        if vd.edge_is_secondary(edge) {
            if let Some(v0) = vd.edge_vertex0(edge) {
                debug_assert!(edge_is_linear(vd, edge));
                let cell = vd.edge_cell(edge);
                let twin_cell = vd.edge_cell(vd.edge_twin(edge));
                debug_assert!(vd.cell_contains_point(cell) != vd.cell_contains_point(twin_cell));
                // The point associated with the point site shall be equal with
                // one vertex of this Voronoi edge.
                let pt_on_contour = if vd.cell_contains_point(cell) {
                    contour_point(vd, cell, lines)
                } else {
                    contour_point(vd, twin_cell, lines)
                };
                let on_contour = |v: VertexIdx| vertex_equal_to_point(vertex_point(vd, v), pt_on_contour);
                match vd.edge_vertex1(edge) {
                    None => {
                        debug_assert!(on_contour(v0));
                        ann.annotate_vertex(v0, VertexCategory::OnContour);
                    }
                    Some(v1) => {
                        // Only one of the two vertices may lie on the input contour.
                        debug_assert!(
                            ann.vertex_category(v0) != VertexCategory::OnContour
                                || ann.vertex_category(v1) != VertexCategory::OnContour
                        );
                        debug_assert!(!(on_contour(v0) && on_contour(v1)));
                        if on_contour(v0) {
                            ann.annotate_vertex(v0, VertexCategory::OnContour);
                        } else {
                            debug_assert!(on_contour(v1));
                            ann.annotate_vertex(v1, VertexCategory::OnContour);
                        }
                    }
                }
            }
        }
    }

    for edge in 0..vd.num_edges() {
        let twin = vd.edge_twin(edge);
        if vd.edge_vertex1(edge).is_none() {
            // Infinite Voronoi edge separating two Point sites or a Point site
            // and a Segment site. An infinite edge is always outside and it
            // references at least one valid vertex.
            debug_assert!(vd.edge_is_infinite(edge));
            debug_assert!(edge_is_linear(vd, edge));
            let v0 = match vd.edge_vertex0(edge) {
                Some(v0) => v0,
                // Upstream asserts vertex0() != nullptr here. A doubly infinite
                // edge exists only for a degenerate (single site) input, which
                // MedialAxis never produces; skip rather than panic.
                None => continue,
            };
            let mut cell = vd.edge_cell(edge);
            let mut cell2 = vd.edge_cell(twin);
            let is_secondary = vd.edge_is_secondary(edge);
            // A Point-Segment secondary Voronoi edge touches the input contour,
            // a Point-Point Voronoi edge does not.
            debug_assert!(if is_secondary {
                vd.cell_contains_segment(cell) != vd.cell_contains_segment(cell2)
            } else {
                vd.cell_contains_point(cell) == vd.cell_contains_point(cell2)
            });
            ann.annotate_edge(edge, EdgeCategory::PointsOutside);
            // The opposite edge of an infinite edge is certainly not active.
            ann.annotate_edge(
                twin,
                if is_secondary {
                    EdgeCategory::PointsToContour
                } else {
                    EdgeCategory::PointsOutside
                },
            );
            ann.annotate_vertex(
                v0,
                if is_secondary {
                    VertexCategory::OnContour
                } else {
                    VertexCategory::Outside
                },
            );
            // edge.vertex1() is null, it is implicitly outside.
            if vd.cell_contains_segment(cell) {
                std::mem::swap(&mut cell, &mut cell2);
            }
            // The state of a cell containing a boundary point is certainly outside.
            debug_assert!(vd.cell_contains_point(cell));
            ann.annotate_cell(cell, CellCategory::Outside);
            debug_assert_eq!(is_secondary, vd.cell_contains_segment(cell2));
            ann.annotate_cell(
                cell2,
                if vd.cell_contains_point(cell2) {
                    CellCategory::Outside
                } else {
                    CellCategory::Boundary
                },
            );
        } else if let Some(v0) = vd.edge_vertex0(edge) {
            debug_assert!(vd.edge_is_finite(edge));
            let mut cell = vd.edge_cell(edge);
            let mut has_line = vd.cell_contains_segment(cell);
            if !has_line {
                cell = vd.edge_cell(twin);
                has_line = vd.cell_contains_segment(cell);
            }
            // Only one of the two vertices may lie on the input contour.
            debug_assert!(
                !edge_is_linear(vd, edge)
                    || ann.vertex_category(v0) != VertexCategory::OnContour
                    || ann.vertex_category(vd.edge_vertex1(edge).unwrap()) != VertexCategory::OnContour
            );
            // Now classify the Voronoi vertices and edges as inside / outside,
            // if at least one Voronoi site is a Segment site. Inside / outside
            // classification of Point-Point Voronoi edges will be done later by
            // a propagation (seed fill).
            if has_line {
                let line = &lines[vd.cell_source_index(cell)];
                let v1 = vd
                    .edge_vertex1(edge)
                    .expect("finite Voronoi edge without vertex1");
                let cell2 = if cell == vd.edge_cell(edge) {
                    vd.edge_cell(twin)
                } else {
                    vd.edge_cell(edge)
                };
                let v0_category = ann.vertex_category(v0);
                let v1_category = ann.vertex_category(v1);
                let on_contour =
                    v0_category == VertexCategory::OnContour || v1_category == VertexCategory::OnContour;
                if on_contour && v1_category == VertexCategory::OnContour {
                    // Skip a secondary edge pointing to a contour point.
                    ann.annotate_edge(edge, EdgeCategory::PointsToContour);
                } else {
                    // v0 is certainly not on the input polygons. Is v1 inside or
                    // outside the input polygons? The Voronoi vertex coordinate
                    // is in doubles, so calculate the orientation in doubles.
                    let l0 = Vec2d::new(line.a.x as f64, line.a.y as f64);
                    let lv = Vec2d::new((line.b.x - line.a.x) as f64, (line.b.y - line.a.y) as f64);
                    let side = cross2(vertex_point(vd, v1) - l0, lv);
                    // No Voronoi edge could connect two vertices of the input polygons.
                    debug_assert!(side != 0.);
                    let vc = if side > 0. {
                        VertexCategory::Outside
                    } else {
                        VertexCategory::Inside
                    };
                    ann.annotate_vertex(v1, vc);
                    let ec = if vc == VertexCategory::Outside {
                        EdgeCategory::PointsOutside
                    } else {
                        EdgeCategory::PointsInside
                    };
                    ann.annotate_edge(edge, ec);
                    // Annotate the twin edge and its vertex. As the Voronoi edge
                    // may never cross the input contour, the twin edge and its
                    // vertex share the property of `edge`.
                    ann.annotate_vertex(v0, if on_contour { VertexCategory::OnContour } else { vc });
                    ann.annotate_edge(
                        twin,
                        if on_contour {
                            EdgeCategory::PointsToContour
                        } else {
                            ec
                        },
                    );
                    debug_assert!(vd.cell_contains_segment(cell));
                    let inside_or_outside = if vc == VertexCategory::Outside {
                        CellCategory::Outside
                    } else {
                        CellCategory::Inside
                    };
                    ann.annotate_cell(
                        cell,
                        if on_contour {
                            CellCategory::Boundary
                        } else {
                            inside_or_outside
                        },
                    );
                    ann.annotate_cell(
                        cell2,
                        if on_contour && vd.cell_contains_segment(cell2) {
                            CellCategory::Boundary
                        } else {
                            inside_or_outside
                        },
                    );
                }
            }
        }
    }

    // Now most Voronoi vertices, edges and cells are annotated, with the
    // exception of some edges separating two Point sites, their cells and
    // vertices. Perform one round of expansion marking Voronoi edges and cells
    // next to boundary cells.
    let mut cell_queue: Vec<CellIdx> = Vec::new();
    for edge in 0..vd.num_edges() {
        let twin = vd.edge_twin(edge);
        debug_assert_eq!(
            ann.edge_category(edge) == EdgeCategory::Unknown,
            ann.edge_category(twin) == EdgeCategory::Unknown
        );
        if ann.edge_category(edge) == EdgeCategory::Unknown {
            debug_assert!(vd.edge_is_finite(edge));
            let cell = vd.edge_cell(edge);
            let cell2 = vd.edge_cell(twin);
            debug_assert!(vd.cell_contains_point(cell) && vd.cell_contains_point(cell2));
            let cc = ann.cell_category(cell);
            let cc2 = ann.cell_category(cell2);
            debug_assert!(cc != CellCategory::Boundary && cc2 != CellCategory::Boundary);
            let mut cc_new = cc;
            if cc_new == CellCategory::Unknown {
                cc_new = cc2;
            } else {
                debug_assert!(cc2 == CellCategory::Unknown || cc == cc2);
            }
            let v0 = vd.edge_vertex0(edge).expect("finite edge without vertex0");
            let v1 = vd.edge_vertex1(edge).expect("finite edge without vertex1");
            if cc_new == CellCategory::Unknown {
                let vc = ann.vertex_category(v0);
                debug_assert!(vc != VertexCategory::OnContour);
                if vc != VertexCategory::Unknown {
                    cc_new = if vc == VertexCategory::Outside {
                        CellCategory::Outside
                    } else {
                        CellCategory::Inside
                    };
                }
            }
            if cc_new != CellCategory::Unknown {
                let vc = if cc_new == CellCategory::Outside {
                    VertexCategory::Outside
                } else {
                    VertexCategory::Inside
                };
                ann.annotate_vertex(v0, vc);
                ann.annotate_vertex(v1, vc);
                let ec_new = if cc_new == CellCategory::Outside {
                    EdgeCategory::PointsOutside
                } else {
                    EdgeCategory::PointsInside
                };
                ann.annotate_edge(edge, ec_new);
                ann.annotate_edge(twin, ec_new);
                if cc != cc_new {
                    ann.annotate_cell(cell, cc_new);
                    cell_queue.push(cell);
                }
                if cc2 != cc_new {
                    ann.annotate_cell(cell2, cc_new);
                    cell_queue.push(cell2);
                }
            }
        }
    }

    // Do a final seed fill over Voronoi cells and unmarked Voronoi edges.
    while let Some(cell) = cell_queue.pop() {
        let cc = ann.cell_category(cell);
        debug_assert!(cc == CellCategory::Outside || cc == CellCategory::Inside);
        let first_edge = match vd.cell_incident_edge(cell) {
            Some(e) => e,
            None => continue,
        };
        let ec_new = if cc == CellCategory::Outside {
            EdgeCategory::PointsOutside
        } else {
            EdgeCategory::PointsInside
        };
        let mut edge = first_edge;
        loop {
            if ann.edge_category(edge) == EdgeCategory::Unknown {
                let twin = vd.edge_twin(edge);
                debug_assert!(
                    vd.cell_contains_point(vd.edge_cell(edge)) && vd.cell_contains_point(vd.edge_cell(twin))
                );
                ann.annotate_edge(edge, ec_new);
                ann.annotate_edge(twin, ec_new);
                let cell2 = vd.edge_cell(twin);
                let cc2 = ann.cell_category(cell2);
                debug_assert!(cc2 == CellCategory::Unknown || cc2 == cc);
                if cc2 != cc {
                    ann.annotate_cell(cell2, cc);
                    cell_queue.push(cell2);
                }
            }
            edge = vd.edge_next(edge);
            if edge == first_edge {
                break;
            }
        }
    }

    ann
}

/// `Voronoi::signed_vertex_distances(vd, lines)`: a signed distance of every
/// Voronoi vertex from the input polygons, negative inside, positive outside.
///
/// `vd` shall already be annotated by [`annotate_inside_outside`], whose result
/// is passed in `ann` (upstream reads the annotations back off the diagram's
/// colours).
///
/// Structural difference: the wrapper has no `vertex.incident_edge()`, so the
/// starting edge of each `rot_next` fan is taken from a one-pass reverse map
/// (the lowest-numbered half-edge leaving each vertex). Upstream starts from
/// whichever incident edge boost recorded. That only changes *which* point cell
/// the loop below settles on when a vertex has several, and by the definition of
/// a Voronoi vertex every one of its sites is equidistant from it, so the
/// distance is the same either way.
pub fn signed_vertex_distances(vd: &VoronoiDiagram, lines: &[Line], ann: &Annotations) -> Vec<f64> {
    // Stand-in for `vertex.incident_edge()`.
    let mut incident: Vec<Option<EdgeIdx>> = vec![None; vd.num_vertices()];
    for e in 0..vd.num_edges() {
        if let Some(v) = vd.edge_vertex0(e) {
            if incident[v].is_none() {
                incident[v] = Some(e);
            }
        }
    }

    let mut out = vec![0.; vd.num_vertices()];
    for (v, slot) in out.iter_mut().enumerate() {
        let vc = ann.vertex_category(v);
        if vc == VertexCategory::OnContour {
            *slot = 0.;
            continue;
        }
        let Some(first_edge) = incident[v] else {
            continue;
        };
        // Walk the fan of edges around this vertex looking for a point site.
        let mut edge = first_edge;
        let mut point_cell: Option<CellIdx> = None;
        loop {
            if vd.cell_contains_point(vd.edge_cell(edge)) {
                point_cell = Some(vd.edge_cell(edge));
                break;
            }
            edge = rot_next(vd, edge);
            if edge == first_edge {
                break;
            }
        }
        let pt = vertex_point(vd, v);
        let mut dist = match point_cell {
            // Distance to a contour point.
            Some(cell) => {
                let cp = contour_point(vd, cell, lines);
                (Vec2d::new(cp.x as f64, cp.y as f64) - pt).norm()
            }
            // Project the vertex onto a contour segment.
            //
            // `Geometry::ray_point_distance` measures to the *infinite* line, not
            // to the segment, so a vertex beyond a segment's end still reports its
            // perpendicular distance. Preserved.
            None => {
                let line = &lines[vd.cell_source_index(vd.edge_cell(edge))];
                let a = Vec2d::new(line.a.x as f64, line.a.y as f64);
                let dir = Vec2d::new((line.b.x - line.a.x) as f64, (line.b.y - line.a.y) as f64);
                (crate::geometry::foot_pt_2d(a, dir, pt) - pt).norm()
            }
        };
        if vc == VertexCategory::Inside {
            dist = -dist;
        }
        *slot = dist;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::libslic3r::scale_;
    use crate::point::Point;
    use crate::polygon::Polygon;

    fn square(size: i64) -> Vec<Line> {
        let poly = Polygon::from_points(vec![
            Point::new(0, 0),
            Point::new(size, 0),
            Point::new(size, size),
            Point::new(0, size),
        ]);
        crate::polygon::to_lines(&poly)
    }

    #[test]
    fn ulp_equal_matches_boost_semantics() {
        assert!(ulp_equal(1.0, 1.0, 128));
        assert!(ulp_equal(0.0, -0.0, 128));
        // One ULP apart is equal, 200 ULPs apart is not.
        let one_ulp = f64::from_bits(1.0f64.to_bits() + 1);
        assert!(ulp_equal(1.0, one_ulp, 128));
        let far = f64::from_bits(1.0f64.to_bits() + 200);
        assert!(!ulp_equal(1.0, far, 128));
        // The window is relative, not absolute: the same 200-ULP step at 1e9 is
        // a much larger absolute difference and is still rejected.
        let big = 1.0e9f64;
        assert!(!ulp_equal(big, f64::from_bits(big.to_bits() + 200), 128));
    }

    #[test]
    fn vertex_equal_to_point_uses_the_relative_window() {
        assert!(vertex_equal_to_point(Vec2d::new(5., 7.), Point::new(5, 7)));
        assert!(!vertex_equal_to_point(Vec2d::new(5.5, 7.), Point::new(5, 7)));
    }

    #[test]
    fn twin_halfedges_are_successive() {
        let lines = square(1_000_000);
        let vd = VoronoiDiagram::from_segments(&lines).unwrap();
        assert!(
            verify_twin_halfedges_successive(&vd),
            "MedialAxis indexes its edge annotations by edge_id / 2; the twin \
             pairing must stay (2k, 2k + 1)"
        );
    }

    #[test]
    fn square_is_annotated_inside_and_outside() {
        let lines = square(1_000_000);
        let vd = VoronoiDiagram::from_segments(&lines).unwrap();
        let ann = annotate_inside_outside(&vd, &lines);

        // Nothing may stay Unknown once the seed fill is done.
        for v in 0..vd.num_vertices() {
            assert_ne!(ann.vertex_category(v), VertexCategory::Unknown, "vertex {v}");
        }
        for e in 0..vd.num_edges() {
            assert_ne!(ann.edge_category(e), EdgeCategory::Unknown, "edge {e}");
        }

        // The centre of the square is a Voronoi vertex and must be Inside.
        let mut found_center = false;
        for v in 0..vd.num_vertices() {
            let p = vertex_point(&vd, v);
            if (p.x - 500_000.).abs() < 1. && (p.y - 500_000.).abs() < 1. {
                found_center = true;
                assert_eq!(ann.vertex_category(v), VertexCategory::Inside);
            }
        }
        assert!(found_center, "the square's centre must be a Voronoi vertex");

        // The four corners lie on the contour.
        for corner in [
            Point::new(0, 0),
            Point::new(1_000_000, 0),
            Point::new(1_000_000, 1_000_000),
            Point::new(0, 1_000_000),
        ] {
            let on = (0..vd.num_vertices())
                .filter(|&v| vertex_equal_to_point(vertex_point(&vd, v), corner))
                .all(|v| ann.vertex_category(v) == VertexCategory::OnContour);
            assert!(on, "corner {corner:?} must be annotated OnContour");
        }
    }

    /// Ported from `TEST_CASE("Voronoi skeleton", "[VoronoiSkeleton]")` in
    /// `third_party/OrcaSlicer/tests/libslic3r/test_voronoi.cpp`.
    ///
    /// Upstream builds two notched polygons, calls `annotate_inside_outside`
    /// **twice** (which is the point: the pass must be idempotent, since it
    /// resets the annotations first) and then requires
    /// `skeleton_edges_rough(...)` to be non-empty.
    ///
    /// `skeleton_edges_rough` is not ported (see the module docs), so that last
    /// assertion is replaced by the equivalent property this module can check:
    /// the annotation is total, it is idempotent, and the notched interior does
    /// produce Inside vertices.
    #[test]
    fn voronoi_skeleton_upstream_case() {
        let mm = scale_(1.) as i64;
        let mut polys = vec![
            Polygon::from_points(vec![
                Point::new(0, 0),
                Point::new(1, 0),
                Point::new(1, 1),
                Point::new(2, 1),
                Point::new(2, 0),
                Point::new(3, 0),
                Point::new(3, 2),
                Point::new(0, 2),
            ]),
            Polygon::from_points(vec![
                Point::new(0, -1 - 2),
                Point::new(3, -1 - 2),
                Point::new(3, -1),
                Point::new(2, -1),
                Point::new(2, -1 - 1),
                Point::new(1, -1 - 1),
                Point::new(1, -1),
                Point::new(0, -1),
            ]),
        ];
        for p in &mut polys {
            for pt in &mut p.points {
                *pt = Point::new(pt.x * mm, pt.y * mm);
            }
        }
        let area: f64 = polys.iter().map(|p| p.area()).sum();
        assert!(area > 0.);

        let lines = crate::polygon::to_lines_polygons(&polys);
        let vd = VoronoiDiagram::from_segments(&lines).unwrap();
        let ann1 = annotate_inside_outside(&vd, &lines);
        // Upstream calls it twice in a row; the second run must agree.
        let ann2 = annotate_inside_outside(&vd, &lines);

        let mut inside = 0usize;
        for v in 0..vd.num_vertices() {
            assert_ne!(ann1.vertex_category(v), VertexCategory::Unknown);
            assert_eq!(ann1.vertex_category(v), ann2.vertex_category(v));
            if ann1.vertex_category(v) == VertexCategory::Inside {
                inside += 1;
            }
        }
        for e in 0..vd.num_edges() {
            assert_eq!(ann1.edge_category(e), ann2.edge_category(e));
        }
        for c in 0..vd.num_cells() {
            assert_eq!(ann1.cell_category(c), ann2.cell_category(c));
        }
        assert!(
            inside > 0,
            "the notched polygons must have interior Voronoi vertices"
        );
    }

    /// Ported from `TEST_CASE("Voronoi missing edges - Alessandro gapfill
    /// 12707", "[Voronoi]")`, the minimal polygon at the end of that case,
    /// including its rotation.
    ///
    /// Upstream only requires that the polygon has no self intersections and
    /// that the diagram can be constructed at all -- the case exists to
    /// reproduce a boost::polygon bug on a real gap-fill shape. Here it doubles
    /// as a robustness test for the classification: on this awkward input every
    /// element must still come out classified.
    #[test]
    fn alessandro_gapfill_12707_is_fully_classified() {
        let mut poly = Polygon::from_points(vec![
            Point::new(0, 10_000_000),
            // Upstream note: it has to be 1; a higher number, zero or -1 work.
            Point::new(700_000, 1),
            Point::new(700_000, 9_000_000),
            Point::new(9_100_000, 9_000_000),
            Point::new(9_100_000, 0),
            Point::new(10_000_000, 10_000_000),
        ]);
        // Upstream rotates the polygon by this exact angle, written as a float
        // literal in C++ (`0.18764587962597876897475f`), so the double it ends up
        // with is the f32 value widened. Reproduced with the same `as f32`.
        let a = 0.187_645_87_f32 as f64;
        let c = a.cos();
        let s = a.sin();
        for p in &mut poly.points {
            let (qx, qy) = (p.x as f64, p.y as f64);
            *p = Point::new((qx * c + qy * s + 0.5) as i64, (-qx * s + qy * c + 0.5) as i64);
        }

        let lines = crate::polygon::to_lines(&poly);
        let vd = VoronoiDiagram::from_segments(&lines).unwrap();
        let ann = annotate_inside_outside(&vd, &lines);
        for v in 0..vd.num_vertices() {
            assert_ne!(
                ann.vertex_category(v),
                VertexCategory::Unknown,
                "vertex {v} left unclassified"
            );
        }
        for e in 0..vd.num_edges() {
            assert_ne!(
                ann.edge_category(e),
                EdgeCategory::Unknown,
                "edge {e} left unclassified"
            );
        }
    }

    #[test]
    fn signed_distances_are_negative_inside() {
        let lines = square(1_000_000);
        let vd = VoronoiDiagram::from_segments(&lines).unwrap();
        let ann = annotate_inside_outside(&vd, &lines);
        let d = signed_vertex_distances(&vd, &lines, &ann);
        for (v, dv) in d.iter().enumerate() {
            let dv = *dv;
            match ann.vertex_category(v) {
                VertexCategory::Inside => assert!(dv < 0., "vertex {v} inside but d = {dv}"),
                VertexCategory::Outside => assert!(dv > 0., "vertex {v} outside but d = {dv}"),
                VertexCategory::OnContour => assert_eq!(dv, 0.),
                VertexCategory::Unknown => panic!("unclassified vertex {v}"),
            }
        }
        // The centre of the square is 500000 away from all four sides.
        let centre = (0..vd.num_vertices())
            .find(|&v| {
                let p = vertex_point(&vd, v);
                (p.x - 500_000.).abs() < 1. && (p.y - 500_000.).abs() < 1.
            })
            .unwrap();
        assert!((d[centre] + 500_000.).abs() < 1e-6);
    }
}

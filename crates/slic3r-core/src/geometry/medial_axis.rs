//! Port of libslic3r/Geometry/MedialAxis.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! Extracts the medial axis transform (MAT) of an [`ExPolygon`] from its Voronoi
//! diagram, keeping only the skeleton edges whose local cross-section width
//! falls between `min_width` and `max_width`, and returns them as
//! [`ThickPolyline`]s carrying that width at every sample.
//!
//! This is what makes thin walls and gap fill visible to the perimeter
//! generator: a feature narrower than one extrusion width has no perimeter loop
//! of its own, and is only ever emitted as a medial-axis extrusion.
//!
//! Not ported: `dump_voronoi_to_svg` and the `boost::polygon::voronoi_visual_utils`
//! copy in the same file -- both are `SLIC3R_DEBUG` only.

use crate::clipper_utils::closing_ex_expolygon_source;
use crate::expolygon::{to_lines, ExPolygon};
use crate::geometry::voronoi::{EdgeIdx, VoronoiDiagram};
use crate::geometry::voronoi_offset::{annotate_inside_outside, rot_next, Annotations, VertexCategory};
use crate::libslic3r::{scaled_epsilon, PI};
use crate::line::Line;
use crate::point::Point;
use crate::polyline::{Polyline, Polylines, ThickPolyline, ThickPolylines};

use boostvoronoi::diagram as bvd;

/// `MedialAxis::EdgeData`: annotation of one *undirected* Voronoi skeleton edge.
#[derive(Debug, Clone, Copy, Default)]
struct EdgeData {
    active: bool,
    width_start: f64,
    width_end: f64,
}

/// `Slic3r::Geometry::MedialAxis`.
pub struct MedialAxis<'a> {
    // Input.
    expolygon: &'a ExPolygon,
    lines: Vec<Line>,
    // For filtering of the skeleton edges.
    min_width: f64,
    max_width: f64,
    // Voronoi diagram; only present once `build` has constructed it.
    vd: Option<VoronoiDiagram>,
    annotations: Option<Annotations>,
    // Annotations of the VD skeleton edges, one entry per twin pair.
    edge_data: Vec<EdgeData>,
}

/// `MedialAxis::edge_data(edge)`: `(index into m_edge_data, reversed)`.
///
/// Upstream quirk, preserved: the pair index is `edge_id / 2` and the "reversed"
/// flag is `edge_id & 1`. That is only correct because boost::polygon allocates
/// Voronoi half-edges in twin pairs, so half-edge `2k` and its twin `2k + 1`
/// share one entry and the odd one is the reversed direction. The invariant is
/// asserted by
/// [`crate::geometry::voronoi_offset::verify_twin_halfedges_successive`], which
/// [`annotate_inside_outside`] checks on every call.
#[inline]
fn edge_data_index(edge: EdgeIdx) -> (usize, bool) {
    (edge / 2, (edge & 1) != 0)
}

impl<'a> MedialAxis<'a> {
    /// `MedialAxis::MedialAxis(min_width, max_width, expolygon)`.
    pub fn new(min_width: f64, max_width: f64, expolygon: &'a ExPolygon) -> Self {
        MedialAxis {
            lines: to_lines(expolygon),
            expolygon,
            min_width,
            max_width,
            vd: None,
            annotations: None,
            edge_data: Vec::new(),
        }
    }

    /// `MedialAxis::build(ThickPolylines*)`.
    pub fn build_thick(&mut self, polylines: &mut ThickPolylines) {
        let mut vd = VoronoiDiagram::from_segments(&self.lines).ok();

        // For several ExPolygons in SPE-1729, an invalid Voronoi diagram was
        // produced that wasn't fixable by rotating input data. Those ExPolygons
        // contain very thin lines and holes formed by very close (1-5nm)
        // vertices that are on the edge of our resolution. Those thin lines and
        // holes are both unprintable and cause the Voronoi diagram to be
        // invalid. So we filter out such thin lines and holes and try to compute
        // the Voronoi diagram again.
        let valid = vd.as_ref().map(|vd| vd.is_valid()).unwrap_or(false);
        if !valid {
            // `closing_ex(ExPolygons, delta)` == `offset2_ex(poly, delta, -delta,
            // DefaultJoinType = jtMiter, DefaultMiterLimit = 3)`.
            let closed = closing_ex_expolygon_source(
                std::slice::from_ref(self.expolygon),
                (2. * scaled_epsilon()) as f32,
                slic3r_clipper::JoinType::Miter,
                3.0,
            );
            self.lines = crate::expolygon::to_lines_expolygons(&closed);
            vd = VoronoiDiagram::from_segments(&self.lines).ok();
            if vd.as_ref().map(|vd| vd.is_valid()) != Some(true) {
                // Upstream logs an error here and carries on with whatever it
                // got; an unconstructible diagram simply yields no skeleton.
                if vd.is_none() {
                    return;
                }
            }
        }
        let vd = match vd {
            Some(vd) => vd,
            None => return,
        };
        if vd.num_edges() == 0 {
            return;
        }

        let annotations = annotate_inside_outside(&vd, &self.lines);
        self.vd = Some(vd);
        self.annotations = Some(annotations);

        // Collect valid edges (i.e. prune those not belonging to the MAT).
        // Note: this keeps twins, so it inserts twice the number of valid edges.
        let num_edges = self.vd.as_ref().unwrap().num_edges();
        self.edge_data = vec![EdgeData::default(); num_edges / 2];
        for edge in (0..num_edges).step_by(2) {
            let vd = self.vd.as_ref().unwrap();
            let ann = self.annotations.as_ref().unwrap();
            if vd.edge_is_primary(edge)
                && vd.edge_is_finite(edge)
                && (ann.vertex_category(vd.edge_vertex0(edge).unwrap()) == VertexCategory::Inside
                    || ann.vertex_category(vd.edge_vertex1(edge).unwrap()) == VertexCategory::Inside)
                && self.validate_edge(edge)
            {
                // Valid skeleton edge.
                self.edge_data[edge_data_index(edge).0].active = true;
            }
        }

        // Iterate through the valid edges to build polylines.
        let mut reverse_polyline = ThickPolyline::new();
        for seed_edge in (0..num_edges).step_by(2) {
            if !self.edge_data[edge_data_index(seed_edge).0].active {
                continue;
            }
            // Mark this edge as visited.
            let seed = self.edge_data[edge_data_index(seed_edge).0];
            self.edge_data[edge_data_index(seed_edge).0].active = false;

            // Start a polyline.
            let mut polyline = ThickPolyline::new();
            {
                let vd = self.vd.as_ref().unwrap();
                polyline.points.push(vd_point(vd, seed_edge, false));
                polyline.points.push(vd_point(vd, seed_edge, true));
            }
            polyline.width.push(seed.width_start);
            polyline.width.push(seed.width_end);
            // Grow the polyline in a forward direction.
            self.process_edge_neighbors(seed_edge, &mut polyline);
            debug_assert_eq!(polyline.width.len(), polyline.points.len() * 2 - 2);

            // Grow the polyline in a backward direction.
            // Upstream quirk, preserved: `reverse_polyline` is declared *outside*
            // this loop and `ThickPolyline::clear()` clears only `points` and
            // `width`, never `endpoints`. `process_edge_neighbors` only ever sets
            // `endpoints.second = true` and never clears it, so once any seed's
            // backward walk reaches a dead end the flag stays true for every
            // later seed, whose `endpoints.first` is then set from it even when
            // that walk actually stopped at a T- or star-shaped junction.
            //
            // This is stale state upstream, but it is observable: it decides
            // which polylines `ExPolygon::medial_axis` extends out to the contour
            // and, through the `length() < max_w * 2` cut-off, which of them it
            // then prunes. Resetting the flag here would silently change the
            // emitted thin walls, so it is reproduced exactly. Pinned by
            // `reverse_polyline_endpoint_flag_is_sticky` below.
            reverse_polyline.clear();
            let twin = self.vd.as_ref().unwrap().edge_twin(seed_edge);
            self.process_edge_neighbors(twin, &mut reverse_polyline);
            let mut head: Vec<Point> = reverse_polyline.points.iter().rev().copied().collect();
            head.extend(std::mem::take(&mut polyline.points));
            polyline.points = head;
            let mut head_w: Vec<f64> = reverse_polyline.width.iter().rev().copied().collect();
            head_w.extend(std::mem::take(&mut polyline.width));
            polyline.width = head_w;
            polyline.endpoints.0 = reverse_polyline.endpoints.1;
            debug_assert_eq!(polyline.width.len(), polyline.points.len() * 2 - 2);

            // Prevent loop endpoints from being extended.
            if polyline.points.first() == polyline.points.last() {
                polyline.endpoints = (false, false);
            }

            // Append polyline to result.
            polylines.push(polyline);
        }
    }

    /// `MedialAxis::build(Polylines*)`.
    pub fn build(&mut self, polylines: &mut Polylines) {
        let mut tp = ThickPolylines::new();
        self.build_thick(&mut tp);
        polylines.reserve(tp.len());
        for pl in tp {
            polylines.push(Polyline::from_points(pl.points));
        }
    }

    /// `MedialAxis::process_edge_neighbors(edge, polyline)`.
    fn process_edge_neighbors(&mut self, mut edge: EdgeIdx, polyline: &mut ThickPolyline) {
        loop {
            let vd = self.vd.as_ref().unwrap();
            // Since rot_next() works on the edge starting point but we want to
            // find neighbors on the ending point, we just swap edge with its
            // twin.
            let twin = vd.edge_twin(edge);

            // Count neighbors for this edge.
            let mut num_neighbors = 0usize;
            let mut first_neighbor: Option<EdgeIdx> = None;
            let mut neighbor = rot_next(vd, twin);
            while neighbor != twin {
                if self.edge_data[edge_data_index(neighbor).0].active {
                    if num_neighbors == 0 {
                        first_neighbor = Some(neighbor);
                    }
                    num_neighbors += 1;
                }
                neighbor = rot_next(vd, neighbor);
            }

            // If we have a single neighbor then we can continue recursively.
            if num_neighbors == 1 {
                let first_neighbor = first_neighbor.unwrap();
                let (idx, reversed) = edge_data_index(first_neighbor);
                // Upstream re-tests `active` here; it is always true because the
                // counting loop above only counted active edges. Kept for shape.
                if self.edge_data[idx].active {
                    self.edge_data[idx].active = false;
                    polyline.points.push(vd_point(vd, first_neighbor, true));
                    if reversed {
                        polyline.width.push(self.edge_data[idx].width_end);
                        polyline.width.push(self.edge_data[idx].width_start);
                    } else {
                        polyline.width.push(self.edge_data[idx].width_start);
                        polyline.width.push(self.edge_data[idx].width_end);
                    }
                    edge = first_neighbor;
                    // Continue chaining.
                    continue;
                }
            } else if num_neighbors == 0 {
                polyline.endpoints.1 = true;
            } else {
                // T-shaped or star-shaped joint.
            }
            // Stop chaining.
            break;
        }
    }

    /// `MedialAxis::validate_edge(edge)`.
    ///
    /// Returns true and records the two cross-section widths in
    /// [`EdgeData`] when the edge belongs to the medial axis of a
    /// narrow region between `min_width` and `max_width`.
    fn validate_edge(&mut self, edge: EdgeIdx) -> bool {
        let vd = self.vd.as_ref().unwrap();
        let lines = &self.lines;
        let retrieve_segment = |cell: usize| -> Line { lines[vd.cell_source_index(cell)] };
        let retrieve_endpoint = |cell: usize| -> Point {
            let line = retrieve_segment(cell);
            if vd.cell_source_category(cell) == bvd::SourceCategory::SegmentStart {
                line.a
            } else {
                line.b
            }
        };

        // Construct the line representing this edge of the Voronoi diagram.
        //
        // Upstream quirk, preserved: the `double` Voronoi coordinates are
        // narrowed to `coord_t` by C++'s implicit double -> int64_t conversion,
        // which truncates toward zero. Rust's `as` does the same. Note that this
        // is *not* Arachne's `VoronoiUtils::to_point`, which rounds; using
        // rounding here would move edge endpoints by up to half a scaled unit
        // relative to upstream and shift the widths below.
        let line = Line::new(vd_point(vd, edge, false), vd_point(vd, edge, true));

        // Retrieve the original line segments which generated the edge we're
        // checking.
        let cell_l = vd.edge_cell(edge);
        let cell_r = vd.edge_cell(vd.edge_twin(edge));
        let segment_l = retrieve_segment(cell_l);
        let segment_r = retrieve_segment(cell_r);

        // Calculate the thickness of the cross-section at both the endpoints of
        // this edge. Our Voronoi edge is part of a CCW sequence going around its
        // Voronoi cell located on the left side (segment_l). This edge's twin
        // goes around segment_r. Thus segment_r is oriented in the same
        // direction as our main edge, and segment_l is oriented in the same
        // direction as our twin edge. We used to only consider the
        // (half-)distances to segment_r, and that works whenever segment_l and
        // segment_r are almost specular and facing. However, at curves they are
        // staggered and they only face for a very little length (our very short
        // edge represents such visibility). Both w0 and w1 can be calculated
        // either towards cell_l or cell_r with equal results by Voronoi
        // definition. When cell_l or cell_r don't refer to the segment but only
        // to an endpoint, we calculate the distance to that endpoint instead.
        let mut w0 = if vd.cell_contains_segment(cell_r) {
            segment_r.distance_to(line.a) * 2.
        } else {
            (retrieve_endpoint(cell_r) - line.a).to_vec2d().norm() * 2.
        };

        let mut w1 = if vd.cell_contains_segment(cell_l) {
            segment_l.distance_to(line.b) * 2.
        } else {
            (retrieve_endpoint(cell_l) - line.b).to_vec2d().norm() * 2.
        };

        if vd.cell_contains_segment(cell_l) && vd.cell_contains_segment(cell_r) {
            // Calculate the relative angle between the two boundary segments.
            let mut angle = (segment_r.orientation() - segment_l.orientation()).abs();
            if angle > PI {
                angle = 2. * PI - angle;
            }
            debug_assert!((0. ..=PI).contains(&angle));

            // fabs(angle) ranges from 0 (collinear, same direction) to PI
            // (collinear, opposite direction); we're interested only in segments
            // close to the second case (facing segments), so we allow some
            // tolerance. This filter ensures that we're dealing with a
            // narrow/oriented area (longer than thick). We don't run it on edges
            // not generated by two segments (thus generated by one segment and
            // the endpoint of another segment), since their orientation would
            // not be meaningful.
            if PI - angle > PI / 8. {
                // The angle is not narrow enough. Only apply this filter to
                // segments that are not too short, otherwise their angle could
                // possibly be not meaningful.
                //
                // Upstream quirk, preserved: `line.length() >= m_min_width`
                // compares a *length along the skeleton* against a *width*
                // threshold. It reads like a bug, but it is load bearing --
                // relaxing it lets wide, blunt corners into the skeleton.
                if w0 < scaled_epsilon() || w1 < scaled_epsilon() || line.length() >= self.min_width {
                    return false;
                }
            }
        } else if w0 < scaled_epsilon() || w1 < scaled_epsilon() {
            return false;
        }

        // Upstream quirk, preserved: the width window is an OR on each side, not
        // an AND. An edge survives when *either* endpoint is at least min_width
        // and *either* endpoint is at most max_width, so an edge that runs from
        // a too-thin end to a too-thick end is kept whole.
        if (w0 >= self.min_width || w1 >= self.min_width) && (w0 <= self.max_width || w1 <= self.max_width) {
            let (idx, reversed) = edge_data_index(edge);
            if reversed {
                std::mem::swap(&mut w0, &mut w1);
            }
            self.edge_data[idx].width_start = w0;
            self.edge_data[idx].width_end = w1;
            return true;
        }

        false
    }
}

/// The Voronoi endpoint of `edge` as a `Point`, narrowed the way upstream
/// narrows it.
///
/// `end == false` is `vertex0()`, `end == true` is `vertex1()`. See the note in
/// [`MedialAxis::validate_edge`] about truncation vs. rounding.
#[inline]
fn vd_point(vd: &VoronoiDiagram, edge: EdgeIdx, end: bool) -> Point {
    let v = if end {
        vd.edge_vertex1(edge)
    } else {
        vd.edge_vertex0(edge)
    }
    .expect("MedialAxis only walks finite Voronoi edges");
    let (x, y) = vd.vertex_xy(v);
    Point::new(x as i64, y as i64)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::libslic3r::scale_;
    use crate::polygon::Polygon;

    /// `Point::new_scale(mm, mm)`.
    fn p(x_mm: f64, y_mm: f64) -> Point {
        Point::new(scale_(x_mm) as i64, scale_(y_mm) as i64)
    }

    /// `ExPolygon` requires a counter-clockwise contour, and
    /// `annotate_inside_outside` relies on it to tell inside from outside (its
    /// upstream `annotate_vertex` assertion fires on a clockwise one). Assert
    /// rather than silently fix, so a test shape written the wrong way round is
    /// caught at its definition.
    fn expolygon(points: Vec<Point>) -> ExPolygon {
        let contour = Polygon::from_points(points);
        assert!(
            contour.is_counter_clockwise(),
            "test contours must be counter-clockwise"
        );
        ExPolygon::from_contour(contour)
    }

    fn medial_axis(ex: &ExPolygon, min_width: f64, max_width: f64) -> ThickPolylines {
        let mut out = ThickPolylines::new();
        MedialAxis::new(min_width, max_width, ex).build_thick(&mut out);
        out
    }

    fn total_length(pls: &ThickPolylines) -> f64 {
        pls.iter()
            .map(|pl| {
                pl.points
                    .windows(2)
                    .map(|w| (w[1] - w[0]).to_vec2d().norm())
                    .sum::<f64>()
            })
            .sum()
    }

    /// A 0.3 mm x 10 mm bar. Its raw skeleton is a single chain down the centre.
    #[test]
    fn thin_rectangle_yields_one_centred_polyline() {
        let ex = expolygon(vec![p(0., 0.), p(10., 0.), p(10., 0.3), p(0., 0.3)]);
        let pls = medial_axis(&ex, scale_(0.05), scale_(1.0));
        assert_eq!(pls.len(), 1, "expected a single skeleton chain, got {pls:?}");
        let pl = &pls[0];

        // Runs down the centre line y = 0.15 mm.
        for pt in &pl.points {
            let dy = (pt.y as f64 - scale_(0.15)).abs();
            assert!(
                dy < scale_(0.01),
                "medial axis point {pt:?} is not on the centre line"
            );
        }

        // Roughly 10 mm long: the raw skeleton stops short of the two end caps
        // by about half the width on each side.
        let len = crate::libslic3r::unscale_(total_length(&pls));
        assert!(
            (9.0..=10.0).contains(&len),
            "medial axis length {len} mm is not ~10 mm"
        );

        // Width is ~0.3 mm everywhere.
        for w in &pl.width {
            let w_mm = crate::libslic3r::unscale_(*w);
            assert!(
                (w_mm - 0.3).abs() < 0.02,
                "sampled width {w_mm} mm is not ~0.3 mm"
            );
        }
    }

    /// A rectangle wider than `max_width` is filtered out completely.
    #[test]
    fn rectangle_wider_than_max_width_is_filtered_out() {
        let ex = expolygon(vec![p(0., 0.), p(10., 0.), p(10., 2.0), p(0., 2.0)]);
        let pls = medial_axis(&ex, scale_(0.05), scale_(0.5));
        assert!(
            pls.is_empty(),
            "a 2 mm wide bar must not survive max_width = 0.5 mm, got {pls:?}"
        );
    }

    /// An L-shaped thin region must produce one connected polyline that turns the
    /// corner, not two disjoint pieces.
    #[test]
    fn l_shaped_thin_region_is_one_connected_polyline() {
        // Outer corner at (0,0), 0.4 mm thick arms 6 mm long.
        let t = 0.4;
        let ex = expolygon(vec![p(0., 0.), p(6., 0.), p(6., t), p(t, t), p(t, 6.), p(0., 6.)]);
        let pls = medial_axis(&ex, scale_(0.05), scale_(1.0));
        assert_eq!(
            pls.len(),
            1,
            "the L must stay a single chain around the corner, got {} pieces",
            pls.len()
        );
        let pl = &pls[0];
        // It must visit both arms: a point well out along +x and one well out
        // along +y.
        let far_x = pl.points.iter().any(|q| q.x > scale_(4.) as i64);
        let far_y = pl.points.iter().any(|q| q.y > scale_(4.) as i64);
        assert!(far_x && far_y, "the chain does not reach both arms");
    }

    /// A tapering wedge: the widths vary monotonically along the polyline.
    #[test]
    fn tapering_wedge_widths_are_monotonic() {
        // 10 mm long, 0.1 mm at x = 0 growing to 0.9 mm at x = 10.
        let ex = expolygon(vec![p(0., -0.05), p(10., -0.45), p(10., 0.45), p(0., 0.05)]);
        let pls = medial_axis(&ex, scale_(0.02), scale_(2.0));
        assert!(!pls.is_empty(), "the wedge must produce a skeleton");
        // Take the longest chain and read the widths in x order.
        let pl = pls
            .iter()
            .max_by(|a, b| a.points.len().cmp(&b.points.len()))
            .unwrap();
        let mut samples: Vec<(f64, f64)> = Vec::new();
        for (i, w) in pl.thicklines().iter().enumerate() {
            let _ = i;
            samples.push((w.a.x as f64, w.a_width));
            samples.push((w.b.x as f64, w.b_width));
        }
        samples.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
        // Non-decreasing width as x grows, up to a small numeric slack.
        for pair in samples.windows(2) {
            assert!(
                pair[1].1 >= pair[0].1 - scale_(0.01),
                "width dropped from {} to {} while x grew",
                pair[0].1,
                pair[1].1
            );
        }
        // And it really does taper: last is clearly wider than first.
        assert!(
            samples.last().unwrap().1 > samples[0].1 * 2.,
            "the wedge did not taper: {:?} .. {:?}",
            samples[0],
            samples.last().unwrap()
        );
    }

    /// `MedialAxis::build_thick` reuses one `reverse_polyline` across seed edges
    /// and relies on `ThickPolyline::clear()` clearing only `points` and `width`,
    /// exactly as upstream's does. Pinned here because the whole "sticky
    /// endpoints" behaviour documented in `build_thick` hangs off it: if
    /// `clear()` ever started resetting `endpoints`, the medial axis would
    /// silently change which thin walls get extended to the contour.
    #[test]
    fn thick_polyline_clear_preserves_endpoints() {
        let mut pl = ThickPolyline::new();
        pl.points.push(Point::new(0, 0));
        pl.points.push(Point::new(1, 0));
        pl.width.push(1.);
        pl.width.push(1.);
        pl.endpoints = (true, true);
        pl.clear();
        assert!(pl.points.is_empty());
        assert!(pl.width.is_empty());
        assert_eq!(
            pl.endpoints,
            (true, true),
            "ThickPolyline::clear() must not reset endpoints; MedialAxis depends on it"
        );
    }

    /// A thin cross: the skeleton breaks into chains that meet at the centre.
    ///
    /// One chain runs straight through the junction from arm tip to arm tip and
    /// is flagged as an endpoint at both ends; the others stop *at* the junction
    /// and are deliberately not flagged there, because
    /// `process_edge_neighbors` sets no endpoint flag when it stops at a T- or
    /// star-shaped joint. That distinction is what `ExPolygon::medial_axis` uses
    /// to decide which ends to extend out to the contour.
    #[test]
    fn thin_cross_breaks_into_chains_meeting_at_the_centre() {
        let t = 0.2; // half thickness of each arm
        let a = 5.0; // arm reach
        let ex = expolygon(vec![
            p(-t, -a),
            p(t, -a),
            p(t, -t),
            p(a, -t),
            p(a, t),
            p(t, t),
            p(t, a),
            p(-t, a),
            p(-t, t),
            p(-a, t),
            p(-a, -t),
            p(-t, -t),
        ]);
        let pls = medial_axis(&ex, scale_(0.05), scale_(1.0));
        assert_eq!(
            pls.len(),
            3,
            "a thin cross gives one through-chain plus two stubs, got {}",
            pls.len()
        );

        let centre = Point::new(0, 0);
        // Every chain touches the centre, either as an end or as an interior point.
        for pl in &pls {
            assert!(
                pl.points.contains(&centre),
                "chain {:?} does not pass through the centre",
                pl.points
            );
        }

        // The chains that stop at the centre are not flagged as endpoints there.
        for pl in &pls {
            if pl.points[0] == centre {
                assert!(
                    !pl.endpoints.0,
                    "a chain stopping at a star junction must not be flagged as an endpoint"
                );
            }
            if *pl.points.last().unwrap() == centre {
                assert!(!pl.endpoints.1);
            }
        }

        // Exactly one chain runs right through, flagged at both arm tips.
        let through: Vec<_> = pls.iter().filter(|pl| pl.endpoints.0 && pl.endpoints.1).collect();
        assert_eq!(through.len(), 1, "exactly one chain crosses the junction");
        assert_ne!(through[0].points[0], centre);
        assert_ne!(*through[0].points.last().unwrap(), centre);
    }

    /// A square is not a thin region: no edge passes the "facing segments"
    /// angle filter with a small `min_width`, so nothing is emitted.
    #[test]
    fn fat_square_yields_nothing_below_max_width() {
        let ex = expolygon(vec![p(0., 0.), p(5., 0.), p(5., 5.), p(0., 5.)]);
        let pls = medial_axis(&ex, scale_(0.1), scale_(0.6));
        assert!(pls.is_empty(), "a 5 mm square is not a thin wall: {pls:?}");
    }

    /// `MedialAxis::build(Polylines*)` returns the same geometry without widths.
    #[test]
    fn polylines_overload_matches_the_thick_one() {
        let ex = expolygon(vec![p(0., 0.), p(10., 0.), p(10., 0.3), p(0., 0.3)]);
        let thick = medial_axis(&ex, scale_(0.05), scale_(1.0));
        let mut plain = Polylines::new();
        MedialAxis::new(scale_(0.05), scale_(1.0), &ex).build(&mut plain);
        assert_eq!(plain.len(), thick.len());
        for (a, b) in plain.iter().zip(thick.iter()) {
            assert_eq!(a.points, b.points);
        }
    }
}
